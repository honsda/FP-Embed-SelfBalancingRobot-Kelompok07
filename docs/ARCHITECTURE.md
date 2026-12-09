# Architecture

## Why this split

A self-balancing robot is a 250 Hz control loop with a hard deadline: every
missed tick is a visible wobble. Splitting it by *direction of data flow*
(input vs output) puts the slow I2C work and the time-critical PWM work on
different cores, so neither can starve the other.

```
                    ┌─────────────────────────── CORE 1 (input) ──┐
                    │                                             │
  MPU6050 ──INT──▶ GPIO ISR ──notify──▶ [imu task, prio 6, 500 Hz] │
                                          │  I2C burst read 14 B  │
                                          │  complementary filter │
                                          ▼                       │
                                   ┌──────────────┐               │
                                   │  shared::    │  spinlock     │
                                   │  ImuState    │  (~40 bytes)  │
                                   └──────┬───────┘               │
                    └──────────────────────┼────────────────────┘
                                           │  read-only snapshot
                    ┌──────────────────────▼──── CORE 0 (output) ─┐
                    │  [control task, prio 7, 250 Hz]             │
                    │      │ PID + yaw damping                    │
                    │      ▼                                      │
                    │   DRV8833 L/R  ──▶ motors                   │
                    └─────────────────────────────────────────────┘
```

The two tasks never call each other. They share only `ImuState` (producer:
IMU task) and `DriveState` (producer: control task), each behind its own
`portMUX_TYPE` spinlock. Critical sections touch ~40 bytes, so the hold
time is well under a microsecond.

## Why the IMU is interrupt-driven and the controller is timer-driven

**IMU — event driven.** The MPU6050 raises an INT pulse when a fresh sample
is in the FIFO-less output registers. Sampling *on that pulse* means the
filter's `dt` is the chip's actual sample period, there is no aliasing, and
there is no risk of reading the same sample twice (which silently halves
your effective rate and corrupts the derivative term).

The ISR is deliberately trivial:

```cpp
void IRAM_ATTR onDataReady() {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(s_task, &woken);
  portYIELD_FROM_ISR(woken);
}
```

Newsflash for the I2C: never do a 400 kHz bus transaction in an ISR. The
notification costs ~1 µs and lets FreeRTOS pick the right moment to wake
the task.

**Controller — timer driven.** The PID needs a *known* `dt`, not a
*measured* one, otherwise an I2C hiccup changes your loop gain and can
destabilise the robot. `vTaskDelayUntil()` gives an exact 4 ms period at
250 Hz (it compensates for the execution time of each iteration).

## Interrupt inventory

| source | mechanism | why |
|---|---|---|
| MPU6050 data ready | GPIO ISR → task notify | sleep instead of busy-polling at 500 Hz |
| (none) motor | LEDC peripheral | PWM generated in silicon, no CPU after setup |

There is no software timer ISR anywhere, and nothing does floating-point
math in an ISR. This build has no encoder inputs — it is IMU-only.

## Where the time goes (250 Hz budget = 4.0 ms)

| stage | typical |
|---|---|
| I2C burst, 14 bytes @ 400 kHz | 0.32 ms |
| complementary filter + publish | < 0.01 ms |
| PID + yaw damping + 2× PWM write | < 0.005 ms |
| one HTTP poll, JSON reply | ~1 ms (core 1, priority 1) |

That is why telemetry and HTTP sit on `loop()` at priority 1: they are the
only things in the system with unbounded execution time, so they get the
leftovers. Nothing in the real-time path calls `printf` — log messages go
through a small spinlock-protected ring in `logq.cpp` and are printed later,
in bulk, by the telemetry task.

## The control law

```
sp     = trim + lean                // trim from z/t, lean from the joystick
error  = sp - pitch
base   = Kp·error + Ki·∫error + Kd·(0 - pitchRate)
         ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
         D acts on the gyro, not on d(error)/dt

turn   = Kturn · (yawCmd - yawRate)   // yawCmd = 0 => plain damping
left   = base - turn
right  = base + turn
```

Notes:

* **D on measurement.** Differencing the fused angle amplifies accelerometer
  noise; the gyro already gives you a clean rate. It also removes
  derivative kick whenever `setpoint` moves.
* **Integrator clamped** to ±`PID_I_LIMIT` and only advanced while the
  output is not saturated in the direction the error is pushing.
* **Positive feedback is the point.** Lean forward → pitch > 0 → error < 0
  → negative base → wheels drive forward under the falling mass. If the
  robot runs *away* from the fall, the sign is inverted — stop and fix the
  axis convention before tuning further.

### Steering

`sp` is not the mechanical upright angle, it is where you *want* the robot
to lean. A constant forward lean makes the wheels accelerate forward, which
is how every two-wheel balancing vehicle moves. So:

| joystick | changes | effect |
|---|---|---|
| Y (up/down) | `lean`, ±`RC_MAX_LEAN_DEG` | accelerate / reverse |
| X (left/right) | `yawCmd`, ±`RC_MAX_YAW_DPS` | differential wheel speed |

Both are slew-limited (`RC_LEAN_SLEW_DPS`, `RC_YAW_SLEW_DPS`) so a stick
flick becomes a ramp, not a step.

**Yaw sign.** Positive yaw rate is counter-clockwise seen from above, i.e.
a left turn, and a left turn needs the *right* wheel faster. That is why
`turn` is subtracted from the left wheel and added to the right. With
`yawCmd = 0` the term collapses to `-Kturn·yawRate`, which damps any
unwanted rotation from motor mismatch.

If the robot slowly spins with the stick centred, the gyro's Z axis is
mounted inverted relative to the wheels: flip `IMU_YAW_SIGN` in `config.h`
rather than editing the maths.

### Dead-man timer

`setDrive()` only records a timestamp. The control task checks it every
tick:

```c
rcOk = (now - lastRc) < RC_TIMEOUT_MS;      // 400 ms
if (!rcOk) { leanTarget = 0; yawTarget = 0; }
```

Because this lives on the control core, it is immune to the web task
hanging, the browser dying, or Wi-Fi dropping. Losing the controller
cannot leave the robot driving into a wall.

## Dashboard and the Wi-Fi tax

The ESP32-S3 Arduino build pins the Wi-Fi driver tasks to **core 0**. That
is a Kconfig value compiled into the prebuilt `libnet80211.a`, so no build
flag here can move it. Core 0 is also where the control task lives, which
means the dashboard is the one feature that can disturb the output side.
The design accepts that and makes it visible rather than hiding it.

Priority ladder on core 0:

| prio | task | consequence |
|---|---|---|
| 23 | Wi-Fi event / timer | can preempt the control tick, but only for ~100-500 µs |
| **20** | **control** | our 4 ms tick |
| 18 | lwIP | cannot delay a tick at all |
| 1 | `loop()` | HTTP, serial, telemetry |

Two things make this survivable:

* **The input core is untouched.** The IMU task is on core 1, and the Wi-Fi
  driver never runs there. The 500 Hz sensor path is immune, so the data
  feeding the filter has no network jitter — only the 250 Hz tick that
  consumes it does.
* **Control outranks lwIP.** A burst of TCP processing cannot push the tick
  around; only the Wi-Fi driver itself can, and only briefly.

The dashboard reports the damage directly: `jitter` is the worst deviation
from the 4 ms period over the last second.

```
Wi-Fi off      jitter ~ 20-80 us
dashboard on   jitter ~ 200-800 us  (occasional 3 ms spike)
```

If that is not acceptable — a competition run, for example — either set
`WEB_ENABLED 0` in `config.h` or send `x` over serial to kill the radio at
runtime and power-cycle later.

### Why HTTP polling instead of WebSocket

A WebSocket needs a persistent connection serviced by an async task, and
every off-the-shelf async server brings a library dependency with its own
scheduling behaviour. The dashboard needs 10 Hz of numbers and one button
press at a time. `WebServer` + `fetch()` polling is ~30 lines, uses only
core libraries, and the entire cost lands in `loop()` at priority 1 on
core 1, where it can only steal idle time.

### Cost of the page

| item | cost |
|---|---|
| HTML in flash | 11 KB (one `PROGMEM` string, no LittleFS upload step) |
| RAM once Wi-Fi is up | +29 KB (49 KB total, 15% of the heap) |
| per poll | ~250 byte JSON, ~1 ms of core-1 idle time |

## Tuning, in the only order that works

1. **Motors, no PID.** Disarm. Temporarily call
   `s_left.set(0.3f)` from `control::begin()` and confirm both wheels push
   the robot *forward*. Fix `MOTOR_L_INVERT` / `MOTOR_R_INVERT` if not.
2. **Zero the setpoint.** Hold the robot upright, send `z`. Now "upright"
   is 0°.
3. **Kp only.** `p 0.15`, then `i 0` `k 0`. Arm. Raise Kp in 0.05 steps
   until the robot oscillates, then back off ~30 %. Around 0.25–0.45 for a
   ~1 kg bot; it depends on wheel size and CoG height.
4. **Kd.** Now add `k` in 0.001 steps. It kills the high-frequency wobble.
   Too much and the motors buzz and the robot feels "numb".
5. **Ki.** Last, and small. `i 0.5` → `i 2.0`. It removes the slow drift
   where the robot slowly rolls forward. Too much and it hunts.
6. **Kturn.** Only if the robot yaws. 0.004 is a reasonable start.

If it ever runs away at full throttle, the first suspect is an inverted
sign in step 1, not the gains.

## Extending

* **Velocity loop (needs encoders — not fitted).** The placeholder in
  `control.cpp` is compiled out. With discs fitted, it adds
  `Kv × (0 − velocity)` onto `base`. Keep Kv tiny; the angle loop must
  remain dominant or the robot becomes a segway that runs away.
* **Different driver.** TB6612 and DRV8848 use the same IN1/IN2 scheme —
  only `motor.cpp` changes. Stepper drivers (DRV8825) need a fundamentally
  different interface and are not worth it for this robot.
* **Wireless tuning.** Already in: the dashboard calls the same `cmd::execute()`
  as the serial console. Anything new added there is instantly available on
  both transports — the usual mistake is writing a second parser for the web
  layer and letting the two drift.
