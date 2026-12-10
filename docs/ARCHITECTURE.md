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
err    = pitch - sp              // + = leaning forward
sp     = trim + lean             // trim from z/t, lean from the joystick
base   = Kp·err + Ki·∫err + Kd·pitchRate
         ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
         D acts on the gyro, not on d(err)/dt

turn   = Kturn · (yawCmd - yawRate)   // yawCmd = 0 => plain damping
left   = base - turn
right  = base + turn
```

Notes:

* **Sign convention.** `err` is *measurement minus setpoint*, so it is
  positive when the robot leans forward, which is also the direction the
  wheels must turn to get back under the centre of mass. Every gain is
  therefore **positive**. Writing it the other way round (`sp - pitch`)
  needs negative gains on an unstable plant, and if you get it wrong the
  wheels drive *away* from the fall and the robot is down in about 0.4 s
  with no gain able to help. This is the single most common way to break a
  balancing robot, so `Pid::update()` takes `(err, rate, dt)` rather than
  `(setpoint, meas, rate, dt)` — the compiler cannot save you, but the
  signature at least makes the intent obvious.
* **D on measurement.** Differencing the fused angle amplifies accelerometer
  noise; the gyro already gives you a clean rate. It also removes
  derivative kick whenever `setpoint` moves.
* **Integrator clamped** to ±`PID_I_LIMIT` (0.15) and only advanced while
  the output is not saturated in the direction the error is pushing. The
  clamp must stay below the output range, or the loop can wind up and then
  spend a second unwinding.
* **The integrator is gated.** Anti-windup on the *output* is not enough
  here: the output never saturates on a balancing robot, so a 0.1° standing
  error ramps the integrator into its 0.15 limit in ~10 s and then acts as
  a constant 15% duty push. Bench log: `pitch +0.86, sp +0.76, out +0.159`.
  The integrator therefore only runs outside `PID_I_BAND_DEG` (0.5°) and
  leaks at `PID_I_LEAK_HZ` (2/s) inside it. The same pose then reads
  `out +0.01` indefinitely.
* **Ki is not optional.** With `Ki = 0` the simulation falls over even with
  a perfectly good P and D: a small gyro bias or a CG offset leaves a
  standing angle error that nothing else removes. The gate above keeps
  that correction without letting it become a velocity command.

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

### Auto-arm at boot

The robot is expected to balance the moment power is applied, so the
control task offers one automatic arm per boot. The gate is the same test
a manual arm uses, plus a hold:

```c
tilt = |pitch - setpoint|
if (tilt < ARM_TILT_DEG && |pitchRate| < ARM_RATE_DPS) held++;
else held = 0;
if (held >= AUTO_ARM_HOLD_MS && now - lastDisarm > AUTO_ARM_COOLDOWN) {
  trim = pitch; arm();
}
```

`trim = pitch` is the second half of the fix. The V3.6 chassis rests at
about +1.2°, and this build has no wheel feedback: with `sp = 0` the
integral saturates at its +0.15 limit and the robot drives off until it
falls. Measured on the bench, `out` sat at **+0.26** with `sp = 0` and at
**+0.01** after `z`/auto-trim — same robot, same pose. Auto-trim makes
the boot-time upright reading the setpoint, so the first few seconds are
neutral instead of a forced run. The gate is `|pitch| <= 3°` so a chassis
held at a strange angle cannot arm with a bogus lean target.

Four properties matter:

* **It cannot fire before the IMU is trustworthy.** `step()` returns early
  on a stale snapshot, so auto-arm only sees samples published after gyro
  calibration. The 300 ms hold is measured on that real data.
* **It zeroes the setpoint.** `AUTO_TRIM` makes the measured upright angle
  the balance target, which removes the constant integral drive that made
  the robot run away on the first attempt.
* **A standing offer.** Unlike the first revision, arming does not consume
  the offer. The robot may be powered up lying on its side; when it is
  later stood upright it arms within 300 ms. A 1 s cooldown after any
  disarm keeps a fall from bouncing straight back into an arm.
* **A human can always stop it.** `d` (serial, dashboard, Blynk) clears
  the offer until the next power-up; `FAILSAFE` does the same. A robot put
  down on purpose stays down.
* **No new failure mode.** Auto-arm only chooses *when* to call the same
  arm path; the tilt cutoff, IMU failsafe and dead-man timer are unchanged.

`AUTO_ARM 0` in `config.h` restores command-only arming for bench work.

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

## Blynk: the cloud as a setpoint source

`blynkcloud.cpp` is the optional Blynk client. It is compiled only when
`BLYNK_ENABLED 1`; otherwise it is three empty stubs, so the default build
has no Blynk symbols and no credentials.

The rule that keeps it safe is the same one the dashboard follows: **the
network writes a setpoint, never a duty**. `BLYNK_WRITE(V0/V1)` stores a
lean angle and a yaw rate, and `poll()` hands them to `control::setDrive()`
— the exact function the HTTP `/api/drive` endpoint uses. The PID, the
failsafe checks and the 400 ms dead-man timer all stay local and unchanged.

Three details are deliberate:

* **No `syncVirtual()` on connect.** Syncing `V0/V1/V2` would replay the
  last values stored in the cloud. A switch left ON from yesterday would
  arm the robot during boot. Instead the device *writes* its real arm state
  to `V2` so the widget catches up.
* **A 1.2 s replay window.** Blynk only pushes a value when it changes, so
  a slider would starve the 400 ms watchdog. The last command is re-sent
  at 25 Hz for `BLYNK_CMD_HOLD_MS`, then dropped. A joystick, which streams
  while touched, behaves normally; a slider stops the robot after 1.2 s.
* **AP+STA.** `webui::begin()` selects `WIFI_AP_STA` when Blynk is enabled,
  so the dashboard AP on `192.168.4.1` survives a dead router. If
  `WEB_ENABLED 0` there is no AP, but Blynk still runs.

Traffic budget: 4 telemetry pins at 2 Hz = 8 outgoing commands/s, under
`BLYNK_MSG_LIMIT` (15/s). Exceeding that limit makes `sendCmd()` spin in
`run()` until the slot frees, which would show up as `loop()` jitter — not
as a control failure, since the control task is on the other core.

Protocol work happens in `loop()` at priority 1 on core 1, next to the HTTP
server. Cloud latency (100–500 ms) is irrelevant to balance because the
robot never waits for the cloud to decide how to stay upright.

Two costs are worth knowing. `WiFi.setSleep(false)` is called before the
join so that the station does not add 100–300 ms of latency, which costs a
few tens of mA. And a *reconnect* attempt runs inside `loop()`: a dead
router can block that task for a few seconds, which stalls the console and
the dashboard but not the IMU task (priority 6, same core) or the control
task (other core).

## Tuning, in the only order that works

> The shipped defaults (`Kp 0.090`, `Ki 0.150`, `Kd 0.0060`) are not
> guesses: they come from the V3.6 mass/CG/motor model in `sim/` and are
> verified against this exact `Pid` class. If your build matches the
> specification, they should work on the first arm. Tune anyway — every
> printed robot differs by a few percent.

1. **Axis first, before any gain.** Arm nothing. Open the dashboard and
   tilt the robot *forward*. `pitch` must go **positive**. If it goes
   negative, set `IMU_PITCH_SIGN` to `-1.0f` in `config.h`; if it barely
   moves at all, the wrong accelerometer axis is selected — check
   `IMU_BALANCE_AXIS_Y` (the V3.6 frame balances about **Y**). Getting this
   wrong is not a tuning problem and no gain will fix it.
2. **Motors, no PID.** Disarm. Temporarily call
   `s_left.set(0.3f)` from `control::begin()` and confirm both wheels push
   the robot *forward*. Fix `MOTOR_L_INVERT` / `MOTOR_R_INVERT` if not.
3. **Zero the setpoint.** Hold the robot upright, send `z`. Now "upright"
   is 0°.
4. **Kp only.** `i 0` `k 0`. Arm. Raise Kp in 0.01 steps until the robot
   oscillates, then back off ~30 %. For the V3.6 geometry the useful window
   is roughly **0.05–0.09**; below `Kp_min = 0.020` the pendulum cannot be
   held at all, and above ~0.10 the duty saturates before the robot can
   catch an 8° lean, so it falls.
5. **Kd.** Now add `k` in 0.001 steps. It kills the high-frequency wobble.
   Too much and the motors buzz and the robot feels "numb".
6. **Ki.** Last, and small: `i 0.1` → `i 0.3`. It removes the slow drift
   where the robot leans and rolls away. Too much and it hunts.
7. **Kturn.** Only if the robot yaws. 0.004 is a reasonable start.

If it ever runs away at full throttle, the first suspect is step 1 (axis or
sign), not the gains. `python sim/run.py` reproduces both failure modes and
the working configuration.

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
