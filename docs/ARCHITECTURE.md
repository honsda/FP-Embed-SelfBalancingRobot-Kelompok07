# Architecture

## Why this split

A self-balancing robot is a 250 Hz control loop with a hard deadline: every
missed tick is a visible wobble. Splitting it by *direction of data flow*
(input vs output) puts the slow I2C work and the time-critical PWM work on
different cores, so neither can starve the other.

```
                    ┌─────────────────────────── CORE 1 (input) ──┐
                    │                                             │
  MPU6050 ──I2C──▶ [imu task, prio 6]                           │
            (INT optional, dashed)  500 Hz configured            │
                    │  timer-paced poll (≈376 Hz on this board)   │
                    │  I2C burst read 14 B                        │
                    │  complementary filter                       │
                    ▼                                             │
             ┌──────────────┐                                     │
             │  shared::    │  spinlock                           │
             │  ImuState    │  (~40 bytes)                        │
             └──────┬───────┘                                     │
                    └──────────────────────┼──────────────────────┘
                                           │  read-only snapshot
                    ┌──────────────────────▼──── CORE 0 (output) ─┐
                    │  [control task, prio 20, 250 Hz]            │
                    │      │ PID + yaw damping                    │
                    │      ▼                                      │
                    │   DRV8833 L/R  ──▶ motors                   │
                    └─────────────────────────────────────────────┘
```

The two tasks never call each other. They share only `ImuState` (producer:
IMU task) and `DriveState` (producer: control task), each behind its own
`portMUX_TYPE` spinlock. Critical sections touch ~40 bytes, so the hold
time is well under a microsecond.

## Why the IMU is polled and the controller is timer-driven

**IMU — timer-paced by default.** The shipped GY-521 module has no INT pin
broken out, so `config.h` sets `IMU_USE_INT 0`. The IMU task waits on its
notification with a one-sample timeout, then reads the output registers even
when the timeout expired. Measured on this board the publish rate is
**≈376 Hz**, comfortably above the 250 Hz control loop, with a little more
timestamp jitter than a sensor-clocked design.

An INT wire is still supported and remains the better option when the
breakout exposes it. With `IMU_USE_INT 1` the MPU6050 raises a pulse when a
fresh sample is in the FIFO-less output registers. Sampling *on that pulse*
means the filter's `dt` is the chip's actual sample period and there is no
risk of reading the same sample twice. The ISR stays deliberately trivial:

```cpp
void IRAM_ATTR onDataReady() {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(s_task, &woken);
  portYIELD_FROM_ISR(woken);
}
```

Never do a 400 kHz I2C transaction in an ISR. The notification costs ~1 µs
and lets FreeRTOS pick the right moment to wake the task. Do **not** leave
`IMU_USE_INT 1` with GPIO 10 floating: the pin picks up noise and fires
spurious interrupts, so the task reads the same sample twice.

**Controller — timer driven.** The PID needs a *known* `dt`, not a
*measured* one, otherwise an I2C hiccup changes your loop gain and can
destabilise the robot. `vTaskDelayUntil()` gives an exact 4 ms period at
250 Hz (it compensates for the execution time of each iteration).

## Interrupt inventory

| source | mechanism | why |
|---|---|---|
| MPU6050 data ready (**optional**) | GPIO ISR → task notify, only when `IMU_USE_INT 1` | sleep until the chip has a sample |
| (none) motor | LEDC peripheral | PWM generated in silicon, no CPU after setup |

The default build has no IMU interrupt at all: the task paces itself on a
FreeRTOS timer and polls the sensor. There is no software timer ISR
anywhere, and nothing does floating-point math in an ISR. This build has no
encoder inputs — it is IMU-only.

## Where the time goes (250 Hz budget = 4.0 ms)

| stage | typical |
|---|---|
| I2C burst, 14 bytes @ 400 kHz | 0.32 ms per sample |
| complementary filter + publish | < 0.01 ms |
| PID + yaw damping + 2× PWM write | < 0.005 ms |
| one HTTP poll, JSON reply | ~1 ms (core 1, priority 1) |

The IMU task wakes every 2 ms (500 Hz target). In polling mode the wake is
a timeout rather than a sensor pulse, and the read itself adds time to the
period; the measured publish rate is ≈376 Hz rather than 500 Hz.

That is why telemetry and HTTP sit on `loop()` at priority 1: they are the
only things in the system with unbounded execution time, so they get the
leftovers. Nothing in the real-time path calls `printf` — log messages go
through a small spinlock-protected ring in `logq.cpp` and are printed later,
in bulk, by the telemetry task.

## The control law

```
err    = pitch - sp              // sign follows the mounted IMU frame
sp     = trim + lean             // trim from z/t, lean from the joystick
base   = Kp·err + Ki·∫err + Kd·pitchRate
         ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
         D acts on the gyro, not on d(err)/dt

turn   = Kturn · (yawCmd - yawRate)   // yawCmd = 0 => plain damping
left   = base - turn
right  = base + turn
```

Notes:

* **Sign convention.** `err` is *measurement minus setpoint*, and `rate`
  comes from the same IMU frame, so both flip together. On this build a
  forward lean reads **positive**, which is the convention `include/pid.h`
  documents, so every gain is **positive**. `MOTOR_L_INVERT` /
  `MOTOR_R_INVERT` exist to fix the wheel *wiring*; they are not the knob for
  a wrong pitch sign.

  Two different faults look similar and have different fixes:

  | pitch when tilted forward | fault | fix |
  |---|---|---|
  | ~0, barely moves | wrong *axis* — the angle is coming from the roll plane | `IMU_BALANCE_AXIS_Y` / `axisTilt()` |
  | drives *away* from the fall and accelerates | the loop direction bit is wrong — a mounting fact, not derivable from the axes | `y!` (live), then `z`, then `S` |
  | plausible, but the robot drives *away* from the fall | angle and rate disagree in sign — the filter settles at `-theta` while the accel publishes `+theta` | pair `atan2(-ax, az)` with `+gy` (mirror the roll pair, `atan2(+ay, az)` with `+gx`) |

  A wrong sign is not a tuning problem: the loop becomes positive feedback,
  the command pins at 100 % duty, the robot swings about ±10° for a few
  seconds and then goes over, and no gain can rescue it. On the flight log a
  correct sign gives `corr(err, rate) < 0`; an inverted one gives **positive**
  (energy is being pumped into the oscillation).

  `Pid::update()` takes `(err, rate, dt)` rather than
  `(setpoint, meas, rate, dt)` — the compiler cannot catch a sign error, but
  the signature at least makes the intent obvious.
* **D on measurement.** Differencing the fused angle amplifies accelerometer
  noise; the gyro already gives you a clean rate. It also removes
  derivative kick whenever `setpoint` moves.
* **Integrator clamped** to ±`PID_I_LIMIT` (**0.05**) and only advanced
  while the output is not saturated in the direction the error is pushing.
  The clamp must stay below the output range, or the loop can wind up and
  then spend a second unwinding. The value is live-tunable with `n<v>`;
  0.15–0.25 gives the trim "teeth" but tends to hunt.
* **The integrator is gated.** Anti-windup on the *output* is not enough
  here: the output never saturates on a balancing robot, so a 0.1° standing
  error ramps the integrator into its limit and then acts as a constant
  duty push. With the old 0.15 limit the bench log read
  `pitch +0.86, sp +0.76, out +0.159`; the shipped 0.05 limit caps that at
  a quarter of the old push. The integrator therefore only runs outside
  `PID_I_BAND_DEG` (0.5°) and leaks at `PID_I_LEAK_HZ` (2/s) inside it.
  The same pose now reads `out +0.01` indefinitely.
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
rather than editing the maths. The `Y` command flips it live (disarmed only)
for the hand-twist test described in `docs/WIRING.md`; `Y!` twice restores it.
This build uses **-1.0f**, measured by fitting the armed flight log
(`d(yawRate)/dt` against the applied differential) rather than inferred from
the axes; the sign is a property of the motor/IMU wiring, so it must be
re-checked after either is changed.
The differential is also clamped to `TURN_MAX` so a large yaw swing can never
zero one wheel against the balance command. `g<v>` and `G<v>` tune the gain
and the clamp without a reflash.

The base is additionally limited to `1 - |turn|` before the differential is
added. Clamping the two wheels separately seems equivalent, but once the
balance base reaches the rail the wheel that gets `turn` added is already
pinned, so only part of the requested differential reaches the motors. That
loss lands exactly when the robot is running fast, and a runaway then turns
into a spin and a roll. Trading a little thrust for the full `2·turn` of yaw
authority keeps the steering loop able to work while the balance loop is
saturated.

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

### Auto-arm (opt-in, off by default)

The shipped build is **command-only**: `AUTO_ARM 0` and `AUTO_TRIM 0`, so
the robot stays disarmed until the operator sends `a`, presses ARM on the
dashboard, or flips the Blynk switch. That is deliberate — a robot that
arms itself on the bench is an expensive failure mode.

Setting `AUTO_ARM 1` re-enables the feature. The control task then offers
an automatic arm whenever the same gates as a manual arm pass, plus a
hold:

```c
// Judged over a ~2 s window, NOT instantaneously. Hand tremor is 8-20 dps
// peak, so an instantaneous rate test refuses every attempt to arm or zero
// the robot while holding it. Note the gate uses the ANGLE only - the gyro
// rate carries a residual bias and cannot distinguish bias from motion.
tilt   = |mean(pitch, 2s) - setpoint|
spread = 2 * stdev(pitch, 2s)      // NOT half peak-to-peak - see below
trend  = mean(newest half) - mean(oldest half)
still  = spread < HOLD_MAX_SPREAD_DEG &&
         |trend| < HOLD_MAX_TREND_DEG &&
         ARM_AMAG_MIN <= mean(|a|, 2s) <= ARM_AMAG_MAX &&
         az > ARM_MIN_AZ_G
if (tilt < ARM_TILT_DEG && still && now - lastDisarm > AUTO_ARM_COOLDOWN)
  held++;
else
  held = 0;
if (held >= AUTO_ARM_HOLD_MS) {
  if (AUTO_TRIM) trim = pitch;
  arm();
}
```

> **`spread` is 2 sigma, not half peak-to-peak.** Half peak-to-peak is set by
> the single worst sample in the window, and a hand-held robot always has one:
> at 1.5 deg of gaussian tremor the peak-to-peak is ~6 sigma, so the old metric
> scored a 3.2 deg "spread" against a 3 deg limit and refused a robot that was
> effectively motionless. 2 sigma is ~1.4x the amplitude of a sinusoid, so the
> threshold keeps its meaning while a lone spike no longer decides.
>
> **The stillness gate judges `|a|`, not the accelerometer angle.** It used to
> require `|mean(accPitch) - mean(pitch)|` to be small, which failed twice
> over. First, it deadlocked: the zero-rate update that pulls the fused angle
> back onto the accelerometer was gated on the same predicate, so a large
> disagreement switched off the only mechanism that could resolve it.
> Second, it punished the operator — the accelerometer *angle* is corrupted by
> any non-gravity force, so bracing the robot against a wall to stop it
> wobbling made the refusal **more** certain. `|a|` is the honest contact
> test: it reads 1.00 g at any attitude under gravity alone, and a hand or a
> wall moves it without saying anything about direction. `ok` from
> `holdStats()` therefore means one thing only — the angle was not swinging —
> and callers apply `amagOk()` separately.

`AUTO_TRIM 1` is the second half of the feature. The V3.6 chassis rests at
about +1.2°, and this build has no wheel feedback: with `sp = 0` the
integrator saturates and the robot drives off until it falls. Measured on
the bench with the old 0.15 limit, `out` sat at **+0.26** with `sp = 0` and
at **+0.01** after `z`/auto-trim — same robot, same pose. Auto-trim makes
the measured upright angle the setpoint, so the first few seconds are
neutral instead of a forced run. The gate is `|pitch| <= 3°` so a chassis
held at a strange angle cannot arm with a bogus lean target.

With the feature enabled, these properties matter:

* **It cannot fire before the IMU is trustworthy.** `step()` returns early
  on a stale snapshot, so auto-arm only sees samples published after gyro
  calibration. The 300 ms hold is measured on that real data.
* **The offer stays open.** `AUTO_ARM_WINDOW_MS 0` means the robot may be
  powered up lying on its side and still arms within 300 ms of being stood
  upright. A 1 s `AUTO_ARM_COOLDOWN_MS` after any disarm keeps a fall from
  bouncing straight back into an arm.
* **A human can always stop it.** `d` (serial, dashboard, Blynk) clears
  the offer until the next power-up; `FAILSAFE` does the same. A robot put
  down on purpose stays down.
* **No new failure mode.** Auto-arm only chooses *when* to call the same
  arm path; the tilt cutoff, IMU failsafe and dead-man timer are unchanged.

On the shipped build, do the equivalent by hand: hold the robot upright,
send `z` to make that angle the setpoint, then `a` to arm.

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
  driver never runs there. The sensor path (500 Hz configured, ≈376 Hz
  polled on this board) is immune, so the data feeding the filter has no
  network jitter — only the 250 Hz tick that consumes it does.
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
scheduling behaviour. The dashboard needs a handful of numbers per second
and one button press at a time. `WebServer` + `fetch()` polling is ~30
lines, uses only core libraries, and the entire cost lands in `loop()` at
priority 1 on core 1, where it can only steal idle time.

The page polls `/api/state` at **4 Hz** (`POLL_MS 250`) with one request in
flight, stops when the tab is hidden, and backs off to 1 s after a failure.
Ten hertz was tried and made the display *worse*: a response can take
~56 ms on this AP (up to ~190 ms when a flash write lands), so at 100 ms
intervals requests queued and the numbers shown came from two or three
replies ago.

### Cost of the page

| item | cost |
|---|---|
| HTML in flash | ~11 KB per page (`PROGMEM` string, no LittleFS upload step) |
| RAM once Wi-Fi is up | the largest single consumer; see the build table in `README.md` §8.1 |
| per poll | ~250 byte JSON, ~1 ms of core-1 idle time (4 polls/s) |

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

> The shipped defaults (`Kp 0.120`, `Ki 0.030`, `Kd 0.012`, `I_LIMIT 0.05`)
> are a later, hand-tuned set. The `sim/` model that produced the previous
> 0.090 / 0.150 / 0.0060 values has **not** been updated to match them, so
> `sim/run.py` currently describes a different controller. `sim/verify.py`
> only proves the `Pid` maths is identical to the Python port — it does not
> validate the gains. Tune on the robot.
>
> **Zero before every session.** `z` (or auto-trim) now refuses unless the
> robot was genuinely still over the last ~2 s, because a latched offset is
> permanent and drives the robot past vertical. The gate is a *window*, not
> an instantaneous sample: a human holding the robot cannot beat 8-20 dps of
> peak tremor, so the old instantaneous 3 dps test rejected every `z` and `a`
> the operator ever tried. `src/control.cpp` averages ~2 s and tests the
> SPREAD and TREND of the angle (`HOLD_MAX_SPREAD_DEG`, `HOLD_MAX_TREND_DEG`),
> latching the mean of the recent half of that window. It deliberately does
> **not** consult the gyro rate, which carries a residual bias.
>
> **Residual gyro bias is learned automatically.** `calibrateGyro()` runs once
> at boot over 1.6 s, and an MPU6500's zero-rate offset drifts with
> temperature. The complementary filter turns any leftover bias `b` into a
> permanent standing lean of `b * IMU_LPF_TAU_S` — measured on this robot, a
> +4.6 dps residual at tau 0.35 is a 1.6° lean, i.e. exactly the "it reads
> +1.6° when I hold it upright" offset. So whenever the window proves the
> robot is not rotating *and* it is disarmed, the controller subtracts the
> observed rate from the bias (`imu::nudgeRateBias`, a zero-rate update). The
> bias is not persisted to NVS, because it is temperature-dependent; it is
> re-learned every session. Watch it in `/api/state` as `gyro_bias`.

1. **Axis first, before any gain.** Arm nothing. Run
   `python check_axes.py` and tilt the robot forward, then sideways, when
   prompted. It prints the true pairing (which accelerometer axis moves,
   which gyro axis rings) and compares it with `IMU_BALANCE_AXIS_Y`.
   They must agree; if not, fix the axis in `src/imu.cpp` (`axisTilt`)
   and/or `IMU_BALANCE_AXIS_Y`. Getting this wrong is not a tuning problem
   and no gain will fix it.

   > **A wrong pitch sign is a loop inversion, not a label.**
   > `IMU_PITCH_SIGN` multiplies the gyro rate as well as the accelerometer
   > angle, so flipping it reverses the *control* direction — which is
   > exactly what you want when the sign is wrong, and useless when the axis
   > is wrong. Distinguish them by tilting the robot forward:
   >
   > * reads **~0** → wrong axis (`IMU_BALANCE_AXIS_Y` / `axisTilt()`)
   > * drives away from the fall → wrong loop direction; `y!` (live switch)
   >
   > The historical symptom of the wrong axis was *not* an inverted sign — it
   > was a pitch that carried almost no angle information. The old code read
   > `atan2(ay, az)` (roll) while integrating `gy`, so the estimate tracked
   > the gyro alone and slowly decayed toward the roll angle. A 20° tilt read
   > back as +0.3°, and gyro bias set the standing lean. That is why a
   > permanent trim was needed and why `IMU_LPF_TAU_S` was so sensitive.
   >
   > **The rule: the pair must be self-consistent.** On a right-handed MPU
   > frame `d/dt atan2(+ay, az) = +gx`, so roll is `atan2(+ay, az)` with
   > `+gx`. Pitch is the mirror with the opposite X sign, because `R_y`
   > carries minus signs where `R_x` does not:
   > `d/dt atan2(-ax, az) = +gy`, so pitch is `atan2(-ax, az)` with `+gy`.
   > Pairing `atan2(+ax, az)` with `+gy` leaves the angle and the rate
   > pointing in *opposite* directions. Because the complementary filter is
   > ~99 % gyro integration at `tau` 0.35, it then settles on `-theta` while
   > the accelerometer publishes `+theta`, and the controller is handed a
   > sign-flipped angle. No gain and no `IMU_PITCH_SIGN` value can rescue
   > that: the estimator itself is inconsistent. `IMU_PITCH_SIGN` then only
   > chooses which physical lean counts as positive, and it ships at
   > `-1.0f`: the raw `atan2(-ax, az)` of a forward lean is negative, so the
   > published pitch becomes positive — the convention `pid.h` expects. It
   > is a runtime switch (`y`) on purpose; only the robot on the floor can
   > settle the absolute direction.
2. **Motors, no PID.** Disarm. Temporarily call
   `s_left.set(0.3f)` from `control::begin()` and confirm both wheels push
   the robot *forward*. Fix `MOTOR_L_INVERT` / `MOTOR_R_INVERT` if not.
3. **Zero the setpoint.** Hold the robot upright, send `z`. Now "upright"
   is 0°.
4. **Kp only.** `i0` `k0`. Arm. Raise Kp in 0.01 steps until the robot
   oscillates, then back off ~30 %. The ideal-plant model suggests
   **0.05–0.09**, but the real chassis is softer than the model (wheel
   slip, buck current limit), and the hand-tuned shipped value is
   **0.120**. Below `Kp_min = 0.020` the pendulum cannot be held at all;
   on the real robot the upper limit is where the wheels start to buzz or
   the robot overshoots instead of catching the fall.
5. **Kd.** Now add `k` in 0.001 steps. It kills the high-frequency wobble.
   Too much and the motors buzz and the robot feels "numb".
6. **Ki.** Last, and small: start at `i0.01` and work up toward
   `i0.05`. It removes the slow drift where the robot leans and rolls
   away. Too much and it hunts; the integrator also has its own 0.5° band
   and leak (`PID_I_BAND_DEG`, `PID_I_LEAK_HZ`), so it cannot become a
   constant velocity command.
7. **Kturn.** Only if the robot yaws. 0.004 is a reasonable start.

If it ever runs away at full throttle, the first suspect is step 1 (axis or
sign), not the gains. `python sim/run.py` reproduces the *historical*
failure modes and the old 0.090/0.150/0.0060 working configuration; it does
not model the shipped gains or the corrected sensor axis, so treat it as a
teaching aid, not a tuning oracle. Use `autotune.py` or a real `trace.csv`
for the current robot.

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
