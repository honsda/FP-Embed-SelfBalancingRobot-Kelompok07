#pragma once
#include <Arduino.h>

/* =====================================================================
 *  BalanceBot - build-time configuration
 *  ESP32-S3 | MPU6050 | DRV8833 | TT gearbox
 *
 *  A note on the driver: "DVR8888" is not a real part number. This build
 *  targets the DRV8833 dual H-bridge (IN1/IN2 per channel, 3.3 V logic).
 *  Swapping to TB6612/DRV8848 later only touches src/motor.cpp.
 * ===================================================================== */

#define FW_NAME    "BalanceBot-S3"
#define FW_VERSION "0.2.0"

/* ---------------------------------------------------------------------
 *  CORE MAP
 *  The S3 has two cores. Arduino's setup()/loop() run on core 1 (APP).
 *  Requested split:  "Core 1 -> input",  "Core 2 -> output".
 *  The S3 numbers its second core 0 (PRO), hence CORE_OUTPUT == 0.
 * ------------------------------------------------------------------- */
#define CORE_INPUT   1
#define CORE_OUTPUT  0

#define PRIO_IMU      6
/* Control sits ABOVE lwIP (18) so a TCP burst cannot delay a 4 ms tick,
 * but BELOW the Wi-Fi driver (23) so beacons still get serviced.
 * When the dashboard is on, this is the only task that competes with the
 * network stack - and it never shares a core with the IMU task. */
#define PRIO_CONTROL  20
#define STACK_IMU     4096
#define STACK_CONTROL 3072

/* ---------------------------------------------------------------------
 *  I2C / MPU6050
 *  Pins chosen to avoid the S3 strapping pins (0, 3, 45, 46), the
 *  native-USB pins (19, 20) and the flash/PSRAM pins (26..37).
 * ------------------------------------------------------------------- */
#define PIN_SDA        8
#define PIN_SCL        9
#define I2C_HZ         400000
#define IMU_ADDR       0x68
#define PIN_IMU_INT    10          // MPU6050 INT -> data-ready pulse.
                                   // Strongly recommended: without it the IMU
                                   // task falls back to polling (~370 Hz on the
                                   // bench) instead of the sensor's 500 Hz.

#define IMU_SAMPLE_HZ  500         // 1000 Hz / (1 + SMPLRT_DIV)
/* 3 s, not 0.25 s. The accelerometer cannot distinguish gravity from the
 * cart's own acceleration: ay = g*sin(theta) + a*cos(theta), and this
 * chassis only manages ~1.5 m/s^2 at full duty, so a hard correction drags
 * the tilt estimate by up to 8 deg - always in the direction that makes a
 * fall look steeper, which is positive feedback at the filter's crossover.
 * A long tau keeps the gyro (clean, bias < 1 dps) in charge and lets the
 * accelerometer only trim slow drift: 1 deg of accelerometer error pulls
 * the estimate at 1/tau = 0.33 dps instead of 4 dps. */
#define IMU_LPF_TAU_S  3.0f        // complementary filter time constant
#define IMU_TIMEOUT_US 120000      // no sample for 120 ms => failsafe
                                   // (a LittleFS write stalls every core
                                   // for up to ~50 ms, so 30 ms made the
                                   // recorder look like a dead sensor)

/* ---------------------------------------------------------------------
 *  IMU MOUNTING / AXIS CONVENTION
 *
 *  The V3.6 chassis datum is "X sejajar sumbu roda, Y arah depan-belakang,
 *  Z vertikal" - X runs along the WHEEL AXLE, Y is front-back and is the
 *  axis the robot actually balances about. Reading the X pair therefore
 *  measures roll, not the balance tilt, and the controller ends up driving
 *  the wheels AWAY from the fall: it falls in ~0.2 s and no gain can save
 *  it. Keep this at 1 for the V3.6 frame.
 *
 *  Set to 0 only if you remount the IMU rotated 90 deg (X pointing
 *  forward).
 * ------------------------------------------------------------------- */
#define IMU_BALANCE_AXIS_Y 1

/* Flip to -1.0f if the module is mounted upside-down: arm the robot, tilt
 * it forward by hand and check that `pitch` goes POSITIVE. If it goes
 * negative, flip this rather than touching the maths.
 *
 * This build: +1.0f is correct on the real robot (verified on the bench -
 * with -1.0f the wheels pushed away from the fall). */
constexpr float IMU_PITCH_SIGN = 1.0f;

/* ---------------------------------------------------------------------
 *  DRV8833  (nSLEEP must be tied to 3V3 - see docs/WIRING.md)
 *
 *  VM is expected to be 6 V from a dedicated buck. That is inside the
 *  DRV8833's 2.7-10.8 V range, but it is on the low side for a balancing
 *  bot: less voltage headroom means less torque authority, so the PID
 *  gains below may need to go up. Running VM straight off the 2S pack
 *  (7.4-8.4 V) gives noticeably more punch if the pack can take it.
 * ------------------------------------------------------------------- */
#define PIN_L_IN1     4
#define PIN_L_IN2     5
#define PIN_R_IN1     6
#define PIN_R_IN2     7

#define PWM_HZ        20000
#define PWM_BITS      10           // 0..1023

/* Drive model. The flight trace says the wheels need ~8 % duty to break
 * away and that the chassis only reaches ~1.5 m/s^2 at full duty, so the
 * usable control range is small and the lurch people feel is the step from
 * coast to MOTOR_KICK. Kick and slew are live-tunable from the dashboard
 * (`j` and `w`); these are the values a fresh boot starts with. */
#define MOTOR_DEADBAND   0.015f    // below this, treat as "stop"
#define MOTOR_KICK       0.080f    // minimum duty that moves the wheels
#define MOTOR_SLEW_PER_S 25.0f     // duty units per second - a limit for the
                                   // gearbox, not a lag: 6/s took 0.33 s to
                                   // reverse, which is what felt "delayed"

constexpr bool MOTOR_L_INVERT = false;   // flip if a wheel runs backwards
constexpr bool MOTOR_R_INVERT = false;

/* ---------------------------------------------------------------------
 *  ENCODERS - NOT USED in this build.
 *
 *  This robot is IMU-only: the control loop has no wheel feedback at all.
 *  Everything below is compiled out (ENCODER_ENABLED 0) and the control
 *  code contains no encoder references, so nothing silently depends on it.
 *
 *  Keep it at 0 unless you actually fit the 6-pin encoder discs. With them,
 *  set this to 1 and the velocity loop scaffold in control.cpp activates.
 * ------------------------------------------------------------------- */
#define ENCODER_ENABLED 0
#define PIN_ENC_L_A   11
#define PIN_ENC_L_B   12
#define PIN_ENC_R_A   13
#define PIN_ENC_R_B   14
#define ENC_PPR       11           // TT motor: 11 poles per motor rev
#define ENC_GEAR      48           // yellow gearbox ratio (verify yours)

/* ---------------------------------------------------------------------
 *  CONTROL
 *
 *  The mechanical spec (65 mm wheels, 1:48 TT gearbox, ~352 g, CG 56 mm
 *  above the axle) predicts a 2.09 Hz unstable pole and 4.82 N of ground
 *  force per unit duty. The flight recorder says the real machine is far
 *  softer: the angle takes ~1 s to double after release, and at full duty
 *  the chassis only reaches ~1.5 m/s^2, i.e. about 0.5 N per unit duty -
 *  roughly 10x less than the geometry predicts, most likely wheel slip on
 *  a smooth floor plus the buck converter's current limit. There is no
 *  encoder, so the loop cannot tell "rolling" from "slipping".
 *
 *  Practical consequences, both visible in flight7.csv:
 *    - authority is marginal: full duty is barely enough to arrest a
 *      10 deg lean, which is why every run dies between 10 and 25 deg;
 *    - the loop must react on the gyro, not the accelerometer (see
 *      IMU_LPF_TAU_S above), because the accelerometer is dragged by the
 *      cart's own acceleration right when the robot needs a true angle.
 *
 *  Kp/Kd below are tuned for "react now": Kd on the clean gyro rate is
 *  what makes a small deviation produce an immediate wheel response, while
 *  the slew limit keeps the gearbox from being shocked.
 *
 *  Reproduce with:  python sim/run.py    (see sim/README.md)
 * ------------------------------------------------------------------- */
#define CONTROL_HZ        250      // must divide 1000 evenly
#define PID_KP            0.120f   // throttle per degree of tilt
#define PID_KI            0.030f   // throttle per deg*s (trims slow drift)
#define PID_KD            0.012f   // throttle per deg/s (acts on gyro)
/* The integral term is a slow trim, not a motor. At 0.15 it saturated in
 * half a second whenever the robot was held 2 deg off target, and the
 * stored 15% duty turned into a lurch the instant it was released. */
#define PID_I_LIMIT       0.05f    // must stay below the output range
#define TURN_KP           0.0040f  // yaw damping, throttle per deg/s

/* Integral gating - see pid.h. The chassis has no wheel feedback, so a
 * persistent 0.1 deg error is enough for the integrator to reach
 * PID_I_LIMIT and become a constant 15% duty push (the robot then drives
 * away until it falls). The integrator now only runs outside a 0.5 deg
 * band and bleeds out with a 0.5 s time constant inside it. */
#define PID_I_BAND_DEG    0.5f
#define PID_I_LEAK_HZ     2.0f

#define TILT_CUTOFF_DEG   45.0f    // beyond this: disarm + coast
#define ARM_TILT_DEG      10.0f    // only arm when near upright
#define ARM_RATE_DPS      60.0f
/* A robot lying on its side has gravity on the accelerometer X axis and
 * the Y/Z pitch pair becomes degenerate (both near zero), which used to
 * print a plausible-looking +70 deg of noise. The real gate is therefore
 * "is the module's up-axis actually pointing up": on this chassis the IMU
 * is mounted with a ~27 deg roll offset, so a fixed roll limit rejects a
 * perfectly upright robot. Gravity on Z stays ~1 g within that offset and
 * collapses to ~0 g when the robot is on its side. */
#define ARM_MIN_AZ_G      0.5f

/* ---------------------------------------------------------------------
 *  AUTO-ARM (balance as soon as the robot is powered up)
 *
 *  The controller arms itself when the robot sits upright and still for
 *  AUTO_ARM_HOLD_MS. The offer stays open for the whole session, so it
 *  does not matter whether the board was powered up while the robot was
 *  lying down: stand it up and it comes alive.
 *
 *  Safety rules:
 *    - explicit `d` (or the dashboard DISARM) cancels auto-arm until the
 *      next power-up, and the robot stays down;
 *    - a FAILSAFE cancels it too;
 *    - after any disarm there is a AUTO_ARM_COOLDOWN_MS pause, so a fall
 *      does not bounce straight back into an arm;
 *    - it only arms while |pitch| <= AUTO_TRIM_MAX_DEG, so a robot held
 *      at a strange angle is left alone.
 *
 *  Set AUTO_ARM to 0 for a build that only arms on command.
 * ------------------------------------------------------------------- */
#define AUTO_ARM            1
#define AUTO_ARM_HOLD_MS    300
/* 0 = the offer never expires: the robot arms the moment it is stood
 * upright, however long after boot that happens. Set e.g. 8000 to only
 * allow auto-arm during the first 8 s after power-up. */
#define AUTO_ARM_WINDOW_MS  0
/* After a disarm, wait this long before offering auto-arm again, so a
 * fall does not turn into an instant re-arm. */
#define AUTO_ARM_COOLDOWN_MS 1000

/* ---------------------------------------------------------------------
 *  AUTO-TRIM (learn the upright angle at boot)
 *
 *  The V3.6 chassis does not rest at exactly 0 deg: on the bench it sits
 *  at +1.2 deg, and this build has no encoders. A 1 deg setpoint error is
 *  enough for the integrator to saturate (+0.15 duty) and drive the robot
 *  away until it falls - it balances, but it does not stay put.
 *
 *  When auto-arm fires it therefore takes the current pitch as the new
 *  zero (`sp = pitch`), exactly like sending `z` on the floor. Auto-arm
 *  is only allowed while |pitch| <= AUTO_TRIM_MAX_DEG so a robot held at
 *  a strange angle cannot arm with a bogus lean target.
 *
 *  Set AUTO_TRIM to 0 to keep sp = 0 at boot and trim by hand with `z`.
 * ------------------------------------------------------------------- */
#define AUTO_TRIM           1
#define AUTO_TRIM_MAX_DEG   3.0f
#define CALIB_SAMPLES     800      // gyro bias averaging (1.6 s @ 500 Hz)
#define CALIB_MAX_SPREAD  4.0f     // dps; more motion => calibration fails

/* ---------------------------------------------------------------------
 *  REMOTE CONTROL (dashboard joystick)
 *
 *  The stick does NOT drive the motors directly. Pushing it changes the
 *  pitch setpoint (lean => accelerate) and the yaw-rate target, which is
 *  how a balancing robot is actually steered. Both are slewed and both
 *  are watchdog'd: stop sending and the robot settles back upright.
 * ------------------------------------------------------------------- */
#define RC_TIMEOUT_MS     400      // no command for this long => motion -> 0
#define RC_MAX_LEAN_DEG   6.0f     // full stick forward
#define RC_MAX_YAW_DPS    140.0f   // full stick sideways
#define RC_LEAN_SLEW_DPS  25.0f    // command ramp, keeps the setpoint smooth
#define RC_YAW_SLEW_DPS   600.0f

constexpr float IMU_YAW_SIGN = 1.0f;   // flip to -1.0f if it spins by itself

/* ---------------------------------------------------------------------
 *  MISC
 * ------------------------------------------------------------------- */
#define PIN_LED   48               // DevKitC-1 v1.0. Some clones use 38.
#define PIN_VBAT  1                // ADC1_CH0, through a 2:1 divider.
                                   // NOT WIRED / NOT USED by default - see
                                   // docs/WIRING.md before trusting the pack.
#define TELEMETRY_HZ 25

/* ---------------------------------------------------------------------
 *  FLIGHT RECORDER
 *
 *  The real robot runs on the battery only (Buck A and USB must not be
 *  powered together - docs/WIRING.md section 7), so a laptop cannot watch
 *  a balancing attempt. The controller writes a CSV into LittleFS
 *  instead; `l` on the console dumps it after the run, with USB
 *  reconnected and the pack switched off.
 * ------------------------------------------------------------------- */
#define FLIGHTLOG_ENABLED   1
#define FLIGHTLOG_HZ        100
#define FLIGHTLOG_MAX_BYTES (1500 * 1024)   // ~5 min at 100 Hz, then rotate
/* While ARMED the trace is only buffered in RAM: a flash write disables
 * the cache for every core, and the IMU task on core 1 would miss its
 * deadline. 48 kB is about nine seconds of running. Do not make this
 * bigger: the static buffer is taken from DRAM, and at 128 kB LittleFS
 * could no longer allocate its own cache and the boot marker crashed the
 * board with a divide-by-zero inside lfs_alloc. */
#define FLIGHTLOG_ARMED_BUFFER (48 * 1024)

/* ---------------------------------------------------------------------
 *  DASHBOARD
 *  The ESP32 runs its own access point, so no router and no phone setup:
 *  join "BalanceBot" and open http://192.168.4.1 (or balancebot.local).
 *
 *  Set WEB_ENABLED to 0 for "race mode". The Wi-Fi driver runs on core 0
 *  at priority 23 and WILL occasionally preempt the control loop; the
 *  dashboard exposes the resulting jitter so you can see it.
 * ------------------------------------------------------------------- */
#define WEB_ENABLED   1
#define WIFI_SSID     "BalanceBot"
#define WIFI_PASS     "balance123"      // must be >= 8 chars
#define WEB_PORT      80
#define WEB_MDNS      1                 // balancebot.local (adds a low-prio task)
#define WEB_MDNS_HOST "balancebot"

/* ---------------------------------------------------------------------
 *  BLYNK CLOUD (remote control over the internet)
 *
 *  "blink" in the brief means Blynk. It is a SETPOINT source only: the
 *  app writes a lean angle and a yaw rate, and the local 250 Hz PID does
 *  the balancing exactly as it does for the dashboard joystick. No number
 *  arriving over the network ever reaches the motors directly.
 *
 *  Setup (full table in README section 10.3):
 *    1. copy include/blynk_secrets.h.example -> include/blynk_secrets.h
 *    2. fill in template ID/name, auth token, 2.4 GHz Wi-Fi
 *    3. set BLYNK_ENABLED to 1 here
 *  With BLYNK_ENABLED 0 this whole module compiles to empty stubs, so the
 *  project builds and runs with no account and no secrets file.
 *
 *  Datastreams (Blynk console -> template -> Datastreams):
 *    V0  double   lean setpoint   -RC_MAX_LEAN_DEG .. +RC_MAX_LEAN_DEG
 *    V1  double   yaw rate        -RC_MAX_YAW_DPS  .. +RC_MAX_YAW_DPS
 *    V2  integer  arm switch      0 = disarm, 1 = arm
 *    V3  double   telemetry pitch (read-only)
 *    V4  double   telemetry rate  (read-only)
 *    V5  double   telemetry duty  (read-only)
 *    V6  string   telemetry mode  (read-only)
 *
 *  The station link keeps the soft AP alive (WIFI_AP_STA), so the local
 *  dashboard at 192.168.4.1 still works when the router or the internet
 *  is gone.
 * ------------------------------------------------------------------- */
#ifndef BLYNK_ENABLED
#define BLYNK_ENABLED 0
#endif

#define BLYNK_TELEMETRY_MS  500         // 2 Hz -> 8 writes/s over 4 pins
                                        // (Blynk floods above ~10 writes/s)
#define BLYNK_CMD_HOLD_MS   1200        // a V0/V1 value is re-sent for this long
                                        // after the last update, then the
                                        // 400 ms RC watchdog takes over
