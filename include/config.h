#pragma once
#include <Arduino.h>

/* Build-time configuration.
 * Board: ESP32-S3 | MPU6050 | DRV8833 | TT gearbox
 * "DVR8888" in the brief is a typo; this build uses the DRV8833. */

#define FW_NAME    "BalanceBot-S3"
#define FW_VERSION "0.2.0"

/* Core map: the S3 has two cores. Arduino runs setup()/loop() on core 1,
 * so the requested "core 2" maps to core 0. */
#define CORE_INPUT   1
#define CORE_OUTPUT  0

#define PRIO_IMU      6
/* Control sits above lwIP (18) so a TCP burst cannot delay a 4 ms tick,
 * but below the Wi-Fi driver (23) so beacons are still serviced. */
#define PRIO_CONTROL  20
#define STACK_IMU     4096
#define STACK_CONTROL 3072

/* I2C pins avoid strapping (0/3/45/46), native USB (19/20) and the
 * flash/PSRAM pins (26..37). */
#define PIN_SDA        8
#define PIN_SCL        9
#define I2C_HZ         400000
#define IMU_ADDR       0x68
#define PIN_IMU_INT    10          // data-ready pulse, used only with IMU_USE_INT 1

/* 0: no INT wire (common on GY-521 clones), the task paces itself on a
 * timer. 1: sensor-clocked. Do not set 1 with the pin floating: noise
 * fires spurious interrupts and the same sample is read twice. */
#define IMU_USE_INT    0

#define IMU_SAMPLE_HZ  500         // 1000 Hz / (1 + SMPLRT_DIV)
/* Complementary filter. A long tau keeps the gyro in charge against the
 * cart's own acceleration, but turns residual bias into standing lean:
 * offset = bias * tau. Measured bias is +1.1 dps, so tau 0.35 gives
 * 0.39 deg and tau 1.0 gives 1.11 deg (diverges). Keep bias*tau under
 * ~0.5 deg. */
#define IMU_LPF_TAU_S  0.35f
/* 120 ms: a LittleFS write can stall both cores for ~50 ms. */
#define IMU_TIMEOUT_US 120000

/* IMU mounting (measured with check_axes.py): a forward tilt swings chip X,
 * so the balance angle is atan2(-ax, az) with rate gy. The minus keeps the
 * angle derivative equal to +gy (right-handed frame); atan2(+ax, az) would
 * need -gy. Set 0 only if the module is remounted rotated 90 deg.
 */
#define IMU_BALANCE_AXIS_Y 1

/* Loop direction: multiplies BOTH the accelerometer angle and the gyro rate,
 * so it is self-consistent at either value and only decides which physical
 * lean counts as "positive".
 *
 * A forward lean makes atan2(-ax, az) and gy read NEGATIVE on this chassis,
 * so -1.0f publishes it as POSITIVE - the convention pid.h expects: err > 0
 * means "drive forward and catch it". +1.0f is the loop inversion that makes
 * the controller drive away from the fall and accelerate until it hits
 * something; that is not a gain problem and no Kp can fix it.
 *
 * Do not "fix" this by reasoning about the axes: the absolute sign of ax for
 * a forward lean depends on how the module is physically oriented, and no
 * amount of static analysis settles it. Use the `y` command: tilt the robot
 * forward with the wheels off the ground, and if it drives the wrong way
 * send `y!`. Then `S` to keep it. */
constexpr float IMU_PITCH_SIGN = -1.0f;

/* Static tilt of the IMU board on the chassis, in published-pitch degrees.
 * Subtracted from the fused angle and from the accelerometer angle, so that
 * `pitch` reads ~0.00 with the robot physically upright. This is NOT the
 * balance point and NOT a tuning knob - it is a mounting fact, measured once.
 *
 * It exists because the mount on this robot is roughly 30 deg off vertical.
 * Without it, "upright" reads +30, so any stale or badly-latched trim is
 * wrong by 30 deg, which at kp 0.28 commands a duty of ~8 and saturates the
 * motors permanently - the robot drives off and accelerates instead of
 * balancing. With the offset applied, a stale trim can only ever be a few
 * degrees off, which is survivable. `z` sets it; `o<deg>` sets it by hand. */
#define IMU_PITCH_OFFSET_DEG  0.0f

/* DRV8833: nSLEEP tied to 3V3. VM at 6 V is within 2.7-10.8 V but leaves
 * little torque headroom; gains may need to rise. */
#define PIN_L_IN1     4
#define PIN_L_IN2     5
#define PIN_R_IN1     6
#define PIN_R_IN2     7

#define PWM_HZ        20000
#define PWM_BITS      10           // 0..1023

/* Drive model: the wheels break away near 8 % duty and full duty gives
 * only ~1.5 m/s^2. Kick is a relay and limit-cycles; 0.045 with a 0.008
 * deadband avoids the old 0.080 step that rocked the robot onto its side.
 * Kick and slew are live-tunable with `j` and `w`. */
#define MOTOR_DEADBAND   0.015f    // below this, treat as "stop"
#define MOTOR_KICK       0.080f    // minimum duty that moves the wheels
/* This must exceed the gearbox stiction or the robot cannot correct a small
 * lean at all: below it the controller commands a duty that does not turn the
 * wheels, so the error grows unchecked until the command jumps past it. That
 * reads as "it barely responds, then lurches" and it is why 0.045 felt worse
 * than 0.080. Measure yours with the `m` motor test and set it just above the
 * duty at which the wheels first move. */
#define MOTOR_SLEW_PER_S 25.0f     // gearbox protection; 6/s felt delayed

/* Both motors are wired backwards for positive throttle. Fix it here, not
 * with IMU_PITCH_SIGN. `m0.3` with the wheels up must drive forward. */
constexpr bool MOTOR_L_INVERT = false;   // flip if a wheel runs backwards
constexpr bool MOTOR_R_INVERT = false;
/* These were flipped to `true` in an attempt to fix "wheels spin backwards".
 * That was the wrong lever: it inverted BOTH wheels, which inverts the whole
 * balance loop - the robot then drives AWAY from a lean and accelerates. The
 * known-good build (00c82fc) had both false, and so does this one.
 * Verify with `m0.3` and the wheels off the ground: positive must roll
 * FORWARD. */

/* Encoders are not used in this build (IMU-only). Set 1 only if the discs
 * are fitted; the velocity loop in control.cpp then activates. */
#define ENCODER_ENABLED 0
#define PIN_ENC_L_A   11
#define PIN_ENC_L_B   12
#define PIN_ENC_R_A   13
#define PIN_ENC_R_B   14
#define ENC_PPR       11           // TT motor: 11 poles per motor rev
#define ENC_GEAR      48           // yellow gearbox ratio (verify yours)

/* Control. The real machine is much softer than the CAD model (~0.5 N per
 * unit duty instead of 4.82 N): wheel slip plus the buck current limit.
 * Full duty barely arrests a 10 deg lean, so react on the gyro rate. */
#define CONTROL_HZ        250      // must divide 1000 evenly
/* Defaults are the values from the first autotune run that behaved
 * (trim +1.31, kp 0.280, ki 0.050, kd 0.0080, i_limit 0.050, slew 25,
 * tau 0.35). They are only defaults - NVS overrides them once something
 * saves - but a rejected blob (see persist.cpp kVersion) lands here.
 *
 * kick stays at 0.045 rather than that run's 0.080 on purpose: 0.080 was
 * never tuned, it was the autotuner's START value, and the kick is a relay -
 * duty jumps 0 -> kick the instant |out| crosses the deadband, which
 * limit-cycles and excites roll, the one axis a differential-drive balancer
 * cannot correct. */
#define PID_KP            0.280f   // throttle per degree of tilt
#define PID_KI            0.050f   // throttle per deg*s (trims slow drift)
#define PID_KD            0.008f   // throttle per deg/s (acts on gyro)
/* Slow trim, not a motor: 0.15 saturated in half a second when the robot
 * was held 2 deg off target and produced a lurch on release. */
/* Low-pass on the derivative input. THIS IS A REGRESSION-SENSITIVE VALUE.
 * An earlier build had an inverted one-pole here, so a nominal 20 Hz was
 * really filtering at ~44 Hz. Correcting the formula without raising the
 * number silently slowed the derivative term 4x, which makes the robot lazy
 * and slow to oscillate - "the loops are much slower". 44 Hz restores the
 * bandwidth that build actually had, with the formula now correct. */
#define PID_D_LPF_HZ      44.0f
#define PID_I_LIMIT       0.05f
/* Yaw damping. The yaw axis has no accelerometer to fall back on: this term
 * is the WHOLE steering loop, so phase and sign matter more here than in the
 * pitch loop. At 0.0040 a residual ±100 dps yaw swing (normal on a bumpy
 * floor) commanded ±0.40 duty of differential - as much as the balance term
 * itself - and one wheel stopped while the other drove, which twists the
 * robot and rolls it over. Start low; `g<v>` tunes it live. */
#define TURN_KP           0.0018f  // yaw damping, throttle per deg/s
/* Hard limit on the differential term. Even with the right sign a large yaw
 * rate should never be allowed to cancel the balance command: at base 0.40 a
 * 0.42 differential is one dead wheel. 0.25 keeps both wheels driving through
 * a normal yaw swing. `G<v>` sets it live. */
#define TURN_MAX          0.25f    // clamp on |turn|, duty
/* Sign of gz vs the chassis yaw. Positive chip Z is not guaranteed to point
 * up, and a differential-drive yaw loop with the wrong sign is positive
 * feedback: it spins, scrubs, and falls over.
 *
 * This build measured -1.0f from an armed flight log, not from the axis
 * sketches: fit d(yawRate)/dt against the applied differential and it came
 * out with the wrong sign over 462 quiet samples at every lag from 0 to
 * 200 ms, i.e. `turn` was accelerating the rotation it was supposed to damp.
 * The spin then grew until TURN_MAX saturated and the robot rolled over.
 * `Y` flips it live (disarmed only) if a rewiring changes the answer. */
constexpr float IMU_YAW_SIGN = -1.0f;

/* Integral gating (see pid.h): with no wheel feedback, a 0.1 deg error
 * would saturate the integrator into a constant push. Run only outside a
 * 0.5 deg band and bleed with a 0.5 s constant inside it. */
#define PID_I_BAND_DEG    0.5f
#define PID_I_LEAK_HZ     2.0f

#define TILT_CUTOFF_DEG   45.0f    // beyond this: disarm + coast
#define ARM_TILT_DEG      10.0f    // only arm when near upright
/* 8 dps: 60 dps let a hand-held, slowly drifting robot pass the "still"
 * test and latch an angle mid-swing. */
#define ARM_RATE_DPS      8.0f

/* Zero / arm gate: latching the current pitch as upright bakes an error into
 * the loop permanently, so both refuse unless the robot was genuinely still.
 *
 * These are WINDOW limits, not instantaneous ones. A human holding a robot
 * cannot beat ~8-20 dps of peak tremor, so the old instantaneous test at
 * 3 dps refused every `z` and every `a` the operator ever attempted - the
 * commands were unusable. src/control.cpp therefore averages ~2 s of
 * history (holdStats) and judges the SPREAD of the angle, which is small for
 * a firmly held robot even while its instantaneous rate swings by tens of
 * dps. The window mean is also the right value to latch. */
/* TWICE the standard deviation of pitch over the 2 s window - NOT half the
 * peak-to-peak. Half-peak-to-peak is decided by the single worst sample in the
 * window, and a hand-held robot always produces one: at 1.5 deg of gaussian
 * tremor the peak-to-peak is ~6 sigma, i.e. a "spread" of 4.5 deg, so the old
 * metric rejected a robot that was, by any useful definition, perfectly still.
 * 2 sigma is ~1.4x the amplitude of a sinusoid and ignores single spikes. */
#define HOLD_MAX_SPREAD_DEG    4.0f
#define HOLD_MAX_TREND_DEG     1.2f   // angle moved between the two halves
/* Contact test on the accelerometer MAGNITUDE.
 *
 * This gate used to be judged on |accPitch - pitch|, which was a mistake with
 * a nasty failure mode: the accelerometer ANGLE is corrupted by any non-gravity
 * force, so the moment the operator braced the robot against something to stop
 * it wobbling, the gate refused HARDER. Holding it more still made it worse.
 *
 * |a| is the honest test. Under gravity alone it measures 1.00 g regardless of
 * attitude; a hand or a wall adds a vector and moves it. It says nothing about
 * which way the robot is leaning, so it cannot be confused with the angle.
 *
 * Arming is deliberately loose: the robot re-converges in ~0.35 s anyway, and
 * a robot that will not arm cannot be tested at all. Zeroing is tighter,
 * because the latch is only as good as the gravity reading it came from. */
#define ARM_AMAG_MIN           0.70f
#define ARM_AMAG_MAX           1.30f
#define ZERO_AMAG_MIN          0.85f
#define ZERO_AMAG_MAX          1.15f
/* A robot on its side makes the X/Z pitch pair degenerate. The real gate
 * is az > 0.5 g: the mount has a ~27 deg roll offset, so a fixed roll
 * limit would reject an upright robot. */
#define ARM_MIN_AZ_G      0.5f

/* Auto-arm (off by default): arms when the robot is upright and still for
 * AUTO_ARM_HOLD_MS. `d`/DISARM or FAILSAFE cancels it, and a cooldown
 * follows every disarm. Set 0 to arm only on command. */
#define AUTO_ARM             0
#define AUTO_ARM_HOLD_MS    300
/* 0 = offer never expires; e.g. 8000 = first 8 s after boot only. */
#define AUTO_ARM_WINDOW_MS  0
/* Pause after a disarm so a fall does not re-arm instantly. */
#define AUTO_ARM_COOLDOWN_MS 1000

/* Auto-trim: V3.6 rests at +1.2 deg, and without encoders that is enough
 * to saturate the integrator. On auto-arm, take the current pitch as zero
 * (sp = pitch), with the same sanity gate as `z`. Set 0 to trim by hand. */
#define AUTO_TRIM           0
#define AUTO_TRIM_MAX_DEG   3.0f
#define CALIB_SAMPLES     800      // gyro bias averaging (1.6 s @ 500 Hz)
#define CALIB_MAX_SPREAD  4.0f     // dps; more motion => calibration fails

/* --- residual gyro bias, learned while the robot is not moving -----------
 *
 * A boot-time calibration cannot be perfect: it runs once, over 1.6 s, and an
 * MPU6500's zero-rate offset drifts with temperature. Whatever is left over
 * becomes a permanent standing lean of
 *
 *     lean_deg = residual_dps * IMU_LPF_TAU_S
 *
 * because the complementary filter integrates the rate. Measured on this
 * robot: a residual of +4.6 dps at tau 0.35 -> a 1.6 deg lean, which is
 * exactly the "it reads +1.6 when I hold it upright" offset. The robot then
 * balances at 1.6 deg off vertical and creeps forward forever.
 *
 * So the firmware corrects it continuously instead of relying on one lucky
 * calibration. Whenever the controller can prove the robot is not rotating
 * (the same test `z` uses: the angle is not swinging and not trending), the
 * true rate is zero and whatever the gyro still reports IS the residual. It
 * is subtracted with a slow gain. This is a standard zero-rate update.
 *
 * It never runs while ARMED, because then the robot is legitimately rotating.
 * The bias is NOT persisted to NVS - see imu.h nudgeRateBias(). */
#define GYRO_BIAS_LIMIT_DPS 30.0f  // sanity clamp on the learned bias
#define ZUPT_GAIN           0.02f  // per 50 Hz update => ~1 s time constant

/* Remote: the stick moves the lean setpoint and yaw-rate target, never
 * the motors directly. Both are slewed and watchdog'd. */
#define RC_TIMEOUT_MS     400      // no command for this long => motion -> 0
#define RC_MAX_LEAN_DEG   6.0f     // full stick forward
#define RC_MAX_YAW_DPS    140.0f   // full stick sideways
#define RC_LEAN_SLEW_DPS  25.0f    // command ramp, keeps the setpoint smooth
#define RC_YAW_SLEW_DPS   600.0f

#define PIN_LED   48               // DevKitC-1 v1.0. Some clones use 38.
#define PIN_VBAT  1                // ADC1_CH0 via 2:1 divider; not wired.
#define TELEMETRY_HZ 25

/* Flight recorder: the robot runs on battery, so log to LittleFS and dump
 * the CSV with `l` after the run. */
#define FLIGHTLOG_ENABLED   1
#define FLIGHTLOG_HZ        100
/* 512 kB cap: two files share a 1.5 MB partition. A larger cap corrupted
 * LittleFS and crashed the next boot. */
#define FLIGHTLOG_MAX_BYTES (512 * 1024)
/* Buffered in RAM while armed: a flash write stalls every core. 48 kB is
 * ~9 s; larger buffers starve LittleFS's own cache. */
#define FLIGHTLOG_ARMED_BUFFER (48 * 1024)
/* Keep recording this long after leaving ARMED, to capture the fall. */
#define FLIGHTLOG_TAIL_MS 1500

/* Dashboard AP: join "BalanceBot" and open http://192.168.4.1. Set
 * WEB_ENABLED 0 for race mode; the Wi-Fi driver can preempt the loop. */
#define WEB_ENABLED   1
#define WIFI_SSID     "BalanceBot"
#define WIFI_PASS     "balance123"      // must be >= 8 chars
#define WEB_PORT      80
#define WEB_MDNS      1                 // balancebot.local
#define WEB_MDNS_HOST "balancebot"

/* Blynk: setpoint source only, never direct motor control.
 * Setup: copy blynk_secrets.h.example, fill token/Wi-Fi, set to 1.
 * With 0 the module compiles to empty stubs.
 * Datastreams: V0 lean, V1 yaw, V2 arm, V3 pitch, V4 rate, V5 duty,
 * V6 mode. WIFI_AP_STA keeps the local AP alive when the router is gone. */
#ifndef BLYNK_ENABLED
#define BLYNK_ENABLED 0
#endif

#define BLYNK_TELEMETRY_MS  500         // 2 Hz -> 8 writes/s over 4 pins
#define BLYNK_CMD_HOLD_MS   1200        // replay V0/V1, then RC watchdog
