#include "control.h"

#include <esp_timer.h>
#include <math.h>

#include "config.h"
#if ENCODER_ENABLED
#include "encoder.h"
#endif
#include "imu.h"
#include "logq.h"
#include "motor.h"
#include "pid.h"
#include "state.h"

/* Balance controller on CORE_OUTPUT. Fixed CONTROL_HZ, independent of the
 * IMU rate, so PID dt stays constant (worst sample age ~2-6 ms).
 * Effective setpoint = trim + stick lean. Allocation- and printf-free:
 * logs go to the non-blocking queue. */

namespace {

constexpr float   kDt          = 1.0f / (float)CONTROL_HZ;
constexpr int32_t kPeriodUs    = 1000000 / CONTROL_HZ;
constexpr int64_t kRcTimeoutUs = (int64_t)RC_TIMEOUT_MS * 1000;

Pid     s_pid;
Motor   s_left, s_right;
#if ENCODER_ENABLED
Encoder s_encL, s_encR;   // IMU-only build: not even constructed
#endif

float    s_trim  = 0.0f;   // operator trim from z / t

/* Remote-control state. Targets come from the network; the applied values
 * are slewed towards them so a joystick flick cannot step the setpoint. */
int64_t  s_lastRcUs = 0;
float    s_leanTgt  = 0.0f, s_lean = 0.0f;
float    s_yawTgt   = 0.0f, s_yaw  = 0.0f;
bool     s_rcOk     = false;

float    s_kp = PID_KP, s_ki = PID_KI, s_kd = PID_KD;
float    s_iLimit = PID_I_LIMIT;
float    s_dLpfHz = PID_D_LPF_HZ;
/* Yaw damping is its own loop and its own set of knobs. `g` / `G` tune them
 * live and `Y` flips the gyro sign: a yaw axis with no wheel feedback has no
 * way to recover from an inverted or over-aggressive differential except by
 * being retuned by hand. Runtime, not compile-time, for the same reason as
 * the pitch sign - the correct sign is a mounting fact. */
float    s_turnKp   = TURN_KP;
float    s_turnMax  = TURN_MAX;
float    s_yawSign  = IMU_YAW_SIGN;
float    s_outL = 0.0f, s_outR = 0.0f;
float    s_turn = 0.0f;   // last applied yaw differential, for telemetry
uint32_t s_loops  = 0;
uint32_t s_faults = 0;
bool     s_armed  = false;
BotMode  s_mode   = BotMode::BOOT;
int64_t  s_lastDisarmUs = 0;   // auto-arm cooldown

/* Bench motor test from the serial console (m<duty>, 3 s, auto-stop). */
int64_t  s_testUntil = 0;
float    s_testDuty  = 0.0f;

/* ---- hold window: "is the robot being held still?" ----------------------
 *
 * A human cannot hold a 0.5 kg robot steady. The old gate compared the
 * INSTANTANEOUS |pitchRate| against 3 dps, and hand tremor peaks at 8-20 dps,
 * so `z` refused every single time the operator tried to zero the robot. The
 * command was unusable.
 *
 * Tremor is zero-mean oscillation, so the useful question is not "is the
 * rate small right now" but "did the angle stay put over the last second".
 * We keep ~2 s of history decimated to 50 Hz and test the SPREAD of the
 * fused pitch. A firmly held robot gives a spread under ~1 deg even while
 * its instantaneous rate swings by tens of dps.
 *
 * The MEAN pitch over that window is also the correct value to latch: it is
 * the tremor averaged out, not one unlucky sample. Latching a single sample
 * is how the trim ended up permanently wrong in the first place. */
constexpr uint32_t kHoldHz          = 50;
constexpr uint32_t kHoldSlots       = 100;                 // 2.0 s
constexpr uint32_t kHoldPeriodUs    = 1000000u / kHoldHz;
constexpr uint8_t  kHoldMinSlots    = 50;                  // 1.0 s of data
constexpr float    kHoldMaxSpread   = HOLD_MAX_SPREAD_DEG;
constexpr float    kHoldMaxTrend    = HOLD_MAX_TREND_DEG;

struct HoldSample { float pitch, acc, rate, amag; };
HoldSample s_hold[kHoldSlots];
uint8_t    s_holdIdx    = 0;
uint8_t    s_holdN      = 0;
int64_t    s_holdLastUs = 0;

struct HoldStats {
  bool        ok;      // motion gate only - see the comment in holdStats()
  uint8_t     n;
  float       pitch, acc, rate, spread, trend, amag;
  const char* why;
};

HoldStats holdStats();

/* Written by the 250 Hz control task, read by holdStats() from whichever task
 * handled the HTTP request. No lock: a 32-bit aligned float load is atomic on
 * the ESP32-S3, and the worst case is one sample arriving on the wrong side of
 * the window boundary, which cannot move a 2 s mean by a meaningful amount. */
void holdUpdate(const ImuState& st, const int64_t now) {
  if (s_holdLastUs != 0 && (now - s_holdLastUs) < (int64_t)kHoldPeriodUs)
    return;
  s_holdLastUs = now;
  s_hold[s_holdIdx].pitch = st.pitch;
  s_hold[s_holdIdx].acc   = st.accPitch;
  s_hold[s_holdIdx].rate  = st.pitchRate;
  s_hold[s_holdIdx].amag  = sqrtf(st.ax * st.ax + st.ay * st.ay + st.az * st.az);
  s_holdIdx = (uint8_t)((s_holdIdx + 1) % kHoldSlots);
  if (s_holdN < kHoldSlots) s_holdN++;

  /* Zero-rate update: if the window proves the robot is not rotating, the
   * gyro reading IS the residual bias. Runs at the 50 Hz sample rate, so the
   * gain is per-sample, and only while DISARMED - an armed robot is
   * legitimately rotating and learning then would erase real motion. */
  if (s_mode == BotMode::DISARMED) {
    const HoldStats h = holdStats();
    /* `h.ok` is the MOTION gate only, never a settle test: gating the
     * correction on the error it is meant to remove deadlocks the loop. */
    if (h.ok) imu::nudgeRateBias(h.rate, ZUPT_GAIN);
  }
}

HoldStats holdStats() {
  HoldStats h{};
  h.n   = s_holdN;
  h.why = "ok";
  if (h.n < kHoldMinSlots) {
    h.why = "not enough samples yet - hold it still for a moment";
    return h;
  }

  /* Walk the ring in AGE order (oldest first). It is only "full" once n has
   * reached kHoldSlots, and before that the oldest sample sits at index 0. */
  const uint8_t start = (h.n == kHoldSlots) ? s_holdIdx : 0;
  const uint8_t half  = (uint8_t)(h.n / 2);

  float sr = 0.0f;                            // mean rate over the full window
  float sa = 0.0f;                            // mean |a| (contact test)
  float rp = 0.0f, ra = 0.0f;                 // recent half (the latch)
  float op = 0.0f;                            // oldest half (the trend)
  float sp = 0.0f;                            // sum of pitch, for the mean
  float sq = 0.0f;                            // sum of squares, for 2*sigma
  uint8_t nRecent = 0, nOldest = 0;

  for (uint8_t i = 0; i < h.n; i++) {
    const HoldSample& s = s_hold[(uint8_t)((start + i) % kHoldSlots)];
    sr += s.rate;
    sa += s.amag;
    sq += s.pitch * s.pitch;
    sp += s.pitch;
    if (i >= half) {
      rp += s.pitch;
      ra += s.acc;
      nRecent++;
    } else {
      op += s.pitch;
      nOldest++;
    }
  }

  /* 2 sigma, not half peak-to-peak. Half peak-to-peak is set by the single
   * worst sample in the window, and a hand-held robot always has one - at
   * 1.5 deg of gaussian tremor the peak-to-peak is ~6 sigma, which the old
   * metric scored as a 4.5 deg "spread" and refused. 2 sigma is ~1.4x the
   * amplitude of a sinusoid, so the threshold still means what it says, but a
   * lone spike no longer decides the outcome. */
  const float meanP = sp / (float)h.n;
  const float var   = fmaxf(0.0f, sq / (float)h.n - meanP * meanP);
  h.spread = 2.0f * sqrtf(var);
  h.rate   = sr / (float)h.n;
  h.amag   = sa / (float)h.n;
  /* Latch the RECENT half, not the whole window: if the hand is drifting
   * slowly the full-window mean is the midpoint in time and sits behind the
   * robot's actual attitude by half a window. Validation still uses the full
   * window, because that is what proves it was not swinging. */
  h.pitch = rp / (float)nRecent;
  h.acc   = ra / (float)nRecent;
  h.trend = (nOldest != 0) ? (h.pitch - op / (float)nOldest) : 0.0f;

  if (h.spread > kHoldMaxSpread) {
    h.why = "it is moving";
    return h;
  }
  /* TREND, not mean rate. A steady rotation of r deg/s produces a spread of
   * only ~r deg over a 2 s window, so the spread test alone tolerates ~3 dps
   * of creeping rotation. The trend (recent half mean minus oldest half mean,
   * i.e. the angle moved over ~1 s) closes that gap.
   *
   * It is judged on the ANGLE, deliberately, because the gyro carries a
   * residual bias that shows up as a constant "rate" even when the robot is
   * stone still. Measured on this build: spread 0.2 deg while pitchRate read
   * +4.6 dps - physically impossible, since 4.6 dps would move the angle 9 deg
   * in 2 s. That is bias, not motion, and a mean-rate test cannot tell the
   * difference. The angle can. */
  if (fabsf(h.trend) > kHoldMaxTrend) {
    h.why = "it is drifting";
    return h;
  }
  /* Deliberately NO accelerometer-angle test here.
   *
   * Two things went wrong with it. First, it deadlocked: the zero-rate update
   * is gated on this same `ok`, and the update is what pulls the fused angle
   * back onto the accelerometer - so a large disagreement switched off the one
   * mechanism that could resolve it, permanently. Second, it punished the
   * operator: leaning the robot against a wall to stop it wobbling loads the
   * accelerometer, which moves its ANGLE, so "hold it still" made the refusal
   * more certain.
   *
   * `ok` now means exactly one thing: the angle was not swinging. Callers that
   * additionally need a trustworthy gravity reading apply amagOk(). */
  h.ok = true;
  return h;
}

/* Auto-arm, compiled out unless AUTO_ARM. See config.h. */
#if AUTO_ARM
bool     s_autoArm     = true;
int64_t s_uprightUs   = 0;   // 0 = not upright right now
int64_t s_firstImuUs  = 0;   // first valid sample => start of the window
int64_t s_lastWhyUs   = 0;   // rate-limit for "waiting for the filter"
#endif

/* Loop-timing instrumentation. Once Wi-Fi is enabled this is the number
 * that tells you whether the network stack is eating your control loop. */
int64_t  s_lastIter   = 0;
int64_t  s_winStart   = 0;
uint32_t s_winLoops   = 0;
uint32_t s_jitterMax  = 0;
uint32_t s_jitterLast = 0;
float    s_hz         = 0.0f;

inline float approach(float cur, float target, float maxDelta) {
  const float d = target - cur;
  if (fabsf(d) <= maxDelta) return target;
  return cur + (d > 0 ? maxDelta : -maxDelta);
}

float effectiveSetpoint() { return s_trim + s_lean; }

void publish() {
  DriveState d;
  d.throttleL = s_outL;
  d.throttleR = s_outR;
  d.pidOut    = s_pid.p() + s_pid.i() + s_pid.d();
  d.turn      = s_turn;
  d.setpoint  = effectiveSetpoint();
  d.loops     = s_loops;
  d.faults    = s_faults;
  d.mode      = s_mode;
  shared::publishDrive(d);
  shared::setMode(s_mode);
}

void disarm(const char* why) {
  if (s_armed) logq::writef("[ctl] DISARM (%s)", why);
  s_armed = false;
  s_lastDisarmUs = esp_timer_get_time();
  s_pid.reset();
  s_mode = BotMode::DISARMED;
  s_outL = 0.0f;
  s_outR = 0.0f;
  s_turn = 0.0f;
  s_left.coast();
  s_right.coast();
}

/* Arm without a command once the robot has been upright and still for
 * AUTO_ARM_HOLD_MS. The offer stays open all session; an explicit disarm
 * or a failsafe cancels it until the next power-up. */
void tryAutoArm(const ImuState& imu, const int64_t now) {
#if AUTO_ARM
  if (!s_autoArm) return;
  if (s_armed) { s_uprightUs = 0; return; }

  if (s_firstImuUs == 0) {
    s_firstImuUs = now;
    logq::writef("[ctl] auto-arm: watching (hold upright %u ms)",
                 (unsigned)AUTO_ARM_HOLD_MS);
  }

  if (s_mode == BotMode::FAILSAFE) {
    s_uprightUs = 0;
    return;
  }

  /* Do not bounce straight back up after a fall or a bench test. */
  if (s_lastDisarmUs != 0 &&
      (now - s_lastDisarmUs) < (int64_t)AUTO_ARM_COOLDOWN_MS * 1000) {
    s_uprightUs = 0;
    return;
  }

  /* Same hold-window judgement as `z`: hand tremor is 8-20 dps peak, so an
   * instantaneous rate test would never let the robot arm. */
  const HoldStats h = holdStats();
  const float tilt = fabsf(h.pitch - effectiveSetpoint());
  bool upright = (h.n >= kHoldMinSlots) &&
                 (h.spread <= kHoldMaxSpread) &&
                 (tilt < ARM_TILT_DEG) &&
                 (fabsf(h.rate) < ARM_RATE_DPS) &&
                 (imu.az > ARM_MIN_AZ_G);
#if AUTO_TRIM
  /* Auto-trim needs a plausible upright reading. */
  if (fabsf(h.pitch) > AUTO_TRIM_MAX_DEG) upright = false;
#endif

  if (!upright) {
    s_uprightUs = 0;
    /* Say why, but only every 2 s: this runs at 250 Hz. */
    if ((now - s_lastWhyUs) > 2000000) {
      s_lastWhyUs = now;
      logq::writef("[ctl] auto-arm waiting: pitch %+.1f (%.1f from sp), "
                   "spread %.1f deg, drift %+.1f deg",
                   h.pitch, tilt, h.spread, h.trend);
    }
#if AUTO_ARM_WINDOW_MS > 0
    if ((now - s_firstImuUs) > (int64_t)AUTO_ARM_WINDOW_MS * 1000) {
      s_autoArm = false;
      logq::writef("[ctl] auto-arm window expired - waiting for command");
    }
#endif
    return;
  }

  if (s_uprightUs == 0) {
    s_uprightUs = now;
    return;
  }
  if ((now - s_uprightUs) < (int64_t)AUTO_ARM_HOLD_MS * 1000) return;

#if AUTO_TRIM
  /* Same as `z`, latched from the window mean rather than one sample. */
  s_trim = h.pitch;
  logq::writef("[ctl] auto-trim: sp = %+.2f deg (accel %+.2f)", s_trim,
               h.acc);
#endif

  s_uprightUs = 0;
  s_armed = true;
  s_mode  = BotMode::ARMED;
  s_pid.reset();
  logq::writef("[ctl] AUTO-ARM (pitch %+.1f deg, upright %u ms)",
               h.pitch, (unsigned)AUTO_ARM_HOLD_MS);
#endif
}

void trackTiming() {
  const int64_t now = esp_timer_get_time();

  if (s_lastIter != 0) {
    const int32_t d = (int32_t)(now - s_lastIter);
    const int32_t dev = (d > kPeriodUs) ? (d - kPeriodUs) : (kPeriodUs - d);
    if ((uint32_t)dev > s_jitterMax) s_jitterMax = (uint32_t)dev;
  }
  s_lastIter = now;

  if (s_winStart == 0) s_winStart = now;
  s_winLoops++;

  if (now - s_winStart >= 1000000) {
    s_jitterLast = s_jitterMax;
    s_jitterMax  = 0;
    s_hz = 1e6f * (float)s_winLoops / (float)(now - s_winStart);
    s_winLoops = 0;
    s_winStart = now;
  }
}

/* Joystick commands decay to zero if the controller stops talking. This
 * runs on the control core, so it works even if the web task wedges. */
void updateRemote(const int64_t now) {
  s_rcOk = (s_lastRcUs != 0) && (now - s_lastRcUs) < kRcTimeoutUs;
  if (!s_rcOk) {
    s_leanTgt = 0.0f;
    s_yawTgt  = 0.0f;
  }
  s_lean = approach(s_lean, s_leanTgt, RC_LEAN_SLEW_DPS * kDt);
  s_yaw  = approach(s_yaw,  s_yawTgt,  RC_YAW_SLEW_DPS * kDt);
}

void handleCommands(const ImuState& imu) {
  bool want = false;
  if (shared::takeArmRequest(&want)) {
    s_testUntil = 0;          /* a human command cancels any bench test */
#if AUTO_ARM
    /* A human decision cancels auto-arm. */
    s_autoArm   = false;
    s_uprightUs = 0;
#endif
    if (!want) {
      disarm("request");
    } else {
      /* Judge the last ~2 s, not this instant. The operator is HOLDING the
       * robot when they press `a` and lets go immediately after, so an
       * instantaneous rate test (hand tremor is 8-20 dps peak) refuses every
       * attempt. What matters is that the mean attitude is near the balance
       * point and the angle was not swinging. */
      const HoldStats h = holdStats();
      const float tilt = fabsf(h.pitch - effectiveSetpoint());
      if (!h.ok) {
        logq::writef("[ctl] arm refused: %s (spread %.1f deg, moved %+.1f deg)",
                     h.why, h.spread, h.trend);
      } else if (!control::amagOk(h.amag, false)) {
        logq::writef("[ctl] arm refused: something is pushing it (|a| = %.2f g,"
                     " want 1.00) - hold the body, not against anything",
                     h.amag);
      } else if (tilt > ARM_TILT_DEG) {
        logq::writef("[ctl] arm refused: pitch %+.1f deg is %.1f deg from the "
                     "balance point (limit %.1f) - stand it upright",
                     h.pitch, tilt, ARM_TILT_DEG);
      } else {
        s_armed = true;
        s_mode  = BotMode::ARMED;
        s_pid.reset();
        logq::writef("[ctl] ARMED (mean pitch %+.1f deg, spread %.1f deg)",
                     h.pitch, h.spread);
      }
    }
  }

  if (shared::takeZeroSetpointRequest()) {
    /* A bad zero is permanent: the PID would chase a lean that is not there.
     * Judge the last ~2 s, not this instant - see holdStats(). */
    const HoldStats h = holdStats();
    if (!h.ok) {
      logq::writef("[ctl] zero refused: %s (spread %.1f deg, drift %+.1f "
                   "deg)",
                   h.why, h.spread, h.trend);
    } else if (!control::amagOk(h.amag, true)) {
      /* |a| off 1 g means something other than gravity is acting on the board,
       * so the accelerometer angle is not the gravity direction. This is the
       * honest reason, and it is actionable. */
      logq::writef("[ctl] zero refused: something is pushing it (|a| = %.2f g, "
                   "want 1.00) - hold the body, do not lean it on anything",
                   h.amag);
    } else {
      /* Zero by moving the MOUNT OFFSET, not by latching a large trim.
       * On this robot the IMU sits ~30 deg off vertical, so latching the
       * whole reading into the trim meant that one bad zero (or one NVS
       * version bump) left a 30 deg error, which at kp 0.28 is a duty of ~8:
       * permanently saturated, drives off, accelerates. Shifting the offset
       * instead keeps `pitch` reading ~0 when upright, so the trim stays a
       * small balance-point correction and every threshold, the dashboard
       * and `t<deg>` all stay in intuitive units. */
      /* Latch from the ACCELEROMETER angle, not the fused one. Standing still
       * with |a| = 1 g, the accelerometer IS the gravity direction, and it is
       * exact; the fused angle is a 0.35 s average that may still be walking
       * a gyro bias out. */
      imu::setPitchOffset(imu::pitchOffset() + h.acc);
      s_trim = 0.0f;
      s_lean = 0.0f;
      s_leanTgt = 0.0f;
      s_pid.reset();
      logq::writef("[ctl] zero: mount offset = %+.2f deg, trim = 0.00 "
                   "(accel %+.2f, fused %+.2f, spread %.1f deg, |a| %.2f g, "
                   "%u samples)",
                   imu::pitchOffset(), h.acc, h.pitch, h.spread, h.amag, h.n);
    }
  }
}

void step() {
  trackTiming();
  s_loops++;

  const ImuState imu = shared::imuSnapshot();
  const int64_t  now = esp_timer_get_time();

  updateRemote(now);
  /* Feed the hold window used by `z` before commands are handled, so a `z`
   * arriving this tick already sees this sample. */
  holdUpdate(imu, now);
  handleCommands(imu);

  /* ---- failsafe: IMU died or stopped publishing ---- */
  const bool stale = !imu.valid || (now - imu.t_us) > IMU_TIMEOUT_US;
  if (stale) {
    if (s_mode != BotMode::FAILSAFE) {
#if AUTO_ARM
      const bool wasArmed = s_armed;
#endif
      s_faults++;
      s_mode = BotMode::FAILSAFE;
      logq::writef("[ctl] FAILSAFE: no IMU data -> coasting");
      s_armed = false;
      s_pid.reset();
#if AUTO_ARM
      /* Only a fault while actually balancing cancels the standing offer.
       * A flash write during a dump or a trace flush can make the IMU look
       * dead for a moment while the robot is parked on the bench; letting
       * that cancel auto-arm is what kept the robot from ever arming
       * again after a battery session. */
      if (wasArmed) {
        s_autoArm   = false;
        s_uprightUs = 0;
      }
#endif
    }
    s_outL = s_outR = 0.0f;
    s_turn = 0.0f;
    s_left.coast();
    s_right.coast();
    publish();
    return;
  }
  if (s_mode == BotMode::FAILSAFE) {
    s_mode = BotMode::DISARMED;
  }

  /* ---- bench motor test: open loop, 3 s, auto-stop ---- */
  if (s_testUntil != 0) {
    if (now < s_testUntil) {
      s_outL = s_outR = s_testDuty;
      s_turn = 0.0f;
      s_mode = BotMode::DISARMED;
      s_left.set(s_testDuty);
      s_right.set(s_testDuty);
      publish();
      return;
    }
    s_testUntil = 0;
    s_left.coast();
    s_right.coast();
    logq::writef("[ctl] motor test done");
  }

  tryAutoArm(imu, now);

  if (!s_armed) {
    if (s_mode != BotMode::CALIBRATING) s_mode = BotMode::DISARMED;
    s_outL = s_outR = 0.0f;
    s_turn = 0.0f;
    s_left.coast();
    s_right.coast();
    publish();
    return;
  }

  const float sp = effectiveSetpoint();

  /* ---- fallen over ---- */
  if (fabsf(imu.pitch - sp) > TILT_CUTOFF_DEG) {
    s_faults++;
    disarm("tilt cutoff");
    publish();
    return;
  }

  /* Balance law. err is positive when leaning forward, which is the
   * direction the wheels must drive, so all three gains are positive.
   *   err = imu.pitch - sp
   *   out = Kp*err + Ki*integral + Kd*pitchRate */
  const float err  = imu.pitch - sp;
  float base = s_pid.update(err, imu.pitchRate, kDt);

#if ENCODER_ENABLED
  /* Placeholder for the velocity loop. Once the encoders are fitted:
   *   vel = (s_encL.readAndReset() + s_encR.readAndReset()) * 0.5 / ticksPerRev
   *   base += KV * (0.0f - vel);      // hold position
   * Keep KV small - the angle loop must stay in charge. */
#endif

  /* ---- yaw-rate tracking ----
   * Positive yaw rate = counter-clockwise (seen from above) = LEFT turn.
   * A left turn needs the right wheel faster, so `turn` is SUBTRACTED from
   * the left wheel and ADDED to the right. With yawCmd = 0 this reduces to
   * plain damping of the measured rate.
   *
   * The clamp is not cosmetic: without it a large measured yaw rate drives
   * |turn| past the balance term `base`, the mixer zeros one wheel, and the
   * robot pivots on the other instead of driving both. That is the "suddenly
   * only one wheel" symptom, and it is a steering-loop fault, not a tilt-axis
   * one. */
  const float yawMeas = s_yawSign * imu.yawRate;
  s_turn              = clampf(s_turnKp * (s_yaw - yawMeas),
                               -s_turnMax, s_turnMax);

  /* Keep the differential intact at the duty rail. Clamping each wheel
   * separately (base - turn, base + turn) looks harmless, but when the
   * balance base is already at +-1 the wheel that gets `turn` added is
   * pinned, so only half the requested differential reaches the motors -
   * exactly when the robot is running fast and needs the steering most.
   * Lowering the base by |turn| instead costs some thrust but always
   * delivers 2*turn of yaw authority. */
  const float headroom = 1.0f - fabsf(s_turn);
  base = clampf(base, -headroom, headroom);

  s_outL = clampf(base - s_turn, -1.0f, 1.0f);
  s_outR = clampf(base + s_turn, -1.0f, 1.0f);

  s_left.set(s_outL);
  s_right.set(s_outR);

  publish();
}

void task(void*) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_HZ);

  for (;;) {
    vTaskDelayUntil(&last, period);
    step();
  }
}

}  // namespace

namespace {

/* One place that builds the gain struct. There used to be two copies of this
 * block (begin() and setILimit()), which is exactly how a live knob ends up
 * being written into one path and silently ignored by the other. */
void applyGains() {
  PidGains g;
  g.kp = s_kp;
  g.ki = s_ki;
  g.kd = s_kd;
  g.iMin = -s_iLimit;
  g.iMax = s_iLimit;
  g.outMin = -1.0f;
  g.outMax = 1.0f;
  g.dLpfHz = s_dLpfHz;
  g.iDeadband = PID_I_BAND_DEG;
  g.iLeakHz   = PID_I_LEAK_HZ;
  s_pid.configure(g);
}

}  // namespace

namespace control {

void begin() {
  applyGains();

  s_left.begin(PIN_L_IN1, PIN_L_IN2, MOTOR_L_INVERT);
  s_right.begin(PIN_R_IN1, PIN_R_IN2, MOTOR_R_INVERT);

#if ENCODER_ENABLED
  s_encL.begin(PCNT_UNIT_0, PIN_ENC_L_A, PIN_ENC_L_B, MOTOR_L_INVERT);
  s_encR.begin(PCNT_UNIT_1, PIN_ENC_R_A, PIN_ENC_R_B, MOTOR_R_INVERT);
#endif

  s_mode = BotMode::DISARMED;
  publish();
}

void startTask() {
  xTaskCreatePinnedToCore(task, "control", STACK_CONTROL, nullptr,
                          PRIO_CONTROL, nullptr, CORE_OUTPUT);
}

void  setSetpoint(float deg) { s_trim = deg; }
float setpoint() { return s_trim + s_lean; }
void  nudgeSetpoint(float delta) { s_trim += delta; }

void tune(float kp, float ki, float kd) {
  s_kp = kp; s_ki = ki; s_kd = kd;
  s_pid.setGains(kp, ki, kd);
  s_pid.reset();
}

void gains(float* kp, float* ki, float* kd) {
  if (kp) *kp = s_kp;
  if (ki) *ki = s_ki;
  if (kd) *kd = s_kd;
}

void pidTerms(float* p, float* i, float* d) {
  if (p) *p = s_pid.p();
  if (i) *i = s_pid.i();
  if (d) *d = s_pid.d();
}

void setTurn(float kp, float maxDuty) {
  if (kp >= 0.0f)       s_turnKp  = clampf(kp, 0.0f, 0.05f);
  if (maxDuty >= 0.0f)  s_turnMax = clampf(maxDuty, 0.0f, 1.0f);
}

void turn(float* kp, float* maxDuty) {
  if (kp)      *kp      = s_turnKp;
  if (maxDuty) *maxDuty = s_turnMax;
}

void setYawSign(float sign) { s_yawSign = (sign < 0.0f) ? -1.0f : 1.0f; }
float yawSign() { return s_yawSign; }

bool amagOk(float amag, bool tight) {
  const float lo = tight ? ZERO_AMAG_MIN : ARM_AMAG_MIN;
  const float hi = tight ? ZERO_AMAG_MAX : ARM_AMAG_MAX;
  return amag >= lo && amag <= hi;
}

bool holdWindow(float* pitch, float* acc, float* spread, float* trend,
                float* amag, const char** why) {
  /* Read-only mirror of what `z` / `a` will decide, so the HTTP reply and the
   * serial log cannot disagree. Reports the MEAN over the hold window, not
   * the instantaneous reading - see holdStats().
   *
   * Note there is deliberately no `rate` out-parameter: the published gyro
   * rate carries a residual bias, so quoting it in a refusal message sends
   * the operator chasing motion that is not there ("mean rate +4.6 dps" while
   * the angle moved 0.2 deg). The trend is the honest measure. */
  const HoldStats h = holdStats();
  if (pitch)  *pitch  = h.pitch;
  if (acc)    *acc    = h.acc;
  if (spread) *spread = h.spread;
  if (trend)  *trend  = h.trend;
  if (amag)   *amag   = h.amag;
  if (why)    *why    = h.why;
  return h.ok;
}

void setILimit(float v) {
  s_iLimit = clampf(v, 0.0f, 1.0f);
  applyGains();   /* configure() also resets the integrator */
}

float iLimit() { return s_iLimit; }

/* Live D-term cutoff in Hz. 0 disables the filter; above 200 the 250 Hz
 * control rate cannot represent it. This is the most phase-critical knob in
 * the loop: every Hz removed from it is lag added straight to the derivative
 * feedback, and a balance loop is fundamentally a phase-margin argument. */
void setDLpfHz(float hz) {
  s_dLpfHz = clampf(hz, 0.0f, 200.0f);
  applyGains();
}
float dLpfHz() { return s_dLpfHz; }

void setDrive(float leanDeg, float yawDps) {
  /* Clamp here as well as at the HTTP layer: this is the last line of
   * defence before a number from the network reaches the motors. */
  s_leanTgt  = clampf(leanDeg, -RC_MAX_LEAN_DEG, RC_MAX_LEAN_DEG);
  s_yawTgt   = clampf(yawDps, -RC_MAX_YAW_DPS, RC_MAX_YAW_DPS);
  s_lastRcUs = esp_timer_get_time();
}

bool rcActive() { return s_rcOk; }

void testMotors(float duty) {
  if (duty == 0.0f) {
    s_testUntil = 0;
    s_left.coast();
    s_right.coast();
    logq::writef("[ctl] motor test stopped");
    return;
  }
  disarm("motor test");
  s_testDuty  = clampf(duty, -0.5f, 0.5f);
  s_testUntil = esp_timer_get_time() + 3000000;
  logq::writef("[ctl] motor test %+.2f for 3 s", s_testDuty);
}

uint32_t jitterUs() { return s_jitterLast; }
float    loopHz() { return s_hz; }

}  // namespace control
