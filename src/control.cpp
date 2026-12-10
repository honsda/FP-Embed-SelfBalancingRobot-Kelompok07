#include "control.h"

#include <esp_timer.h>
#include <math.h>

#include "config.h"
#if ENCODER_ENABLED
#include "encoder.h"
#endif
#include "logq.h"
#include "motor.h"
#include "pid.h"
#include "state.h"

/* =====================================================================
 *  Balance controller - runs on CORE_OUTPUT.
 *
 *  Loop rate is fixed (CONTROL_HZ) and independent of the IMU rate, so
 *  the PID always sees a clean, constant dt. The IMU task on the other
 *  core keeps the shared snapshot topped up; worst-case age of the
 *  sample we act on is 1000/IMU_SAMPLE_HZ + jitter ~= 2-6 ms.
 *
 *  Two inputs steer the robot:
 *
 *    trim   - the true "upright" angle, set with z/t (mechanical offset,
 *             or a deliberate constant lean)
 *    stick  - remote-control lean and yaw-rate targets from the joystick,
 *             slewed and watchdog'd
 *
 *  effective setpoint = trim + stick.lean
 *
 *  Everything here is allocation-free and printf-free. Messages go to the
 *  non-blocking log queue, which is drained by the telemetry task.
 * ===================================================================== */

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
float    s_outL = 0.0f, s_outR = 0.0f;
uint32_t s_loops  = 0;
uint32_t s_faults = 0;
bool     s_armed  = false;
BotMode  s_mode   = BotMode::BOOT;
int64_t  s_lastDisarmUs = 0;   // auto-arm cooldown

/* Bench motor test from the serial console (m<duty>, 3 s, auto-stop). */
int64_t  s_testUntil = 0;
float    s_testDuty  = 0.0f;

/* Auto-arm: offered once, right after boot. See config.h. */
#if AUTO_ARM
bool    s_autoArm     = true;
int64_t s_uprightUs   = 0;   // 0 = not upright right now
int64_t s_firstImuUs  = 0;   // first valid sample => start of the window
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

  const float tilt = fabsf(imu.pitch - effectiveSetpoint());
  bool upright = (tilt < ARM_TILT_DEG) &&
                 (fabsf(imu.pitchRate) < ARM_RATE_DPS) &&
                 (imu.az > ARM_MIN_AZ_G);
#if AUTO_TRIM
  /* the automatic path needs a plausible upright reading, because it
   * makes it the new zero */
  if (fabsf(imu.pitch) > AUTO_TRIM_MAX_DEG) upright = false;
#endif
  if (!upright) {
    s_uprightUs = 0;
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
  /* Same effect as `z`, but without needing a console: whatever this
   * chassis calls upright becomes the balance setpoint. */
  s_trim = imu.pitch;
  logq::writef("[ctl] auto-trim: sp = %+.2f deg", s_trim);
#endif

  s_uprightUs = 0;
  s_armed = true;
  s_mode  = BotMode::ARMED;
  s_pid.reset();
  logq::writef("[ctl] AUTO-ARM (pitch %+.1f deg, upright %u ms)",
               imu.pitch, (unsigned)AUTO_ARM_HOLD_MS);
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
    /* A human decision always wins over the boot-time offer. */
    s_autoArm   = false;
    s_uprightUs = 0;
#endif
    if (!want) {
      disarm("request");
    } else {
      const float tilt = fabsf(imu.pitch - effectiveSetpoint());
      if (tilt < ARM_TILT_DEG && fabsf(imu.pitchRate) < ARM_RATE_DPS) {
        s_armed = true;
        s_mode  = BotMode::ARMED;
        s_pid.reset();
        logq::writef("[ctl] ARMED (pitch %+.1f deg)", imu.pitch);
      } else {
        logq::writef("[ctl] arm refused: pitch %+.1f, rate %+.1f - hold upright",
                     imu.pitch, imu.pitchRate);
      }
    }
  }

  if (shared::takeZeroSetpointRequest()) {
    s_trim = imu.pitch - s_lean;
    s_pid.reset();
    logq::writef("[ctl] zero: trim = %+.1f deg", s_trim);
  }
}

void step() {
  trackTiming();
  s_loops++;

  const ImuState imu = shared::imuSnapshot();
  const int64_t  now = esp_timer_get_time();

  updateRemote(now);
  handleCommands(imu);

  /* ---- failsafe: IMU died or stopped publishing ---- */
  const bool stale = !imu.valid || (now - imu.t_us) > IMU_TIMEOUT_US;
  if (stale) {
    if (s_mode != BotMode::FAILSAFE) {
      const bool wasArmed = s_armed;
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

  /* ---- balance law ----

   * err is measured - setpoint, i.e. POSITIVE when the robot leans
   * forward. Driving the wheels forward is what brings the centre of mass
   * back over the axle, so all three gains are positive (see pid.h).
   *
   *   err = imu.pitch - sp
   *   out = Kp*err + Ki*integral + Kd*pitchRate
   */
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
   * plain damping of the measured rate. */
  const float yawMeas = IMU_YAW_SIGN * imu.yawRate;
  const float turn    = TURN_KP * (s_yaw - yawMeas);

  s_outL = clampf(base - turn, -1.0f, 1.0f);
  s_outR = clampf(base + turn, -1.0f, 1.0f);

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

namespace control {

void begin() {
  PidGains g;
  g.kp = s_kp;
  g.ki = s_ki;
  g.kd = s_kd;
  g.iMin = -PID_I_LIMIT;
  g.iMax = PID_I_LIMIT;
  g.outMin = -1.0f;
  g.outMax = 1.0f;
  g.dLpfHz = 20.0f;
  g.iDeadband = PID_I_BAND_DEG;
  g.iLeakHz   = PID_I_LEAK_HZ;
  s_pid.configure(g);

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
