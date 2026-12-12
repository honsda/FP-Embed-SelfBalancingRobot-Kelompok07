#pragma once
#include <math.h>

/* PID with derivative-on-measurement.
 *
 * update() takes ERROR and MEASURED RATE, both positive when leaning
 * forward (the direction the wheels must drive to catch the fall):
 *     err = pitch - setpoint, rate = pitchRate
 *     out = Kp*err + Ki*integral + Kd*rate
 * Every gain is positive. Reversing the sign makes the robot drive away
 * from the fall. The D term uses the gyro rate, so setpoint moves do not
 * kick it. Anti-windup: the integrator advances only while the output is
 * not saturated in the direction the error is pushing. */

static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

struct PidGains {
  float kp = 0, ki = 0, kd = 0;
  float iMin = -1, iMax = 1;
  float outMin = -1, outMax = 1;
  float dLpfHz = 44.0f;  // low-pass on the rate input (see PID_D_LPF_HZ)
  /* Integral gating for the IMU-only build: a small standing error would
   * otherwise ramp the integrator to its limit. Below iDeadband it decays
   * at iLeakHz instead of growing. */
  float iDeadband = 0.0f;  // deg; 0 disables the gate
  float iLeakHz = 0.0f;    // 1/s; 0 disables the leak
};

class Pid {
 public:
  void configure(const PidGains& g) { _g = g; reset(); }

  void setGains(float kp, float ki, float kd) {
    _g.kp = kp; _g.ki = ki; _g.kd = kd;
  }

  void reset() {
    _i = 0; _dState = 0; _p = 0; _d = 0;
  }

  /* err, measured rate, dt (s) -> clamped output.
   * Both err and dMeas are positive when the robot leans forward. */
  float update(float err, float dMeas, float dt) {
    _p = _g.kp * err;

    /* One-pole low-pass on the rate input. alpha must rise with dLpfHz;
     * the old inverse form pinned the cutoff near 30 Hz at 250 Hz and left
     * the D term amplifying gyro noise. */
    float alpha = 1.0f;
    if (_g.dLpfHz > 0.0f && dt > 0.0f)
      alpha = 1.0f - expf(-6.2831853f * _g.dLpfHz * dt);
    _dState += alpha * (dMeas - _dState);
    _d = _g.kd * _dState;   /* same sign as err: damping, not anti-damping */

    const float raw = _p + _i + _d;
    const bool  pushingUp   = (raw < _g.outMax) || (err < 0.0f);
    const bool  pushingDown = (raw > _g.outMin) || (err > 0.0f);

    float iErr = err;
    if (_g.iDeadband > 0.0f && fabsf(iErr) < _g.iDeadband) iErr = 0.0f;

    if (iErr != 0.0f) {
      if (pushingUp && pushingDown) {
        _i = clampf(_i + _g.ki * iErr * dt, _g.iMin, _g.iMax);
      }
    } else if (_g.iLeakHz > 0.0f) {
      _i *= 1.0f - clampf(_g.iLeakHz * dt, 0.0f, 1.0f);
    }

    return clampf(_p + _i + _d, _g.outMin, _g.outMax);
  }

  float p() const { return _p; }
  float i() const { return _i; }
  float d() const { return _d; }

 private:
  PidGains _g{};
  float _i = 0, _dState = 0, _p = 0, _d = 0;
};
