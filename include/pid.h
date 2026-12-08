#pragma once
#include <math.h>

/* =====================================================================
 *  PID with derivative-on-measurement.
 *
 *  The D term is fed the measured rate (gyro) instead of d(error)/dt.
 *  That kills derivative kick when the setpoint changes and gives a
 *  cleaner signal than differencing a noisy angle.
 *
 *  Anti-windup: the integrator only advances while the output is not
 *  saturated in the direction the error is pushing.
 * ===================================================================== */

static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

struct PidGains {
  float kp = 0, ki = 0, kd = 0;
  float iMin = -1, iMax = 1;
  float outMin = -1, outMax = 1;
  float dLpfHz = 20.0f;  // low-pass on the rate input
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

  /* setpoint, measurement, measured-rate, dt (s) -> clamped output */
  float update(float setpoint, float meas, float dMeas, float dt) {
    const float err = setpoint - meas;

    _p = _g.kp * err;

    float alpha = 1.0f;
    if (_g.dLpfHz > 0.0f && dt > 0.0f)
      alpha = 1.0f / (1.0f + 6.2831853f * _g.dLpfHz * dt);
    _dState += alpha * (dMeas - _dState);
    _d = -_g.kd * _dState;

    const float raw = _p + _i + _d;
    const bool  pushingUp   = (raw < _g.outMax) || (err < 0.0f);
    const bool  pushingDown = (raw > _g.outMin) || (err > 0.0f);
    if (pushingUp && pushingDown) {
      _i = clampf(_i + _g.ki * err * dt, _g.iMin, _g.iMax);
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
