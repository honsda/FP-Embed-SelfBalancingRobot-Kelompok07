/* =====================================================================
 *  Equivalence harness: runs the REAL include/pid.h (the code that ships
 *  in the firmware) and the REAL Motor::writeDuty() mapping, so the
 *  gains calibrated in sim/model.py are proven to apply to the binary
 *  and not just to a Python re-implementation of it.
 *
 *  stdin : err rate dt        (one triple per line)
 *  stdout: p i d out duty     (one line per input)
 *
 *  Build: see sim/verify.py
 * ===================================================================== */
#include <cstdio>
#include <cmath>

#include "../include/pid.h"

/* Motor::writeDuty() from src/motor.cpp, with the config.h constants */
static float writeDuty(float throttle) {
  const float DEADBAND = 0.03f, KICK = 0.10f;
  const float mag = fabsf(throttle);
  if (mag < DEADBAND) return 0.0f;
  float duty = KICK + (mag - DEADBAND) * (1.0f - KICK) / (1.0f - DEADBAND);
  duty = clampf(duty, 0.0f, 1.0f);
  return copysignf(duty, throttle);
}

int main() {
  PidGains g;
  g.kp = 0.090f;
  g.ki = 0.150f;
  g.kd = 0.0060f;
  g.iMin = -0.15f;
  g.iMax = 0.15f;
  g.outMin = -1.0f;
  g.outMax = 1.0f;
  g.dLpfHz = 20.0f;

  Pid pid;
  pid.configure(g);

  float slew = 0.0f;          /* Motor::_out */
  float err, rate, dt;
  while (scanf("%f %f %f", &err, &rate, &dt) == 3) {
    const float out = pid.update(err, rate, dt);

    /* Motor::set() slew limit */
    float d = (dt <= 0.0f || dt > 0.1f) ? 0.001f : dt;
    const float maxStep = 8.0f * d;
    float delta = out - slew;
    if (delta > maxStep) delta = maxStep;
    if (delta < -maxStep) delta = -maxStep;
    slew += delta;

    printf("%.9g %.9g %.9g %.9g %.9g\n",
           pid.p(), pid.i(), pid.d(), out, writeDuty(slew));
  }
  return 0;
}

