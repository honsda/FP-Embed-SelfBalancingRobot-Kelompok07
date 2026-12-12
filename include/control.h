#pragma once
#include <Arduino.h>

/* Balance controller. Owns CORE_OUTPUT. Per tick at CONTROL_HZ: consume
 * arm/disarm/zero requests, read the IMU snapshot, failsafe on a stale
 * sample or tilt past TILT_CUTOFF, PID on tilt, yaw-rate differential, then
 * write both DRV8833 channels. */

namespace control {

void begin();
void startTask();

void  setSetpoint(float deg);
float setpoint();
void  nudgeSetpoint(float delta);

/* Runtime gain tuning - lets you re-tune over serial without a reflash. */
void tune(float kp, float ki, float kd);
void gains(float* kp, float* ki, float* kd);

/* Yaw / steering loop. Kept separate from the balance gains because a wrong
 * or too-large differential is what makes the robot pivot on one wheel and
 * roll over, not what makes it fail to balance. `kp` < 0 or `maxDuty` < 0
 * leaves that value unchanged. */
void setTurn(float kp, float maxDuty);
void turn(float* kp, float* maxDuty);
/* Flip the gyro-Z sign used by the damping term. Must only be called while
 * disarmed: inverting a live differential command spins the robot. */
void setYawSign(float sign);
float yawSign();
/* Individual PID contributions, for tuning diagnostics. `i` is the useful
 * one: with no wheel feedback a saturated integrator is the only visible
 * evidence that the robot is holding a lean it should not be holding. */
void pidTerms(float* p, float* i, float* d);
/* Mean/spread over the ~2 s hold window, shared by `z` and `a` so the HTTP
 * reply cannot disagree with the decision the control task makes.
 *
 * Judged over a WINDOW, not instantaneously: hand tremor is 8-20 dps peak, so
 * an instantaneous rate test refuses every attempt to zero or arm the robot
 * while holding it. Returns false with a reason when the window is not
 * trustworthy: too short, the angle was swinging, or it was creeping.
 *
 * Note what is NOT in that list: any comparison between the fused angle and
 * the accelerometer angle. That test both deadlocked the zero-rate update and
 * punished the operator for bracing the robot against something. `amag` is
 * reported instead, and callers judge contact with amagOk(). */
bool holdWindow(float* pitch, float* acc, float* spread, float* trend,
                float* amag, const char** why);

/* |a| sanity band. `tight` selects the zeroing band (the latch is only as good
 * as the gravity reading it came from) or the looser arming band (the robot
 * re-converges in ~0.35 s, and a robot that will not arm cannot be tested). */
bool amagOk(float amag, bool tight);
/* Integral clamp, live-tunable. The integrator is the only thing that can
 * cancel a residual setpoint error on an encoder-less robot, so this needs
 * to be adjustable without a reflash: at Kp 0.12 a limit of 0.05 can only
 * absorb 0.42 deg of lean. */
void setILimit(float v);
float iLimit();
void setDLpfHz(float hz);
float dLpfHz();

/* Remote-control stream (joystick). leanDeg = forward lean offset,
 * yawDps = target yaw rate. Both are slewed and watchdog'd: if the caller
 * stops calling for RC_TIMEOUT_MS, motion decays to zero on its own. */
void setDrive(float leanDeg, float yawDps);

/* True while a remote-control stream is arriving. */
bool rcActive();

/* Bench test: drive both wheels open loop for 3 s, then coast.
 * Disarms first; any arm/disarm request cancels it. Used to prove the
 * drivetrain works when the robot "does not move". */
void testMotors(float duty);

/* Control-loop timing diagnostics. jitterUs() is the worst deviation from
 * the 4 ms period in the last second - the number to watch once Wi-Fi is
 * running on the same core. */
uint32_t jitterUs();
float    loopHz();

}  // namespace control
