#pragma once
#include <Arduino.h>

/* =====================================================================
 *  Balance controller. Owns CORE_OUTPUT.
 *
 *  Pipeline per tick (CONTROL_HZ):
 *    1. consume arm/disarm/zero commands
 *    2. read latest IMU snapshot (written by core 1)
 *    3. failsafe: stale IMU, or tilt beyond TILT_CUTOFF -> coast
 *    4. PID on tilt        -> base throttle
 *    5. yaw-rate tracking  -> differential throttle
 *    6. write the two DRV8833 channels
 * ===================================================================== */

namespace control {

void begin();
void startTask();

void  setSetpoint(float deg);
float setpoint();
void  nudgeSetpoint(float delta);

/* Runtime gain tuning - lets you re-tune over serial without a reflash. */
void tune(float kp, float ki, float kd);
void gains(float* kp, float* ki, float* kd);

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
