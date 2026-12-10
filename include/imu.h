#pragma once
#include <Arduino.h>

/* =====================================================================
 *  MPU6050 driver + attitude estimator.
 *  Runs on CORE_INPUT as a hard-real-time task, clocked by the
 *  MPU6050 data-ready interrupt (no polling delay, no timer jitter).
 * ===================================================================== */

namespace imu {

/* Wire up I2C, configure the chip (DLPF, ranges, sample rate) and check
 * WHO_AM_I. Does NOT start the sampling task yet.
 *
 * verbose=false suppresses the boot-time chatter and the bus scan, so this
 * can be called repeatedly as a hot-plug probe without flooding the log. */
bool begin(bool verbose = true);

/* Scan the I2C bus and write the ACKing addresses into `out` (max `max`).
 * Returns how many were found. Does not print. Only call this when the IMU
 * task is not running - it shares the Wire instance with the sampler. */
int scan(uint8_t* out, int max);

/* Create the Core-1 task and enable the data-ready interrupt.
 * The first thing the task does is a gyro-bias calibration, so the robot
 * must be sitting still and upright when this is called. */
void startTask();

/* Block until the first calibration has finished (or timeout). */
bool waitReady(uint32_t timeoutMs);

/* Re-run gyro-bias calibration (robot must be still). Non-blocking:
 * queued to the sampling task. */
void requestCalibration();

/* Treat the current pitch as 0 deg (mechanical mounting offset). */
void requestZeroPitch();

/* Complementary-filter time constant in seconds. Large = trust the gyro.
 * Live-tunable so the loop can be re-tuned from the dashboard without a
 * reflash: the accelerometer feels the cart's own acceleration, so this is
 * the knob that decides whether the controller fights its own output. */
void  setFilterTau(float s);
float filterTau();

/* Diagnostics for the boot banner. */
void printInfo();

}  // namespace imu
