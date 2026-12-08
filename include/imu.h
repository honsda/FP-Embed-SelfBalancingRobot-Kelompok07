#pragma once
#include <Arduino.h>

/* =====================================================================
 *  MPU6050 driver + attitude estimator.
 *  Runs on CORE_INPUT as a hard-real-time task, clocked by the
 *  MPU6050 data-ready interrupt (no polling delay, no timer jitter).
 * ===================================================================== */

namespace imu {

/* Wire up I2C, configure the chip (DLPF, ranges, sample rate) and check
 * WHO_AM_I. Does NOT start the sampling task yet. */
bool begin();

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

/* Diagnostics for the boot banner. */
void printInfo();

}  // namespace imu
