#pragma once
#include <Arduino.h>

/* MPU6050 driver + attitude estimator, running on CORE_INPUT as a
 * hard-real-time task. It can be clocked by the data-ready interrupt, but
 * this build polls on a timer (IMU_USE_INT 0). */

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

/* Complementary-filter time constant in seconds. Large = trust the gyro.
 * Live-tunable so the loop can be re-tuned from the dashboard without a
 * reflash: the accelerometer feels the cart's own acceleration, so this is
 * the knob that decides whether the controller fights its own output. */
void  setFilterTau(float s);

/* Learn away the residual gyro bias on the balance axis.
 *
 * `measuredRateDps` is the PUBLISHED pitch rate (the one `/api/state` and the
 * flight log report, mounting sign already applied) observed while the robot
 * is provably not rotating. Since the true rate is then zero, whatever the
 * gyro still reports IS the residual bias, and it is subtracted from the
 * stored bias. `gain` in (0,1) sets how much of the observed residual to
 * remove per call - keep it well below 1 so a single bad sample cannot swing
 * the estimate.
 *
 * Why this matters more than it looks: the complementary filter turns a rate
 * bias b into a permanent standing lean of b * IMU_LPF_TAU_S. A residual of
 * 4.6 dps at tau 0.35 is a 1.6 deg lean - a robot that balances but creeps
 * forward forever, with every gain looking "almost right". That is exactly
 * the offset operators end up trying to cancel with `z` or with the trim.
 *
 * The bias is deliberately NOT persisted to NVS: an MPU6500's zero-rate
 * offset moves with temperature, so a stored value from a cold boot is wrong
 * an hour later. It is re-learned every session instead. */
void nudgeRateBias(float measuredRateDps, float gain);

/* Current balance-axis (chip Y) gyro bias in dps, for diagnostics. */
float gyroBiasDps();

/* Mounting sign applied to BOTH the accelerometer angle and the gyro rate.
 *
 * This is the loop-direction switch. Positive duty must drive the robot
 * forward and a forward lean must read positive pitch; if either is wrong the
 * loop becomes positive feedback and the robot drives away from the fall,
 * accelerating until it hits something. No gain can fix that.
 *
 * Exposed at runtime because the only reliable test is physical: hold the
 * robot, tilt it forward, watch which way it drives. Getting it wrong twice
 * from a static analysis of the axes is easy - the sign of ax depends on how
 * the module happens to be mounted, which no code can know.
 *
 * Flipping it also negates the fused angle, so the trim is invalidated: the
 * caller must re-zero (`z`) afterwards. */
void  setPitchSign(float s);
float pitchSign();

/* Static tilt of the IMU board on the chassis, in published-pitch degrees.
 * Subtracted from the published pitch and from accPitch, so `pitch` reads ~0
 * with the robot physically upright. This is a MOUNTING fact - not the
 * balance point, not a gain. `z` sets it. */
void  setPitchOffset(float deg);
float pitchOffset();
float filterTau();

/* Diagnostics for the boot banner. */
void printInfo();

}  // namespace imu
