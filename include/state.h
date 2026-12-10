#pragma once
#include <Arduino.h>

/* =====================================================================
 *  Shared state between the two cores.
 *
 *  Core 1 (input)  writes ImuState at the IMU rate.
 *  Core 0 (output) reads it and writes DriveState.
 *  loop() / telemetry reads both.
 *
 *  A spinlock (portMUX) protects each struct. The sections are a few
 *  dozen bytes, so the hold time is sub-microsecond and never blocks
 *  either core for a whole tick.
 * ===================================================================== */

enum class BotMode : uint8_t {
  BOOT,
  CALIBRATING,
  DISARMED,
  ARMED,
  FAILSAFE,
};

const char* modeName(BotMode m);

struct ImuState {
  float    pitch;      // deg, + = leaning forward (fused)
  float    accPitch;   // deg, same sign/zero as pitch, accelerometer only
  float    pitchRate;  // deg/s, + = tipping forward
  float    roll;       // deg
  float    yawRate;    // deg/s
  float    ax, ay, az; // g, accelerometer (sensor frame)
  float    gx, gy, gz; // deg/s, bias-corrected gyro
  float    dt;         // s, time since previous sample
  uint32_t seq;
  int64_t  t_us;
  bool     valid;
};

struct DriveState {
  float    throttleL;
  float    throttleR;
  float    pidOut;
  float    setpoint;
  uint32_t loops;
  uint32_t faults;
  BotMode  mode;
};

namespace shared {

void     begin();

void     publishImu(const ImuState& s);
ImuState imuSnapshot();

void       publishDrive(const DriveState& s);
DriveState driveSnapshot();

void    setMode(BotMode m);
BotMode mode();

/* Arm/disarm requests are latched by the producer and consumed by the
 * control task, so a button press or a serial command can never be lost. */
void requestArm(bool arm);
bool takeArmRequest(bool* armOut);

void requestCalibration();
bool takeCalibrationRequest();

void requestZeroSetpoint();
bool takeZeroSetpointRequest();

}  // namespace shared
