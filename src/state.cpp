#include "state.h"

namespace {

portMUX_TYPE s_imuMux   = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE s_driveMux = portMUX_INITIALIZER_UNLOCKED;

ImuState   s_imu{};
DriveState s_drive{};

BotMode s_mode = BotMode::BOOT;

volatile bool s_armReq        = false;
volatile bool s_armValue      = false;
volatile bool s_calibReq      = false;
volatile bool s_zeroSpReq     = false;

}  // namespace

const char* modeName(BotMode m) {
  switch (m) {
    case BotMode::BOOT:        return "BOOT";
    case BotMode::CALIBRATING: return "CALIBRATING";
    case BotMode::DISARMED:    return "DISARMED";
    case BotMode::ARMED:       return "ARMED";
    case BotMode::FAILSAFE:    return "FAILSAFE";
  }
  return "?";
}

namespace shared {

void begin() {
  taskENTER_CRITICAL(&s_imuMux);
  s_imu = ImuState{};
  taskEXIT_CRITICAL(&s_imuMux);

  taskENTER_CRITICAL(&s_driveMux);
  s_drive = DriveState{};
  taskEXIT_CRITICAL(&s_driveMux);

  s_mode = BotMode::BOOT;
}

void publishImu(const ImuState& s) {
  taskENTER_CRITICAL(&s_imuMux);
  s_imu = s;
  taskEXIT_CRITICAL(&s_imuMux);
}

ImuState imuSnapshot() {
  taskENTER_CRITICAL(&s_imuMux);
  ImuState copy = s_imu;
  taskEXIT_CRITICAL(&s_imuMux);
  return copy;
}

void publishDrive(const DriveState& s) {
  taskENTER_CRITICAL(&s_driveMux);
  s_drive = s;
  taskEXIT_CRITICAL(&s_driveMux);
}

DriveState driveSnapshot() {
  taskENTER_CRITICAL(&s_driveMux);
  DriveState copy = s_drive;
  taskEXIT_CRITICAL(&s_driveMux);
  return copy;
}

void    setMode(BotMode m) { s_mode = m; }
BotMode mode() { return s_mode; }

void requestArm(bool arm) {
  s_armValue = arm;
  s_armReq   = true;
}

bool takeArmRequest(bool* armOut) {
  if (!s_armReq) return false;
  s_armReq = false;
  if (armOut) *armOut = s_armValue;
  return true;
}

void requestCalibration() { s_calibReq = true; }

bool takeCalibrationRequest() {
  if (!s_calibReq) return false;
  s_calibReq = false;
  return true;
}

void requestZeroSetpoint() { s_zeroSpReq = true; }

bool takeZeroSetpointRequest() {
  if (!s_zeroSpReq) return false;
  s_zeroSpReq = false;
  return true;
}

}  // namespace shared
