#include <Arduino.h>

#include "blynkcloud.h"
#include "config.h"
#include "control.h"
#include "flightlog.h"
#include "imu.h"
#include "logq.h"
#include "state.h"
#include "telemetry.h"
#include "webui.h"

/* =====================================================================
 *  BalanceBot - entry point.
 *
 *  Robotic real-time work lives in the FreeRTOS tasks, never in loop():
 *
 *    CORE 1  "imu"      prio 6   500 Hz   I2C read, attitude filter,
 *                                         published to shared state.
 *                    ^ triggered by the MPU6050 data-ready interrupt.
 *
 *    CORE 0  "control"  prio 7   250 Hz   PID, yaw damping, DRV8833 PWM.
 *
 *    CORE 1  loop()     prio 1    25 Hz   console + telemetry + LED.
 *                                         Lowest priority, so it can only
 *                                         run when the IMU task is idle.
 *
 *  If the MPU6050 is not present at boot the robot still comes up, with the
 *  dashboard alive in FAILSAFE and the motors coasting. loop() then probes
 *  the bus every two seconds, so wiring the sensor after power-on recovers
 *  without a reset.
 * ===================================================================== */

namespace {

bool     s_imuUp     = false;
bool     s_controlUp = false;
uint32_t s_lastProbe = 0;

constexpr uint32_t kRetryMs = 2000;

void startImuAndControl() {
  Serial.println("[imu] found - calibrating gyro, keep the robot still...");
  imu::startTask();

  if (!imu::waitReady(6000)) {
    Serial.println("! IMU not ready after 6 s - it keeps calibrating in the "
                   "background (check the INT wire)");
  }
  imu::printInfo();

  if (!s_controlUp) {
    control::startTask();
    s_controlUp = true;
  }
  s_imuUp = true;

  if (shared::mode() != BotMode::CALIBRATING) {
    shared::setMode(BotMode::DISARMED);
  }
  logq::writef("[boot] IMU online");
}

}  // namespace

void setup() {
  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 1500) delay(10);

  Serial.println();
  Serial.println("=================================================");
  Serial.printf("  %s  v%s\n", FW_NAME, FW_VERSION);
  Serial.println("  ESP32-S3 / MPU6050 / DRV8833 / TT gearbox");
  Serial.println("=================================================");
  Serial.printf("  cores: input=%d  output=%d\n", CORE_INPUT, CORE_OUTPUT);
  Serial.printf("  motor pins: L(%d,%d)  R(%d,%d)\n",
                PIN_L_IN1, PIN_L_IN2, PIN_R_IN1, PIN_R_IN2);
  Serial.printf("  i2c: sda=%d scl=%d @%d Hz   imu int=%d\n",
                PIN_SDA, PIN_SCL, I2C_HZ, PIN_IMU_INT);

  shared::begin();
  logq::begin();
  control::begin();  // motors go to coast immediately

  if (imu::begin(true)) {
    startImuAndControl();
  } else {
    Serial.println("!! IMU not found - motors stay coasting.");
    Serial.println("[boot] DEGRADED: dashboard is up, probing I2C every 2 s.");
    shared::setMode(BotMode::FAILSAFE);
  }

  telemetry::begin();
  flightlog::begin();
  webui::begin();
  blynkcloud::begin();   // no-op unless BLYNK_ENABLED 1
  s_lastProbe = millis();

  Serial.println("[boot] ready.  'a' = arm, 'd' = disarm, '?' = help");
}

void loop() {
  /* Hot-plug / recovery: the sensor may have been wired up after boot, or
   * its 3V3 rail may have been flaky. Keep probing until it answers, then
   * bring the whole stack up without a reset. */
  if (!s_imuUp && millis() - s_lastProbe >= kRetryMs) {
    s_lastProbe = millis();
    if (imu::begin(false)) {
      startImuAndControl();
    } else {
      static uint16_t tries = 0;
      if (++tries % 15 == 0) {   // ~every 30 s, not every probe
        Serial.printf("[imu] still no answer after %u probes\n", tries);
      }
    }
  }

  telemetry::poll();
  webui::poll();
  blynkcloud::poll();    // Blynk.run(): protocol + 2 Hz telemetry
  vTaskDelay(1);
}
