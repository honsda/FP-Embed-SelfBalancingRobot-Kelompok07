#include <Arduino.h>

#include "config.h"
#include "control.h"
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
 * ===================================================================== */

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

  if (!imu::begin()) {
    /* Do not halt: bring up the dashboard anyway. With no IMU there is no
     * balance loop and the motors stay coasting, but you can still open the
     * web page, see mode=FAILSAFE and the boot log, and re-check wiring. */
    Serial.println("!! IMU init failed - motors stay coasting.");
    shared::setMode(BotMode::FAILSAFE);
    telemetry::begin();
    webui::begin();
    Serial.println("[boot] DEGRADED: no IMU. Fix I2C wiring, then reset.");
    return;
  }

  /* The IMU task calibrates the gyro before it publishes anything, so
   * it must be started with the robot sitting still and upright. */
  Serial.println("[boot] calibrating gyro - keep the robot still...");
  imu::startTask();

  if (!imu::waitReady(6000)) {
    Serial.println("!! calibration timed out - continuing anyway.");
  }
  imu::printInfo();

  control::startTask();
  telemetry::begin();
  webui::begin();

  Serial.println("[boot] ready.  'a' = arm, 'd' = disarm, '?' = help");
  if (shared::mode() != BotMode::CALIBRATING) {
    shared::setMode(BotMode::DISARMED);
  }
}

void loop() {
  telemetry::poll();
  webui::poll();
  vTaskDelay(1);
}
