#pragma once
#include <Arduino.h>

/* =====================================================================
 *  Blynk cloud link.
 *
 *  Optional, compile-time gated by BLYNK_ENABLED in config.h. When the
 *  flag is 0 every function below is an inline stub, so main.cpp and
 *  webui.cpp do not need their own #if around the calls.
 *
 *  The module is deliberately dumb: it translates Blynk datastreams into
 *  control::setDrive() / shared::requestArm() and publishes telemetry
 *  back. It never touches the PID, the motors or the IMU.
 * ===================================================================== */

namespace blynkcloud {

/* Join Wi-Fi (AP+STA), configure the token and try one connection. Safe to
 * call when BLYNK_ENABLED is 0 - it just prints a line and returns. */
void begin();

/* Pump the Blynk protocol, re-assert the last command while it is fresh,
 * and push telemetry at BLYNK_TELEMETRY_MS. Call from loop() only. */
void poll();

bool connected();

}  // namespace blynkcloud
