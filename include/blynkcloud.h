#pragma once
#include <Arduino.h>

/* Blynk cloud link, gated by BLYNK_ENABLED. With the flag at 0 every
 * function is an inline stub, so callers need no #if of their own.
 *
 * The module is deliberately dumb: it maps datastreams to
 * control::setDrive() / shared::requestArm() and publishes telemetry. It
 * never touches the PID, the motors or the IMU. */

namespace blynkcloud {

/* Join Wi-Fi (AP+STA), configure the token and try one connection. Safe to
 * call when BLYNK_ENABLED is 0 - it just prints a line and returns. */
void begin();

/* Pump the Blynk protocol, re-assert the last command while it is fresh,
 * and push telemetry at BLYNK_TELEMETRY_MS. Call from loop() only. */
void poll();

bool connected();

}  // namespace blynkcloud
