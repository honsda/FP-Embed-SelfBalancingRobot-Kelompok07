#pragma once
#include <Arduino.h>

/* =====================================================================
 *  Web dashboard. The ESP32 hosts its own Wi-Fi access point and an HTTP
 *  server; the page polls /api/state at 10 Hz and posts commands to
 *  /api/cmd. No external libraries, no filesystem, no build-time upload
 *  step - the HTML lives in flash as one string.
 *
 *  Everything here executes from loop() on core 1 (lowest priority).
 * ===================================================================== */

namespace webui {

void begin();
void poll();          // call from loop(); cheap, never blocks long

bool   running();
String ip();

/* Ask the radio to shut down. Handled in poll(), outside any HTTP request,
 * so the reply to the triggering command still reaches the browser. */
void requestShutdown();

}  // namespace webui
