#pragma once
#include <Arduino.h>

/* Web dashboard. The ESP32 hosts its own access point and HTTP server; the
 * page polls /api/state at 4 Hz and posts commands to /api/cmd. No external
 * libraries, no filesystem, no upload step: the HTML is one string in flash.
 *
 * Everything runs from loop() on core 1 at the lowest priority. */

namespace webui {

void begin();
void poll();          // call from loop(); cheap, never blocks long

bool   running();
String ip();

/* Ask the radio to shut down. Handled in poll(), outside any HTTP request,
 * so the reply to the triggering command still reaches the browser. */
void requestShutdown();

}  // namespace webui
