#pragma once
#include <Arduino.h>

/* One command language, two transports: serial console and web dashboard
 * send identical strings. Commands return their reply text instead of
 * printing, so the caller can be Serial or an HTTP response.
 *
 * Runs on core 1 at low priority, never in the control task, so the String
 * allocations here cannot touch the balance loop. */

namespace cmd {

/* Executes one command line ("a", "p0.35", "t2.0", ...).
 * Returns the reply text; an empty String means "unrecognised". */
String execute(const char* line);

String help();
String status();

/* Live plot stream on/off (serial console 'v'). */
bool streamOn();
void toggleStream();

}  // namespace cmd
