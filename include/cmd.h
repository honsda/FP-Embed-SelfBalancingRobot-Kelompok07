#pragma once
#include <Arduino.h>

/* =====================================================================
 *  One command language, two transports.
 *
 *  The serial console and the web dashboard send the exact same strings,
 *  so there is no chance of the two drifting apart. Commands return their
 *  reply text instead of printing it, which keeps the caller free to be
 *  Serial, an HTTP response, or anything else.
 *
 *  Note: this runs on core 1 at low priority. It is never called from the
 *  control task, so String allocations here cannot touch the balance loop.
 * ===================================================================== */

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
