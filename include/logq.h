#pragma once
#include <Arduino.h>

/* =====================================================================
 *  Non-blocking log queue.
 *
 *  Task-context logging used to mean Serial.printf() straight from the
 *  control loop - which can block for milliseconds at 115200 baud. That
 *  is unacceptable once Wi-Fi is sharing core 0. Instead the real-time
 *  tasks push a line into this ring and the telemetry task (on the other
 *  core, lowest priority) drains it.
 *
 *  Full queue => the line is dropped, never blocked on.
 * ===================================================================== */

namespace logq {

void begin();

/* ISR-safe, task-safe, never blocks. */
void writef(const char* fmt, ...) __attribute__((format(printf, 1, 2)));

/* Consumer: returns false when empty. `out` is always NUL-terminated. */
bool pop(char* out, size_t cap);

uint32_t dropped();

}  // namespace logq
