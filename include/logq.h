#pragma once
#include <Arduino.h>

/* Non-blocking log queue. Serial.printf() from a real-time task can block
 * for milliseconds at 115200 baud, so tasks push a line into this ring and
 * the telemetry task drains it.
 *
 * A full queue drops the line, it never blocks. */

namespace logq {

void begin();

/* ISR-safe, task-safe, never blocks. */
void writef(const char* fmt, ...) __attribute__((format(printf, 1, 2)));

/* Consumer: returns false when empty. `out` is always NUL-terminated. */
bool pop(char* out, size_t cap);

uint32_t dropped();

}  // namespace logq
