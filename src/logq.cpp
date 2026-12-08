#include "logq.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

namespace {

constexpr size_t kLines = 12;
constexpr size_t kLineLen = 96;

char      s_buf[kLines][kLineLen];
size_t    s_head = 0;   // next write
size_t    s_tail = 0;   // next read
volatile uint32_t s_dropped = 0;

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

}  // namespace

namespace logq {

void begin() {
  taskENTER_CRITICAL(&s_mux);
  s_head = s_tail = 0;
  s_dropped = 0;
  taskEXIT_CRITICAL(&s_mux);
}

void writef(const char* fmt, ...) {
  char tmp[kLineLen];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);

  taskENTER_CRITICAL(&s_mux);
  const size_t next = (s_head + 1) % kLines;
  if (next == s_tail) {
    s_dropped++;                     // full: drop, never block
  } else {
    strncpy(s_buf[s_head], tmp, kLineLen - 1);
    s_buf[s_head][kLineLen - 1] = '\0';
    s_head = next;
  }
  taskEXIT_CRITICAL(&s_mux);
}

bool pop(char* out, size_t cap) {
  bool ok = false;
  taskENTER_CRITICAL(&s_mux);
  if (s_tail != s_head) {
    strncpy(out, s_buf[s_tail], cap - 1);
    out[cap - 1] = '\0';
    s_tail = (s_tail + 1) % kLines;
    ok = true;
  }
  taskEXIT_CRITICAL(&s_mux);
  return ok;
}

uint32_t dropped() { return s_dropped; }

}  // namespace logq
