#include "telemetry.h"

#include <esp_timer.h>

#include "cmd.h"
#include "config.h"
#include "control.h"
#include "flightlog.h"
#include "logq.h"
#include "state.h"

/* =====================================================================
 *  Serial console + plot stream, plus the consumer side of the log queue.
 *
 *  This runs from loop() on core 1 at the lowest priority, so a slow or
 *  blocked Serial write can never touch the balance loop.
 *
 *  Output is Arduino-Serial-Plotter friendly:  pitch:1.2,rate:-3.4,...
 *  Async messages from the real-time tasks are printed as "# ..." lines.
 * ===================================================================== */

namespace {

char     s_line[48];
uint8_t  s_len = 0;
uint32_t s_lastPrint = 0;
uint32_t s_lastLog = 0;
uint32_t s_lastStatus = 0;
int64_t  s_lastUs = 0;
bool     s_raw = false;

void blink() {
  static uint32_t last = 0;
  static bool on = false;
  uint32_t period;
  switch (shared::mode()) {
    case BotMode::ARMED:       period = 100; break;
    case BotMode::FAILSAFE:    period = 60;  break;
    case BotMode::CALIBRATING: period = 300; break;
    default:                   period = 900; break;
  }
  if (millis() - last >= period) {
    last = millis();
    on = !on;
    digitalWrite(PIN_LED, on ? HIGH : LOW);
  }
}

}  // namespace

namespace telemetry {

void setRaw(bool on) { s_raw = on; }
bool rawOn() { return s_raw; }

void begin() {
  pinMode(PIN_LED, OUTPUT);
  s_lastUs = esp_timer_get_time();
  Serial.print(cmd::help());
  Serial.print(cmd::status());
}

void poll() {
  /* ---- console ---- */
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (s_len > 0) {
        s_line[s_len] = '\0';
        const String r = cmd::execute(s_line);
        Serial.print(r.isEmpty() ? cmd::help() : r);
        s_len = 0;
      }
    } else if (s_len < sizeof(s_line) - 1) {
      s_line[s_len++] = c;
    }
  }

  /* ---- messages pushed by the real-time tasks ---- */
  char logline[96];
  while (logq::pop(logline, sizeof(logline))) {
    Serial.printf("# %s\n", logline);
  }

  const uint32_t now = millis();

  /* ---- flight recorder ----
   * Advance the phase instead of stamping `now`: with a 1 ms loop tick the
   * plain `s_lastLog = now` quantises a 10 ms period up to 11 ms, which
   * silently turns 100 Hz into 91 Hz. */
  const uint32_t logPeriod = 1000 / FLIGHTLOG_HZ;
  if (now - s_lastLog >= logPeriod) {
    s_lastLog += logPeriod;
    if (now - s_lastLog > 5 * logPeriod) s_lastLog = now;  // resync after a stall
    flightlog::record(now, shared::imuSnapshot(), shared::driveSnapshot());
  }

  /* ---- plot stream ---- */
  if (cmd::streamOn() && now - s_lastPrint >= (1000 / TELEMETRY_HZ)) {
    s_lastPrint = now;
    const ImuState   m = shared::imuSnapshot();
    const DriveState d = shared::driveSnapshot();
    const int64_t us = esp_timer_get_time();
    const float hz = 1e6f / (float)(us - s_lastUs + 1);
    s_lastUs = us;

    Serial.printf("pitch:%.2f,rate:%.1f,sp:%.2f,out:%.3f,L:%.3f,R:%.3f,"
                  "jitter:%lu,hz:%.1f\n",
                  m.pitch, m.pitchRate, control::setpoint(),
                  d.pidOut, d.throttleL, d.throttleR,
                  (unsigned long)control::jitterUs(), hz);
    if (s_raw) {
      Serial.printf("raw:%.3f,%.3f,%.3f,gx:%.1f,gy:%.1f,gz:%.1f,r:%.1f\n",
                    m.ax, m.ay, m.az, m.gx, m.gy, m.gz, m.roll);
    }
  }

  /* ---- status line every 2 s ---- */
  if (now - s_lastStatus >= 2000) {
    s_lastStatus = now;
    Serial.print(cmd::status());
  }

  blink();
}

}  // namespace telemetry
