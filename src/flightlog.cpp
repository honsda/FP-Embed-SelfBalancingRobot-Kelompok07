#include "flightlog.h"

#include <LittleFS.h>

#include "config.h"

/* Flight recorder storage. One rotating file keeps the footprint bounded:
 * at FLIGHTLOG_MAX_BYTES /trace.csv becomes /trace.old.csv and a new file
 * starts. The cap stays well below the 1.5 MB partition because two files
 * must fit; overrunning it corrupts littlefs and crashes the next boot.
 *
 * Lines are formatted in RAM and pushed in 8 kB chunks from loop(), so a
 * flash erase never runs on the control core. */

namespace {

constexpr const char* kActive = "/trace.csv";
constexpr const char* kPrev   = "/trace.old.csv";

char     s_buf[FLIGHTLOG_ARMED_BUFFER];
size_t   s_len = 0;
size_t   s_fileBytes = 0;
bool     s_ok = false;
bool     s_paused = false;
uint32_t s_lastFlushMs = 0;
uint32_t s_armedUntilMs = 0;   // last tick we saw ARMED/FAILSAFE, 0 = never

File s_file;

char modeChar(BotMode m) {
  switch (m) {
    case BotMode::BOOT:        return 'B';
    case BotMode::CALIBRATING: return 'C';
    case BotMode::DISARMED:    return 'D';
    case BotMode::ARMED:       return 'A';
    case BotMode::FAILSAFE:    return 'F';
  }
  return '?';
}

/* Push at most maxBytes of the RAM buffer. A flash write disables the
 * cache for every core, so whole-buffer flushes would trip the failsafe. */
void pushChunk(size_t maxBytes) {
  if (!s_ok || s_len == 0) return;
  if (!s_file) {
    s_file = LittleFS.open(kActive, FILE_APPEND);
    if (!s_file) { s_ok = false; return; }
  }
  const size_t n = s_len < maxBytes ? s_len : maxBytes;
  const size_t written = s_file.write((const uint8_t*)s_buf, n);
  /* flush() commits the VFS cache; otherwise a battery switch loses it. */
  s_file.flush();
  s_fileBytes += written;
  if (written < s_len) memmove(s_buf, s_buf + written, s_len - written);
  s_len -= written;
  if (s_fileBytes >= (size_t)FLIGHTLOG_MAX_BYTES) {
    s_file.close();
    if (LittleFS.exists(kPrev)) LittleFS.remove(kPrev);
    LittleFS.rename(kActive, kPrev);
    s_file = LittleFS.open(kActive, FILE_APPEND);
    s_fileBytes = 0;
    if (!s_file) s_ok = false;
  }
}

void push() { pushChunk((size_t)-1); }

void closeActive() {
  if (s_file) {
    s_file.flush();
    s_file.close();
  }
}

}  // namespace

namespace flightlog {

void begin() {
#if FLIGHTLOG_ENABLED
  if (!LittleFS.begin(true)) {   // format on first use
    Serial.println("[log] LittleFS mount failed - recorder off");
    return;
  }
  /* littlefs divides by block_count when it allocates a block, so a
   * filesystem reporting zero total size panics the CPU on the first
   * write - silently, and before the web UI starts. Two traces must also
   * both fit, or the pair fills the partition and corrupts the free list.
   * Refuse to record rather than take the whole robot down with us. */
  const size_t fsTotal = LittleFS.totalBytes();
  if (fsTotal == 0 || fsTotal < (size_t)FLIGHTLOG_MAX_BYTES * 2) {
    Serial.printf("[log] fs %lu kB cannot hold 2 x %lu kB - recorder off\n",
                  (unsigned long)(fsTotal / 1024),
                  (unsigned long)(FLIGHTLOG_MAX_BYTES / 1024));
    return;
  }
  s_ok = true;
  closeActive();

  /* The trace survives a power cycle on purpose: the only way to read it
   * is to plug USB back in, which reboots the board. So append a marker
   * line per boot and only rotate once the file is genuinely full. */
  s_fileBytes = 0;
  File old = LittleFS.open(kActive, FILE_READ);
  if (old) {
    s_fileBytes = old.size();
    old.close();
  }
  if (s_fileBytes >= (size_t)FLIGHTLOG_MAX_BYTES) {
    if (LittleFS.exists(kPrev)) LittleFS.remove(kPrev);
    LittleFS.rename(kActive, kPrev);
    s_fileBytes = 0;
  }

  s_file = LittleFS.open(kActive, FILE_APPEND);
  if (!s_file) {
    s_ok = false;
    Serial.println("[log] cannot create trace.csv - recorder off");
    return;
  }
  Serial.printf("[log] heap %lu free, %lu largest - opening trace\n",
                (unsigned long)ESP.getFreeHeap(),
                (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
  /* -1 in the time column marks a boot; the analyser splits sessions on
   * it instead of guessing from the timestamp wrapping. */
  const int mark = s_file.printf(
      "-1,0.00,0.00,0,0.00,0.000,0.000,0.000,0,0.00,0,B\n");
  s_file.flush();                 // must survive an abrupt power-off
  if (mark > 0) s_fileBytes += (size_t)mark;
  Serial.printf("[log] recording to %s (%lu bytes stored, %.1f MB max)\n",
                kActive, (unsigned long)s_fileBytes,
                FLIGHTLOG_MAX_BYTES / 1048576.0f);
#else
  s_ok = false;
#endif
}

void record(uint32_t nowMs, const ImuState& imu, const DriveState& drive) {
  if (!s_ok || s_paused) return;

  /* Only an ARMED (or FAILSAFE) trace is worth a flash write: disarmed rows
   * are useless and every LittleFS flush blocks loop() and the web server.
   * A short tail after ARMED keeps the fall or disarm in the file. */
  const bool live = (drive.mode == BotMode::ARMED ||
                     drive.mode == BotMode::FAILSAFE);
  if (live) s_armedUntilMs = nowMs;
  const bool inTail = s_armedUntilMs != 0 &&
                      (uint32_t)(nowMs - s_armedUntilMs) <= FLIGHTLOG_TAIL_MS;

  /* Append only while live or in the tail. The drain below still runs,
   * otherwise a long trial would lose its second half. */
  if (live || inTail) {
    char line[128];
    const int n = snprintf(line, sizeof(line),
                           "%lu,%.2f,%.2f,%.0f,%.2f,%.3f,%.3f,%.3f,%.0f,"
                           "%.2f,%.0f,%c\n",
                           (unsigned long)nowMs, imu.pitch, imu.accPitch,
                           imu.pitchRate, drive.setpoint, drive.pidOut,
                           drive.throttleL, drive.throttleR, imu.yawRate,
                           imu.roll, imu.gx, modeChar(drive.mode));
    if (n > 0) {
      const size_t need = (size_t)n;
      if (need <= sizeof(s_buf)) {
        if (need > sizeof(s_buf) - s_len) {
          if (drive.mode != BotMode::ARMED) {
            /* Full while disarmed: safe to commit, nobody is balancing. */
            pushChunk(8192);
          } else {
            /* While ARMED the trace stays in RAM. A full buffer is a ring:
             * drop the oldest chunk so the recording ends with the fall. */
            const size_t drop = 4096 < s_len ? 4096 : s_len;
            memmove(s_buf, s_buf + drop, s_len - drop);
            s_len -= drop;
          }
        }
        if (need <= sizeof(s_buf) - s_len) {
          memcpy(s_buf + s_len, line, need);
          s_len += need;
        }
      }
    }
  }

  /* Drain in small chunks so no flash write starves the IMU task. Runs only
   * after the trial; a backlog drains at 100 ms, otherwise 500 ms, because
   * autotune.py fetches the trace ~1.2 s after disarm. */
  const uint32_t flushPeriod = (s_len > 8192) ? 100 : 500;
  if (drive.mode != BotMode::ARMED && s_len &&
      nowMs - s_lastFlushMs >= flushPeriod) {
    s_lastFlushMs = nowMs;
    pushChunk(8192);
  }
}

void flush() { push(); }

size_t size() { return s_fileBytes + s_len; }

const char* path() { return kActive; }

bool dump(Print& out) {
  s_paused = true;
  push();
  closeActive();

  File f = LittleFS.open(kActive, FILE_READ);
  if (!f) {
    s_paused = false;
    return false;
  }

  const size_t total = f.size();
  out.printf("# --- log begin %s (%lu bytes) ---\n", kActive,
             (unsigned long)total);
  while (f.available()) {
    uint8_t chunk[256];
    const size_t n = f.read(chunk, sizeof(chunk));
    if (n == 0) break;
    out.write(chunk, n);
  }
  out.printf("# --- log end ---\n");
  f.close();

  /* Re-open so recording can continue after the dump. */
  s_file = LittleFS.open(kActive, FILE_APPEND);
  s_fileBytes = total - s_len;
  s_len = 0;
  if (!s_file) s_ok = false;
  s_paused = false;
  return true;
}

void erase() {
  closeActive();
  LittleFS.remove(kActive);
  if (LittleFS.exists(kPrev)) LittleFS.remove(kPrev);
  s_fileBytes = 0;
  s_len = 0;
  s_armedUntilMs = 0;   // so a fresh file starts empty, not mid-tail
  s_file = LittleFS.open(kActive, FILE_APPEND);
  s_ok = (bool)s_file;
}

}  // namespace flightlog
