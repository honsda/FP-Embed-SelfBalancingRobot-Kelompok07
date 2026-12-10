#include "flightlog.h"

#include <LittleFS.h>

#include "config.h"

/* =====================================================================
 *  Flight recorder storage.
 *
 *  One rotating file keeps the footprint bounded: when the active trace
 *  reaches FLIGHTLOG_MAX_BYTES it becomes /trace.old.csv and a new
 *  /trace.csv starts. At 100 Hz a line is ~52 bytes, so 1.5 MB holds about
 *  five minutes - far more than a balancing session needs, and 100 Hz is
 *  fine enough to see the oscillation that 25 Hz aliased into noise.
 *
 *  Columns: t_ms,pitch,accPitch,rate,sp,out,L,R,yaw,mode
 *  (`accPitch` is the accelerometer-only tilt: when it diverges from
 *  `pitch` in step with `out`, the control action is leaking back into
 *  the tilt estimate. `roll` is not recorded - the mount offset is
 *  constant, so it only cost bytes.)
 *
 *  Lines are formatted in RAM during a session and pushed to the
 *  filesystem in 8 kB chunks whenever the robot is DISARMED. A LittleFS
 *  erase can take tens of milliseconds; doing it from loop() (core 1)
 *  leaves the control task (core 0) untouched.
 * ===================================================================== */

namespace {

constexpr const char* kActive = "/trace.csv";
constexpr const char* kPrev   = "/trace.old.csv";

char     s_buf[FLIGHTLOG_ARMED_BUFFER];
size_t   s_len = 0;
size_t   s_fileBytes = 0;
bool     s_ok = false;
bool     s_paused = false;
uint32_t s_lastFlushMs = 0;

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

/* Push at most maxBytes of the RAM buffer into the open file.  A flash
 * write disables the cache for every core, so a flush of the whole 48 kB
 * buffer in one go stalls the 500 Hz IMU task long enough to trip the
 * failsafe.  Writing one chunk per pass keeps each stall under ~50 ms. */
void pushChunk(size_t maxBytes) {
  if (!s_ok || s_len == 0) return;
  if (!s_file) {
    s_file = LittleFS.open(kActive, FILE_APPEND);
    if (!s_file) { s_ok = false; return; }
  }
  const size_t n = s_len < maxBytes ? s_len : maxBytes;
  const size_t written = s_file.write((const uint8_t*)s_buf, n);
  /* LittleFS buffers writes in the VFS cache. Without an explicit sync
   * they are lost when the battery switch is turned off, which is exactly
   * how the first battery session vanished: not a single boot marker
   * reached the flash. flush() commits the file metadata. */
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
      "-1,0.00,0.00,0,0.00,0.000,0.000,0.000,0,B\n");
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

  char line[112];
  const int n = snprintf(line, sizeof(line),
                         "%lu,%.2f,%.2f,%.0f,%.2f,%.3f,%.3f,%.3f,%.0f,%c\n",
                         (unsigned long)nowMs, imu.pitch, imu.accPitch,
                         imu.pitchRate, drive.setpoint, drive.pidOut,
                         drive.throttleL, drive.throttleR,
                         imu.yawRate, modeChar(drive.mode));
  if (n <= 0) return;

  const size_t need = (size_t)n;
  if (need > sizeof(s_buf)) return;
  if (need > sizeof(s_buf) - s_len) {
    if (drive.mode != BotMode::ARMED) {
      /* Buffer full while disarmed: safe to commit, nobody is balancing. */
      pushChunk(8192);
    } else {
      /* While ARMED the trace stays in RAM only - a flash write would
       * starve the IMU task. A full buffer is a ring: drop the oldest
       * chunk so the recording always ends with the fall we care about. */
      const size_t drop = 4096 < s_len ? 4096 : s_len;
      memmove(s_buf, s_buf + drop, s_len - drop);
      s_len -= drop;
    }
  }
  if (need <= sizeof(s_buf) - s_len) {
    memcpy(s_buf + s_len, line, need);
    s_len += need;
  }

  /* Drain the buffer in small chunks so no single flash write can starve
   * the IMU task long enough to look like a dead sensor. */
  if (drive.mode != BotMode::ARMED && s_len &&
      nowMs - s_lastFlushMs >= 100) {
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
  s_file = LittleFS.open(kActive, FILE_APPEND);
  s_ok = (bool)s_file;
}

}  // namespace flightlog
