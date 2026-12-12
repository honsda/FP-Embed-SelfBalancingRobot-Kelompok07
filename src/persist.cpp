#include "persist.h"

#include <Preferences.h>

#include "config.h"
#include "control.h"
#include "imu.h"
#include "motor.h"

/* One Preferences namespace, one versioned blob. Writing the whole struct
 * with putBytes() lets a single read check the layout version: on a mismatch
 * the bytes are ignored instead of reinterpreted as different fields.
 *
 * NVS is flash, and a commit takes the cache from both cores for a few
 * milliseconds. So save() is only called from command handlers, never from
 * the control task, and never per-change: the autotuner rewrites all seven
 * knobs before each trial. */

namespace {

constexpr const char* kNamespace = "balancebot";
constexpr const char* kKey       = "cfg";
constexpr uint32_t    kMagic     = 0xB17AB0B1u;
/* Bump when the struct changes or when a stored value stops meaning what it
 * used to.
 *   v2: IMU_PITCH_SIGN flipped +1 -> -1.
 *   v3: axisTilt() moved to atan2(+ax, az), making angle and rate consistent.
 *   v4: the loop-direction sign became a persisted runtime value (the `y`
 *       command). It is not a tuning parameter - it is the difference between
 *       a balancing robot and one that accelerates into the nearest wall - so
 *       it must survive a power cycle. The struct also grew, so the old
 *       layout is unreadable anyway.
 *   v5: added the IMU mount offset. Before this, "upright" was encoded as a
 *       ~30 deg trim because the IMU board sits ~30 deg off vertical on this
 *       chassis. That made the trim meaningless as a balance point: one bad
 *       zero left a 30 deg error, which at kp 0.28 is a duty of ~8 and the
 *       robot drives off instead of balancing. The offset now carries the
 *       mount and the trim carries only the balance point.
 *   v6: the sensor pairing and the motor polarity were both reverted to the
 *       known-good build (00c82fc): pitch = +atan2(ay, az), rate = +gy,
 *       MOTOR_*_INVERT false. Every value latched against the broken pair
 *       (sign = -1, a 30 deg trim, a 30 deg mount offset) is now meaningless
 *       and must be discarded, so bump the version and start clean.
 *   v7: the pitch angle moved to atan2(-ax, az), the pair that matches the
 *       measured chip frame and shares a sign with +gy. The old ay/az angle
 *       was read from the roll plane, so every stored sign, trim and mount
 *       offset was latched against a different estimator. Discard them. */
constexpr uint16_t    kVersion   = 7;

struct Blob {
  uint32_t magic;
  uint16_t version;
  uint16_t pad;
  float    trim;
  float    kp;
  float    ki;
  float    kd;
  float    iLimit;
  float    kick;
  float    slew;
  float    tau;
  float    sign;      // loop direction, +1 or -1 (see imu::setPitchSign)
  float    pitchOffset;  // IMU mounting tilt, published-pitch degrees
};

Preferences s_prefs;
bool        s_open  = false;
bool        s_avail = false;
uint32_t    s_dueMs = 0;      // 0 = no save pending

bool openRW() {
  if (s_open) return true;
  s_open = s_prefs.begin(kNamespace, false);
  return s_open;
}

void snapshot(Blob* b) {
  b->magic  = kMagic;
  b->version = kVersion;
  b->pad    = 0;
  b->trim   = control::setpoint();
  control::gains(&b->kp, &b->ki, &b->kd);
  b->iLimit = control::iLimit();
  b->kick   = motor::kick();
  b->slew   = motor::slew();
  b->tau    = imu::filterTau();
  b->sign   = imu::pitchSign();
  b->pitchOffset = imu::pitchOffset();
}

/* Reject anything that could make the robot dangerous on the next boot.
 * A corrupted blob is far more likely than a deliberate 50-duty kick, and
 * the failure mode of accepting one is a robot that launches itself. */
bool sane(const Blob& b) {
  if (b.magic != kMagic || b.version != kVersion) return false;
  if (!(b.trim > -30.0f && b.trim < 30.0f)) return false;
  if (!(b.kp >= 0.0f && b.kp <= 2.0f))       return false;
  if (!(b.ki >= 0.0f && b.ki <= 2.0f))       return false;
  if (!(b.kd >= 0.0f && b.kd <= 2.0f))       return false;
  if (!(b.iLimit >= 0.0f && b.iLimit <= 1.0f)) return false;
  if (!(b.kick >= 0.0f && b.kick <= 0.30f))  return false;
  if (!(b.slew > 0.0f && b.slew <= 200.0f))  return false;
  if (!(b.tau >= 0.02f && b.tau <= 2.0f))    return false;
  if (!(b.sign == 1.0f || b.sign == -1.0f))  return false;
  /* A mounting tilt beyond 90 deg means the sensor is on its head, which is a
   * different axis, not a rotation. Reject rather than half-work. */
  if (!(b.pitchOffset > -90.0f && b.pitchOffset < 90.0f)) return false;
  return true;
}

}  // namespace

namespace persist {

bool begin() {
  /* Open read-WRITE, not read-only. Preferences::begin(name, true) fails
   * with nvs_open NOT_FOUND when the namespace has never been created,
   * which is the state on every first boot - and the failure is logged at
   * error level by IDF, so it reads like a fault when it is simply "nothing
   * saved yet". Opening read-write creates the namespace, after which a
   * zero length cleanly means "no settings stored". */
  if (!openRW()) {
    Serial.println("[nvs] Preferences unavailable - using config.h defaults");
    return false;
  }

  Blob b;
  /* Check the key exists before asking for its length. Preferences logs
   * `nvs_get_blob len fail: cfg NOT_FOUND` at ERROR level otherwise, which
   * on every first boot reads like a fault when it only means "nothing
   * stored yet". */
  if (!s_prefs.isKey(kKey)) {
    Serial.println("[nvs] no stored settings - config.h defaults");
    return false;
  }
  const size_t n = s_prefs.getBytesLength(kKey);
  if (n != sizeof(Blob)) {
    Serial.printf("[nvs] no stored settings (have %u, need %u) - "
                  "config.h defaults\n",
                  (unsigned)n, (unsigned)sizeof(Blob));
    return false;
  }
  if (s_prefs.getBytes(kKey, &b, sizeof(b)) != sizeof(b) || !sane(b)) {
    Serial.println("[nvs] stored settings rejected (version or range) - "
                   "config.h defaults");
    return false;
  }

  /* Apply. Order matters only in that `tune()` resets the integrator, so it
   * goes first; the trim is set afterwards and does not touch the PID. */
  control::tune(b.kp, b.ki, b.kd);
  control::setILimit(b.iLimit);
  control::setSetpoint(b.trim);
  motor::setKick(b.kick);
  motor::setSlew(b.slew);
  imu::setFilterTau(b.tau);
  imu::setPitchSign(b.sign);
  imu::setPitchOffset(b.pitchOffset);

  s_avail = true;
  Serial.printf("[nvs] restored trim=%+.2f kp=%.3f ki=%.3f kd=%.4f "
                "i_limit=%.3f kick=%.3f slew=%.1f tau=%.2f sign=%+.0f "
                "mount=%+.2f\n",
                b.trim, b.kp, b.ki, b.kd, b.iLimit, b.kick, b.slew, b.tau,
                b.sign, b.pitchOffset);
  return true;
}

bool save() {
  if (!openRW()) {
    Serial.println("[nvs] save failed: Preferences unavailable");
    return false;
  }
  Blob b;
  snapshot(&b);
  if (!sane(b)) {
    Serial.println("[nvs] save refused: live values out of range");
    return false;
  }
  const size_t n = s_prefs.putBytes(kKey, &b, sizeof(b));
  if (n != sizeof(b)) {
    Serial.println("[nvs] save failed: short write");
    return false;
  }
  s_avail = true;
  return true;
}

void clear() {
  if (!openRW()) return;
  s_prefs.remove(kKey);
  s_avail = false;
}

bool present() { return s_avail; }

void requestSave() { s_dueMs = millis() + 150; }

void service() {
  if (s_dueMs == 0) return;
  if ((int32_t)(millis() - s_dueMs) < 0) return;
  s_dueMs = 0;
  save();
}

}  // namespace persist
