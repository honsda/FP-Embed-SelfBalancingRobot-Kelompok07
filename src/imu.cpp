#include "imu.h"

#include <Wire.h>
#include <esp_timer.h>
#include <math.h>

#include "config.h"
#include "pid.h"  // clampf()
#include "state.h"

/* MPU6050 over raw I2C: fixed sample rate, DLPF and optional data-ready
 * interrupt, without a library.
 *
 * Axis convention - measured with check_axes.py, not derived from the
 * datasheet. Tilting the robot forward swings chip X (ax) and rings gy, so
 * the balance tilt lives in the X-Z plane: the ANGLE comes from X and the
 * RATE from Y. Reading atan2(ay, az) here samples the roll plane (it barely
 * moves on a forward lean) while integrating gy, so the filter runs on the
 * gyro alone and the angle slowly decays toward roll.
 *
 *   1 -> pitch = atan2(-ax, az), rate = gy   (default, this chassis)
 *   0 -> pitch = atan2(-ax, ...), rate = gx  (legacy mount)
 *
 * The angle and the rate MUST share one sign. For a right-handed MPU frame
 * d/dt atan2(-ax, az) = +gy, which is why the minus is there; atan2(+ax, az)
 * would need -gy. Pairing +ax with +gy makes the filter settle on -theta
 * while the accelerometer publishes +theta, which inverts the loop and looks
 * exactly like a gain problem ("drives away from the fall and accelerates").
 *
 * Which absolute lean counts as forward is still a mounting fact no static
 * analysis can settle: that is what the runtime `y` switch is for.
 */

namespace {

/* ---------------- register map (only what we touch) ---------------- */
constexpr uint8_t R_SMPLRT_DIV   = 0x19;
constexpr uint8_t R_CONFIG       = 0x1A;
constexpr uint8_t R_GYRO_CONFIG  = 0x1B;
constexpr uint8_t R_ACCEL_CONFIG = 0x1C;
constexpr uint8_t R_INT_PIN_CFG  = 0x37;
constexpr uint8_t R_INT_ENABLE   = 0x38;
constexpr uint8_t R_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t R_PWR_MGMT_1   = 0x6B;
constexpr uint8_t R_WHO_AM_I     = 0x75;

constexpr float ACCEL_LSB_PER_G  = 8192.0f;  // AFS_SEL = 1  (+-4 g)
constexpr float GYRO_LSB_PER_DPS = 65.5f;    // FS_SEL  = 1  (+-500 dps)

struct Raw {
  int16_t ax, ay, az, gx, gy, gz;
};

TaskHandle_t  s_task  = nullptr;
volatile bool s_ready = false;

volatile bool s_calibReq = false;

float s_bias[3]   = {0, 0, 0};  // gyro bias, dps, x/y/z

/* The mounting sign is a RUNTIME value, not a compile-time constant, because
 * getting it wrong inverts the control loop and the only way to tell is to put
 * the robot on the floor and watch which way it drives. A reflash cycle per
 * guess is a bad trade. The `y` command flips it live. */
float s_pitchSign = IMU_PITCH_SIGN;
float s_pitchOffset = IMU_PITCH_OFFSET_DEG;

float s_pitch  = 0.0f;
float s_roll   = 0.0f;
float s_lastDt = 0.001f;
/* Complementary-filter time constant, live-tunable. Large tau trusts the
 * gyro, small tau trusts the accelerometer (and feeds back cart motion). */
float s_lpfTau = IMU_LPF_TAU_S;

uint32_t s_seq    = 0;
uint32_t s_misses = 0;
uint8_t  s_whoAmI = 0;

/* Set by the ISR on the first real INT pulse. Still false after calibration
 * means the wire is missing and the task is polling. */
volatile bool s_irqSeen = false;

/* Timeout for the data-ready wait. With no INT wire this is the sample
 * clock, so it must be one sample period, not three. */
constexpr uint32_t kSampleMs = 1000u / (uint32_t)IMU_SAMPLE_HZ;
constexpr TickType_t kWaitTicks = pdMS_TO_TICKS(kSampleMs);

/* Same period: a 10 ms wait made the 800-sample average miss the 6 s
 * waitReady() budget on boards without the INT wire. */
constexpr TickType_t kCalibWaitTicks = pdMS_TO_TICKS(kSampleMs);

/* ----------------------------- I2C ----------------------------- */

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t* dst, size_t n) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) dst[i] = (uint8_t)Wire.read();
  return true;
}

bool readRaw(Raw& r) {
  uint8_t b[14];
  if (!readRegs(R_ACCEL_XOUT_H, b, sizeof(b))) return false;
  r.ax = (int16_t)((b[0] << 8) | b[1]);
  r.ay = (int16_t)((b[2] << 8) | b[3]);
  r.az = (int16_t)((b[4] << 8) | b[5]);
  r.gx = (int16_t)((b[8] << 8) | b[9]);
  r.gy = (int16_t)((b[10] << 8) | b[11]);
  r.gz = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

/* --------------------------- ISR --------------------------- */

#if IMU_USE_INT
void IRAM_ATTR onDataReady() {
  s_irqSeen = true;
  BaseType_t woken = pdFALSE;
  if (s_task) vTaskNotifyGiveFromISR(s_task, &woken);
  portYIELD_FROM_ISR(woken);
}
#endif

/* ---------------------- calibration ---------------------- */

/* Accelerometer tilt and gyro rate for the selected balance axis. Kept in
 * one place so the calibration seed and the running filter agree. */
inline void axisTilt(const float ax, const float ay, const float az,
                     const float gx, const float gy,
                     float& accPitch, float& accRoll, float& rate,
                     float& rollRate) {
#if IMU_BALANCE_AXIS_Y
  /* Measured frame: a forward tilt swings ax and rings gy (check_axes.py).
   * The minus keeps the angle derivative equal to +gy on a right-handed
   * frame: d/dt atan2(-ax, az) = +gy. atan2(+ax, az) would have to be paired
   * with -gy. The roll pair follows the same rule: d/dt atan2(ay, az) = +gx.
   */
  accPitch = atan2f(-ax, az) * RAD_TO_DEG;
  accRoll  = atan2f( ay, az) * RAD_TO_DEG;
  rate     = gy;
  rollRate = gx;
#else
  /* +X forward (legacy mount): level = ax ~ 0, az ~ +1 g. */
  accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  accRoll  = atan2f( ay, az) * RAD_TO_DEG;
  rate     = gx;
  rollRate = gy;
#endif
}

bool calibrateGyro() {
  shared::setMode(BotMode::CALIBRATING);

  double sum[3] = {0, 0, 0};
  float  lo[3]  = {9999, 9999, 9999};
  float  hi[3]  = {-9999, -9999, -9999};
  int    n = 0;
  int    attempt = 0;

  while (n < CALIB_SAMPLES && attempt < CALIB_SAMPLES * 4) {
    attempt++;
    xTaskNotifyWait(0, 0, nullptr, kCalibWaitTicks);

    Raw r;
    if (!readRaw(r)) continue;

    const float v[3] = {r.gx / GYRO_LSB_PER_DPS,
                        r.gy / GYRO_LSB_PER_DPS,
                        r.gz / GYRO_LSB_PER_DPS};
    for (int i = 0; i < 3; i++) {
      sum[i] += v[i];
      if (v[i] < lo[i]) lo[i] = v[i];
      if (v[i] > hi[i]) hi[i] = v[i];
    }
    n++;
  }

  if (n == 0) return false;

  bool still = true;
  for (int i = 0; i < 3; i++) {
    if ((hi[i] - lo[i]) > CALIB_MAX_SPREAD) still = false;
    s_bias[i] = (float)(sum[i] / n);
  }

  /* Seed the filter from the accelerometer instead of waiting for it to
   * converge. The seed needs the same mounting sign as the running filter,
   * or auto-arm decides during the wrong transient. */
  Raw r;
  if (readRaw(r)) {
    const float ax = r.ax / ACCEL_LSB_PER_G;
    const float ay = r.ay / ACCEL_LSB_PER_G;
    const float az = r.az / ACCEL_LSB_PER_G;
    float seedPitch, seedRoll, seedRate, seedRollRate;
    axisTilt(ax, ay, az, 0.0f, 0.0f, seedPitch, seedRoll, seedRate, seedRollRate);
    s_pitch = seedPitch * s_pitchSign;
    s_roll  = seedRoll;
  }

  Serial.printf("[imu] gyro bias  x=%+.2f  y=%+.2f  z=%+.2f dps  (%s)\n",
                s_bias[0], s_bias[1], s_bias[2], still ? "still" : "MOVED!");
  if (!still) {
    Serial.println("[imu] WARN: the robot moved during calibration - the "
                   "balance-axis bias is probably wrong. Hold it still and "
                   "send `c`, or just let it stand: the residual is learned "
                   "away automatically while it is disarmed and not moving.");
  }
  return still;
}

/* ------------------------ task body ------------------------ */

void task(void*) {
  calibrateGyro();
  s_ready = true;
  if (shared::mode() == BotMode::CALIBRATING) shared::setMode(BotMode::DISARMED);

  int64_t prev = esp_timer_get_time();

  for (;;) {
    if (s_calibReq) { s_calibReq = false; calibrateGyro(); }

    /* With IMU_USE_INT 1 this blocks until the data-ready IRQ; with it 0 the
     * timeout paces the poll and s_misses counts those timer wakes. Either
     * way we sample, just not always on the sensor's own clock. */
    if (xTaskNotifyWait(0, 0, nullptr, kWaitTicks) != pdTRUE) {
      s_misses++;
    }

    Raw r;
    if (!readRaw(r)) {
      /* I2C hiccup: leave prev alone so dt stays sane. */
      vTaskDelay(1);
      continue;
    }

    const int64_t now = esp_timer_get_time();
    float dt = (float)(now - prev) * 1e-6f;
    prev = now;
    dt = clampf(dt, 0.0002f, 0.02f);
    s_lastDt = dt;

    const float ax = r.ax / ACCEL_LSB_PER_G;
    const float ay = r.ay / ACCEL_LSB_PER_G;
    const float az = r.az / ACCEL_LSB_PER_G;

    const float gx = r.gx / GYRO_LSB_PER_DPS - s_bias[0];
    const float gy = r.gy / GYRO_LSB_PER_DPS - s_bias[1];
    const float gz = r.gz / GYRO_LSB_PER_DPS - s_bias[2];

    float accPitch, accRoll, gyroRate, rollRate;
    axisTilt(ax, ay, az, gx, gy, accPitch, accRoll, gyroRate, rollRate);
    /* Apply the mounting sign once so filter, published pitch and rate agree. */
    accPitch *= s_pitchSign;
    gyroRate *= s_pitchSign;

    /* Complementary filter: gyro short-term, accelerometer removes drift. */
    const float alpha = s_lpfTau / (s_lpfTau + dt);
    s_pitch = alpha * (s_pitch + s_pitchSign * gy * dt) +
              (1.0f - alpha) * accPitch;
    s_roll  = alpha * (s_roll + rollRate * dt) + (1.0f - alpha) * accRoll;

    /* The fused angle is kept in raw sensor units; the mount offset is
     * subtracted only on the way out. Doing it here rather than inside the
     * filter means `o<deg>` takes effect instantly and needs no filter
     * surgery. */
    ImuState st;
    st.pitch     = s_pitch - s_pitchOffset;
    /* Accelerometer-only tilt. `pitch` lags it by IMU_LPF_TAU_S, so the
     * difference feeds the controller's settled test and the dashboard. */
    st.accPitch  = accPitch - s_pitchOffset;
    st.pitchRate = gyroRate;
    st.roll      = s_roll;
    st.yawRate   = gz;
    st.ax = ax; st.ay = ay; st.az = az;
    st.gx = gx; st.gy = gy; st.gz = gz;
    st.dt        = dt;
    st.seq       = ++s_seq;
    st.t_us      = now;
    st.valid     = true;
    shared::publishImu(st);
  }
}

}  // namespace

/* Scan the bus and report everything that ACKs. Turns "no answer on I2C"
 * into an actual diagnosis. */
void printScan() {
  Serial.print("[imu] scanning I2C bus (SDA=");
  Serial.print(PIN_SDA);
  Serial.print(", SCL=");
  Serial.print(PIN_SCL);
  Serial.println(")...");
  uint8_t found[8];
  const int n = imu::scan(found, 8);
  for (int i = 0; i < n; i++) {
    const uint8_t addr = found[i];
    Serial.printf("[imu]   device at 0x%02X", addr);
    if (addr == 0x68) Serial.print("  <- MPU6050 (AD0 low)");
    else if (addr == 0x69) Serial.print("  <- MPU6050 (AD0 high!)");
    else if (addr == 0x70 || addr == 0x71) Serial.print("  <- MPU6500/9250?");
    Serial.println();
  }
  if (n == 0) {
    Serial.println("[imu]   nothing responded. Check, in this order:");
    Serial.println("[imu]     1. 3V3 and GND actually reaching the module");
    Serial.println("[imu]     2. SDA=GPIO8 / SCL=GPIO9 not swapped");
    Serial.println("[imu]     3. AD0 tied to GND (else address is 0x69)");
    Serial.println("[imu]     4. 4.7k pull-ups on SDA/SCL (many boards lack them)");
  }
}

/* ============================ public ============================ */

namespace imu {

void  setFilterTau(float s) { s_lpfTau = clampf(s, 0.05f, 10.0f); }
float filterTau() { return s_lpfTau; }

void nudgeRateBias(float measuredRateDps, float gain) {
  /* Derive the sign instead of guessing it.
   *
   *   published = SIGN * (raw - b)
   *   d(published)/d(b) = -SIGN
   *
   * To move `published` toward zero by g*measured we need
   *
   *   -SIGN * db = -g * measured   =>   db = SIGN * g * measured
   *
   * (1/SIGN == SIGN for a +/-1 sign.) Getting this backwards does not merely
   * fail to help - it drives the bias the wrong way every update and the
   * residual grows without bound, so the robot develops a huge standing lean.
   * Clamp each step so one wild reading cannot swing the estimate. */
  const float step = clampf(s_pitchSign * gain * measuredRateDps,
                            -0.5f, 0.5f);
  /* Index follows the balance axis: axisTilt() feeds the pitch rate from gy
   * when the wheels are parallel to chip Y, from gx otherwise. Correcting the
   * wrong axis would silently bias the roll estimate instead. */
#if IMU_BALANCE_AXIS_Y
  constexpr int kAxis = 1;
#else
  constexpr int kAxis = 0;
#endif
  s_bias[kAxis] = clampf(s_bias[kAxis] + step, -GYRO_BIAS_LIMIT_DPS,
                         GYRO_BIAS_LIMIT_DPS);
}

int scan(uint8_t* out, int max) {
  int n = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      if (out && n < max) out[n] = addr;
      n++;
    }
  }
  return n;
}

bool begin(bool verbose) {
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(20);

  /* Power-on settle only matters on the first attempt; on a retry probe we
   * do not want to block the web server for 100 ms every two seconds. */
  delay(verbose ? 100 : 2);

  uint8_t who = 0;
  if (!readRegs(R_WHO_AM_I, &who, 1)) {
    if (verbose) {
      Serial.println("[imu] ERROR: no answer on I2C. Check SDA/SCL/power.");
      printScan();
    }
    return false;
  }
  s_whoAmI = who;
  if (verbose) {
    /* 0x68 = MPU6050. 0x70/0x71/0x73 are MPU6500/MPU9250/MPU9255 parts with
     * a compatible register map and the same WHO_AM_I-independent init. */
    if (who == 0x70 || who == 0x71 || who == 0x73) {
      Serial.printf("[imu] WHO_AM_I = 0x%02X -> MPU6500/9250 compatible\n",
                    who);
    } else if (who != 0x68) {
      Serial.printf("[imu] WARNING: WHO_AM_I = 0x%02X (expected 0x68, "
                    "0x70, 0x71 or 0x73)\n", who);
    }
  }

  if (!writeReg(R_PWR_MGMT_1, 0x80)) return false;  // device reset
  delay(100);

  /* Clock = PLL on X gyro: far more stable than the internal RC. */
  writeReg(R_PWR_MGMT_1, 0x01);

  /* DLPF_CFG = 3 -> 44 Hz accel / 42 Hz gyro bandwidth, 1 kHz internal. */
  writeReg(R_CONFIG, 0x03);

  const int div = (1000 / IMU_SAMPLE_HZ) - 1;
  writeReg(R_SMPLRT_DIV, (uint8_t)clampf((float)div, 0, 255));

  writeReg(R_GYRO_CONFIG, 0x08);   // FS_SEL  = 1 -> +-500 dps
  /* AFS_SEL is bits 4:3, so +-4 g (AFS_SEL = 1) is 0x08. This used to say
   * 0x10, which is AFS_SEL = 2 (+-8 g): every reading came out at half of
   * the true g, i.e. a resting robot measured |a| = 0.51 g instead of 1.00.
   * atan2() is scale invariant so the tilt angle survived, but the
   * resolution was halved for no reason. */
  writeReg(R_ACCEL_CONFIG, 0x08);  // +-4 g

  /* Active-high, push-pull, 50 us pulse, cleared on any register read. */
  writeReg(R_INT_PIN_CFG, 0x00);

  delay(50);
  return true;
}

void startTask() {
#if IMU_USE_INT
  pinMode(PIN_IMU_INT, INPUT);
#endif

  xTaskCreatePinnedToCore(task, "imu", STACK_IMU, nullptr, PRIO_IMU,
                          &s_task, CORE_INPUT);

#if IMU_USE_INT
  /* INT_ENABLE last: nothing can fire before the task exists. */
  writeReg(R_INT_ENABLE, 0x01);
  attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT), onDataReady, RISING);
#else
  /* No INT line: leave the sensor's data-ready interrupt disabled so the
   * INT pin stays quiet, and let the task's own timeout pace it. */
  writeReg(R_INT_ENABLE, 0x00);
#endif
}

bool waitReady(uint32_t timeoutMs) {
  const uint32_t t0 = millis();
  while (!s_ready) {
    if (millis() - t0 > timeoutMs) return false;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return true;
}

void requestCalibration() { s_calibReq = true; }

/* Flip the loop direction. The fused angle is negated in place so the
 * estimate does not have to re-converge from scratch, and the caller is
 * responsible for re-zeroing the trim (the old trim was latched against the
 * opposite sign). Safe to call while the IMU task is running: s_pitch is a
 * single aligned float and the worst case is one sample taken in the old
 * frame. */
void setPitchSign(float v) {
  const float s = (v < 0.0f) ? -1.0f : 1.0f;
  if (s == s_pitchSign) return;
  s_pitchSign = s;
  s_pitch = -s_pitch;
  /* The offset was measured against the old sign, so it no longer means
   * anything. Clear it: the operator must re-zero, which they have to do
   * anyway because the trim is reset below. */
  s_pitchOffset = 0.0f;
  /* The bias is stored in RAW gyro units (before the sign is applied), so it
   * does NOT need negating - only the published angle does. */
}

void setPitchOffset(float deg) {
  s_pitchOffset = clampf(deg, -180.0f, 180.0f);
}
float pitchOffset() { return s_pitchOffset; }

float pitchSign() { return s_pitchSign; }

float gyroBiasDps() {
#if IMU_BALANCE_AXIS_Y
  return s_bias[1];
#else
  return s_bias[0];
#endif
}

void printInfo() {
  const ImuState st = shared::imuSnapshot();
  Serial.printf("[imu] WHO_AM_I=0x%02X  rate=%d Hz  dt=%.2f ms  "
                "wait_timeouts=%lu\n",
                s_whoAmI, IMU_SAMPLE_HZ, s_lastDt * 1000.0f,
                (unsigned long)s_misses);
  Serial.printf("[imu] pitch=%+.2f deg  rate=%+.1f dps  seq=%lu\n",
                st.pitch, st.pitchRate, (unsigned long)st.seq);

  if (!s_irqSeen) {
#if IMU_USE_INT
    Serial.println("[imu] WARN: no INT pulse seen - is GPIO10 wired to the "
                   "MPU6050 INT pin?");
    Serial.println("[imu]       running in POLLING mode (still works, but "
                   "sampling is not locked to the sensor)");
#else
    Serial.println("[imu] no INT pin (IMU_USE_INT 0) - timer-paced polling");
#endif
  }
}

}  // namespace imu
