#include "imu.h"

#include <Wire.h>
#include <esp_timer.h>
#include <math.h>

#include "config.h"
#include "pid.h"  // clampf()
#include "state.h"

/* =====================================================================
 *  MPU6050 over raw I2C.
 *
 *  Why not a library: we need a specific sample rate, a specific DLPF,
 *  and the data-ready interrupt. Doing it by hand is ~40 lines and keeps
 *  the 500 Hz path predictable.
 *
 *  AXIS CONVENTION - V3.6 mechanical spec
 *
 *  The chassis datum is "X sejajar sumbu roda, Y arah depan-belakang,
 *  Z vertikal": X runs along the wheel axle, Y is front-back (the balance
 *  axis) and Z is up. The balance tilt is therefore measured in the Y-Z
 *  plane, i.e. pitch comes from the accelerometer's Y/response and the
 *  gyro's Y rate - NOT the X pair. Using X here is the classic
 *  "robot drives away from the fall" bug.
 *
 *  IMU_BALANCE_AXIS_Y in config.h selects the pair:
 *     1  (default)  +Y = front  ->  pitch = atan2(ay, az), rate = gy
 *     0             +X = front  ->  pitch = atan2(-ax, ...), rate = gx
 *
 *  ``IMU_PITCH_SIGN`` flips the resulting tilt sense if the module is
 *  mounted upside-down; ``IMU_YAW_SIGN`` does the same for yaw.
 * ===================================================================== */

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
volatile bool s_zeroReq  = false;

float s_bias[3]   = {0, 0, 0};  // gyro bias, dps, x/y/z
float s_pitchZero = 0.0f;

float s_pitch  = 0.0f;
float s_roll   = 0.0f;
float s_lastDt = 0.001f;
/* Complementary-filter time constant, live-tunable (see imu::setFilterTau).
 * Large tau = trust the gyro, small tau = trust the accelerometer. This is
 * the single most important knob on this chassis: the accelerometer feels
 * the cart's own acceleration, so a small tau feeds the controller's own
 * output back into its angle estimate. */
float s_lpfTau = IMU_LPF_TAU_S;

uint32_t s_seq    = 0;
uint32_t s_misses = 0;
uint8_t  s_whoAmI = 0;

/* Set by the ISR the first time INT actually pulses. If it is still false
 * after calibration, the INT wire is missing and we are polling. */
volatile bool s_irqSeen = false;

/* Safety-net timeout for the data-ready wait. When the INT wire is fitted
 * the notification wakes us long before this; when it is not, the timeout
 * IS the sample clock, so it must be one sample period and not three -
 * otherwise polling mode runs at ~125 Hz instead of ~400 Hz. */
constexpr uint32_t kSampleMs = 1000u / (uint32_t)IMU_SAMPLE_HZ;
constexpr TickType_t kWaitTicks = pdMS_TO_TICKS(kSampleMs);

/* Calibration uses the same period. The old 10 ms wait made the 800-sample
 * average take 8 s on a board without the INT wire, which blew through the
 * 6 s waitReady() budget and printed a scary "calibration timed out". */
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

void IRAM_ATTR onDataReady() {
  s_irqSeen = true;
  BaseType_t woken = pdFALSE;
  if (s_task) vTaskNotifyGiveFromISR(s_task, &woken);
  portYIELD_FROM_ISR(woken);
}

/* ---------------------- calibration ---------------------- */

/* Accelerometer tilt and gyro rate for the selected balance axis.  Keeping
 * this in one place means the calibration seed and the running filter can
 * never disagree about which axis is "forward". */
inline void axisTilt(const float ax, const float ay, const float az,
                     const float gx, const float gy,
                     float& accPitch, float& accRoll, float& rate) {
#if IMU_BALANCE_AXIS_Y
  /* +Y forward: level = ay ~ 0, az ~ +1 g.  Tipping forward makes ay
   * positive, so pitch rises with the fall. */
  accPitch = atan2f( ay, az) * RAD_TO_DEG;
  accRoll  = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  rate     = gy;
#else
  /* +X forward (legacy mount): level = ax ~ 0, az ~ +1 g. */
  accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  accRoll  = atan2f( ay, az) * RAD_TO_DEG;
  rate     = gx;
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

  /* Seed the filter from the accelerometer so we do not have to wait for
   * the complementary filter to converge. */
  Raw r;
  if (readRaw(r)) {
    const float ax = r.ax / ACCEL_LSB_PER_G;
    const float ay = r.ay / ACCEL_LSB_PER_G;
    const float az = r.az / ACCEL_LSB_PER_G;
    float seedPitch, seedRoll, seedRate;
    axisTilt(ax, ay, az, 0.0f, 0.0f, seedPitch, seedRoll, seedRate);
    /* The running filter applies IMU_PITCH_SIGN to both the accelerometer
     * term and the gyro integration; the seed must use the same sign or
     * the complementary filter starts from the wrong side and takes ~1 s
     * to converge (which is when auto-arm is trying to make a decision). */
    s_pitch = seedPitch * IMU_PITCH_SIGN;
    s_roll  = seedRoll;
  }

  Serial.printf("[imu] gyro bias  x=%+.2f  y=%+.2f  z=%+.2f dps  (%s)\n",
                s_bias[0], s_bias[1], s_bias[2], still ? "still" : "MOVED!");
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
    if (s_zeroReq)  { s_zeroReq = false; s_pitchZero = s_pitch; }

    /* Blocked on the data-ready IRQ. The timeout is only a safety net for
     * a dead INT line - we still sample, just at a lower rate. */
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

    float accPitch, accRoll, gyroRate;
    axisTilt(ax, ay, az, gx, gy, accPitch, accRoll, gyroRate);
    /* Apply the mounting sign once, here, so the filter state, the
     * published pitch and the gyro rate can never disagree. */
    accPitch *= IMU_PITCH_SIGN;
    gyroRate *= IMU_PITCH_SIGN;

    /* Complementary filter: trust the gyro over the short term, let the
     * accelerometer pull out the drift over IMU_LPF_TAU_S. */
    const float alpha = s_lpfTau / (s_lpfTau + dt);
    s_pitch = alpha * (s_pitch + IMU_PITCH_SIGN * gy * dt) +
              (1.0f - alpha) * accPitch;
    s_roll  = alpha * (s_roll + gx * dt) + (1.0f - alpha) * accRoll;

    ImuState st;
    st.pitch     = s_pitch - s_pitchZero;
    /* Accelerometer-only tilt, with the same zero as `pitch`. The two drift
     * apart whenever the chassis accelerates, because the accelerometer
     * feels the cart's own motion - that difference is the tell-tale of the
     * feedback leak in the flight trace. */
    st.accPitch  = accPitch - s_pitchZero;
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
  pinMode(PIN_IMU_INT, INPUT);

  xTaskCreatePinnedToCore(task, "imu", STACK_IMU, nullptr, PRIO_IMU,
                          &s_task, CORE_INPUT);

  /* INT_ENABLE last: nothing can fire before the task exists. */
  writeReg(R_INT_ENABLE, 0x01);
  attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT), onDataReady, RISING);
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
void requestZeroPitch()   { s_zeroReq = true; }

void printInfo() {
  const ImuState st = shared::imuSnapshot();
  Serial.printf("[imu] WHO_AM_I=0x%02X  rate=%d Hz  dt=%.2f ms  "
                "irq_misses=%lu\n",
                s_whoAmI, IMU_SAMPLE_HZ, s_lastDt * 1000.0f,
                (unsigned long)s_misses);
  Serial.printf("[imu] pitch=%+.2f deg  rate=%+.1f dps  seq=%lu\n",
                st.pitch, st.pitchRate, (unsigned long)st.seq);

  if (!s_irqSeen) {
    Serial.println("[imu] WARN: no INT pulse seen - is GPIO10 wired to the "
                   "MPU6050 INT pin?");
    Serial.println("[imu]       running in POLLING mode (still works, but "
                   "sampling is not locked to the sensor)");
  }
}

}  // namespace imu
