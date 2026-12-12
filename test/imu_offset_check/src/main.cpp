/*
 * imu_offset_check — MPU6050 offset / noise check (GY-521 on ESP32-S3)
 *
 * Standalone tool. It does NOT include the main firmware headers, so it can
 * never be confused with the robot build. Wiring is exactly docs/WIRING.md:
 *
 *      MPU6050 VCC  -> 3V3          SDA -> GPIO8
 *      MPU6050 GND  -> GND          SCL -> GPIO9
 *      MPU6050 AD0  -> GND          INT -> GPIO10 (optional here)
 *
 * What it prints
 *   1. WHO_AM_I, and whether the chip answers on the bus.
 *   2. 1.2 s of samples with the robot STILL:
 *        - gyro bias per axis in deg/s (the number the firmware learns at
 *          boot; compare it with the `[imu] gyro bias` line),
 *        - gyro spread (max-min) in deg/s  -> must stay under ~4,
 *        - accelerometer average in g and the tilt it implies,
 *        - noise (standard deviation) per axis.
 *   3. A Serial Plotter stream: pitch, roll, gx, gy, gz.
 *
 * Use it before the first arm: put the robot level on the bench, open the
 * Serial Plotter at 115200. With the shipped mount (IMU_BALANCE_AXIS_Y = 1,
 * axle along chip Y) a FORWARD tilt makes `pitch` and `gy` share a sign:
 * the firmware uses `pitch = atan2(-ax, az)` with rate `gy`, and on a
 * right-handed frame d/dt atan2(-ax, az) = +gy. Pairing atan2(+ax, az) with
 * +gy makes the complementary filter settle on -theta while the
 * accelerometer publishes +theta, which inverts the control loop.
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

static constexpr uint8_t  MPU_ADDR   = 0x68;
static constexpr int      PIN_SDA    = 8;
static constexpr int      PIN_SCL    = 9;
static constexpr uint32_t I2C_HZ     = 400000;

static constexpr uint8_t  R_SMPLRT_DIV   = 0x19;
static constexpr uint8_t  R_CONFIG       = 0x1A;
static constexpr uint8_t  R_GYRO_CONFIG  = 0x1B;
static constexpr uint8_t  R_ACCEL_CONFIG = 0x1C;
static constexpr uint8_t  R_INT_PIN_CFG  = 0x37;
static constexpr uint8_t  R_INT_ENABLE   = 0x38;
static constexpr uint8_t  R_ACCEL_XOUT_H = 0x3B;
static constexpr uint8_t  R_PWR_MGMT_1   = 0x6B;
static constexpr uint8_t  R_WHO_AM_I     = 0x75;

/* Same ranges as include/config.h / src/imu.cpp. */
static constexpr float GYRO_LSB_PER_DPS  = 65.5f;    // +-500 dps
static constexpr float ACCEL_LSB_PER_G   = 8192.0f;  // +-4 g
static constexpr int   CAL_SAMPLES       = 600;      // 1.2 s @ 2 ms
static constexpr float CAL_MAX_SPREAD    = 4.0f;     // same as firmware

struct Raw {
  int16_t ax, ay, az, gx, gy, gz;
};

static float s_bias[3] = {0, 0, 0};   // dps, x/y/z

/* ------------------------------------------------------------------ I2C */
static bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool readRegs(uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static bool readRaw(Raw& r) {
  uint8_t b[14];
  if (!readRegs(R_ACCEL_XOUT_H, b, sizeof(b))) return false;
  r.ax = (int16_t)((b[0]  << 8) | b[1]);
  r.ay = (int16_t)((b[2]  << 8) | b[3]);
  r.az = (int16_t)((b[4]  << 8) | b[5]);
  // b[6..7] = temperature
  r.gx = (int16_t)((b[8]  << 8) | b[9]);
  r.gy = (int16_t)((b[10] << 8) | b[11]);
  r.gz = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

/* -------------------------------------------------------------- sensor */
static bool configure() {
  writeReg(R_PWR_MGMT_1, 0x80);       // device reset
  delay(100);
  writeReg(R_PWR_MGMT_1, 0x01);       // wake, PLL with X gyro
  writeReg(R_SMPLRT_DIV, 1);          // 1000 / (1+1) = 500 Hz
  writeReg(R_CONFIG, 0x03);           // DLPF 44 Hz
  writeReg(R_GYRO_CONFIG, 0x08);      // +-500 dps
  writeReg(R_ACCEL_CONFIG, 0x08);     // +-4 g (0x10 is +-8 g: halves resolution)
  writeReg(R_INT_PIN_CFG, 0x00);      // active-high, push-pull, 50 us
  writeReg(R_INT_ENABLE, 0x01);       // data-ready interrupt
  delay(50);

  uint8_t who = 0;
  if (!readRegs(R_WHO_AM_I, &who, 1)) {
    Serial.println("[i2c] tidak ada jawaban dari 0x68 — cek SDA/SCL/3V3/GND");
    return false;
  }
  /* 0x68 = MPU6050; 0x70/0x71/0x73 are MPU6500/MPU9250/MPU9255 parts with a
   * compatible register map (the board used for this project reads 0x70). */
  const bool known = (who == 0x68 || who == 0x70 || who == 0x71 ||
                      who == 0x73);
  Serial.printf("[i2c] WHO_AM_I = 0x%02X %s\n", who,
                known ? "(OK)" : "(tidak dikenal!)");
  return known;
}

static void calibrate() {
  Serial.println();
  Serial.println("== KALIBRASI ==");
  Serial.println("Letakkan robot diam dan rata di meja. Jangan disentuh...");

  double sumG[3] = {0, 0, 0};
  double sumA[3] = {0, 0, 0};
  double sumA2[3] = {0, 0, 0};
  float  loG[3] = {9999, 9999, 9999};
  float  hiG[3] = {-9999, -9999, -9999};
  int n = 0;

  for (int i = 0; i < CAL_SAMPLES * 3 && n < CAL_SAMPLES; i++) {
    Raw r;
    if (!readRaw(r)) { delay(2); continue; }
    const float g[3] = {r.gx / GYRO_LSB_PER_DPS,
                        r.gy / GYRO_LSB_PER_DPS,
                        r.gz / GYRO_LSB_PER_DPS};
    const float a[3] = {r.ax / ACCEL_LSB_PER_G,
                        r.ay / ACCEL_LSB_PER_G,
                        r.az / ACCEL_LSB_PER_G};
    for (int k = 0; k < 3; k++) {
      sumG[k] += g[k];
      loG[k] = fminf(loG[k], g[k]);
      hiG[k] = fmaxf(hiG[k], g[k]);
      sumA[k] += a[k];
      sumA2[k] += (double)a[k] * a[k];
    }
    n++;
    delay(2);
  }

  if (n < 10) {
    Serial.println("[cal] gagal: sampel terlalu sedikit");
    return;
  }

  bool still = true;
  Serial.println();
  Serial.printf("%-6s %10s %10s %10s\n", "axis", "bias dps", "spread", "noise");
  const char* ax[3] = {"x", "y", "z"};
  for (int k = 0; k < 3; k++) {
    const float mean = (float)(sumG[k] / n);
    const float spread = hiG[k] - loG[k];
    if (spread > CAL_MAX_SPREAD) still = false;
    s_bias[k] = mean;
    Serial.printf("%-6s %+10.2f %10.2f %10.2f\n", ax[k], mean, spread,
                  spread / 4.0f);
  }
  Serial.printf("[cal] %s  (spread batas %.1f dps)\n",
                still ? "STILL - bias valid" : "MOVED - ulangi, jangan pegang robot",
                CAL_MAX_SPREAD);

  const float axg = (float)(sumA[0] / n);
  const float ayg = (float)(sumA[1] / n);
  const float azg = (float)(sumA[2] / n);
  Serial.printf("\n[accel] rata-rata  x=%+.3f  y=%+.3f  z=%+.3f g\n",
                axg, ayg, azg);
  Serial.printf("[accel] |a| = %.3f g %s\n",
                sqrtf(axg * axg + ayg * ayg + azg * azg),
                fabsf(sqrtf(axg * axg + ayg * ayg + azg * azg) - 1.0f) < 0.05f
                    ? "(OK)" : "(cek — modul miring atau offset besar)");

  for (int k = 0; k < 3; k++) {
    const float mean = (float)(sumA[k] / n);
    const float var = (float)(sumA2[k] / n) - mean * mean;
    Serial.printf("[noise] accel %s: %.4f g RMS\n", ax[k],
                  var > 0 ? sqrtf(var) : 0.0f);
  }

  const float pitch = atan2f(-axg, azg) * RAD_TO_DEG;   // sumbu roda (IMU_BALANCE_AXIS_Y)
  const float roll  = atan2f( ayg, azg) * RAD_TO_DEG;   // rotasi tentang X (mount lama)
  Serial.printf("\n[sudut] pitch sumbu Y = %+.2f deg  (dipakai firmware)\n", pitch);
  Serial.printf("[sudut] roll  sumbu X = %+.2f deg  (mount lama)\n", roll);
  Serial.println("Kalau angka ini bukan ~0, miringkan/ratakan dudukan IMU dulu.");
  Serial.println("Bias di atas hanya untuk verifikasi — firmware mengukur ulang");
  Serial.println("sendiri saat boot / perintah `c`.\n");
}

/* ----------------------------------------------------------------- main */
void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n=== BalanceBot · cek offset MPU6050 ===");

  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(50);

  if (configure()) calibrate();
  Serial.println("Stream Serial Plotter: pitch, roll, gx, gy, gz");
  Serial.println("Perintah: c = kalibrasi ulang, h = bantuan");
}

void loop() {
  static uint32_t last = 0;
  static uint32_t lastPrint = 0;

  if (Serial.available()) {
    const int c = Serial.read();
    if (c == 'c' || c == 'C') {
      calibrate();
    } else if (c == 'h' || c == 'H' || c == '?') {
      Serial.println("c = kalibrasi ulang (robot diam), h = bantuan");
    }
  }

  if (millis() - last < 2) return;      // ~500 Hz, same as the firmware
  last = millis();

  Raw r;
  if (!readRaw(r)) {
    if (millis() - lastPrint > 1000) {
      Serial.println("[i2c] read gagal — cek kabel");
      lastPrint = millis();
    }
    return;
  }

  const float ax = r.ax / ACCEL_LSB_PER_G;
  const float ay = r.ay / ACCEL_LSB_PER_G;
  const float az = r.az / ACCEL_LSB_PER_G;
  const float gx = r.gx / GYRO_LSB_PER_DPS - s_bias[0];
  const float gy = r.gy / GYRO_LSB_PER_DPS - s_bias[1];
  const float gz = r.gz / GYRO_LSB_PER_DPS - s_bias[2];

  const float pitch = atan2f(-ax, az) * RAD_TO_DEG;
  const float roll  = atan2f( ay, az) * RAD_TO_DEG;

  if (millis() - lastPrint >= 50) {     // 20 Hz is plenty for a plotter
    lastPrint = millis();
    Serial.printf("pitch:%.2f,roll:%.2f,gx:%.2f,gy:%.2f,gz:%.2f\n",
                  pitch, roll, gx, gy, gz);
  }
}
