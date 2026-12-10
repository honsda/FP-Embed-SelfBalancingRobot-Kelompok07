#include "motor.h"
#include <esp_timer.h>
#include "config.h"
#include "pid.h"   // clampf()

namespace {

/* Arduino-ESP32 3.x replaced the channel-based LEDC API with a pin-based
 * one. Support both so the project builds on either core. */
inline void pwmSetup(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(pin, PWM_HZ, PWM_BITS);
  (void)ch;
#else
  ledcSetup(ch, PWM_HZ, PWM_BITS);
  ledcAttachPin(pin, ch);
#endif
}

inline void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(pin, duty);
  (void)ch;
#else
  ledcWrite(ch, duty);
  (void)pin;
#endif
}

constexpr uint32_t kMaxDuty = (1u << PWM_BITS) - 1u;

/* Live-tunable drive model (see motor.h). Defaults come from config.h so a
 * fresh boot behaves exactly like the built-in tuning. */
float s_kick = MOTOR_KICK;
float s_slew = MOTOR_SLEW_PER_S;

}  // namespace

namespace motor {

void  setKick(float duty) { s_kick = clampf(duty, 0.0f, 0.5f); }
float kick() { return s_kick; }
void  setSlew(float perSec) { s_slew = clampf(perSec, 1.0f, 200.0f); }
float slew() { return s_slew; }

}  // namespace motor

void Motor::begin(uint8_t in1, uint8_t in2, bool invert) {
  _in1 = in1;
  _in2 = in2;
  /* Channels 0..3 are all on the same LEDC timer group, so they share
   * one 20 kHz / 10-bit configuration. */
  static uint8_t nextCh = 0;
  _ch1 = nextCh++;
  _ch2 = nextCh++;
  _inv = invert;
  _out = 0.0f;
  _lastUs = esp_timer_get_time();

  pwmSetup(_in1, _ch1);
  pwmSetup(_in2, _ch2);
  coast();
}

void Motor::writeDuty(float throttle) {
  float t = _inv ? -throttle : throttle;

  const float mag = fabsf(t);
  if (mag < MOTOR_DEADBAND) {
    coast();
    return;
  }

  /* Rescale so that anything above the deadband starts at the runtime
   * kick value instead of crawling against gearbox stiction. */
  float duty = s_kick + (mag - MOTOR_DEADBAND) *
                            (1.0f - s_kick) / (1.0f - MOTOR_DEADBAND);
  duty = clampf(duty, 0.0f, 1.0f);
  const uint32_t counts = (uint32_t)(duty * (float)kMaxDuty);

  if (t > 0.0f) {
    pwmWrite(_in1, _ch1, counts);
    pwmWrite(_in2, _ch2, 0);
  } else {
    pwmWrite(_in1, _ch1, 0);
    pwmWrite(_in2, _ch2, counts);
  }
}

void Motor::set(float throttle) {
  throttle = clampf(throttle, -1.0f, 1.0f);

  /* Slew limit: protects the plastic gearbox from step changes when the
   * controller saturates after a bump. */
  const int64_t now = esp_timer_get_time();
  float dt = (float)(now - _lastUs) * 1e-6f;
  _lastUs = now;
  if (dt <= 0.0f || dt > 0.1f) dt = 0.001f;

  const float maxStep = s_slew * dt;
  _out += clampf(throttle - _out, -maxStep, maxStep);
  writeDuty(_out);
}

void Motor::brake() {
  _out = 0.0f;
  pwmWrite(_in1, _ch1, kMaxDuty);
  pwmWrite(_in2, _ch2, kMaxDuty);
}

void Motor::coast() {
  _out = 0.0f;
  pwmWrite(_in1, _ch1, 0);
  pwmWrite(_in2, _ch2, 0);
}
