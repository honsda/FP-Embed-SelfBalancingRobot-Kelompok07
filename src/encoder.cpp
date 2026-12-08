#include "encoder.h"
#include "config.h"

#if ENCODER_ENABLED
#include "driver/pcnt.h"

namespace {
constexpr uint16_t kFilter = 100;  // APB cycles; ~1 us glitch rejection
}

bool Encoder::begin(int unit, uint8_t pinA, uint8_t pinB, bool invert) {
  _unit   = unit;
  _inv    = invert;
  _last   = 0;
  _offset = 0;

  pcnt_counter_pause((pcnt_unit_t)unit);

  /* Channel 0 counts edges of A while B is the direction reference. */
  pcnt_config_t ch0 = {};
  ch0.pulse_gpio_num = pinA;
  ch0.ctrl_gpio_num  = pinB;
  ch0.lctrl_mode     = PCNT_MODE_REVERSE;
  ch0.hctrl_mode     = PCNT_MODE_KEEP;
  ch0.pos_mode       = PCNT_COUNT_INC;
  ch0.neg_mode       = PCNT_COUNT_DEC;
  ch0.counter_h_lim  = 32767;
  ch0.counter_l_lim  = -32768;
  ch0.unit           = (pcnt_unit_t)unit;
  ch0.channel        = PCNT_CHANNEL_0;

  /* Channel 1 counts edges of B while A is the reference -> full 4x. */
  pcnt_config_t ch1 = ch0;
  ch1.pulse_gpio_num = pinB;
  ch1.ctrl_gpio_num  = pinA;
  ch1.channel        = PCNT_CHANNEL_1;

  if (pcnt_unit_config(&ch0) != ESP_OK) return false;
  if (pcnt_unit_config(&ch1) != ESP_OK) return false;

  pcnt_set_filter((pcnt_unit_t)unit, kFilter);
  pcnt_counter_clear((pcnt_unit_t)unit);
  pcnt_counter_resume((pcnt_unit_t)unit);
  return true;
}

int32_t Encoder::read() {
  int16_t raw = 0;
  pcnt_get_counter_value((pcnt_unit_t)_unit, &raw);

  /* The 16-bit hardware counter wraps; unwrap it in software. */
  if ((int32_t)raw - _last > 32767)       _offset -= 65536;
  else if ((int32_t)raw - _last < -32768) _offset += 65536;
  _last = raw;

  int32_t total = _offset + raw;
  return _inv ? -total : total;
}

int32_t Encoder::readAndReset() {
  const int32_t now = read();
  const int32_t delta = now - _lastDelta;
  _lastDelta = now;
  return delta;
}

float Encoder::ticksPerRev() const {
  return (float)ENC_PPR * 4.0f * (float)ENC_GEAR;
}

#else  /* ENCODER_ENABLED == 0: stub out the whole thing */

bool Encoder::begin(int, uint8_t, uint8_t, bool) { return false; }
int32_t  Encoder::read() { return 0; }
int32_t  Encoder::readAndReset() { return 0; }
float    Encoder::ticksPerRev() const { return 1.0f; }

#endif
