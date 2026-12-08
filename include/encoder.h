#pragma once
#include <Arduino.h>

/* =====================================================================
 *  Quadrature encoder, decoded in hardware by the S3 PCNT peripheral.
 *
 *  Disabled by default (ENCODER_ENABLED == 0) because the TT motors are
 *  not fitted with the magnetic encoder discs yet. When you add them,
 *  flip the flag in config.h - no other change needed, the velocity and
 *  position loops light up automatically.
 *
 *  PCNT does 4x counting in silicon: zero CPU cost, zero missed edges,
 *  no ISR at all. That is why it is preferred over pin interrupts here.
 * ===================================================================== */

class Encoder {
 public:
  /* unit: PCNT_UNIT_0..3 (two units are used, one per wheel) */
  bool begin(int unit, uint8_t pinA, uint8_t pinB, bool invert = false);

  int32_t  read();           // accumulated counts (wraps internally)
  int32_t  readAndReset();   // delta since last call
  float    ticksPerRev() const;

 private:
  int      _unit = -1;
  int32_t  _last = 0;
  int32_t  _offset = 0;
  int32_t  _lastDelta = 0;
  bool     _inv = false;
};
