#pragma once
#include <Arduino.h>

/* Quadrature encoder decoded by the S3 PCNT peripheral: 4x counting in
 * silicon, no CPU cost and no ISR, so no edge is ever missed.
 *
 * Disabled by default (ENCODER_ENABLED 0) because the TT motors have no
 * magnetic discs fitted. Fitting them and flipping the flag in config.h is
 * all that is needed to activate the velocity and position loops. */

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
