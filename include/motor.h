#pragma once
#include <Arduino.h>

/* =====================================================================
 *  DRV8833 channel driver.
 *
 *  Truth table used here (per channel):
 *     IN1 = PWM, IN2 = 0   -> forward, coasts during the off-time
 *     IN1 = 0,  IN2 = PWM  -> reverse, coasts during the off-time
 *     IN1 = 0,  IN2 = 0    -> coast (high-Z)
 *     IN1 = 1,  IN2 = 1    -> brake
 *
 *  Sign/magnitude PWM keeps switching losses low and gives smooth slow
 *  motion instead of the buzz you get from locked-antiphase drive.
 * ===================================================================== */

class Motor {
 public:
  void begin(uint8_t in1, uint8_t in2, bool invert);
  void set(float throttle);  // -1.0 .. +1.0
  void brake();
  void coast();
  float output() const { return _out; }

 private:
  void writeDuty(float throttle);

  uint8_t _in1 = 0, _in2 = 0;
  uint8_t _ch1 = 0, _ch2 = 0;
  bool    _inv = false;
  float   _out = 0.0f;
  int64_t _lastUs = 0;
};

/* Runtime trim of the drive model, so the robot can be calibrated from the
 * dashboard instead of by reflashing. Both are global: there are only two
 * motors and they must share one stiction model. */
namespace motor {
void  setKick(float duty);   // minimum duty that moves the wheels
float kick();
void  setSlew(float perSec); // duty units per second
float slew();
}  // namespace motor
