#pragma once
#include <Arduino.h>

/* =====================================================================
 *  Serial console + telemetry. Runs from loop() on core 1 (low priority,
 *  so it never delays the IMU task).
 *
 *  Output is Arduino-Serial-Plotter friendly:  pitch:1.2,rate:-3.4,...
 * ===================================================================== */

namespace telemetry {

void begin();
void poll();

/* Extra `raw:` line next to the plot line: accelerometer in g and the
 * bias-corrected gyro in dps, so the physical mounting can be checked
 * without guessing from the filtered pitch alone. */
void setRaw(bool on);
bool rawOn();

}  // namespace telemetry
