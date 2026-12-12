#pragma once
#include <Arduino.h>

#include "state.h"

/* On-board flight recorder. The robot can only run on the battery, so the
 * CSV goes to internal flash and is dumped over serial (`l`) or HTTP later.
 *
 * The write path runs from loop() on core 1, never from the control task.
 * While ARMED it only formats into a 48 kB RAM ring, because a flash write
 * disables the cache for every core and would starve the IMU task. The ring
 * drops the oldest chunk when full so the recording ends with the fall.
 *
 * Trace line, one per FLIGHTLOG_HZ:
 *   t_ms,pitch,accPitch,rate,sp,out,L,R,yaw,roll,gx,mode
 * `roll` and `gx` exist because pitch control cannot correct a sideways
 * failure, so the pitch columns alone would look fine. A first field of -1
 * marks a boot. */

namespace flightlog {

void begin();

/* Called at FLIGHTLOG_HZ. Cheap: formats into a RAM buffer. */
void record(uint32_t nowMs, const ImuState& imu, const DriveState& drive);

/* Flush the RAM buffer to flash (done periodically and on demand). */
void flush();

/* Bytes currently stored in the active file. */
size_t    size();
const char* path();

/* Write the whole file to `out` (the serial port). Returns false when
 * there is nothing to send. */
bool dump(Print& out);

/* Delete the stored trace. */
void erase();

}  // namespace flightlog
