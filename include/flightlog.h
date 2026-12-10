#pragma once
#include <Arduino.h>

#include "state.h"

/* =====================================================================
 *  On-board flight recorder.
 *
 *  Why this exists: the robot may only run on the battery (docs/WIRING.md
 *  forbids Buck A and USB at the same time), so a laptop cannot be
 *  attached while the motors are live. Instead the controller writes a
 *  compact CSV to the internal flash while it runs; when the robot is
 *  powered down and USB is reconnected, `l` dumps the file over serial.
 *
 *  The write path runs from loop() on core 1, never from the 250 Hz
 *  control task on core 0, and while the robot is ARMED it only formats
 *  into a 48 kB RAM buffer - a flash write disables the cache for every
 *  core, so committing it mid-balance would starve the IMU task. That
 *  buffer is a ring: if it fills, the oldest 4 kB is dropped so the
 *  recording always ends with the fall. It is drained in 8 kB chunks
 *  (one per loop pass, at most every 100 ms) whenever the robot is
 *  DISARMED.
 *
 *  Trace line (10 columns, one per FLIGHTLOG_HZ):
 *      t_ms,pitch,accPitch,rate,sp,out,L,R,yaw,mode
 *  A first field of -1 marks a boot. Simulator analysis scripts live in
 *  sim/, dump helpers in docs/README.
 * ===================================================================== */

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
