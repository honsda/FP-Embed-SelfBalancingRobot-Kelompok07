#pragma once

/* Persistence for trim, PID gains, motor kick/slew and filter tau. Without
 * it every power cycle reset the setpoint, so a robot whose balance point
 * is +1.6 deg held that error as a permanent forward push.
 *
 * Storage is one versioned NVS blob via `Preferences`, so a layout change is
 * detected and the stored values are ignored rather than misread.
 *
 * Deliberately not stored: gyro bias (re-measured every boot, it drifts with
 * temperature), the flight log (LittleFS), and the joystick lean (it would
 * drive the robot on boot). */

namespace persist {

/* Load the stored values and apply them to control/motor/imu.
 * Safe to call once, after all three have been begun. Returns false when
 * nothing was stored (first boot, or a layout-version mismatch), in which
 * case the compile-time defaults in config.h stay in force. */
bool begin();

/* Snapshot the live values and commit them. Cheap enough to call from a
 * command handler; returns false if NVS refused the write. */
bool save();

/* Ask for a save a moment from now. Needed because `z` only *requests* a
 * zero: the control task owns s_trim and latches it on its next tick, so a
 * save issued from the HTTP handler would commit the pre-zero value. The
 * delay is consumed by service(). */
void requestSave();

/* Call regularly from the loop task (telemetry::poll does). Performs any
 * save that has come due. Never called from the control task: a flash
 * write disables the cache for both cores. */
void service();

/* Erase the stored blob so the next boot uses config.h defaults. */
void clear();

/* True when a blob from this firmware version is present. */
bool present();

}  // namespace persist
