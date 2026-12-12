#!/usr/bin/env python3
"""Find out which physical axis is which, by watching you tilt the robot.

WHY THIS EXISTS
    The pitch ANGLE and the pitch RATE must come from the same rotation axis,
    with the same sign:

        pitch = atan2f(-ax, az)   -> d/dt = +gy   (consistent)
        rate  = gy

    An earlier build read atan2f(ay, az) (the roll plane, 90 degrees away)
    while integrating gy.  That still "balances" because the complementary
    filter is ~99 % gyro at tau 0.35, so it survives on the rate alone and
    merely loses its gravity reference: it drifts, and gyro bias sets a
    standing lean.  Which physical axis moved, and which way, depends on how
    the IMU board happens to be mounted - something no amount of code reading
    can settle.  This script measures the mounting instead of guessing it.

WHAT IT DOES
    Asks you to hold the robot level, then tilt it forward, then tilt it
    sideways.  For each pose it records all three accelerometer axes and all
    three gyro axes.  The axis that changes when you tilt forward is the
    pitch axis; the axis that rings during that tilt is the pitch RATE axis.

    The robot stays DISARMED the whole time, so the motors never spin.

RUN
    python check_axes.py            # COM15
    python check_axes.py --port COM7
"""

import argparse
import math
import statistics
import sys
import threading
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial missing: ~/.platformio/penv/Scripts/python.exe -m pip install pyserial")

PORT = "COM15"
BAUD = 115200
HOLD_S = 4.0          # recording window per pose
LEVEL_DEG = 30.0      # how far we ask you to tilt


class Reader(threading.Thread):
    """Drain the serial port in the background so input() can block."""

    def __init__(self, ser):
        super().__init__(daemon=True)
        self.ser = ser
        self.samples = []          # (host_time, ax, ay, az, gx, gy, gz)
        self.error = None
        self._stop = threading.Event()

    def run(self):
        try:
            while not self._stop.is_set():
                line = self.ser.readline()
                if not line:
                    continue
                line = line.strip()
                if line.startswith(b"raw:"):
                    try:
                        self._parse(line)
                    except (ValueError, IndexError):
                        pass
        except Exception as e:            # noqa: BLE001 - report, do not vanish
            self.error = e

    def _parse(self, line):
        # raw:0.123,-0.045,0.992,gx:-1.2,gy:0.4,gz:0.1,r:-2.5
        parts = line.decode("ascii", "replace").split(",")
        ax = float(parts[0].split(":")[1])
        ay = float(parts[1])
        az = float(parts[2])
        gx = float(parts[3].split(":")[1])
        gy = float(parts[4].split(":")[1])
        gz = float(parts[5].split(":")[1])
        self.samples.append((time.time(), ax, ay, az, gx, gy, gz))

    def take(self, seconds):
        """Record for `seconds`, return only the samples from that window."""
        start = time.time()
        end = start + seconds
        while time.time() < end:
            time.sleep(0.05)
        return [s for s in self.samples if s[0] >= start]

    def stop(self):
        self._stop.set()


def beep(n=1):
    sys.stdout.write("\a" * n)
    sys.stdout.flush()


def say(msg=""):
    print(msg, flush=True)


def send(ser, text, wait=0.9):
    """Send one command and return everything the board says back."""
    ser.reset_input_buffer()
    ser.write((text + "\n").encode())
    ser.flush()
    t = time.time()
    buf = b""
    while time.time() - t < wait:
        d = ser.read(4096)
        if d:
            buf += d
    return buf.decode("ascii", "replace")


def ensure_stream(ser, cmd, marker, label):
    """Turn a toggling flag ON, verified by the data lines themselves.

    Both 'v' and 'r' are toggles, so a blind send may turn the thing OFF.
    They do answer with their new state, but the ground truth is the data:
    keep toggling until the marker actually shows up in the output.
    """
    for _ in range(4):
        txt = send(ser, cmd)
        if marker in txt:
            return True
    say(f"  ! {label} would not turn on - is the firmware the one we flashed?")
    return False


def summarize(samples):
    if not samples:
        return None
    ax = statistics.fmean(s[1] for s in samples)
    ay = statistics.fmean(s[2] for s in samples)
    az = statistics.fmean(s[3] for s in samples)
    gx = max(abs(s[4]) for s in samples)
    gy = max(abs(s[5]) for s in samples)
    gz = max(abs(s[6]) for s in samples)
    return {"ax": ax, "ay": ay, "az": az, "gx": gx, "gy": gy, "gz": gz,
            "n": len(samples)}


def pose(reader, title, instruction):
    say()
    say("-" * 66)
    say(f"  {title}")
    say(f"  {instruction}")
    say("  Recording for %.0f s starting on the beep." % HOLD_S)
    say("-" * 66)
    for i in (3, 2, 1):
        say(f"    {i}...")
        time.sleep(0.8)
    beep(2)
    say("    >>> GO <<<")
    samples = reader.take(HOLD_S)
    r = summarize(samples)
    if r is None:
        say("    ! no samples - is the port right?")
        return None
    say(f"    got {r['n']} samples   "
        f"accel=({r['ax']:+.2f},{r['ay']:+.2f},{r['az']:+.2f}) g   "
        f"peak gyro=({r['gx']:.0f},{r['gy']:.0f},{r['gz']:.0f}) dps")
    return r


def verdict(level, fwd, side):
    say()
    say("=" * 66)
    say("  RESULT")
    say("=" * 66)

    dax = fwd["ax"] - level["ax"]
    day = fwd["ay"] - level["ay"]
    daz = fwd["az"] - level["az"]
    say(f"  forward tilt changed the accelerometer by "
        f"({dax:+.2f}, {day:+.2f}, {daz:+.2f}) g")

    # The pitch angle is the one that moved most, ignoring Z.
    if abs(dax) >= abs(day):
        pitch_accel, pitch_daccel = "x", abs(dax)
        roll_accel = "y"
    else:
        pitch_accel, pitch_daccel = "y", abs(day)
        roll_accel = "x"

    if pitch_daccel < 0.15:
        say("  ! the accelerometer barely moved - you did not tilt it, or the")
        say("    tilt was sideways.  Re-run and tilt clearly forward.")
        return

    # Which gyro axis rang during the forward tilt?
    g = {"x": fwd["gx"], "y": fwd["gy"], "z": fwd["gz"]}
    pitch_gyro = max(g, key=g.get)
    ranked = sorted(g.items(), key=lambda kv: -kv[1])
    if ranked[1][1] > 0.6 * ranked[0][1]:
        say(f"  ! two gyro axes rang almost equally ({ranked[0][0]}={ranked[0][1]:.0f}, "
            f"{ranked[1][0]}={ranked[1][1]:.0f}) - the tilt was diagonal.")
        say("    Re-run and tilt straight forward, nothing else.")

    say(f"  forward tilt = rotation about the {pitch_accel.upper()} axis "
        f"(accelerometer agrees)")
    say(f"  gyro axis that rang during it: {pitch_gyro.upper()}")

    # Sign note.  The angle and the gyro rate must share ONE sign convention,
    # because the complementary filter integrates the rate and trusts the
    # accelerometer only slowly.  On a right-handed MPU frame:
    #
    #     pitch = atan2(-ax, az)   ->  d/dt = +gy   (consistent)
    #     pitch = atan2(+ax, az)   ->  d/dt = -gy   (needs the rate negated)
    #
    # The roll pair shows the same rule: d/dt atan2(+ay, az) = +gx.  Reading
    # ay for pitch while integrating gy samples the roll plane by mistake: the
    # filter runs on the gyro alone and the angle decays toward roll.  Pairing
    # +ax with +gy is the other failure - the filter settles on -theta while
    # the accelerometer publishes +theta, which inverts the loop.
    #
    # The absolute sign that makes a forward lean "positive" is still a
    # mounting fact.  With pitch = atan2(-ax, az), a forward lean that makes
    # ax positive gives a NEGATIVE raw angle, so IMU_PITCH_SIGN = -1.0f is
    # needed to publish it positive (pid.h expects positive = drive forward).
    if pitch_accel == "x":
        fwd_raw = "NEGATIVE" if dax > 0 else "POSITIVE"   # angle uses -ax
        sign_hint = "-1.0f" if dax > 0 else "+1.0f"
    else:
        fwd_raw = "POSITIVE" if day > 0 else "NEGATIVE"
        sign_hint = "+1.0f" if day > 0 else "-1.0f"
    say(f"  raw atan2() angle for a forward lean: {fwd_raw}  ({dax:+.2f} g on "
        f"{pitch_accel})")
    say("  the published pitch must come out POSITIVE for a forward lean,")
    say("  AND the gyro axis must ring with the same sign as that angle.")
    say(f"  -> consistent pair on this frame needs IMU_PITCH_SIGN = "
        f"{sign_hint}. Check config.h.")
    say("  A wrong sign does NOT look like bad gains: the wheels drive away")
    say("  from the fall, duty pins at 100 %, and it falls within seconds.")
    say()
    say(f"  so the true pairing is:  angle from {pitch_accel.upper()},  "
        f"rate from {pitch_gyro.upper()}")

    # What the firmware currently assumes.
    say()
    say("  firmware currently assumes (IMU_BALANCE_AXIS_Y = 1):")
    say("      angle from X,  rate from Y")
    say()

    if pitch_accel == "x" and pitch_gyro == "y":
        say("  ==> MATCHES. The axis choice is correct.")
        return

    say("  ==> MISMATCH - the firmware is reading the wrong plane.")
    if pitch_gyro == "y" and pitch_accel != "x":
        say("      The RATE axis (Y) is right and the ANGLE axis is wrong.")
        say("      The filter integrates the true pitch rate but pulls it toward")
        say("      the sideways tilt angle.  With no real gravity reference, gyro")
        say("      bias sets the standing lean - the 'standing lean = bias x tau'")
        say("      behaviour, which is why IMU_LPF_TAU_S was so touchy.")
        say(f"      Fix: accPitch from the X-Z plane (atan2(-ax, az)), "
            f"paired with +gy.")
    elif pitch_accel == "x" and pitch_gyro != "y":
        say("      The ANGLE axis (X) is right and the RATE axis is wrong.")
        say("      The D term is damping the wrong axis, so the loop has no usable")
        say("      damping on pitch - which is why it needed a large Kp, and why a")
        say("      large Kp limit-cycles against the motor kick.")
        say(f"      Fix: rate from {pitch_gyro.upper()}.")
    else:
        say("      BOTH are wrong - the module is rotated 90 degrees from what")
        say(f"      the firmware assumes.  Fix: angle from {pitch_accel.upper()}, "
            f"rate from {pitch_gyro.upper()}.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=PORT)
    args = ap.parse_args()

    say("=" * 66)
    say("  IMU AXIS CHECK")
    say("=" * 66)
    say("  The robot stays DISARMED - the motors will not spin.")
    say("  Put it on a table where it can lean ~30 degrees without falling off.")
    say()

    try:
        ser = serial.Serial(args.port, BAUD, timeout=0.05)
    except Exception as e:
        sys.exit(f"cannot open {args.port}: {e}")
    time.sleep(0.3)
    ser.setDTR(False)
    ser.setRTS(True)
    time.sleep(0.15)
    ser.setRTS(False)          # hard reset for a clean baseline
    time.sleep(3.5)

    reader = Reader(ser)
    send(ser, "d")             # make sure it is disarmed
    ok_v = ensure_stream(ser, "v", "pitch:", "the plot stream")
    ok_r = ensure_stream(ser, "r", "raw:", "the raw dump")
    if not (ok_v and ok_r):
        ser.close()
        sys.exit("  aborting: no raw data to measure")
    reader.start()
    time.sleep(0.5)
    if len(reader.samples) < 5:
        ser.close()
        sys.exit("  aborting: raw lines are printed but not parseable")
    say(f"  live: {len(reader.samples)} samples buffered")

    say("  Ready. Follow the prompts; do not move it until it says GO.")
    level = pose(reader, "POSE 1 / 3 - LEVEL",
                 "Hold it upright at the balance point, exactly as it stands.")
    fwd = pose(reader, "POSE 2 / 3 - TILT FORWARD",
               f"Tilt it FORWARD about {LEVEL_DEG:.0f} deg (top toward the front, "
               "the way it drives), then hold still.")
    side = pose(reader, "POSE 3 / 3 - TILT SIDEWAYS",
                f"Tilt it SIDEWAYS about {LEVEL_DEG:.0f} deg (top toward one wheel), "
                "then hold still.")

    ser.write(b"v\n")          # stream back off
    ser.flush()
    reader.stop()
    if reader.error:
        say(f"  ! reader stopped: {reader.error}")
    ser.close()

    if level and fwd and side:
        verdict(level, fwd, side)
    say()


if __name__ == "__main__":
    main()
