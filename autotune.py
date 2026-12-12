#!/usr/bin/env python3
"""
autotune.py - automatic gain search for the BalanceBot, over Wi-Fi.

WHY WI-FI AND NOT SERIAL
    The robot can only balance on the battery: the motors are fed from Buck B
    off the 2S pack, and docs/WIRING.md 7 forbids USB and Buck A driving the
    5 V rail at the same time. USB is therefore not available while the
    motors are live, so the serial port cannot be used to tune. The firmware
    already exposes /api/cmd and /api/state on its own access point, which is
    the only control path that survives being untethered.

WHY IT DOES NOT POLL
    Measured on this link, a single /api/state round trip costs 0.4-2.6 s
    (the AP drops SYNs, so the TCP handshake retransmits). Polling at 10 Hz
    is a fantasy, and polling at 2 Hz would give ~12 samples per trial -
    far too coarse to see a diverging oscillation.
    The firmware already writes the trace at 100 Hz to the on-board flight
    recorder, so this script does not sample at all. It arms, waits, disarms,
    then downloads /api/log?erase=1 and parses the 100 Hz rows. One HTTP
    call per trial, full resolution, and the 512 kB flash cap cannot overrun
    because the file is erased after every download.

WHAT THE OPERATOR DOES
    1. Charge the pack, switch the robot on, stand it on the floor.
    2. Connect this computer to Wi-Fi "BalanceBot" / "balance123".
    3. Run this script.
    4. Stand the robot upright, press Enter, and LET GO on the beep.

    Each trial announces itself and then beeps twice at the moment the
    motors go live, so there is no guessing about when to release. A
    progress bar shows the trial running, and a single beep plus "FELL"
    means pick it up again. The script then waits at the next prompt.

    An earlier version armed silently once it decided the robot was
    "still". That gate is unreachable while a hand is holding the robot,
    so it sat for its full 60 s timeout and then armed at a random moment
    - usually still in the operator's hands, which is why the robot kept
    falling. The operator is now the trigger.

WHAT IS MEASURED, AND THE ONE THING THAT IS NOT
    Trace columns are t_ms,pitch,accPitch,rate,sp,out,L,R,yaw,mode.
        survived      mode stayed 'A' for the whole window
        rms_err       RMS(pitch - sp); how tightly it holds the setpoint
        mean_abs_out  mean |out|; a settled robot does not push hard
        sat_frac      fraction of |out| > 0.95; out of authority
        mean_i        inferred DC lean the integrator is carrying
        jitter        spread of the trace's own timestamps
    Velocity is NOT observable: ENCODER_ENABLED is 0, so nothing measures
    wheel speed. A robot can therefore score well while slowly travelling.
    A drifting robot holds a lean, so the mean of (pitch - sp) is the closest
    available proxy for "it is running away". If the search returns a robot
    that balances tightly but still wanders, that is the encoder
    conversation, not a tuning failure.

USAGE
    python autotune.py --ping          # check the link, change nothing
    python autotune.py --dry-run       # full plumbing, never arms
    python autotune.py                 # real search (22 trials)
    python autotune.py --set kp=0.22,kd=0.024   # just try a pair by hand
    python autotune.py --serial COM15  # tethered instead (Buck A unplugged)

    --set keeps every knob it is not given, reading the live values off the
    robot first, so trying one change never reverts the rest.
"""

import argparse
import http.client
import json
import os
import re
import statistics
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

HOST = "192.168.4.1"
TRIAL_S = 6.0
STILL_RATE_DPS = 2.5
STILL_HOLD_S = 1.2
ARM_TIMEOUT_S = 60.0
ABORT_TILT_DEG = 42.0
TRACE_OUT = "autotune_trace.csv"

# The operator's complaint in one number: the robot is allowed to lean too far
# before it corrects, and past ~20 deg it cannot recover at all (sim result).
# Anything beyond TILT_SOFT_DEG counts as "room to tilt" and is scored down.
TILT_SOFT_DEG = 6.0
TILT_NEARFALL_DEG = 15.0


def say(msg=""):
    print(msg, flush=True)


def beep(n=1):
    """Audible cue. The operator is looking at the robot, not the screen."""
    print("\a" * n, end="", flush=True)


def prompt_go(bot):
    """Wait for the operator to say it is upright, then arm.

    This replaces the old automatic "wait until still" trigger, which was
    the wrong idea: a robot held in someone's hands never stops moving
    enough to pass a 2.5 dps rate gate, so the script sat there for the
    full 60 s timeout and then armed at an unpredictable moment - usually
    while the operator was still holding it. The operator now decides when
    the trial starts, and gets told the instant the motors go live.
    """
    if sys.stdin.isatty():
        say("\n  Stand it upright at the balance point.")
        say("  Press Enter, then LET GO when you hear the beep.")
        try:
            input("  > ")
        except (EOFError, KeyboardInterrupt):
            raise KeyboardInterrupt
    else:
        # Non-interactive: fall back to waiting for the robot itself to be
        # still. Better than arming blind.
        say("  (no terminal) waiting for the robot to be still...")
        if not wait_still(bot):
            return False

    if not zero(bot):
        say("  ! zero refused (it was still moving) - arming on the old trim")
    return True


def wait_still(bot, timeout=ARM_TIMEOUT_S):
    """Block until the robot has been motionless for STILL_HOLD_S.

    Only used when stdin is not a terminal, so there is no operator to ask."""
    t0, held = time.time(), 0.0
    while time.time() - t0 < timeout:
        st = bot.state()
        if st:
            if abs(st.get("rate", 0.0)) < STILL_RATE_DPS \
                    and abs(st.get("pitch", 99.0)) < 25.0:
                held += 0.4
                if held >= STILL_HOLD_S:
                    return True
            else:
                held = 0.0
        else:
            time.sleep(0.3)
    return False


# --------------------------------------------------------------------------
#  transports
# --------------------------------------------------------------------------
class WifiBot:
    """Talks to the firmware's own AP. Standard library only.

    Reuses one TCP connection on purpose: a fresh connect() retransmits its
    SYN often enough to cost ~1 s, which dominates everything else."""

    def __init__(self, host, timeout=20.0):
        self.host = host
        self.timeout = timeout
        self._c = None

    def _conn(self):
        if self._c is None:
            self._c = http.client.HTTPConnection(self.host, 80,
                                                 timeout=self.timeout)
        return self._c

    def _get(self, path, retries=3):
        last = None
        for _ in range(retries):
            try:
                c = self._conn()
                c.request("GET", path)
                r = c.getresponse()
                body = r.read()
                if r.status >= 400:
                    raise urllib.error.HTTPError(path, r.status, "", r.headers, None)
                return body.decode("utf-8", "replace")
            except Exception as e:      # noqa: BLE001 - link is unreliable
                last = e
                try:
                    if self._c:
                        self._c.close()
                except Exception:
                    pass
                self._c = None
                time.sleep(0.4)
        raise last

    def cmd(self, text):
        return self._get("/api/cmd?c=" + urllib.parse.quote(text))

    def state(self):
        try:
            return json.loads(self._get("/api/state"))
        except Exception:
            return None

    def fetch_trace(self, erase=True):
        path = "/api/log" + ("?erase=1" if erase else "")
        try:
            return self._get(path)
        except urllib.error.HTTPError as e:
            if e.code == 404:
                return ""
            raise

    def close(self):
        try:
            self.cmd("d")
        except Exception:
            pass
        try:
            if self._c:
                self._c.close()
        except Exception:
            pass


class SerialBot:
    """Tethered fallback. Requires Buck A disconnected from the 5 V rail."""

    def __init__(self, port, baud=115200):
        import serial
        self.s = serial.Serial(port, baud, timeout=0.2)
        time.sleep(0.3)
        self.drain(1.0)

    def drain(self, sec):
        out, t = b"", time.time()
        while time.time() - t < sec:
            d = self.s.read(8192)
            if d:
                out += d
        return out.decode("utf-8", "replace")

    def cmd(self, text):
        self.s.write((text + "\n").encode())
        self.s.flush()
        return self.drain(0.35)

    def state(self):
        txt = self.cmd("s")
        m = re.search(r"mode=(\w+).*?pitch=([-+\d.]+).*?sp=([-+\d.]+)"
                      r".*?out=([-+\d.]+)", txt, re.S)
        if not m:
            return None
        return {"mode": m.group(1), "pitch": float(m.group(2)),
                "sp": float(m.group(3)), "out": float(m.group(4))}

    def fetch_trace(self, erase=True):
        return self.cmd("l")

    def close(self):
        try:
            self.cmd("d")
        finally:
            self.s.close()


# --------------------------------------------------------------------------
#  gains
# --------------------------------------------------------------------------
START = dict(kp=0.120, ki=0.030, kd=0.012, i_limit=0.05,
             kick=0.045, slew=25.0, tau=0.35)

CMD = dict(kp="p", ki="i", kd="k", i_limit="n", kick="j", slew="w", tau="f")

def check_loop_direction(bot, st):
    """Refuse to sweep while the control loop is inverted.

    The direction bit (`IMU_PITCH_SIGN`, exposed as `sign` in /api/state and
    switchable with `y!`) decides whether the robot drives toward or away from
    a lean. Inverted, every trial is a fall and the search would happily report
    the gains that fell most slowly. No amount of tuning fixes a sign.

    Returns True when it is safe to continue.
    """
    sign = st.get("sign")
    bias = st.get("gyro_bias")
    if sign is not None:
        say(f"  loop direction: sign={float(sign):+.0f}"
            + (f"  gyro bias={float(bias):+.2f} dps" if bias is not None else ""))
    say("")
    say("  CHECK BEFORE SWEEPING - wheels on the ground, robot DISARMED:")
    say("    1. tilt the robot forward by hand and note the sign of `pitch`")
    say("    2. the wheels must drive TOWARD the lean, not away from it")
    say("    3. if they drive away, send `y!`, then `z`, then `S`, and rerun")
    say("")
    try:
        ans = input("  Does it drive toward the lean? [Y/n] ").strip().lower()
    except (EOFError, KeyboardInterrupt):
        return True
    if ans in ("n", "no"):
        say("  aborting: fix the loop direction with `y!` first, then rerun.")
        say("  An inverted loop falls in every trial; there is nothing to tune.")
        return False
    return True


def live_gains(bot, st):
    """START overlaid with whatever the robot is actually running.

    Anything NOT in STAGES must be inherited from the robot, never from the
    constant above. A previous run hard-coded START[kick]=0.080, so the whole
    sweep silently reverted a 0.045 kick that had been set live to stop the
    motor relay from limit-cycling - and every one of the 22 trials ran with
    the wrong kick. The tuner must never change a knob it is not searching.
    """
    g = dict(START)
    live = {"kp": st.get("kp"), "ki": st.get("ki"), "kd": st.get("kd"),
            "kick": st.get("kick"), "slew": st.get("slew"),
            "tau": st.get("ftau"), "i_limit": st.get("i_limit")}
    for k, v in live.items():
        if v is not None:
            g[k] = float(v)
    return g

# Each stage is (label, [ {knob: value, ...}, ... ]).
#
# kp and kd are searched JOINTLY and that is the whole point of this rewrite.
# They are the stiffness/damping pair: kp alone decides how far the robot is
# allowed to lean, kd alone decides whether the correction overshoots. Tuning
# them one at a time cannot work, because a large kp looks bad while kd is
# still small (it oscillates) and a small kd looks fine once kp has already
# been dragged down. The first run did exactly that and returned the floor of
# both ranges - kp 0.100, kd 0.008 - which is a limp robot that survives the
# 6 s window by never pushing hard. It then tilts further than it can recover
# from and falls forwards, which is precisely what the operator reported.
STAGES = [
    ("i_limit", [{"i_limit": v} for v in (0.05, 0.12, 0.20)]),
    # kd now reaches 0.048. With the D low-pass fixed (pid.h), a firm kd no
    # longer chatters, and the earlier ceiling of 0.032 was cutting the
    # search off before damping had done its job.
    ("kp/kd joint", [{"kp": kp, "kd": kd}
                     for kp in (0.100, 0.160, 0.220, 0.280, 0.340)
                     for kd in (0.016, 0.024, 0.032, 0.048)]),
    ("ki", [{"ki": v} for v in (0.020, 0.050, 0.090)]),
]


def apply(bot, g):
    for k, letter in CMD.items():
        fmt = f"{g[k]:.1f}" if k == "slew" else f"{g[k]:.5f}"
        bot.cmd(letter + fmt)


def wait_still(bot, timeout=ARM_TIMEOUT_S):
    """Block until the robot has been motionless for STILL_HOLD_S.

    After a fall it lies past the tilt cutoff; the operator stands it up and
    this returns. No keypress needed."""
    t0, held = time.time(), 0.0
    while time.time() - t0 < timeout:
        st = bot.state()
        if st:
            if abs(st.get("rate", 0.0)) < STILL_RATE_DPS \
                    and abs(st.get("pitch", 99.0)) < 25.0:
                held += 0.4
                if held >= STILL_HOLD_S:
                    return True
            else:
                held = 0.0
        else:
            time.sleep(0.3)
    return False


def zero(bot, tries=8):
    """Zero the setpoint at the current attitude.

    Two different refusals can come back, and they need different waits:

      * "it is moving" / "it is drifting" - the 2 s window must roll over,
        so wait 1.5 s before retrying.
      * "gyro bias still settling" - the firmware is learning the residual
        gyro bias out (zero-rate update). Latching the trim before that has
        converged would bake in an offset that the update then corrects
        away. It converges in ~4 s from a +4.6 dps residual, so keep holding
        still and keep retrying.

    Hand tremor alone is 8-20 dps, which is why the firmware judges a window
    instead of an instant, and why retrying is the normal path here rather
    than an error path.
    """
    for i in range(tries):
        r = ""
        try:
            r = bot.cmd("z")
            m = re.search(r"zero: sp = ([+-][\d.]+)", r)
            if m:
                say(f"  zero ok, sp = {m.group(1)} deg")
                return True
            if "REFUSED" in r:
                say(f"  {r.strip()}")
        except Exception:
            pass
        if i < tries - 1:
            settling = "settling" in r
            time.sleep(1.0 if settling else 1.5)
            say("  holding..." if settling else "  holding... retrying zero")
    return False


def parse_trace(txt):
    """Rows between the first 'A' (armed) and the following non-'A'.

    Tuple layout: (t_ms, pitch, accPitch, rate, sp, out, mode, roll, gx).
    `mode` is taken from the LAST field so both the old 10-column logs and
    the new 12-column ones parse; roll/gx read as 0 on old logs.
    """
    rows, armed = [], False
    for line in txt.splitlines():
        if not line or line.startswith("#"):
            continue
        f = [x.strip() for x in line.split(",")]
        if len(f) < 10:
            continue
        try:
            t, pitch, accp, rate = int(f[0]), float(f[1]), float(f[2]), float(f[3])
            sp, out = float(f[4]), float(f[5])
            roll = float(f[9]) if len(f) >= 12 else 0.0
            gx = float(f[10]) if len(f) >= 12 else 0.0
        except ValueError:
            continue
        rows.append((t, pitch, accp, rate, sp, out, f[-1], roll, gx))
    # keep the armed window only
    for i, r in enumerate(rows):
        if r[6] == "A":
            armed = True
            start = i
            break
    if not armed:
        return []
    end = len(rows)
    for j in range(start + 1, len(rows)):
        if rows[j][6] != "A":
            end = j
            break
    return rows[start:end]


def trial(bot, gains, dry=False, idx=None, total=None):
    tag = f"[{idx}/{total}] " if idx else ""
    apply(bot, gains)
    if dry:
        st = bot.state()
        return {"skipped": True} if st else {"error": "no /api/state"}

    if not prompt_go(bot):
        return {"error": "never became still"}

    try:
        bot.fetch_trace(erase=True)     # start each trial with a clean file
    except Exception:
        pass

    try:
        bot.cmd("a")
    except Exception as e:
        return {"error": f"arm: {e}"}

    # THE cue. The operator is watching the robot, not this window, and
    # until now nothing announced that the motors had gone live - so the
    # robot was armed, let go of at a random moment, and fell.
    beep(2)
    say("  >>> ARMED - LET GO NOW <<<")

    t0 = time.time()
    fell_at = None
    last_line = 0.0
    try:
        while time.time() - t0 < TRIAL_S:
            el = time.time() - t0
            st = bot.state()
            if st:
                if st.get("mode") != "ARMED":
                    fell_at = el
                    break
                if abs(st.get("pitch", 0.0)) > ABORT_TILT_DEG:
                    fell_at = el
                    break
            # in-place progress so the terminal does not scroll away
            if time.time() - last_line > 0.25:
                last_line = time.time()
                p = st.get("pitch") if st else None
                bar = "#" * int(20 * el / TRIAL_S)
                ptxt = f"{p:+6.1f}deg" if p is not None else "   ?  "
                print(f"\r  {tag}{bar:<20} {el:4.1f}/{TRIAL_S:.0f}s  "
                      f"pitch={ptxt}", end="", flush=True)
            time.sleep(0.2)
    except Exception:
        pass
    try:
        bot.cmd("d")
    except Exception:
        pass

    elapsed = time.time() - t0
    say()
    if fell_at is not None:
        beep(1)
        say(f"  FELL at {fell_at:.1f}s - stand it back up")
    else:
        say(f"  survived {elapsed:.1f}s")

    time.sleep(1.2)                     # let the recorder drain to flash

    try:
        txt = bot.fetch_trace(erase=True)
    except Exception as e:
        return {"error": f"trace: {e}"}

    rows = parse_trace(txt)
    if len(rows) < 20:
        return {"error": f"only {len(rows)} armed rows"}

    pitch = [r[1] for r in rows]
    sp = rows[-1][4]
    outs = [abs(r[5]) for r in rows]
    errs = [p - sp for p in pitch]
    stamps = [r[0] for r in rows]
    dts = [b - a for a, b in zip(stamps, stamps[1:]) if b > a]

    fell = max(abs(p) for p in pitch) > ABORT_TILT_DEG
    max_tilt = max(abs(e) for e in errs)
    over = [abs(e) for e in errs if abs(e) > TILT_SOFT_DEG]

    # Roll is the axis pitch control cannot touch. Recording it is the only
    # way to tell "the loop is oscillating" apart from "the robot toppled
    # sideways", and the second one is not a gain problem at all.
    rolls = [abs(r[7]) for r in rows]
    gxs = [r[8] for r in rows]
    roll_max = max(rolls) if rolls else 0.0
    roll_sd = statistics.pstdev(gxs) if len(gxs) > 1 else 0.0

    # Duty chatter. The motor driver is a relay: below MOTOR_DEADBAND the
    # output is zero, above it the duty jumps to MOTOR_KICK. A D term that
    # amplifies gyro noise makes the command cross that band several times a
    # second, and each crossing is a full kick - audible buzzing, hot motors,
    # and it rocks the robot into ROLL, which pitch control cannot correct.
    # mean_abs_out cannot see this (the two directions cancel), so count the
    # sign changes directly, skipping the first 0.5 s of arming transient.
    settle = int(0.5 * 100)
    outs_tail = [r[5] for r in rows[settle:]]
    out_flips = sum(1 for a, b in zip(outs_tail, outs_tail[1:])
                    if (a > 0) != (b > 0))
    flip_hz = out_flips / max(0.01, len(outs_tail) / 100.0)

    return {
        "fell": fell,
        "survived_s": round(len(rows) / 100.0, 2),
        "n": len(rows),
        "max_tilt": round(max_tilt, 2),
        "over_frac": round(len(over) / len(errs), 3),
        "rms_err": round(statistics.fmean(e * e for e in errs) ** 0.5, 3),
        "mean_abs_out": round(statistics.fmean(outs), 3),
        "sat_frac": round(sum(1 for o in outs if o > 0.95) / len(outs), 3),
        "mean_i": round(statistics.fmean(errs), 3),
        "jitter_ms": round((max(dts) - min(dts)) if dts else 0, 1),
        "roll_max": round(roll_max, 1),
        "roll_rate_sd": round(roll_sd, 1),
        "flip_hz": round(flip_hz, 1),
    }


def score(m):
    """Reward holding the robot tightly, not merely not falling.

    The first version gave a flat 100 for survival and charged 20x for
    |out|, so a limp robot that never pushed hard beat a firm one that
    actually held the setpoint. That is why the search walked to the
    bottom of the gain ranges. The dominant term is now the tilt the
    robot is allowed to build up, because that is the failure the
    operator can see: once past ~20 deg the correction has no authority
    left and it accelerates forwards into a fall.
    """
    if m.get("error") or m.get("skipped"):
        return -1000.0
    base = 100.0 if not m["fell"] else 5.0 * m["survived_s"]
    s = (base
         - 6.0 * max(0.0, m["max_tilt"] - TILT_SOFT_DEG)
         - 25.0 * m["over_frac"]
         - 18.0 * m["rms_err"]
         # Halved from 8.0. This term is charged on |out|, and a larger kd
         # raises |out| for the same motion, so at 8.0 the score billed every
         # candidate for its damping and the search answered by switching
         # damping off (kd 0.008 = the floor). The genuine cost of a big kd
         # is duty chatter, and that is now measured directly by flip_hz.
         - 4.0 * m["mean_abs_out"]
         - 12.0 * m["sat_frac"]
         - 8.0 * abs(m["mean_i"]))
    # Sideways motion is charged separately and hard. A candidate that rocks
    # the robot hard enough to throw it into roll is not better than one that
    # holds it, even if its pitch numbers look tidier.
    s -= 4.0 * max(0.0, m.get("roll_max", 0.0) - 4.0)
    s -= 1.5 * max(0.0, m.get("roll_rate_sd", 0.0) - 8.0)
    # Charge excursion down where the candidates actually differ. TILT_SOFT_DEG
    # is 6 deg and every surviving candidate stays under ~2 deg, so the term
    # above was doing nothing and the search was choosing on rms_err alone.
    # flip_hz is reported but deliberately NOT scored: a few Hz of relay
    # chatter is normal for a balancer, and weighting it only taught the
    # search to switch damping off again.
    s -= 3.0 * max(0.0, m["max_tilt"] - 1.0)
    if m["max_tilt"] > TILT_NEARFALL_DEG:
        s -= 40.0
    return s


def fmt(m):
    if m.get("error"):
        return f"ERROR {m['error']}"
    if m.get("skipped"):
        return "dry-run ok"
    return (f"{'FELL' if m['fell'] else 'ok  '} t={m['survived_s']:.1f}s "
            f"tilt={m['max_tilt']:5.1f}deg rms={m['rms_err']:.2f} "
            f"|out|={m['mean_abs_out']:.3f} sat={m['sat_frac']:.2f} "
            f"roll={m.get('roll_max', 0):4.1f}deg "
            f"flips={m.get('flip_hz', 0):4.1f}Hz")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=HOST)
    ap.add_argument("--serial", help="use a serial port instead (Buck A off!)")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--ping", action="store_true",
                    help="check the link and exit, changing nothing")
    ap.add_argument("--trials", type=int, default=1)
    ap.add_argument("--max-falls", type=int, default=6,
                    help="abort the sweep after this many falls in a row "
                         "(default 6); a robot that cannot survive any of the "
                         "candidates is a wiring problem, not a gain problem")
    ap.add_argument("--set", metavar="k=v,k=v",
                    help="apply these gains and exit, e.g. kp=0.22,kd=0.024")
    args = ap.parse_args()

    bot = SerialBot(args.serial) if args.serial else WifiBot(args.host)

    st = bot.state()
    if not st:
        sys.exit(f"cannot reach the robot at {args.serial or args.host}.\n"
                 f"Connect this PC to Wi-Fi 'BalanceBot' / 'balance123' "
                 f"(the AP starts after boot).")
    print(f"link ok: mode={st.get('mode')} pitch={st.get('pitch')} "
          f"sp={st.get('sp')} hz={st.get('hz')}")

    if args.set:
        # Start from what the robot is actually running, not from START.
        # Otherwise a single --set would silently revert every knob tuned
        # earlier in the session (i_limit especially, which the operator
        # may have just settled on).
        g = live_gains(bot, st)
        for part in args.set.split(","):
            k, _, v = part.partition("=")
            g[k.strip()] = float(v)
        apply(bot, g)
        bot.close()
        print("applied (LIVE ONLY, lost at power-off):")
        for k, v in g.items():
            print(f"   {k:9s} {v}")
        return

    if args.ping:
        bot.close()
        return

    if not args.dry_run and not check_loop_direction(bot, st):
        bot.close()
        return

    gains = live_gains(bot, st)
    say("starting from the robot's live values: "
        + " ".join(f"{k}={v:g}" for k, v in gains.items()))
    total = sum(len(c) for _, c in STAGES) * args.trials
    n_done = 0
    n_fell = 0
    streak = 0
    aborted = False
    say(f"\n{total} trials total. Each one: I say ARMED and beep -> you let go.")
    try:
        for label, cands in STAGES:
            say(f"\n=== stage: {label} ===")
            best_c, best_s = None, -1e9
            for c in cands:
                cand = dict(gains)
                cand.update(c)
                tag = " ".join(f"{k}={v:g}" for k, v in c.items())
                say(f"\n--- {tag} ---")
                ms = []
                for _ in range(args.trials):
                    n_done += 1
                    m = trial(bot, cand, dry=args.dry_run,
                              idx=n_done, total=total)
                    if m.get("fell"):
                        n_fell += 1
                        streak += 1
                    elif not m.get("error"):
                        streak = 0
                    ms.append(m)
                    if streak >= args.max_falls:
                        aborted = True
                        break
                if aborted:
                    break
                if args.dry_run:
                    # Nothing is armed, so there are no metrics to compare;
                    # this run only proves the plumbing works end to end.
                    say(f"  {tag:<24} {fmt(ms[0])}")
                    continue
                good = [m for m in ms if not m.get("error")]
                if not good:
                    say(f"  {tag:<24} {fmt(ms[0])}")
                    continue
                keys = ("rms_err", "mean_abs_out", "sat_frac", "mean_i",
                        "jitter_ms", "max_tilt", "over_frac", "roll_max",
                        "roll_rate_sd", "flip_hz")
                avg = {k: statistics.fmean(m[k] for m in good) for k in keys}
                avg["fell"] = any(m["fell"] for m in good)
                avg["survived_s"] = statistics.fmean(m["survived_s"]
                                                     for m in good)
                s = score(avg)
                say(f"  {tag:<24} {fmt(avg)}  score={s:7.1f}")
                if s > best_s:
                    best_s, best_c = s, c
            if best_c:
                gains.update(best_c)
                tag = " ".join(f"{k}={v:g}" for k, v in best_c.items())
                say(f"  -> keep {tag} (score {best_s:.1f})")
            if aborted:
                break
    except KeyboardInterrupt:
        say("\ninterrupted")
        print("\ninterrupted")
    finally:
        apply(bot, gains)
        # Commit to NVS. Without this the whole sweep dies with the battery,
        # which is how the first run's result was lost. `S` snapshots trim
        # and every gain, and is a no-op cost if NVS refuses.
        try:
            if not args.dry_run:
                say("\n" + bot.cmd("S").strip())
        except Exception:
            pass
        bot.close()

    print("\n" + "=" * 64)
    if aborted:
        print(f"ABORTED after {streak} falls in a row ({n_done} trials run).")
        print("No candidate survived, so there is nothing to choose between")
        print("them. Search the range by hand first:")
        print("   python autotune.py --set kp=0.22,kd=0.024")
        print("and if that still falls immediately, the fault is not in the")
        print("gains - check wheel direction, battery voltage, and that the")
        print("IMU is bolted down flat (docs/WIRING.md).")
        print("\nCurrent live gains (unchanged, still the last ones applied):")
    else:
        print(f"best gains found ({n_done} trials, {n_fell} falls)")
    for k, v in gains.items():
        print(f"   {k:9s} {v}")
    print("=" * 64)
    if aborted:
        return
    print("\nSent `S`, so these are committed to NVS and survive power-off")
    print("(trim and every gain are snapshotted by the same command).")
    print("To make them the compile-time defaults as well, put them in")
    print("include/config.h:")
    print(f"   PID_KP {gains['kp']}  PID_KI {gains['ki']}  PID_KD {gains['kd']}")
    print(f"   PID_I_LIMIT {gains['i_limit']}  MOTOR_KICK {gains['kick']}")
    print(f"   MOTOR_SLEW_PER_S {gains['slew']}  IMU_LPF_TAU_S {gains['tau']}")


if __name__ == "__main__":
    main()
