#!/usr/bin/env python3
"""Live yaw / steering monitor for BalanceBot over its own Wi-Fi AP.

WHY
    "It balances but keeps rotating" is a steering-loop symptom, not a tilt
    symptom: the pitch term is common to both wheels, so only the yaw
    differential can stop one wheel and pivot the robot. This script shows
    that differential and the measured yaw rate together, in real time.

    It does not decide whether the gyro sign / L-R wiring is right - only a
    hand-twist test can (see docs/WIRING.md). What it does show is whether the
    robot is spinning, how hard the controller is fighting it, and whether a
    wheel is being zeroed by the mixer.

USAGE
    Connect the PC to the robot's AP:
        SSID BalanceBot   password balance123

    Then:
        python observe_yaw.py
        python observe_yaw.py --plot
        python observe_yaw.py --csv yaw_run.csv
        python observe_yaw.py --duration 30 --plot --csv yaw_run.csv
        python observe_yaw.py --duration 20 --csv yaw.csv --flightlog trace.csv \\
                               --clear-log --hz 10
        python observe_yaw.py --host balancebot.local
        python observe_yaw.py --cmd "g0.0012" --arm

    The AP drops requests while the motors are loaded, so a live capture can
    miss whole seconds. --clear-log + --flightlog gives one clean 100 Hz run
    that does not depend on the link.

    Ctrl-C stops. Unless --no-disarm is given, the script sends `d` on exit so
    it does not leave the motors armed.

READING THE TABLE
    gz      raw gyro Z, deg/s (what the chip reports)
    turn    differential actually applied: L = out - turn, R = out + turn
    diff    R - L, should be 2*turn (clamped at the mixer)
    head    heading integrated from the controller's signed yaw rate
    flags   SPIN / YAWD / ONE / SAT / CLAMP / ROLL / TILT / I-SAT / RAIL / LAG

    A SPIN flag with turn near +clamp or -clamp all the time, while the robot
    really is rotating, is the signature of inverted feedback: the differential
    is helping the rotation instead of opposing it. Disarm (`d`), run
    `python observe_yaw.py --flip`, re-arm, and compare.
"""
from __future__ import annotations

import argparse
import csv
import http.client
import json
import math
import sys
import time
import urllib.parse

DEFAULT_HOST = "192.168.4.1"
# The AP needs ~56 ms per /api/state and stalls for whole seconds under motor
# load, so a fast poll only adds contention. 5 Hz is the useful ceiling.
DEFAULT_HZ = 5.0


class Bot:
    """One persistent HTTP connection; the AP drops new SYNs often."""

    def __init__(self, host, port=80, timeout=1.5):
        self.host = host
        self.port = port
        self.timeout = timeout
        self._c = None

    def _conn(self):
        if self._c is None:
            self._c = http.client.HTTPConnection(
                self.host, self.port, timeout=self.timeout)
        return self._c

    def _get(self, path, retries=1):
        last = None
        for _ in range(retries):
            try:
                c = self._conn()
                c.request("GET", path)
                r = c.getresponse()
                body = r.read()
                if r.status >= 400:
                    raise RuntimeError("HTTP %d for %s" % (r.status, path))
                return body.decode("utf-8", "replace")
            except Exception as e:  # noqa: BLE001 - the link is unreliable
                last = e
                try:
                    if self._c:
                        self._c.close()
                except Exception:
                    pass
                self._c = None
                time.sleep(0.2)
        raise last

    def state(self):
        return json.loads(self._get("/api/state"))

    def cmd(self, text):
        return self._get("/api/cmd?c=" + urllib.parse.quote(text))

    def fetch_log(self):
        return self._get("/api/log", retries=2)

    def close(self):
        try:
            if self._c:
                self._c.close()
        except Exception:
            pass
        self._c = None


def fnum(st, key, default):
    try:
        return float(st.get(key, default))
    except (TypeError, ValueError):
        return default


def flags_for(st, yaw_signed, yaw_mean, turn, turn_max, spin_dps):
    flags = []
    if abs(yaw_signed) > spin_dps:
        flags.append("SPIN+" if yaw_signed > 0 else "SPIN-")
    if abs(yaw_mean) > 12.0:
        flags.append("YAWD+" if yaw_mean > 0 else "YAWD-")
    l = fnum(st, "l", 0.0)
    r = fnum(st, "r", 0.0)
    if (abs(l) < 0.02 and abs(r) > 0.15) or (abs(r) < 0.02 and abs(l) > 0.15):
        flags.append("ONE")
    if abs(l) >= 0.999 or abs(r) >= 0.999:
        flags.append("SAT")
    if turn_max > 0 and abs(turn) >= turn_max - 0.001:
        flags.append("CLAMP")
    if abs(fnum(st, "roll", 0.0)) > 8.0:
        flags.append("ROLL")
    if abs(fnum(st, "pitch", 0.0)) > 20.0:
        flags.append("TILT")
    if st.get("mode") == "ARMED":
        hz = fnum(st, "hz", 250.0)
        jit = fnum(st, "jitter", 0.0)
        if hz < 200.0 or jit > 3000.0:
            flags.append("LAG")
        ilim = fnum(st, "i_limit", 0.0)
        if ilim > 0 and abs(fnum(st, "i_term", 0.0)) >= ilim * 0.9:
            flags.append("I-SAT")
        # pidOut is unclamped; the mixer base is clamped to +-1, so this is the
        # point where one wheel railed and the yaw differential gets clipped.
        if abs(fnum(st, "out", 0.0)) > 0.95:
            flags.append("RAIL")
    return " ".join(flags)


def main():
    ap = argparse.ArgumentParser(
        description="Live yaw/steering monitor for BalanceBot over Wi-Fi.")
    ap.add_argument("--host", default=DEFAULT_HOST,
                    help="robot IP or mDNS name (default %s)" % DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=80)
    ap.add_argument("--hz", type=float, default=DEFAULT_HZ,
                    help="poll rate (default %.0f Hz; the AP cannot do much "
                         "better)" % DEFAULT_HZ)
    ap.add_argument("--duration", type=float, default=0.0,
                    help="stop after N seconds (0 = until Ctrl-C)")
    ap.add_argument("--csv", metavar="FILE", help="write samples to CSV")
    ap.add_argument("--flightlog", metavar="FILE",
                    help="download the 100 Hz on-board recorder after stopping")
    ap.add_argument("--clear-log", action="store_true",
                    help="erase the on-board recorder before starting, so the "
                         "download only contains this run")
    ap.add_argument("--plot", action="store_true",
                    help="live matplotlib plot (requires matplotlib)")
    ap.add_argument("--arm", action="store_true",
                    help="send `a` after connecting")
    ap.add_argument("--flip", action="store_true",
                    help="send `Y!` (yaw sign) after connecting; disarmed only")
    ap.add_argument("--cmd", action="append", default=[], metavar="TEXT",
                    help="send a firmware command after connecting (repeatable)")
    ap.add_argument("--no-disarm", action="store_true",
                    help="do not send `d` on exit")
    ap.add_argument("--spin-dps", type=float, default=40.0,
                    help="|yaw| that counts as spinning (default 40)")
    args = ap.parse_args()

    bot = Bot(args.host, args.port)
    try:
        st = bot.state()
    except Exception as e:  # noqa: BLE001
        print("cannot reach %s: %s" % (args.host, e))
        print("  - is the PC joined to SSID 'BalanceBot'?")
        print("  - does http://%s/ open in a browser?" % args.host)
        return 1

    def banner():
        sign = fnum(st, "yaw_sign", 1.0)
        kp = fnum(st, "turn_kp", 0.0018)
        tmax = fnum(st, "turn_max", 0.25)
        print("connected: %s  mode=%s" % (args.host, st.get("mode", "?")))
        print("yaw_sign=%+.0f  turn_kp=%.4f  turn_max=%.2f duty" %
              (sign, kp, tmax))
        print("Ctrl-C stops%s." %
              ("" if args.no_disarm else " and disarms"))

    banner()

    for raw in args.cmd:
        try:
            print("cmd %-12s -> %s" % (raw, bot.cmd(raw).strip().replace("\n", " ")))
        except Exception as e:  # noqa: BLE001
            print("cmd %-12s -> FAILED: %s" % (raw, e))

    if args.clear_log:
        try:
            print("cmd l0           -> " + bot.cmd("l0").strip().replace("\n", " "))
        except Exception as e:  # noqa: BLE001
            print("cmd l0           -> FAILED: %s" % e)

    if args.flip:
        try:
            print("cmd Y!           -> " + bot.cmd("Y!").strip().replace("\n", " "))
        except Exception as e:  # noqa: BLE001
            print("cmd Y!           -> FAILED: %s" % e)

    if args.arm:
        try:
            print("cmd a            -> " + bot.cmd("a").strip().replace("\n", " "))
        except Exception as e:  # noqa: BLE001
            print("cmd a            -> FAILED: %s" % e)

    writer = None
    if args.csv:
        fh = open(args.csv, "w", newline="", encoding="utf-8")
        writer = csv.writer(fh)
        writer.writerow(["t_s", "mode", "pitch", "roll", "gz", "yaw_signed",
                         "turn", "turn_kp", "turn_max", "L", "R", "diff",
                         "out", "p_term", "i_term", "d_term", "sp", "hz",
                         "jitter_us", "heading", "flags"])

    fig = None
    if args.plot:
        try:
            import matplotlib.pyplot as plt
            plt.ion()
            fig, axes = plt.subplots(4, 1, sharex=True, figsize=(9, 7))
            fig.suptitle("BalanceBot yaw monitor - %s" % args.host)
            fig.tight_layout()
        except Exception as e:  # noqa: BLE001
            print("plot disabled: %s (pip install matplotlib)" % e)
            fig = None

    t0 = time.monotonic()
    next_t = t0
    period = 1.0 / max(1.0, args.hz)
    last_draw = 0.0
    heading = 0.0
    prev_t = None
    samples = 0
    spin_samples = 0
    yawd_samples = 0
    one_samples = 0
    sat_samples = 0
    lag_samples = 0
    link_failures = 0
    max_gap = 0.0
    prev_wall = None
    max_yaw = 0.0
    latched = {}
    yaw_hist = []   # (t, yaw) for the rolling mean; rotation is a bias, not noise
    series = {"t": [], "yaw": [], "l": [], "r": [], "roll": [], "head": []}

    line_header = ("mode    pitch   roll     gz     L      R     diff   turn"
                   "      i    head   flags")
    tty = sys.stdout.isatty()
    print(line_header)

    def note(kind, now, msg):
        """Print an event line, at most once per second per kind."""
        if now - latched.get(kind, -99.0) < 1.0:
            return
        latched[kind] = now
        prefix = "\r" if tty else ""
        print("%s[%6.1fs] %-6s %s" % (prefix, now - t0, kind, msg))

    try:
        while True:
            now = time.monotonic()
            if args.duration > 0 and now - t0 >= args.duration:
                break
            if now < next_t:
                time.sleep(min(0.01, next_t - now))
                continue
            next_t = now + period

            try:
                st = bot.state()
            except Exception as e:  # noqa: BLE001
                link_failures += 1
                note("LINK", now, "state failed: %s" % e)
                continue

            if prev_wall is not None:
                gap = now - prev_wall
                max_gap = max(max_gap, gap)
                if gap > 0.5:
                    note("GAP", now, "%.1f s without a sample - Wi-Fi/HTTP stalled"
                         % gap)
            prev_wall = now

            t = now - t0
            pitch = fnum(st, "pitch", math.nan)
            roll = fnum(st, "roll", math.nan)
            gz = fnum(st, "yaw", fnum(st, "gz", 0.0))
            sign = fnum(st, "yaw_sign", 1.0)
            kp = fnum(st, "turn_kp", 0.0018)
            tmax = fnum(st, "turn_max", 0.25)
            yaw = sign * gz
            turn = fnum(st, "turn", math.nan)
            if not math.isfinite(turn):
                turn = max(-tmax, min(tmax, -kp * yaw))
            l = fnum(st, "l", 0.0)
            r = fnum(st, "r", 0.0)
            diff = r - l
            iterm = fnum(st, "i_term", 0.0)

            dt = 0.0 if prev_t is None else max(0.0, min(0.25, t - prev_t))
            prev_t = t
            heading += yaw * dt

            yaw_hist.append((t, yaw))
            while yaw_hist and t - yaw_hist[0][0] > 2.0:
                yaw_hist.pop(0)
            span = t - yaw_hist[0][0]
            # Only judge a sustained bias after a real window; the first samples
            # would otherwise look like one direction.
            yaw_mean = (sum(y for _, y in yaw_hist) / len(yaw_hist)
                        if span >= 1.5 else 0.0)

            samples += 1
            max_yaw = max(max_yaw, abs(yaw))
            flags = flags_for(st, yaw, yaw_mean, turn, tmax, args.spin_dps)
            if "SPIN" in flags:
                spin_samples += 1
            if "YAWD" in flags:
                yawd_samples += 1
            if "ONE" in flags:
                one_samples += 1
            if "SAT" in flags:
                sat_samples += 1
            if "LAG" in flags:
                lag_samples += 1

            if writer:
                writer.writerow([round(t, 3), st.get("mode", ""),
                                 round(pitch, 2), round(roll, 2), round(gz, 1),
                                 round(yaw, 1), round(turn, 3), kp, tmax,
                                 round(l, 3), round(r, 3), round(diff, 3),
                                 round(fnum(st, "out", 0.0), 3),
                                 round(fnum(st, "p_term", 0.0), 3),
                                 round(iterm, 3),
                                 round(fnum(st, "d_term", 0.0), 3),
                                 round(fnum(st, "sp", 0.0), 2),
                                 round(fnum(st, "hz", 0.0), 1),
                                 int(fnum(st, "jitter", 0.0)),
                                 round(heading, 1), flags])
                if samples % 20 == 0:
                    fh.flush()

            if tty:
                sys.stdout.write(
                    "\r%-7s %+6.1f %+6.1f %+7.0f %+6.2f %+6.2f %+6.2f %+6.2f"
                    " %+6.2f %+6.0f  %-28s" %
                    (str(st.get("mode", "?"))[:7], pitch, roll, gz, l, r, diff,
                     turn, iterm, heading, flags[:40]))
                sys.stdout.write("\033[K")
                sys.stdout.flush()
            elif samples % max(1, int(args.hz / 2)) == 0:
                print("%-7s %+6.1f %+6.1f %+7.0f %+6.2f %+6.2f %+6.2f "
                      "%+6.2f %+6.2f %+6.0f  %s" %
                      (str(st.get("mode", "?"))[:7], pitch, roll, gz, l, r,
                       diff, turn, iterm, heading, flags))

            if "SPIN" in flags:
                note("SPIN", now,
                     "gz=%+6.0f yaw=%+6.0f turn=%+.2f L=%+.2f R=%+.2f head=%+5.0f"
                     % (gz, yaw, turn, l, r, heading))

            if "YAWD" in flags:
                note("YAWD", now,
                     "yaw mean %+.0f dps over 2 s - one direction, not noise; "
                     "turn=%+.2f, head=%+5.0f" % (yaw_mean, turn, heading))

            if "LAG" in flags:
                note("LAG", now,
                     "hz=%.0f jitter=%.0f us - Wi-Fi is preempting the control "
                     "tick" % (fnum(st, "hz", 0.0),
                               fnum(st, "jitter", 0.0)))

            if "I-SAT" in flags:
                note("I-SAT", now,
                     "i=%+.3f (limit %.3f) pitch=%+.1f sp=%+.1f - the "
                     "integrator is holding a lean, so it keeps accelerating" %
                     (iterm, fnum(st, "i_limit", 0.0),
                      fnum(st, "pitch", 0.0), fnum(st, "sp", 0.0)))

            if "RAIL" in flags:
                note("RAIL", now,
                     "out=%+.2f pitch=%+.1f - the balance base is at the "
                     "duty rail, so the yaw differential is being clipped"
                     % (fnum(st, "out", 0.0), fnum(st, "pitch", 0.0)))

            if series:
                series["t"].append(t)
                series["yaw"].append(yaw)
                series["l"].append(l)
                series["r"].append(r)
                series["roll"].append(roll)
                series["head"].append(heading)

            if fig is not None and now - last_draw >= 0.2:
                last_draw = now
                try:
                    n = len(series["t"])
                    sl = slice(max(0, n - 1200), n)
                    axes[0].clear()
                    axes[0].plot(series["t"][sl], series["yaw"][sl], lw=1.0,
                                 label="yaw (signed)")
                    axes[0].axhline(0, color="0.6", lw=0.5)
                    axes[0].set_ylabel("yaw dps")
                    axes[0].legend(loc="upper right", fontsize=7)
                    axes[1].clear()
                    axes[1].plot(series["t"][sl], series["l"][sl], lw=1.0,
                                 label="L")
                    axes[1].plot(series["t"][sl], series["r"][sl], lw=1.0,
                                 label="R")
                    axes[1].set_ylim(-1.05, 1.05)
                    axes[1].set_ylabel("duty")
                    axes[1].legend(loc="upper right", fontsize=7)
                    axes[2].clear()
                    axes[2].plot(series["t"][sl], series["roll"][sl], lw=1.0)
                    axes[2].set_ylabel("roll deg")
                    axes[3].clear()
                    axes[3].plot(series["t"][sl], series["head"][sl], lw=1.0)
                    axes[3].set_ylabel("heading deg")
                    axes[3].set_xlabel("t s")
                    fig.canvas.draw_idle()
                    fig.canvas.flush_events()
                except Exception:
                    pass
            if len(series["t"]) > 12000:
                for k in series:
                    del series[k][:-6000]

    except KeyboardInterrupt:
        print("\nstopped")

    if writer:
        fh.close()

    if not args.no_disarm:
        try:
            reply = bot.cmd("d").strip().replace("\n", " ")
            print("disarm -> " + (reply or "ok"))
        except Exception as e:  # noqa: BLE001
            print("disarm FAILED: %s" % e)

    if args.flightlog:
        try:
            data = bot.fetch_log()
            with open(args.flightlog, "w", encoding="utf-8", newline="") as fh:
                fh.write(data)
            print("flight log -> %s (%d bytes)" %
                  (args.flightlog, len(data)))
        except Exception as e:  # noqa: BLE001
            print("flight log FAILED: %s" % e)

    bot.close()

    elapsed = max(1e-6, time.monotonic() - t0)
    print("elapsed %.1fs  samples %d  link-fail %d  max-gap %.1fs  spin %.0f%%  "
          "sustained-yaw %.0f%%  one-wheel %.0f%%  saturated %.0f%%  lag %.0f%%  "
          "max|yaw| %.0f dps  heading %+.0f deg (%.2f turns, %+.1f dps mean)" %
          (elapsed, samples, link_failures, max_gap,
           100.0 * spin_samples / max(1, samples),
           100.0 * yawd_samples / max(1, samples),
           100.0 * one_samples / max(1, samples),
           100.0 * sat_samples / max(1, samples),
           100.0 * lag_samples / max(1, samples), max_yaw, heading,
           heading / 360.0, heading / elapsed))
    if samples and spin_samples > samples * 0.2:
        print("verdict: the robot spent most of the run spinning. If it keeps "
              "turning the same way while `turn` stays pinned at a clamp, the "
              "differential is not opposing the rotation: disarm and run "
              "`--flip` (or swap the motor channel connectors), then repeat.")
    elif samples and max_yaw < 100.0 and spin_samples < samples * 0.05:
        print("verdict: yaw is bounded (max %.0f dps, no sustained bias) - the "
              "differential is opposing the rotation." % max_yaw)
    if max_gap > 1.0 or link_failures > 2:
        print("note: the AP is dropping samples (max gap %.1fs, %d failures). "
              "Poll slower with `--hz 5` and judge the run from "
              "`--flightlog`, not the live table." % (max_gap, link_failures))
    return 0


if __name__ == "__main__":
    sys.exit(main())
