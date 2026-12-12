#!/usr/bin/env python3
"""Report the pitch/roll loop from a downloaded flight log.

WHY
    `observe_yaw.py` reads /api/state over Wi-Fi. While the motors are loaded
    that link drops to 1-2 Hz with multi-second gaps, which is far too slow to
    see a 4 Hz pitch oscillation. The on-board recorder samples at 100 Hz and
    is the only honest instrument for that loop; this turns one download into
    the few numbers a tuning decision needs.

USAGE
    # 1. erase the recorder, arm, run, disarm, download
    curl "http://192.168.4.1/api/log?erase=1"
    curl -o trace.csv "http://192.168.4.1/api/log"

    python analyze_flight.py trace.csv
    python analyze_flight.py trace.csv --tau 1.0     # estimate accel leak
    python analyze_flight.py trace.csv --min-s 1.0

    The log appends across arm sessions, so every contiguous ARMED block is
    reported separately; the newest one is the run you just did.

COLUMNS (include/flightlog.h)
    t_ms,pitch,accPitch,rate,sp,out,L,R,yaw,roll,gx,mode

READING IT
    pitch sd      how much the balance loop is still swinging
    f_pitch       dominant pitch frequency (DFT peak, 1-10 Hz)
    acc sd        raw accelerometer angle; large while driving is normal
    leak          acc sd * 1/(2*pi*f*tau) - what a first-order filter passes
                  into the fused angle at that frequency
    out sat       fraction of samples at the +-1 duty rail
"""
from __future__ import annotations

import argparse
import cmath
import math
import statistics
import sys

MODE_ARMED = "A"


def load(path):
    rows = []
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            p = line.strip().split(",")
            if len(p) != 12:
                continue
            try:
                v = list(map(float, p[:11]))
            except ValueError:
                continue
            rows.append(dict(t=v[0], pitch=v[1], acc=v[2], rate=v[3], sp=v[4],
                             out=v[5], L=v[6], R=v[7], yaw=v[8], roll=v[9],
                             gx=v[10], mode=p[11]))
    return rows


def blocks(rows):
    """Split into contiguous armed blocks, also cutting on a time reset."""
    out, cur = [], []
    prev_t = None
    for r in rows:
        gap = prev_t is None or r["t"] < prev_t or (r["t"] - prev_t) > 200.0
        if gap and cur:
            out.append(cur)
            cur = []
        if r["mode"] == MODE_ARMED:
            cur.append(r)
        elif cur:
            out.append(cur)
            cur = []
        prev_t = r["t"]
    if cur:
        out.append(cur)
    return out


def detrend(x):
    if len(x) < 2:
        return [v - statistics.fmean(x) for v in x]
    n = len(x)
    mx = (n - 1) / 2.0
    my = statistics.fmean(x)
    sxx = sum((i - mx) ** 2 for i in range(n))
    sxy = sum((i - mx) * (v - my) for i, v in enumerate(x))
    b = sxy / sxx if sxx else 0.0
    return [v - (my + b * (i - mx)) for i, v in enumerate(x)]


def spectrum(x, dt, lo=2.0, hi=12.0, step=0.05):
    """One-sided amplitude spectrum, Hann-windowed, peaks in [lo, hi] Hz.

    Starts at 2 Hz on purpose: a 1-2 s window cannot separate the slow
    body-drift mode from a real oscillation, and the tuning question is the
    fast (2-10 Hz) mode."""
    n = len(x)
    if n < 8:
        return []
    w = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1)) for i in range(n)]
    xw = [x[i] * w[i] for i in range(n)]
    norm = max(1e-9, sum(w))
    amps = []
    f = lo
    while f <= hi:
        acc = 0j
        for k in range(n):
            acc += xw[k] * cmath.exp(-2j * math.pi * f * k * dt)
        amps.append((f, 2.0 * abs(acc) / norm))
        f += step
    peaks = []
    for i in range(1, len(amps) - 1):
        if amps[i][1] >= amps[i - 1][1] and amps[i][1] >= amps[i + 1][1]:
            peaks.append(amps[i])
    peaks.sort(key=lambda z: -z[1])
    return peaks[:3]


def report(rows, tau, min_s):
    dt = 0.01
    dur = (rows[-1]["t"] - rows[0]["t"]) / 1000.0
    n = len(rows)
    pitch = detrend([r["pitch"] for r in rows])
    pavg = statistics.fmean(r["pitch"] for r in rows)
    psd = statistics.pstdev(r["pitch"] for r in rows)
    asd = statistics.pstdev(r["acc"] for r in rows)
    rsd = statistics.pstdev(r["rate"] for r in rows)
    osd = statistics.pstdev(r["out"] for r in rows)
    ysd = statistics.pstdev(r["yaw"] for r in rows)
    sat = 100.0 * sum(1 for r in rows if abs(r["out"]) >= 0.99) / n
    rail = 100.0 * sum(1 for r in rows
                       if abs(r["L"]) >= 0.995 or abs(r["R"]) >= 0.995) / n
    rollmax = max(abs(r["roll"]) for r in rows)
    peaks = spectrum(pitch, dt)
    f, amp = peaks[0] if peaks else (0.0, 0.0)
    leak = asd / (2 * math.pi * f * tau) if f > 0 and tau > 0 else 0.0
    print("  %8.1f s  %5d  %+6.2f  %5.2f  %5.2f  %5.0f  %6.2f  %4.0f%%  %3.0f%%  "
          "%5.1f  %5.1f" %
          (dur, n, pavg, psd, asd, rsd, osd, sat, rail, ysd, rollmax))
    top = ", ".join("%.1f Hz/%.2f deg" % p for p in peaks) or "-"
    print("           peaks(>2Hz): %s" % top)
    print("           at %.1f Hz the accel filter (tau %.2f) leaks ~%.2f deg"
          % (f, tau, leak))
    if psd > 2.5:
        print("           verdict: pitch is still swinging (sd %.1f deg)" % psd)
    elif sat > 10.0:
        print("           verdict: pitch is small but the drive is at the rail "
              "%.0f%% of the time - the loop is working hard" % sat)
    else:
        print("           verdict: pitch loop looks settled (sd %.1f deg)" % psd)


def main():
    ap = argparse.ArgumentParser(
        description="Summarise the pitch loop from a 100 Hz flight log.")
    ap.add_argument("file")
    ap.add_argument("--tau", type=float, default=0.35,
                    help="complementary-filter tau used in the run (default 0.35)")
    ap.add_argument("--min-s", type=float, default=0.8,
                    help="ignore armed blocks shorter than this (default 0.8)")
    args = ap.parse_args()

    rows = load(args.file)
    if not rows:
        print("no parsable rows in %s" % args.file)
        return 1
    bl = [b for b in blocks(rows) if (b[-1]["t"] - b[0]["t"]) / 1000.0 >= args.min_s]
    print("%s: %d rows, %d armed block(s) over %.0f s of log" %
          (args.file, len(rows), len(bl),
           (rows[-1]["t"] - rows[0]["t"]) / 1000.0))
    if not bl:
        print("no armed block >= %.1f s - nothing to judge" % args.min_s)
        return 0
    print("\n  duration     n   pitch   sd_p  sd_acc  sd_rate  sd_out  sat  rail"
          "  sd_yaw  roll_max")
    for b in bl:
        report(b, args.tau, args.min_s)
    print("\nlongest block is the best sample; newer runs are appended last.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
