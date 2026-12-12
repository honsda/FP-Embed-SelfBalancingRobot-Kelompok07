"""Analyse a flight-recorder dump from the balance bot.

    python analyze_flight.py <dump.csv>

The dump is whatever `l` printed over serial, so it also contains the 25 Hz
plot lines; anything that is not a 10-column trace row is ignored.

Trace columns:
    t_ms, pitch, accPitch, rate, sp, out, L, R, yaw, roll, gx, mode

What it reports, per ARMED run:
  * how long it stayed up and how big the angle swings were
  * the dominant oscillation frequency (from zero crossings of pitch-sp)
  * the phase lag between the command `out` and the tilt it is chasing -
    a lag near 180 deg means the loop sees the wrong sign at that
    frequency, which is what an accelerometer leak looks like
  * how often the output saturates, and how much L and R disagree
  * the accelerometer leak: correlation between (accPitch-pitch) and out,
    plus the peak drag in degrees per unit duty
"""
import math
import re
import sys

ROW = re.compile(
    r"^(-?\d+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),"
    r"(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),"
    r"(-?[\d.]+),([A-Z])$")

COLS = ("t", "pitch", "accPitch", "rate", "sp", "out", "L", "R", "yaw",
        "roll", "gx", "mode")


def load(path):
    rows = []
    for line in open(path, encoding="utf-8", errors="replace"):
        m = ROW.match(line.strip())
        if not m:
            continue
        g = m.groups()
        if g[0] == "-1":
            rows.append(None)                    # boot / erase marker
            continue
        rows.append({c: (v if c == "mode" else float(v))
                     for c, v in zip(COLS, g)})
    return rows


def armed_runs(rows):
    runs, cur = [], []
    for r in rows:
        if r is None or r["mode"] != "A":
            if len(cur) > 20:
                runs.append(cur)
            cur = []
            continue
        cur.append(r)
    if len(cur) > 20:
        runs.append(cur)
    return runs


def crossings(series, t):
    """Zero crossings with linear interpolation -> frequency in Hz."""
    xs = []
    for i in range(1, len(series)):
        a, b = series[i - 1], series[i]
        if a == 0 or (a < 0) != (b < 0):
            frac = abs(a) / (abs(a) + abs(b) + 1e-9)
            xs.append(t[i - 1] + frac * (t[i] - t[i - 1]))
    if len(xs) < 4:
        return 0.0, 0.0
    period = 2.0 * (xs[-1] - xs[0]) / (len(xs) - 1)   # two crossings / cycle
    return (1.0 / period if period > 0 else 0.0), (xs[-1] - xs[0])


def phase_lag(t, a, b, f):
    """Lag of b behind a at frequency f, in degrees (positive = b lags)."""
    if f <= 0:
        return float("nan")
    w = 2 * math.pi * f
    sa = sb = ca = cb = sab = 0.0
    for ti, ai, bi in zip(t, a, b):
        sa += ai * math.sin(w * ti)
        ca += ai * math.cos(w * ti)
        sb += bi * math.sin(w * ti)
        cb += bi * math.cos(w * ti)
        sab += ai * bi
    pa = math.atan2(ca, sa)
    pb = math.atan2(cb, sb)
    lag = math.degrees(pa - pb)
    while lag > 180:
        lag -= 360
    while lag < -180:
        lag += 360
    return lag


def rms(xs):
    return math.sqrt(sum(x * x for x in xs) / len(xs)) if xs else 0.0


def main():
    path = sys.argv[1]
    rows = load(path)
    runs = armed_runs(rows)
    print(f"{path}: {len(rows)} trace rows, {len(runs)} armed run(s)\n")
    for i, run in enumerate(runs):
        t = [r["t"] / 1000.0 for r in run]
        t = [x - t[0] for x in t]
        e = [r["pitch"] - r["sp"] for r in run]
        out = [r["out"] for r in run]
        acc = [r["accPitch"] - r["pitch"] for r in run]
        f, span = crossings(e, t)
        lag = phase_lag(t, out, e, f)
        sat = sum(1 for o in out if abs(o) >= 1.0) / len(out)
        lr = rms([r["L"] - r["R"] for r in run])
        pitch_rms = rms(e)
        slope = sum(a * o for a, o in zip(acc, out)) / \
            (sum(o * o for o in out) + 1e-9)
        print(f"run {i}: {t[-1]:.1f} s  pitch-sp rms {pitch_rms:.2f} deg  "
              f"swing {min(e):+.1f}..{max(e):+.1f}")
        print(f"        oscillation {f:.2f} Hz  (n={int(span * f * 2)})   "
              f"phase(out->tilt) {lag:+.0f} deg")
        print(f"        saturated {sat * 100:.0f}% of samples   "
              f"|L-R| rms {lr:.3f}   mean duty "
              f"{sum(abs(o) for o in out) / len(out):.3f}")
        print(f"        accel drag {slope:+.2f} deg per unit out   "
              f"peak |accPitch-pitch| {max(abs(a) for a in acc):.2f} deg")
        print()


if __name__ == "__main__":
    main()
