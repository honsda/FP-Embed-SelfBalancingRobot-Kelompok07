"""
BalanceBot V3.6 — calibration + verification run.

    python sim/run.py            # console report + PNGs in sim/out/
    python sim/run.py --no-plot  # console only

Scenarios are all run through sim/model.py, which is proven equivalent to
include/pid.h by sim/verify.py.
"""

import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from model import Plant, Firmware, Sim            # noqa: E402
from tune import constant_push, make_plant        # noqa: E402

OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)

# the three configurations we compare
ORIGINAL = dict(kp=0.30, ki=1.20, kd=0.0060, i_limit=0.35,
                axis_y=False, negate_out=True)
YFIXED = dict(kp=0.30, ki=1.20, kd=0.0060, i_limit=0.35)
RECAL = dict(kp=0.090, ki=0.150, kd=0.0060, i_limit=0.15)


def sim(fw_kw, th0=3.0, secs=6.0, push=None, mis=None, bias=0.3, seed=5):
    p = make_plant(**(mis or dict(mass=1, cg=1, torque=1, speed=1)))
    fw = Firmware(gyro_bias_dps=bias, **fw_kw)
    s = Sim(p, fw, seed=seed)
    s.th = math.radians(th0)
    s.pitch = th0
    r = s.run(secs, disturb=push)
    return r, s


def envelope(fw_kw, what="tilt", mis=None):
    lo, hi = (0.5, 40.0) if what == "tilt" else (0.0, 0.30)
    for _ in range(12):
        mid = 0.5 * (lo + hi)
        if what == "tilt":
            r, _ = sim(fw_kw, th0=mid, mis=mis)
        else:
            r, _ = sim(fw_kw, th0=0.5, push=constant_push(mid, 0.1), mis=mis)
        if r["fell"]:
            hi = mid
        else:
            lo = mid
    return lo


def main(plot=True):
    lines = []

    def say(s=""):
        print(s)
        lines.append(s)

    plant = Plant()
    say("=" * 76)
    say(" BalanceBot V3.6 - plant derived from the mechanical specification")
    say("=" * 76)
    for k, v in plant.report().items():
        say(f"   {k:26s} {v}")

    say()
    say("   mass budget (PDF p.2 datum: axle Z = 0, floor Z = -32.5 mm)")
    say(f"   {'item':24s} {'mass g':>7s} {'Z mm':>7s} {'m*Z g.mm':>10s}")
    for m, z, label in plant.items:
        say(f"   {label:24s} {m * 1e3:7.1f} {z * 1e3:7.1f} "
            f"{m * z * 1e6:10.1f}")
    say(f"   {'body total':24s} {plant.m_body * 1e3:7.1f} "
        f"{plant.L * 1e3:7.1f}")

    say()
    say("=" * 76)
    say(" 1. What was wrong")
    say("=" * 76)
    rows = [("original  (X axis + inverted law)", ORIGINAL),
            ("Y axis only, original gains", YFIXED),
            ("Y axis + recalibrated gains", RECAL)]
    def fmt(r, key, w=8, p=3):
        """Fallen runs diverge, so their tail metrics are meaningless."""
        if r["fell"]:
            return f"{'--':>{w}s}"
        return f"{r[key]:{w}.{p}f}"

    say(f"   {'configuration':34s} {'fell':>5s} {'t_fall':>8s} "
        f"{'settle':>7s} {'rms deg':>8s} {'duty':>6s}")
    for name, kw in rows:
        r, _ = sim(kw)
        say(f"   {name:34s} {str(r['fell']):>5s} "
            f"{(r['fall_time_s'] or 0):8.3f} {r['settle_time_s']:7.2f} "
            f"{fmt(r, 'rms_deg')} {r['peak_duty']:6.2f}")

    say()
    say("=" * 76)
    say(" 2. Recalibrated performance (Kp .090 / Ki .150 / Kd .0060)")
    say("=" * 76)
    say(f"   {'scenario':30s} {'settle':>7s} {'rms deg':>8s} "
        f"{'duty':>6s} {'v_end':>8s}")
    scen = [
        ("tilt +3 deg", dict(th0=3.0)),
        ("tilt -3 deg", dict(th0=-3.0)),
        ("tilt +8 deg", dict(th0=8.0, secs=8)),
        ("tilt +15 deg", dict(th0=15.0, secs=8)),
        ("push 0.06 N.m / 80 ms", dict(th0=0.5, secs=8,
                                       push=constant_push(0.06))),
        ("gyro bias 1 dps", dict(th0=1.0, secs=10, bias=1.0)),
    ]
    for name, kw in scen:
        r, _ = sim(RECAL, **kw)
        say(f"   {name:30s} {r['settle_time_s']:7.2f} {r['rms_deg']:8.3f} "
            f"{r['peak_duty']:6.2f} {r['final_v_mps']:8.3f}")

    say()
    say("=" * 76)
    say(" 3. Recovery envelope (largest disturbance that still balances)")
    say("=" * 76)
    say(f"   {'configuration':34s} {'tilt deg':>9s} {'N.m.s':>8s}")
    for name, kw in rows:
        say(f"   {name:34s} {envelope(kw, 'tilt'):9.1f} "
            f"{envelope(kw, 'push'):8.3f}")

    say()
    say("   plant mismatch, recalibrated gains (tilt recovery, deg)")
    for lbl, mis in [("nominal", None),
                     ("mass x1.4", dict(mass=1.4, cg=1, torque=1, speed=1)),
                     ("CG x1.4", dict(mass=1, cg=1.4, torque=1, speed=1)),
                     ("torque x0.6", dict(mass=1, cg=1, torque=0.6, speed=1)),
                     ("speed x0.6", dict(mass=1, cg=1, torque=1, speed=0.6))]:
        say(f"     {lbl:14s} {envelope(RECAL, 'tilt', mis):5.1f}")

    if plot:
        plot_all()
        say()
        say(f"   plots -> {OUT}")

    with open(os.path.join(OUT, "report.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")


# ---------------------------------------------------------------------------
def plot_all():
    plt.rcParams.update({"figure.dpi": 130, "font.size": 9,
                         "axes.grid": True, "grid.alpha": .3})

    # --- 1. the axis bug -------------------------------------------------
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    for name, kw, c in [("X axis (as shipped)", ORIGINAL, "#c0392b"),
                        ("Y axis, same gains", YFIXED, "#e67e22"),
                        ("Y axis + recalibrated", RECAL, "#27ae60")]:
        r, s = sim(kw, secs=2.0)
        t = [x[0] for x in s.log]
        th = [math.degrees(x[1]) for x in s.log]
        ax[0].plot(t, th, color=c, lw=1.6, label=name)
    ax[0].axhline(45, color="k", ls="--", lw=.8)
    ax[0].axhline(-45, color="k", ls="--", lw=.8)
    ax[0].set(xlabel="time (s)", ylabel="body tilt (deg)",
              title="Start at 3 deg of tilt", ylim=(-60, 60))
    ax[0].legend(fontsize=7, loc="lower left")

    for name, kw, c in [("X axis (as shipped)", ORIGINAL, "#c0392b"),
                        ("Y axis, same gains", YFIXED, "#e67e22"),
                        ("Y axis + recalibrated", RECAL, "#27ae60")]:
        r, s = sim(kw, secs=2.0)
        t = [x[0] for x in s.log]
        d = [x[5] for x in s.log]
        ax[1].plot(t, d, color=c, lw=1.4, label=name)
    ax[1].set(xlabel="time (s)", ylabel="motor duty (-1..1)",
              title="Corrective drive")
    ax[1].legend(fontsize=7)
    fig.suptitle("BalanceBot V3.6 - axis convention and gains", y=1.02)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "01_axis_and_gains.png"),
                bbox_inches="tight")
    plt.close(fig)

    # --- 2. disturbance rejection ---------------------------------------
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    for lbl, kw, th0, push, c in [
            ("tilt 3 deg", RECAL, 3.0, None, "#2980b9"),
            ("tilt 8 deg", RECAL, 8.0, None, "#8e44ad"),
            ("tilt 15 deg", RECAL, 15.0, None, "#27ae60"),
            ("push 0.06 N.m", RECAL, 0.5, constant_push(0.06), "#e67e22")]:
        r, s = sim(kw, th0=th0, secs=4.0, push=push)
        ax[0].plot([x[0] for x in s.log], [math.degrees(x[1]) for x in s.log],
                   color=c, lw=1.5, label=lbl)
        ax[1].plot([x[0] for x in s.log], [x[6] for x in s.log],
                   color=c, lw=1.3, label=lbl)
    ax[0].axhline(0, color="k", lw=.6)
    ax[0].set(xlabel="time (s)", ylabel="body tilt (deg)",
              title="Angle recovery")
    ax[0].legend(fontsize=7)
    ax[1].set(xlabel="time (s)", ylabel="travelled (m)",
              title="Position (IMU-only: it rolls, then stops)")
    ax[1].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "02_disturbances.png"), bbox_inches="tight")
    plt.close(fig)

    # --- 3. stability map in the Kp/Kd plane ----------------------------
    kps = [0.03 + 0.01 * i for i in range(13)]
    kds = [0.002 + 0.001 * i for i in range(10)]
    z = []
    for kd in kds:
        row = []
        for kp in kps:
            ok = 0
            for th0 in (3.0, 8.0):
                r, _ = sim(dict(kp=kp, ki=0.15, kd=kd, i_limit=0.15), th0=th0)
                ok += 0 if r["fell"] else 1
            row.append(ok / 2.0)
        z.append(row)
    fig, ax = plt.subplots(figsize=(6.4, 4.0))
    xs = [k - 0.005 for k in kps] + [kps[-1] + 0.005]
    ys = [k - 0.0005 for k in kds] + [kds[-1] + 0.0005]
    im = ax.pcolormesh(xs, ys, z, cmap="RdYlGn", vmin=0, vmax=1,
                       shading="flat", edgecolors="none")
    ax.plot(0.090, 0.0060, "k*", ms=14, label="recalibrated")
    ax.axvline(0.0197, color="k", ls=":", lw=1)
    ax.text(0.021, 0.0095, "Kp_min = 0.0197", fontsize=7, rotation=90)
    ax.set(xlabel="Kp  (duty per degree)", ylabel="Kd  (duty per deg/s)",
           title="Balances from 3 deg and 8 deg of tilt?")
    ax.legend(fontsize=8, loc="upper left")
    fig.colorbar(im, ax=ax, label="fraction of scenarios balanced")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "03_stability_map.png"),
                bbox_inches="tight")
    plt.close(fig)

    # --- 4. plant mismatch ----------------------------------------------
    labels, vals = [], []
    for lbl, mis in [("nominal", None),
                     ("mass\nx1.4", dict(mass=1.4, cg=1, torque=1, speed=1)),
                     ("CG\nx1.4", dict(mass=1, cg=1.4, torque=1, speed=1)),
                     ("torque\nx0.6", dict(mass=1, cg=1, torque=0.6, speed=1)),
                     ("speed\nx0.6", dict(mass=1, cg=1, torque=1, speed=0.6))]:
        labels.append(lbl)
        vals.append(envelope(RECAL, "tilt", mis))
    fig, ax = plt.subplots(figsize=(5.6, 3.2))
    ax.bar(labels, vals, color="#2980b9")
    as_shipped = envelope(ORIGINAL, "tilt")
    ax.axhline(as_shipped, color="#c0392b", ls="--", lw=1.2,
               label=f"as-shipped envelope ({as_shipped:.1f} deg)")
    for i, v in enumerate(vals):
        ax.text(i, v + .3, f"{v:.1f}", ha="center", fontsize=8)
    ax.set(ylabel="tilt recovered (deg)",
           title="Recovery envelope under plant mismatch")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "04_mismatch.png"), bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    main(plot="--no-plot" not in sys.argv)
