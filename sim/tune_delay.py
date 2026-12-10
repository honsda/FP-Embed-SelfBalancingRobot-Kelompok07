"""Gain search that assumes the loop has delay, sensor noise and plant
mismatch - the three things the ideal model leaves out.

    python tune_delay.py
"""
import itertools
import json
import math
import os
import sys

sys.path.insert(0, ".")

from model import Firmware  # noqa: E402
from sim_delay import DelaySim  # noqa: E402
from tune import make_plant  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")


def impulse(nm, dur=0.08):
    return lambda t: nm if t < dur else 0.0


CASES = [
    ("tilt2",   dict(th0=2.0, push=None, secs=10)),
    ("tilt-2",  dict(th0=-2.0, push=None, secs=10)),
    ("tilt6",   dict(th0=6.0, push=None, secs=10)),
    ("tap",     dict(th0=0.5, push=impulse(0.05), secs=10)),
]

MISMATCH = [
    ("nominal", dict(mass=1.0, cg=1.0, torque=1.0, speed=1.0)),
    ("heavy",   dict(mass=1.4, cg=1.0, torque=1.0, speed=1.0)),
    ("light",   dict(mass=0.7, cg=1.0, torque=1.0, speed=1.0)),
    ("highCG",  dict(mass=1.0, cg=1.4, torque=1.0, speed=1.0)),
    ("weak",    dict(mass=1.0, cg=1.0, torque=0.6, speed=1.0)),
    ("slow",    dict(mass=1.0, cg=1.0, torque=1.0, speed=0.6)),
]

DELAYS = (0.0, 0.010, 0.020)


def run(kp, ki, kd, tau, delay, kick, sleek, sc, mis, bias=0.5, seed=7):
    p = make_plant(**mis)
    fw = Firmware(kp=kp, ki=ki, kd=kd, lpf_tau=tau, motor_kick=kick,
                  motor_slew_per_s=sleek, gyro_bias_dps=bias)
    s = DelaySim(p, fw, delay_s=delay, seed=seed)
    s.th = math.radians(sc["th0"])
    s.pitch = sc["th0"]
    return s.run(sc["secs"], disturb=sc["push"])


def score(kp, ki, kd, tau, kick, slew, quick=False):
    total = 0.0
    falls = 0
    worst_v = 0.0
    worst_duty = 0.0
    cases = CASES if quick else CASES
    mism = [MISMATCH[0]] if quick else MISMATCH
    for name, sc in cases:
        for mname, mis in mism:
            for d in (DELAYS if not quick else (0.0, 0.015)):
                r = run(kp, ki, kd, tau, d, kick, slew, sc, mis)
                if r["fell"]:
                    falls += 1
                    total += 500.0
                    continue
                total += (1.2 * r["settle_time_s"] + 40.0 * r["rms_deg"]
                          + 6.0 * r["peak_duty"]
                          + 25.0 * abs(r["final_v_mps"]))
                worst_v = max(worst_v, abs(r["final_v_mps"]))
                worst_duty = max(worst_duty, r["peak_duty"])
    return total, falls, worst_v, worst_duty


def main():
    best = []
    for kp, kd, tau in itertools.product(
            [0.035, 0.045, 0.055, 0.070, 0.085],
            [0.004, 0.007, 0.010, 0.014],
            [0.08, 0.15, 0.30]):
        s, falls, v, duty = score(kp, 0.03, kd, tau, 0.08, 8.0, quick=True)
        best.append((s, falls, kp, tau, kd, v, duty))
    best.sort()
    print(" quick screen (nominal plant, delay 0/15 ms) - top 8")
    print("   score  falls    Kp    tau      Kd   |v|end   duty")
    for s, f, kp, tau, kd, v, duty in best[:8]:
        print(f"  {s:7.1f} {f:5d}  {kp:.3f}  {tau:.2f}  {kd:.4f}  "
              f"{v:.2f}  {duty:.2f}")

    print("\n full score on the top 5 (all mismatches, delay 0/10/20 ms)")
    full = []
    for s, f, kp, tau, kd, v, duty in best[:5]:
        s2, f2, v2, d2 = score(kp, 0.03, kd, tau, 0.08, 8.0)
        full.append((s2, f2, kp, tau, kd, v2, d2))
        print(f"  {s2:8.1f} falls={f2:3d}  Kp={kp:.3f} tau={tau:.2f} "
              f"Kd={kd:.4f}  |v|end={v2:.2f}  duty={d2:.2f}")

    full.sort()
    s2, f2, kp, tau, kd, v2, d2 = full[0]
    print(f"\n chosen: Kp={kp} Ki=0.030 Kd={kd} tau={tau} "
          f"(falls={f2}, score={s2:.1f})")
    with open(os.path.join(OUT, "tune_delay.json"), "w") as f:
        json.dump({"kp": kp, "ki": 0.03, "kd": kd, "tau": tau,
                   "falls": f2, "score": s2,
                   "top": [{"score": r[0], "falls": r[1], "kp": r[2],
                            "tau": r[3], "kd": r[4]} for r in full]}, f,
                  indent=2)


if __name__ == "__main__":
    main()
