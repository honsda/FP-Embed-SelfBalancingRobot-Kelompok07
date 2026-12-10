"""
Gain calibration for the V3.6 plant.

Sweeps Kp/Kd/Ki against a battery of scenarios (tilt both ways, a push,
a CG offset, sensor bias) plus +-30 % plant mismatch, and scores each
candidate on: does it stay up, how fast, how tight, how much duty, how
much it drifts.

    python sim/tune.py
"""

import itertools
import json
import math
import os

from model import Plant, Firmware, Sim

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)


def constant_push(tau_nm, dur=0.08):
    """An impulse: someone taps the top deck."""
    def f(t):
        return tau_nm if t < dur else 0.0
    return f


SCENARIOS = [
    ("tilt+3", dict(th0=3.0, push=None, bias=0.3, secs=6)),
    ("tilt-3", dict(th0=-3.0, push=None, bias=0.3, secs=6)),
    ("tilt+8", dict(th0=8.0, push=None, bias=0.3, secs=8)),
    ("push", dict(th0=0.5, push=constant_push(0.06), bias=0.3, secs=8)),
    ("bias1dps", dict(th0=1.0, push=None, bias=1.0, secs=8)),
]

# +-40 % mismatch on the numbers a hobbyist can only estimate
MISMATCH = [
    ("heavy", dict(mass=1.40, cg=1.0, torque=1.0, speed=1.0)),
    ("light", dict(mass=0.70, cg=1.0, torque=1.0, speed=1.0)),
    ("highCG", dict(mass=1.0, cg=1.40, torque=1.0, speed=1.0)),
    ("lowCG", dict(mass=1.0, cg=0.70, torque=1.0, speed=1.0)),
    ("weak", dict(mass=1.0, cg=1.0, torque=0.60, speed=1.0)),
    ("slow", dict(mass=1.0, cg=1.0, torque=1.0, speed=0.60)),
]


def make_plant(mass=1.0, cg=1.0, torque=1.0, speed=1.0):
    p = Plant()
    # scale the body mass and the CG independently, then re-derive
    for i, (m, z, _) in enumerate(p.items):
        p.items[i] = (m * mass, z, _)
    p.m_body *= mass
    p.L *= cg
    p.I_c *= mass * cg ** 2
    p.stall_torque *= torque
    p.no_load_rpm *= speed
    p._derive()
    return p


def run_case(kp, ki, kd, sc, mis=None):
    mis = mis or dict(mass=1.0, cg=1.0, torque=1.0, speed=1.0)
    p = make_plant(**mis)
    fw = Firmware(kp=kp, ki=ki, kd=kd, gyro_bias_dps=sc["bias"])
    s = Sim(p, fw, seed=7)
    s.th = math.radians(sc["th0"])
    s.pitch = sc["th0"]
    return s.run(sc["secs"], disturb=sc["push"])


def score(kp, ki, kd, robust=True):
    total = 0.0
    worst = {}
    cases = [(n, sc, None) for n, sc in SCENARIOS]
    if robust:
        cases += [(f"{SCENARIOS[0][0]}/{m[0]}", SCENARIOS[0][1], m[1])
                  for m in MISMATCH]

    for name, sc, mis in cases:
        r = run_case(kp, ki, kd, sc, mis)
        if r["fell"]:
            total += 1000.0
            worst[name] = "FELL"
            continue
        # drift matters: an IMU-only bot that walks away is unusable
        c = (2.0 * r["settle_time_s"]
             + 40.0 * r["rms_deg"]
             + 4.0 * r["peak_duty"]
             + 12.0 * abs(r["final_v_mps"]))
        total += c
        worst[name] = round(c, 2)
    return total, worst


def main():
    print("=" * 74)
    print(" V3.6 plant:", json.dumps(Plant().report()))
    print("=" * 74)

    best = None
    rows = []
    for kp, kd, ki in itertools.product(
            [0.050, 0.065, 0.080, 0.095, 0.110, 0.125],
            [0.0030, 0.0040, 0.0050, 0.0060, 0.0075],
            [0.05, 0.15, 0.30, 0.60]):
        tot, worst = score(kp, ki, kd)
        rows.append((tot, kp, ki, kd, worst))
        if best is None or tot < best[0]:
            best = (tot, kp, ki, kd, worst)

    rows.sort()
    print("\n top 10 candidates (lower is better)")
    print("   score      Kp      Ki      Kd")
    for tot, kp, ki, kd, worst in rows[:10]:
        print(f"  {tot:8.2f}  {kp:.3f}  {ki:5.2f}  {kd:.5f}")

    tot, kp, ki, kd, worst = best
    print(f"\n chosen: Kp={kp} Ki={ki} Kd={kd}  (score {tot:.2f})")

    # --- detailed report of the winner -----------------------------------
    print("\n per-scenario detail")
    print(f"  {'case':16s} {'fell':6s} {'settle':>7s} {'rms°':>8s} "
          f"{'duty':>6s} {'v_end':>8s} {'x_end':>8s}")
    for name, sc, mis in ([(n, s, None) for n, s in SCENARIOS]
                          + [(f"{SCENARIOS[0][0]}/{m[0]}", SCENARIOS[0][1], m[1])
                             for m in MISMATCH]):
        r = run_case(kp, ki, kd, sc, mis)
        print(f"  {name:16s} {str(r['fell']):6s} {r['settle_time_s']:7.2f} "
              f"{r['rms_deg']:8.3f} {r['peak_duty']:6.2f} "
              f"{r['final_v_mps']:8.3f} {r['final_x_m']:8.3f}")

    with open(os.path.join(OUT, "gains.json"), "w") as f:
        json.dump({"kp": kp, "ki": ki, "kd": kd,
                   "plant": Plant().report(),
                   "score": tot,
                   "top": [{"score": r[0], "kp": r[1], "ki": r[2],
                            "kd": r[3]} for r in rows[:10]]}, f, indent=2)
    print(f"\n wrote {OUT}/gains.json")
    return kp, ki, kd


if __name__ == "__main__":
    main()
