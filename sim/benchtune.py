"""Pick gains that survive the real loop: delay, plant mismatch, and the
motor's sticking behaviour. Usage: python benchtune.py
"""
import itertools
import math
import sys

sys.path.insert(0, ".")

from model import Firmware                      # noqa: E402
from sim_delay import DelaySim                  # noqa: E402
from tune import make_plant                     # noqa: E402


def run(kp, ki, kd, tau, kick, slew, delay, th0, mis=None, push=None,
        secs=12.0, bias=0.5, seed=7):
    p = make_plant(**(mis or {}))
    fw = Firmware(kp=kp, ki=ki, kd=kd, lpf_tau=tau, motor_kick=kick,
                  motor_slew_per_s=slew, gyro_bias_dps=bias)
    s = DelaySim(p, fw, delay_s=delay, seed=seed)
    s.th = math.radians(th0)
    s.pitch = th0
    return s.run(secs, disturb=push), s


def impulse(nm, dur=0.08):
    return lambda t: nm if t < dur else 0.0


MIS = [dict(mass=1.0), dict(mass=1.4), dict(mass=0.7),
       dict(cg=1.3), dict(torque=0.7)]


def evaluate(kp, ki, kd, tau, kick, slew):
    falls = 0
    settle = []
    peak = 0.0
    drift = 0.0
    # small tilt both ways + a tap, at three loop delays, worst-case plant
    for th0, push in ((2.0, None), (-2.0, None), (0.6, impulse(0.04))):
        for d in (0.0, 0.012, 0.025):
            for mis in MIS:
                r, _ = run(kp, ki, kd, tau, kick, slew, d, th0, mis,
                           push, secs=12.0)
                if r["fell"]:
                    falls += 1
                else:
                    settle.append(r["settle_time_s"])
                    peak = max(peak, r["peak_duty"])
                    drift = max(drift, abs(r["final_v_mps"]))
    # resting limit cycle: start dead upright, no disturbance
    r, s = run(kp, ki, kd, tau, kick, slew, 0.010, 0.10, None, None,
               secs=10.0)
    th = [math.degrees(x[1]) for x in s.log[-1500:]]
    buzz = (max(th) - min(th)) if not r["fell"] else 99.0
    return falls, (sum(settle) / len(settle) if settle else 99), peak, drift, buzz


if __name__ == "__main__":
    grid = list(itertools.product(
        (0.045, 0.055, 0.070),        # kp
        (0.006, 0.009, 0.012),        # kd
        (0.05, 0.10),                 # tau
        (0.05, 0.08),                 # kick
        (5.0, 8.0)))                  # slew
    rows = []
    for kp, kd, tau, kick, slew in grid:
        f, st, pk, dr, bz = evaluate(kp, 0.030, kd, tau, kick, slew)
        rows.append((f, st, bz, dr, pk, kp, kd, tau, kick, slew))
    rows.sort()
    print("falls settle buzz drift peak |  kp    kd   tau  kick slew")
    for r in rows[:14]:
        print(f"{r[0]:5d} {r[1]:6.2f} {r[2]:5.2f} {r[3]:5.2f} {r[4]:5.2f}"
              f" | {r[5]:.3f} {r[6]:.3f} {r[7]:.2f} {r[8]:.2f} {r[9]:.0f}")
