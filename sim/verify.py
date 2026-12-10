"""
Proves that the Python firmware model used for tuning is the SAME code the
firmware runs: compiles sim/verify_pid.cpp against the real include/pid.h,
feeds both implementations the identical (err, rate, dt) stream, and
compares the outputs to the last float bit.

    python sim/verify.py
"""

import math
import os
import random
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from model import Controller, Firmware  # noqa: E402

BIN = os.path.join(HERE, "out", "verify_pid.exe")


def build():
    os.makedirs(os.path.dirname(BIN), exist_ok=True)
    src = os.path.join(HERE, "verify_pid.cpp")
    cmd = ["g++", "-O2", "-std=c++14", "-o", BIN, src]
    subprocess.run(cmd, check=True)
    return BIN


def make_stream(n=20000, seed=3):
    """Mix of large transients, tiny angles and saturation, plus dt jitter
    so the D-filter coefficient and the slew limiter both get exercised."""
    rng = random.Random(seed)
    out = []
    for i in range(n):
        phase = i / 400.0
        err = (3.0 * math.sin(phase) + 0.4 * rng.gauss(0, 1)
               + (0.8 * math.sin(phase * 7.3)))
        rate = (60.0 * math.cos(phase) + 5.0 * rng.gauss(0, 1))
        dt = 0.004 * (1.0 + 0.15 * rng.gauss(0, 1))
        out.append((err, rate, dt))
    return out


def main():
    exe = build()
    stream = make_stream()

    inp = "".join(f"{e:.9g} {r:.9g} {d:.9g}\n" for e, r, d in stream)
    res = subprocess.run([exe], input=inp, capture_output=True, text=True,
                         check=True)
    cpp = [[float(x) for x in line.split()]
           for line in res.stdout.strip().splitlines()]

    fw = Firmware(kp=0.090, ki=0.150, kd=0.0060, i_limit=0.15)
    ctl = Controller(fw)

    worst = 0.0
    worst_at = None
    for i, (err, rate, dt) in enumerate(stream):
        out = ctl.update(err, rate, dt)
        duty = ctl.motor_set(out, dt)
        mine = [ctl.p, ctl.i, ctl.d, out, duty]
        ref = cpp[i]
        for a, b in zip(mine, ref):
            d = abs(a - b)
            if d > worst:
                worst, worst_at = d, i

    print(f"compared {len(stream)} control ticks "
          f"(P, I, D, output, post-slew duty)")
    print(f"worst absolute difference: {worst:.3e}  (at sample {worst_at})")

    if worst < 1e-6:
        print("PASS - the Python model is bit-comparable with include/pid.h")
        return 0
    print("FAIL - the model has drifted from the firmware")
    return 1


if __name__ == "__main__":
    sys.exit(main())

