"""Reproduce the hardware runs in the simulator, then look for better
gains. Usage: python sim_compare.py [tau]"""
import math
import sys

from model import Firmware, Sim, Plant

sys.path.insert(0, ".")
from tune import make_plant  # noqa: E402


def run(kp, ki, kd, tau=0.35, kick=0.10, slew=8.0, bias=0.3, th0=2.0,
        push=None, secs=20.0, seed=7):
    p = make_plant()
    fw = Firmware(kp=kp, ki=ki, kd=kd, lpf_tau=tau, motor_kick=kick,
                  motor_slew_per_s=slew, gyro_bias_dps=bias)
    s = Sim(p, fw, seed=seed)
    s.th = math.radians(th0)
    s.pitch = th0
    r = s.run(secs, disturb=push)
    return r, s


def describe(name, r, s, secs):
    th = [math.degrees(x[1]) for x in s.log]
    duty = [abs(x[5]) for x in s.log]
    out = [x[4] for x in s.log]
    # zero crossings of theta over the first 12 s
    zc = sum(1 for k in range(1, min(len(th), 12 * 250))
             if th[k-1] * th[k] < 0)
    print(f"  {name:22s} fell={str(r['fell']):5s} "
          f"t_fall={r['fall_time_s']}  rms={r['rms_deg']:6.2f}  "
          f"peak_duty={r['peak_duty']:.2f}  zc={zc}  "
          f"v_end={r['final_v_mps']:+.2f}")


def tap(nm, dur=0.08):
    return lambda t: nm if t < dur else 0.0


if __name__ == "__main__":
    print("current firmware: kp=0.090 ki=0.030 kd=0.0060 tau=0.35")
    for th0, push in ((2.0, None), (5.0, None), (0.5, tap(0.05)),
                      (1.0, None)):
        r, s = run(0.090, 0.030, 0.0060, th0=th0, push=push, secs=25)
        describe(f"th0={th0} push={push is not None}", r, s, 25)
