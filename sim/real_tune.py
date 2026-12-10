"""Realistic loop model: a weak motor (measured ~40 % of the datasheet
model) plus an accelerometer that feels the cart's own acceleration.

For each gain set, report how many of a battery of cases fall.

    python real_tune.py
"""
import math
import sys

sys.path.insert(0, ".")

from model import Firmware, Sim       # noqa: E402
from tune import make_plant           # noqa: E402

G = 9.80665


class RealSim(Sim):
    def __init__(self, plant, fw, delay_s=0.0, acc_scale=1.0, seed=1):
        super().__init__(plant, fw, seed=seed)
        self.delay_s = delay_s
        self.acc_per_duty = (2.0 * plant.stall_torque / plant.r) / \
            (plant.M + plant.m_body) * acc_scale
        self.xdd = 0.0
        self.duty_cmd = 0.0

    def _sense(self, dt_imu):
        fw = self.fw
        th = self.th
        a = self.xdd
        ay = G * math.sin(th) - a * math.cos(th)
        az = G * math.cos(th) + a * math.sin(th)
        ay += self.rng.gauss(0, fw.accel_noise_g) * G
        az += self.rng.gauss(0, fw.accel_noise_g) * G
        gyro = math.degrees(self.thd) + fw.gyro_bias_dps + \
            self.rng.gauss(0, fw.gyro_noise_dps)

        acc_pitch = math.degrees(math.atan2(ay, az))
        alpha = fw.lpf_tau / (fw.lpf_tau + dt_imu)
        self.pitch = alpha * (self.pitch + gyro * dt_imu) + \
            (1 - alpha) * acc_pitch
        self.pitch_rate = gyro

    def _physics(self, duty, dt):
        before = self.xd
        super()._physics(duty, dt)
        self.xdd = (self.xd - before) / dt

    def run(self, seconds, disturb=None, sp=0.0):
        fw = self.fw
        dt_ctrl = 1.0 / fw.control_hz
        sub = dt_ctrl / self.SUBSTEPS
        imu_per = max(1, fw.imu_hz // fw.control_hz)
        n_delay = max(1, int(round(self.delay_s / dt_ctrl)))
        self.log = []
        hist = [0.0] * n_delay
        for _ in range(int(seconds / dt_ctrl)):
            for _ in range(imu_per):
                self._sense(dt_ctrl / imu_per)
            err = self.pitch - sp
            out = self.ctrl.update(err, self.pitch_rate, dt_ctrl)
            duty_now = self.ctrl.motor_set(out, dt_ctrl)
            duty = hist.pop(0)
            hist.append(duty_now)
            for _ in range(self.SUBSTEPS):
                self._physics(duty, sub)
                if disturb is not None:
                    extra = disturb(self.t)
                    if extra:
                        self.thd += extra / self.p.J * sub
                self.t += sub
            self.log.append((self.t, self.th, self.thd, self.pitch,
                             out, duty, self.x, self.xd))
        return self.metrics()


CASES = [("nom", {}, 0.012, 2.0), ("nom-", {}, 0.012, -2.0),
         ("nom25", {}, 0.025, 2.0), ("torque.6", dict(torque=0.6), 0.012, 2.0),
         ("cg1.3", dict(cg=1.3), 0.012, 2.0), ("mass1.3", dict(mass=1.3), 0.012, 2.0)]


def trial(kp, ki, kd, tau, kick, mis, delay, th0, secs=15.0):
    p = make_plant(**mis)
    fw = Firmware(kp=kp, ki=ki, kd=kd, lpf_tau=tau, motor_kick=kick,
                  motor_slew_per_s=8.0, gyro_bias_dps=0.5)
    s = RealSim(p, fw, delay_s=delay, seed=7)
    s.th = math.radians(th0)
    s.pitch = th0
    return s.run(secs)


def score(kp, ki, kd, tau, kick=0.10, verbose=False):
    falls = 0
    rms = 0.0
    duty = 0.0
    for nm, mis, d, th0 in CASES:
        r = trial(kp, ki, kd, tau, kick, mis, d, th0)
        if r["fell"]:
            falls += 1
            if verbose:
                print("      fall:", nm)
        else:
            rms = max(rms, r["rms_deg"])
            duty = max(duty, r["peak_duty"])
    return falls, rms, duty


if __name__ == "__main__":
    print("weak motor (torque scale 0.4) - the measured plant")
    best = []
    for kp in (0.060, 0.075, 0.090, 0.110, 0.130):
        for kd in (0.006, 0.009, 0.012):
            for tau in (0.15, 0.25, 0.35):
                f, rms, duty = score(kp, 0.030, kd, tau)
                best.append((f, rms, kp, kd, tau, duty))
    best.sort()
    print("falls  rms   kp    kd   tau  duty")
    for f, rms, kp, kd, tau, duty in best[:12]:
        print(f"{f:5d} {rms:5.2f} {kp:.3f} {kd:.3f} {tau:.2f} {duty:5.2f}")
    print("\nbest gains, per-case:")
    f, rms, kp, kd, tau, duty = best[0]
    print(f"  kp={kp} kd={kd} tau={tau}")
    score(kp, 0.030, kd, tau, verbose=True)
