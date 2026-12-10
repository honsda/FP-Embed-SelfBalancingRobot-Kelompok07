"""Accelerometer that feels the cart's own acceleration, plus the fix:
subtract the acceleration implied by the duty we just commanded.

The wheels are the only thing that can accelerate the chassis, and we know
exactly what duty we applied, so the leak is observable.

    python sim_leak2.py
"""
import math
import sys

sys.path.insert(0, ".")

from model import Firmware, Sim       # noqa: E402
from tune import make_plant           # noqa: E402

G = 9.80665
# from Plant().report(): 4.82 N per unit duty, 0.3519 kg total
FORCE_PER_DUTY = 4.82
M_TOTAL = 0.3519
ACC_PER_DUTY = FORCE_PER_DUTY / M_TOTAL      # 13.7 m/s^2 per unit duty
ACC_SCALE_ERR = 1.3                          # we over-estimate by 30 %


class LeakSim(Sim):
    def __init__(self, plant, fw, delay_s=0.0, comp=True, still_tau=0.06,
                 gate_g=0.05, gate=True, seed=1):
        super().__init__(plant, fw, seed=seed)
        self.delay_s = delay_s
        self.comp = comp
        self.still_tau = still_tau
        self.gate_g = gate_g
        self.gate_on = gate
        self.xdd = 0.0
        self.duty_cmd = 0.0

    def _sense(self, dt_imu):
        fw = self.fw
        th = self.th
        # what the accelerometer really feels, minus what we think we caused
        a = self.xdd
        if self.comp:
            a -= ACC_SCALE_ERR * ACC_PER_DUTY * self.duty_cmd
        ay = G * math.sin(th) - a * math.cos(th)
        az = G * math.cos(th) + a * math.sin(th)
        ay += self.rng.gauss(0, fw.accel_noise_g) * G
        az += self.rng.gauss(0, fw.accel_noise_g) * G
        gyro = math.degrees(self.thd) + fw.gyro_bias_dps + \
            self.rng.gauss(0, fw.gyro_noise_dps)

        acc_pitch = math.degrees(math.atan2(ay, az))
        rate = gyro

        mag = math.hypot(ay, az) / G
        tau = fw.lpf_tau
        if self.gate_on:
            w = min(max(1.0 - abs(mag - 1.0) / self.gate_g, 0.0), 1.0)
            tau = self.still_tau + (fw.lpf_tau - self.still_tau) * (1.0 - w)

        alpha = tau / (tau + dt_imu)
        self.pitch = alpha * (self.pitch + rate * dt_imu) + \
            (1 - alpha) * acc_pitch
        self.pitch_rate = rate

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
            self.duty_cmd = duty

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


def run(kp, ki, kd, tau, delay=0.015, comp=True, kick=0.10, slew=8.0,
        th0=2.0, mis=None, secs=20.0, bias=0.5, push=None, still=0.06,
        gate=True):
    p = make_plant(**(mis or {}))
    fw = Firmware(kp=kp, ki=ki, kd=kd, lpf_tau=tau, motor_kick=kick,
                  motor_slew_per_s=slew, gyro_bias_dps=bias)
    s = LeakSim(p, fw, delay_s=delay, comp=comp, still_tau=still, seed=7,
                gate=gate)
    s.th = math.radians(th0)
    s.pitch = th0
    return s.run(secs, disturb=push)


def show(tag, r):
    print(f"  {tag:42s} fell={str(r['fell']):5s} rms={r['rms_deg']:7.2f} "
          f"duty={r['peak_duty']:.2f} x_end={r['final_x_m']:+7.2f} "
          f"v_end={r['final_v_mps']:+.2f}")


if __name__ == "__main__":
    print("no compensation (control action leaks into the tilt estimate):")
    show("kp.090 kd.0060 tau.35", run(0.090, 0.030, 0.0060, 0.35, comp=False))
    print("\nwith command compensation:")
    for tau in (0.35, 0.20, 0.10, 0.06):
        show(f"tau={tau:.2f}", run(0.090, 0.030, 0.0060, tau))
    print()
    for kp, kd in ((0.090, 0.0060), (0.070, 0.0060), (0.055, 0.0060),
                   (0.055, 0.0090), (0.045, 0.0090)):
        show(f"kp={kp:.3f} kd={kd:.4f} tau=.10",
             run(kp, 0.030, kd, 0.10))
