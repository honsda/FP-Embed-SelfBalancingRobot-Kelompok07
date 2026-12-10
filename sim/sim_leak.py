"""The accelerometer measures specific force, so while the wheels are
accelerating the tilt estimate is dragged by atan(a/g).  This is what the
ideal model in model.py leaves out.  Add it and see which gains survive.

    python sim_leak.py
"""
import math
import sys

sys.path.insert(0, ".")

from model import Firmware, Sim       # noqa: E402
from tune import make_plant           # noqa: E402

G = 9.80665


class LeakSim(Sim):
    """Sim with (a) transport delay and (b) a realistic accelerometer that
    also feels the cart's linear acceleration.

    gate=True turns on the proposal: only trust the accelerometer while the
    specific force is close to 1 g, i.e. while the robot is quasi-static.
    """

    def __init__(self, plant, fw, delay_s=0.0, gate=False, still_tau=0.05,
                 gate_g=0.12, seed=1):
        super().__init__(plant, fw, seed=seed)
        self.delay_s = delay_s
        self.gate = gate
        self.still_tau = still_tau
        self.gate_g = gate_g
        self.xdd = 0.0
        self.log_xdd = []

    def _sense(self, dt_imu):
        fw = self.fw
        th = self.th
        ay = G * math.sin(th) - self.xdd * math.cos(th)
        az = G * math.cos(th) + self.xdd * math.sin(th)
        ax = self.rng.gauss(0, fw.accel_noise_g) * G
        ay += self.rng.gauss(0, fw.accel_noise_g) * G
        az += self.rng.gauss(0, fw.accel_noise_g) * G
        gyro = math.degrees(self.thd) + fw.gyro_bias_dps + \
            self.rng.gauss(0, fw.gyro_noise_dps)

        acc_pitch = math.degrees(math.atan2(ay, az))
        rate = gyro

        mag = math.sqrt(ax * ax + ay * ay + az * az) / G
        tau = fw.lpf_tau
        if self.gate:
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


def run(kp, ki, kd, tau, delay=0.015, gate=False, still=0.05,
        kick=0.10, slew=8.0, th0=2.0, mis=None, secs=20.0, bias=0.5, push=None):
    p = make_plant(**(mis or {}))
    fw = Firmware(kp=kp, ki=ki, kd=kd, lpf_tau=tau, motor_kick=kick,
                  motor_slew_per_s=slew, gyro_bias_dps=bias)
    s = LeakSim(p, fw, delay_s=delay, gate=gate, still_tau=still, seed=7)
    s.th = math.radians(th0)
    s.pitch = th0
    return s.run(secs, disturb=push)


def show(tag, r):
    print(f"  {tag:38s} fell={str(r['fell']):5s} rms={r['rms_deg']:7.2f} "
          f"duty={r['peak_duty']:.2f} x_end={r['final_x_m']:+6.2f} "
          f"v_end={r['final_v_mps']:+.2f}")


if __name__ == "__main__":
    print("accelerometer leakage on (impossible in the ideal sim)")
    show("now  kp.090 kd.0060 tau.35 delay15", run(0.090, 0.030, 0.0060, 0.35))
    show("now  + gate", run(0.090, 0.030, 0.0060, 0.35, gate=True))
    print()
    for tau in (0.35, 0.20, 0.10, 0.05):
        show(f"gate kp.090 kd.0060 tau{tau:4.2f}", run(0.090, 0.030, 0.0060, tau, gate=True))
    print()
    for kp in (0.055, 0.070, 0.090):
        for kd in (0.0060, 0.0090):
            show(f"gate kp{kp:.3f} kd{kd:.4f} tau.10",
                 run(kp, 0.030, kd, 0.10, gate=True))
