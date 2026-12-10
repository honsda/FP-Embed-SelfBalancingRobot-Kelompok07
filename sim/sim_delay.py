"""Does the current tune reproduce the hardware failure once loop delay is
modelled?  Then: which gains stay stable with that delay?

    python sim_delay.py
"""
import math
import sys

sys.path.insert(0, ".")

from model import Firmware, Sim  # noqa: E402
from tune import make_plant      # noqa: E402


class DelaySim(Sim):
    """Adds a pure transport delay between the controller and the wheels,
    which is what the real loop has (sensor DLPF group delay, I2C polling,
    PWM update, gearbox)."""

    def __init__(self, plant, fw, delay_s=0.0, seed=1):
        super().__init__(plant, fw, seed=seed)
        self.delay_s = delay_s
        self.hist = []

    def run(self, seconds, disturb=None, sp=0.0):
        fw = self.fw
        dt_ctrl = 1.0 / fw.control_hz
        sub = dt_ctrl / self.SUBSTEPS
        imu_per = max(1, fw.imu_hz // fw.control_hz)
        n_delay = max(1, int(round(self.delay_s / dt_ctrl)))
        steps = int(seconds / dt_ctrl)
        self.log = []
        self.hist = [0.0] * n_delay

        for _ in range(steps):
            for _ in range(imu_per):
                self._sense(dt_ctrl / imu_per)

            err = self.pitch - sp
            out = self.ctrl.update(err, self.pitch_rate, dt_ctrl)
            duty_now = self.ctrl.motor_set(out, dt_ctrl)

            duty = self.hist.pop(0)
            self.hist.append(duty_now)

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


def trial(kp, ki, kd, tau, delay_s, kick=0.10, slew=8.0, bias=0.3,
          th0=2.0, push=None, secs=20.0, seed=7):
    p = make_plant()
    fw = Firmware(kp=kp, ki=ki, kd=kd, lpf_tau=tau, motor_kick=kick,
                  motor_slew_per_s=slew, gyro_bias_dps=bias)
    s = DelaySim(p, fw, delay_s=delay_s, seed=seed)
    s.th = math.radians(th0)
    s.pitch = th0
    return s.run(secs, disturb=push)


def show(name, r, delay):
    print(f"  {name:34s} delay={delay*1000:4.0f}ms  fell={str(r['fell']):5s}  "
          f"t_fall={str(r['fall_time_s']):>6s}  rms={r['rms_deg']:7.3f}  "
          f"duty={r['peak_duty']:.2f}  v_end={r['final_v_mps']:+.2f}")


if __name__ == "__main__":
    print("current tune vs loop delay (th0 = 2 deg)")
    for d in (0.0, 0.01, 0.02, 0.03, 0.04, 0.06):
        show("kp=.090 ki=.030 kd=.0060 tau=.35", trial(0.090, 0.030, 0.0060, 0.35, d), d)

    print("\nsame, but with the faster complementary filter (tau = 0.05)")
    for d in (0.0, 0.02, 0.03, 0.04):
        show("tau=.05", trial(0.090, 0.030, 0.0060, 0.05, d), d)
