"""
BalanceBot V3.6 — plant + firmware model, for offline tuning.

Everything here is derived from Spesifikasi_Mekanik_BalanceBot_V3_6.pdf
(the FINAL mechanical configuration), not from cad/params.py, which still
describes the older 42 mm-wheel two-tier chassis.

    coordinate system (per the PDF datum)
        X  along the wheel axle      (roll axis)
        Y  front-back                (BALANCE axis - this is the one we use)
        Z  vertical, 0 at the axle

Plant: planar 2-DOF inverted pendulum on a driven wheel pair, with wheel
inertia and gearbox-reflected rotor inertia kept explicit.

    (M + m) x'' + m L th''  = tau / r          (cart / wheel axis)
    m L x'' + J th''        = m g L th         (body about the axle)
    M = m_wheels + J_w/r^2 + 2 G^2 J_rotor/r^2
    J = m L^2 + I_c

Firmware model: a line-for-line port of
    Pid::update()        include/pid.h
    Motor::set/writeDuty src/motor.cpp   (deadband, kick, slew limit)
    complementary filter src/imu.cpp
at the same rates the real thing runs (500 Hz IMU, 250 Hz control).
"""

from dataclasses import dataclass, field, asdict
import math

G = 9.80665


# ---------------------------------------------------------------------------
#  MECHANICAL PARAMETERS  (from the V3.6 PDF)
# ---------------------------------------------------------------------------
@dataclass
class Plant:
    # --- wheels (PDF p.3: "roda karet asli berdiameter 65, tebal 25,
    #     massa 30 g per roda") ---
    wheel_d: float = 0.065
    wheel_mass: float = 0.030          # each
    # --- TT yellow gearbox (PDF p.3: badan 70 x 22 x 18.5, 1:48) ---
    motor_mass: float = 0.030          # each, gearbox + rotor
    gear_ratio: float = 48.0
    rotor_inertia: float = 4.0e-8      # kg m^2, 130-size armature (estimate)
    # --- motor authority. TT yellow @ 6 V: ~0.8 kg.cm stall, ~220 rpm
    #     no-load at the output shaft. ---
    stall_torque: float = 0.0784       # N.m per motor at the output shaft
    no_load_rpm: float = 220.0
    # --- printed frame. PDF p.5: 12 parts, 122.991 cm^3 solid = 152.5 g
    #     if it were solid.  Printed with 4 walls at 30 % gyroid the three
    #     plates come out at ~60 % of solid (0.744 g/cm^3); the spacers are
    #     printed 100 % so they keep the full 1.24 g/cm^3.  They are split
    #     into the individual parts below because each has its own height.
    hardware_mass: float = 0.050       # PDF p.6: 4 x M3 rod 140 mm, 8 nuts,
                                       # 8 washers, 4 motor bolts, 2 sensor
                                       # and 2 switch bolts, velcro + ties
    wiring_mass: float = 0.010         # jumpers, headers, solder, XT30
    # --- electronics (PDF p.4, dimensions only; masses are estimates) ---
    esp32_mass: float = 0.010
    buck_mass: float = 0.012
    imu_mass: float = 0.003
    drv_mass: float = 0.003
    switch_mass: float = 0.005
    # Ovonic 2S, 64 x 16.5 x 13 mm (PDF p.4).  The PDF gives no mass; 14 cm^3
    # of LiPo at ~2 g/cm^3 plus leads is 33-38 g, so 35 g is used.  This is
    # the single most uncertain number in the budget: +25 g moves the CG by
    # about 5 mm, which the gain sweep covers explicitly.
    battery_mass: float = 0.035

    # --- derived at construction ---
    r: float = field(init=False)
    m_body: float = field(init=False)   # body mass (everything but wheels)
    L: float = field(init=False)        # axle -> body CG
    I_c: float = field(init=False)      # body inertia about its own CG
    M: float = field(init=False)        # cart equivalent mass
    J: float = field(init=False)
    A: float = field(init=False)        # th'' = A th - B u
    B: float = field(init=False)
    F_max: float = field(init=False)    # N of ground force per unit duty
    k_v: float = field(init=False)      # N per (m/s), torque-speed droop
    v_nl: float = field(init=False)

    def __post_init__(self):
        self.r = self.wheel_d / 2.0
        self._mass_budget()
        self._derive()

    # -- mass budget, z measured from the axle -----------------------------
    def _mass_budget(self):
        """Every z comes from the CAD datum in PDF p.2:

        wheel axle Z = 0; base plate -15..-11; middle deck 65..69; top deck
        107..111; wheel radius 32.5 (floor at -32.5).  Motor body is 70 mm
        long with the shaft 11 mm from its lower end, so it spans -11..+59
        and its CG sits at +24.  MPU/DRV ride on 8 mm risers on the base, the
        ESP32 on 10 mm rails and the LM2596 on 4 mm standoffs on the middle
        deck, the battery in a 3 mm cradle on the top deck (PDF p.3/p.4).
        """
        # (mass kg, z m, label)
        self.items = [
            (self.motor_mass, 0.024, "TT motor x1"),
            (self.motor_mass, 0.024, "TT motor x1"),
            (0.0271, -0.006, "base plate (36.4 cm3)"),
            (0.0253, 0.0672, "electronics deck (34.0 cm3)"),
            (0.0189, 0.109, "battery deck (25.4 cm3)"),
            (0.0207, 0.027, "spacer 76 x4"),
            (0.0103, 0.088, "spacer 38 x4"),
            (0.0016, 0.074, "switch bracket"),
            (self.esp32_mass, 0.088, "ESP32-S3"),
            (self.buck_mass, 0.079, "LM2596"),
            (self.imu_mass, 0.003, "MPU6050"),
            (self.drv_mass, 0.003, "DRV8833"),
            (self.switch_mass, 0.074, "KC011 switch"),
            (self.battery_mass, 0.1205, "LiPo 2S"),
            (self.hardware_mass, 0.052, "M3 hardware"),
            (self.wiring_mass, 0.060, "wiring"),
        ]
        self.m_body = sum(m for m, _, _ in self.items)
        z_cg = sum(m * z for m, z, _ in self.items) / self.m_body
        # body inertia about its own CG (point-mass sum; component
        # self-inertia is <5 % here and folded into the 1.15 factor)
        i_c = sum(m * (z - z_cg) ** 2 for m, z, _ in self.items)
        self.L = z_cg
        self.I_c = i_c * 1.15

    def _derive(self):
        J_w = 2.0 * 0.5 * self.wheel_mass * self.r ** 2
        J_rotor = 2.0 * self.gear_ratio ** 2 * self.rotor_inertia
        self.M = (2.0 * self.wheel_mass
                  + J_w / self.r ** 2
                  + J_rotor / self.r ** 2)
        self.J = self.m_body * self.L ** 2 + self.I_c
        D = (self.M + self.m_body) * self.J - (self.m_body * self.L) ** 2
        self.A = (self.M + self.m_body) * self.m_body * G * self.L / D
        self.B = self.m_body * self.L / D
        self.F_max = 2.0 * self.stall_torque / self.r
        self.v_nl = self.no_load_rpm * 2.0 * math.pi / 60.0 * self.r
        self.k_v = self.F_max / self.v_nl

    # -- reporting ---------------------------------------------------------
    def report(self):
        f_p = math.sqrt(max(self.A, 0.0)) / (2 * math.pi)
        kp_min = self.A / (self.B * self.F_max)     # duty per rad
        return {
            "mass_total_kg": round(self.m_body + 2 * self.wheel_mass, 4),
            "cg_above_axle_mm": round(self.L * 1e3, 1),
            "cg_above_floor_mm": round((self.L + self.r) * 1e3, 1),
            "body_inertia_kgm2": round(self.I_c, 6),
            "cart_mass_M_kg": round(self.M, 4),
            "unstable_pole_rad_s": round(math.sqrt(max(self.A, 0.0)), 2),
            "unstable_pole_Hz": round(f_p, 2),
            "force_per_duty_N": round(self.F_max, 2),
            "droop_N_per_mps": round(self.k_v, 2),
            "kp_min_duty_per_deg": round(kp_min * math.pi / 180.0, 4),
            "A": round(self.A, 2), "B": round(self.B, 2),
        }


# ---------------------------------------------------------------------------
#  FIRMWARE MODEL
# ---------------------------------------------------------------------------
@dataclass
class Firmware:
    # --- config.h ---
    control_hz: int = 250
    imu_hz: int = 500
    kp: float = 0.090
    ki: float = 0.150
    kd: float = 0.0060
    i_limit: float = 0.15
    d_lpf_hz: float = 10.0
    motor_deadband: float = 0.03
    motor_kick: float = 0.10
    motor_slew_per_s: float = 8.0
    lpf_tau: float = 0.35
    # --- measurement model ---
    axis_y: bool = True            # IMU_BALANCE_AXIS_Y
    pitch_sign: float = 1.0        # IMU_PITCH_SIGN
    gyro_noise_dps: float = 0.04   # MPU6050 noise density, rms per sample
    accel_noise_g: float = 0.002
    gyro_bias_dps: float = 0.0     # residual after calibration
    # Pre-fix firmware used  out = Kp*(sp-pitch) - Kd*rate, which is exactly
    # -1x the corrected law. Set True to reproduce the shipped behaviour.
    negate_out: bool = False

    def duty(self, throttle: float) -> float:
        """Motor::writeDuty — deadband + stiction kick."""
        mag = abs(throttle)
        if mag < self.motor_deadband:
            return 0.0
        d = self.motor_kick + (mag - self.motor_deadband) * \
            (1.0 - self.motor_kick) / (1.0 - self.motor_deadband)
        return math.copysign(min(max(d, 0.0), 1.0), throttle)


class Controller:
    """Pid::update() ported exactly, including the anti-windup gate."""

    def __init__(self, fw: Firmware):
        self.fw = fw
        self.reset()

    def reset(self):
        self.i = 0.0
        self.d_state = 0.0
        self.p = self.d = 0.0
        self.duty_out = 0.0        # Motor::_out (slewed)

    def update(self, err, rate, dt):
        """err = pitch - setpoint, rate = pitch rate.  Both positive when
        the robot is falling forward, so both drive the wheels forward."""
        fw = self.fw
        self.p = fw.kp * err

        alpha = 1.0
        if fw.d_lpf_hz > 0 and dt > 0:
            # One-pole. alpha must RISE with d_lpf_hz; the old
            # 1/(1+2*pi*f*dt) form was inverted and pinned the cutoff near
            # 26-40 Hz whatever the setting, so it never actually filtered.
            alpha = 1.0 - math.exp(-2 * math.pi * fw.d_lpf_hz * dt)
        self.d_state += alpha * (rate - self.d_state)
        self.d = fw.kd * self.d_state

        raw = self.p + self.i + self.d
        pushing_up = (raw < 1.0) or (err < 0.0)
        pushing_down = (raw > -1.0) or (err > 0.0)
        if pushing_up and pushing_down:
            self.i = min(max(self.i + fw.ki * err * dt, -fw.i_limit),
                         fw.i_limit)

        out = min(max(self.p + self.i + self.d, -1.0), 1.0)
        return -out if self.fw.negate_out else out

    def motor_set(self, throttle, dt):
        """Motor::set — slew limit, then writeDuty."""
        if dt <= 0 or dt > 0.1:
            dt = 0.001
        max_step = self.fw.motor_slew_per_s * dt
        delta = min(max(throttle - self.duty_out, -max_step), max_step)
        self.duty_out += delta
        return self.fw.duty(self.duty_out)


# ---------------------------------------------------------------------------
#  SIMULATION
# ---------------------------------------------------------------------------
class Sim:
    """Semi-implicit integrator at 4 kHz; firmware clocks at 500/250 Hz."""

    SUBSTEPS = 16          # 250 Hz control / 16 -> 4 kHz physics

    def __init__(self, plant: Plant, fw: Firmware, seed=1):
        import random
        self.p = plant
        self.fw = fw
        self.ctrl = Controller(fw)
        self.rng = random.Random(seed)

        # state
        self.th = 0.0      # body angle from upright, + = forward lean
        self.thd = 0.0
        self.x = 0.0
        self.xd = 0.0
        self.t = 0.0

        # estimator
        self.pitch = 0.0
        self.pitch_rate = 0.0
        self.latency_buf = []
        self.log = []

    # -- sensor ----------------------------------------------------------
    def _sense(self, dt_imu):
        fw = self.fw
        # accelerometer: gravity projected on the sensor axes.  Body tilted
        # forward by th -> a_y = +g sin th, a_z = +g cos th.
        th = self.th
        ay = G * math.sin(th) + self.rng.gauss(0, fw.accel_noise_g) * G
        az = G * math.cos(th) + self.rng.gauss(0, fw.accel_noise_g) * G
        ax = self.rng.gauss(0, fw.accel_noise_g) * G
        gyro = math.degrees(self.thd) + fw.gyro_bias_dps + \
            self.rng.gauss(0, fw.gyro_noise_dps)

        # --- axis selection, mirroring axisTilt() in src/imu.cpp ---
        if fw.axis_y:
            acc_pitch = math.degrees(math.atan2(ay, az))
            rate = gyro
        else:
            # the X pair on a Y-forward chassis sees the roll axis:
            # this is the bug being reproduced.
            acc_pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
            rate = 0.0
        acc_pitch *= fw.pitch_sign
        rate *= fw.pitch_sign

        alpha = fw.lpf_tau / (fw.lpf_tau + dt_imu)
        self.pitch = alpha * (self.pitch + rate * dt_imu) + \
            (1 - alpha) * acc_pitch
        self.pitch_rate = rate

    # -- physics ---------------------------------------------------------
    def _physics(self, duty, dt):
        p = self.p
        # torque-speed droop, per direction; coasting gives no torque.
        # Both sides must be linear velocity: v_nl is the no-load ground
        # speed, so the ratio is |xd| / v_nl (not the angular pair).
        droop = 1.0 - abs(self.xd) / p.v_nl if abs(self.xd) < p.v_nl else 0.0
        tau = 2.0 * p.stall_torque * duty * droop
        u = tau / p.r                      # ground force

        # linearised 2-DOF:  [M+m  mL ; mL  J] [xd'] = [u ; m g L th]
        #                                     [th']     [m g L th]
        a11, a12 = p.M + p.m_body, p.m_body * p.L
        a21, a22 = p.m_body * p.L, p.J
        b1 = u
        b2 = p.m_body * G * p.L * self.th
        det = a11 * a22 - a12 * a21
        xdd = (a22 * b1 - a12 * b2) / det
        thdd = (a11 * b2 - a21 * b1) / det

        # viscous + coulomb friction at the axle (polymer gears are sticky)
        fric = 0.02 * self.xd + 0.02 * math.copysign(1.0, self.xd)
        xdd -= fric / (p.M + p.m_body)

        self.xd += xdd * dt
        self.x += self.xd * dt
        self.thd += thdd * dt
        self.th += self.thd * dt

    # -- main loop -------------------------------------------------------
    def run(self, seconds, disturb=None, sp=0.0):
        """disturb(t) -> extra body torque [N.m] (a push)."""
        fw = self.fw
        dt_ctrl = 1.0 / fw.control_hz
        sub = dt_ctrl / self.SUBSTEPS
        imu_every = max(1, fw.control_hz // fw.imu_hz)   # 500 Hz -> every 0
        # IMU runs faster than control: sample twice per control tick
        imu_samples_per_ctrl = max(1, fw.imu_hz // fw.control_hz)

        steps = int(seconds / dt_ctrl)
        self.log = []
        for k in range(steps):
            # --- IMU at 500 Hz (2 samples per 4 ms tick) ---
            for _ in range(imu_samples_per_ctrl):
                self._sense(dt_ctrl / imu_samples_per_ctrl)

            # --- control at 250 Hz ---
            err = self.pitch - sp
            out = self.ctrl.update(err, self.pitch_rate, dt_ctrl)
            duty = self.ctrl.motor_set(out, dt_ctrl)

            # --- physics ---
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

    def metrics(self):
        if not self.log:
            return {}
        th = [abs(r[1]) for r in self.log]
        fall = max(th) > math.radians(45.0)
        t_fall = next((r[0] for r in self.log if abs(r[1]) > math.radians(45)),
                      None)
        tail = self.log[len(self.log) // 2:]
        rms = math.degrees(math.sqrt(
            sum(r[1] ** 2 for r in tail) / len(tail)))
        peak_duty = max(abs(r[5]) for r in self.log)
        # settling: last time |th| leaves 1 deg
        settle = 0.0
        for r in self.log:
            if abs(math.degrees(r[1])) > 1.0:
                settle = r[0]
        return {
            "fell": fall,
            "fall_time_s": t_fall,
            "settle_time_s": round(settle, 2),
            "rms_deg": round(rms, 3),
            "peak_duty": round(peak_duty, 3),
            "final_pitch_deg": round(math.degrees(self.log[-1][1]), 3),
            "final_x_m": round(self.log[-1][6], 3),
            "final_v_mps": round(self.log[-1][7], 3),
        }


def sp_deg(row):
    return 0.0
