"""
Generate the report figures in assets/ (block diagram, wiring schematic,
Serial Plotter capture).

    python tools/make_assets.py

Only matplotlib + numpy are required; the Serial Plotter figure imports the
plant model in sim/ and feeds it the current include/config.h gains. The
sim's sensor model is still the old axis convention, so that figure is an
illustration, not a validation of the robot's tuning.
"""

import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, "assets")
os.makedirs(OUT, exist_ok=True)

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9,
    "figure.dpi": 150,
    "savefig.dpi": 150,
    "axes.edgecolor": "#333333",
})

# palette
BLUE = "#dce9f7"
BLUE_E = "#2c6fbb"
GREEN = "#dff0e2"
GREEN_E = "#2e7d32"
ORANGE = "#fdebd0"
ORANGE_E = "#c77c1c"
RED = "#f9dcdc"
RED_E = "#b03a2e"
GREY = "#eceff1"
GREY_E = "#546e7a"
WHITE = "#ffffff"


# ---------------------------------------------------------------------------
def box(ax, x, y, w, h, text, fc=WHITE, ec="#333333", fs=8.5, weight="normal",
        lw=1.1, rounding=0.06, z=2):
    p = FancyBboxPatch((x, y), w, h,
                       boxstyle=f"round,pad=0.02,rounding_size={rounding}",
                       facecolor=fc, edgecolor=ec, linewidth=lw, zorder=z)
    ax.add_patch(p)
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center",
            fontsize=fs, fontweight=weight, zorder=z + 1, linespacing=1.25)
    return p


def arrow(ax, x1, y1, x2, y2, text=None, fs=7.2, color="#37474f",
          style="-|>", lw=1.2, ls="-", rad=0.0, tx=None, ty=None,
          tcolor=None, ha="center", va="center"):
    a = FancyArrowPatch((x1, y1), (x2, y2),
                        arrowstyle=style, mutation_scale=11,
                        linewidth=lw, linestyle=ls, color=color,
                        connectionstyle=f"arc3,rad={rad}", zorder=3,
                        shrinkA=1, shrinkB=1)
    ax.add_patch(a)
    if text:
        ax.text(tx if tx is not None else (x1 + x2) / 2,
                ty if ty is not None else (y1 + y2) / 2,
                text, fontsize=fs, color=tcolor or color, ha=ha, va=va,
                zorder=4,
                bbox=dict(boxstyle="round,pad=0.16", fc="white", ec="none",
                          alpha=0.85))


def wire(ax, pts, color="#37474f", lw=1.2, z=2, ls="-"):
    ax.plot([p[0] for p in pts], [p[1] for p in pts],
            color=color, lw=lw, zorder=z, solid_capstyle="round",
            linestyle=ls)


# ---------------------------------------------------------------------------
def block_diagram():
    fig, ax = plt.subplots(figsize=(15.4, 8.4))
    ax.set_xlim(0, 15.4)
    ax.set_ylim(0, 8.4)
    ax.axis("off")

    ax.text(7.7, 8.18, "Diagram Blok Sistem BalanceBot V3.6",
            ha="center", va="top", fontsize=15, fontweight="bold")

    # --- power column -----------------------------------------------------
    box(ax, 0.35, 6.55, 2.60, 0.90, "Baterai LiPo 2S\n7.4 V (8.4 V penuh)",
        fc=ORANGE, ec=ORANGE_E, fs=8.4, weight="bold")
    box(ax, 0.35, 5.45, 2.60, 0.70, "Fuse 5–10 A + saklar",
        fc=ORANGE, ec=ORANGE_E, fs=8.0)
    box(ax, 0.35, 3.95, 2.60, 0.80, "Buck A → 5.0 V\n(≥ 1 A)",
        fc=ORANGE, ec=ORANGE_E, fs=8.0)
    box(ax, 0.35, 2.55, 2.60, 0.80, "Buck B → 6.0 V\n(≥ 3 A)",
        fc=ORANGE, ec=ORANGE_E, fs=8.0)

    arrow(ax, 1.65, 6.55, 1.65, 6.15, "+", fs=8.5, tx=1.85, ty=6.35)
    arrow(ax, 1.15, 5.45, 1.15, 4.75)
    arrow(ax, 2.15, 5.45, 2.15, 3.35)

    # --- MPU6050 ----------------------------------------------------------
    box(ax, 3.45, 5.55, 2.60, 1.25,
        "MPU6050 (GY-521)\nIMU 6-sumbu\nakselerometer + giroskop",
        fc=RED, ec=RED_E, fs=8.3, weight="bold")

    # --- ESP32 ------------------------------------------------------------
    box(ax, 6.55, 1.45, 4.00, 6.00, "", fc=BLUE, ec=BLUE_E, lw=1.8,
        rounding=0.10)
    ax.text(8.55, 7.16, "ESP32-S3 DevKitC-1", ha="center", va="center",
            fontsize=11.5, fontweight="bold", color="#173d66", zorder=4)
    ax.text(8.55, 6.92, "240 MHz · 320 KB RAM · 8 MB flash",
            ha="center", va="center", fontsize=7.2, color="#173d66", zorder=4)

    box(ax, 6.75, 5.90, 3.60, 0.90,
        "Core 1 — imu task (prio 6)\n500 Hz target · ≈376 Hz polling\nI2C burst + complementary filter",
        fc=GREEN, ec=GREEN_E, fs=7.4)
    box(ax, 6.75, 4.75, 3.60, 0.80,
        "Core 0 — control task (prio 20, 250 Hz)\nPID sudut + redaman yaw → PWM",
        fc=GREEN, ec=GREEN_E, fs=7.8)
    box(ax, 6.75, 2.15, 3.60, 1.55,
        "loop() / housekeeping (prio 1, 25 Hz)\ntelemetri serial · web server · Wi-Fi AP\n"
        "NVS + LittleFS · snapshot antar-core",
        fc=GREY, ec=GREY_E, fs=7.8)
    box(ax, 6.75, 1.57, 3.60, 0.42,
        "NVS: trim + gain   ·   LittleFS: trace.csv",
        fc=GREY, ec=GREY_E, fs=6.8)
    arrow(ax, 8.55, 5.90, 8.55, 5.55, "pitch, rate", fs=7.2)
    ax.annotate("", xy=(8.55, 3.72), xytext=(8.55, 4.73),
                arrowprops=dict(arrowstyle="<|-|>", lw=1.0,
                                color="#546e7a", mutation_scale=9))
    ax.text(8.68, 4.22, "state", fontsize=7.0, color="#546e7a",
            ha="left", va="center")

    # --- links ------------------------------------------------------------
    arrow(ax, 6.05, 6.45, 6.55, 6.45, "I2C", fs=6.9, tx=6.30, ty=6.60)
    arrow(ax, 6.05, 6.05, 6.55, 6.05, "INT (ops.)", fs=6.5, tx=6.30, ty=5.86,
          ls="--", color="#78909c")
    ax.text(4.75, 5.38, "SDA GPIO8 · SCL GPIO9 · INT GPIO10 (opsional)",
            fontsize=6.4, color="#7f1d1d", ha="center", va="center")
    ax.text(4.75, 5.18, "tanpa INT: polling ≈376 Hz",
            fontsize=6.4, color="#546e7a", ha="center", va="center")

    wire(ax, [(2.95, 4.35), (6.15, 4.35), (6.15, 1.70), (6.55, 1.70)])
    ax.annotate("", xy=(6.55, 1.70), xytext=(6.40, 1.70),
                arrowprops=dict(arrowstyle="-|>", lw=1.2, color="#37474f",
                                mutation_scale=11))
    ax.text(4.55, 4.52, "5 V ke pin 5V", fontsize=7.2, ha="center")
    wire(ax, [(2.95, 2.95), (3.20, 2.95), (3.20, 0.95),
              (12.25, 0.95), (12.25, 2.00)], color="#b9770e")
    ax.annotate("", xy=(12.25, 2.00), xytext=(12.25, 1.10),
                arrowprops=dict(arrowstyle="-|>", lw=1.2, color="#b9770e",
                                mutation_scale=11))
    ax.text(7.55, 0.70, "6 V → VM DRV8833", fontsize=7.2, color="#b9770e",
            ha="center", va="center")

    # --- driver + motors --------------------------------------------------
    box(ax, 11.00, 2.00, 2.60, 2.55,
        "DRV8833\n2 × H-bridge\nVM 6 V\nSTBY = 3V3",
        fc=BLUE, ec=BLUE_E, fs=8.4, weight="bold")
    box(ax, 11.00, 6.10, 2.60, 0.80, "Wi-Fi AP 2.4 GHz\nSSID: BalanceBot",
        fc=GREEN, ec=GREEN_E, fs=8.0)
    box(ax, 14.00, 6.10, 1.35, 0.80, "HP /\nlaptop\n192.168.4.1",
        fc=WHITE, ec=GREY_E, fs=7.4)

    box(ax, 14.00, 3.55, 1.35, 0.72, "Motor\nkiri", fc=ORANGE,
        ec=ORANGE_E, fs=8.0)
    box(ax, 14.00, 2.45, 1.35, 0.72, "Motor\nkanan", fc=ORANGE,
        ec=ORANGE_E, fs=8.0)

    arrow(ax, 10.55, 5.15, 11.00, 4.35,
          "PWM 4×", fs=6.4, tx=10.77, ty=5.42)
    arrow(ax, 13.60, 3.91, 14.00, 3.91, "AO1/AO2", fs=6.4, tx=13.80, ty=4.06)
    arrow(ax, 13.60, 2.81, 14.00, 2.81, "BO1/BO2", fs=6.4, tx=13.80, ty=2.96)
    arrow(ax, 13.60, 6.50, 14.00, 6.50, "HTTP", fs=6.4, tx=13.80, ty=6.66)
    arrow(ax, 10.55, 6.90, 11.00, 6.50, "", ls="--", color="#2e7d32")

    ax.text(12.05, 1.45, "Wajib: 470 µF + 0.1 µF\ndi VM–GND",
            fontsize=6.4, color="#546e7a", ha="right", va="center")

    ax.text(0.35, 0.30,
            "Semua GND disatukan di satu titik (star ground) dekat baterai.\n"
            "Jangan memberi daya Buck A dan USB bersamaan.",
            fontsize=7.2, color="#455a64", va="bottom", ha="left")
    ax.text(15.05, 0.30, "Kelompok 07 · FP-Embed-SelfBalancingRobot",
            fontsize=7.2, color="#78909c", ha="right", va="bottom")

    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "blok_diagram.png"),
                bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------------------
def wiring_diagram():
    fig, ax = plt.subplots(figsize=(15.2, 9.0))
    ax.set_xlim(0, 15.2)
    ax.set_ylim(0, 9.0)
    ax.axis("off")

    ax.text(7.6, 8.86, "Skema Rangkaian — pin map aktual",
            ha="center", va="top", fontsize=15, fontweight="bold")
    ax.text(7.6, 8.56, "ESP32-S3 DevKitC-1 · MPU6050 · DRV8833 · 2 × TT",
            ha="center", va="top", fontsize=8.6, color="#546e7a")

    # --- ESP32 ------------------------------------------------------------
    box(ax, 5.45, 1.75, 4.30, 6.20, "", fc=BLUE, ec=BLUE_E, lw=2.0,
        rounding=0.12)
    ax.text(7.60, 7.72, "ESP32-S3 DevKitC-1", ha="center", va="center",
            fontsize=11.5, fontweight="bold", color="#173d66", zorder=4)
    ax.text(7.60, 7.45, "logic 3.3 V", ha="center", va="center",
            fontsize=7.4, color="#173d66", zorder=4)

    left_pins = [
        ("3V3", 6.90), ("GND", 6.50), ("SDA  GPIO8", 6.10),
        ("SCL  GPIO9", 5.70), ("INT  GPIO10 (ops.)", 5.30),
        ("AIN1  GPIO4", 4.60), ("AIN2  GPIO5", 4.20),
        ("BIN1  GPIO6", 3.80), ("BIN2  GPIO7", 3.40),
        ("5V", 2.30), ("GND", 1.90),
    ]
    for lab, y in left_pins:
        ax.plot([5.05, 5.45], [y, y], color="#37474f", lw=1.3, zorder=3)
        ax.text(5.57, y, lab, ha="left", va="center", fontsize=7.2,
                zorder=4, family="DejaVu Sans Mono")

    # --- MPU6050 ----------------------------------------------------------
    box(ax, 0.55, 4.30, 2.55, 2.75, "", fc=RED, ec=RED_E, lw=1.6)
    ax.text(1.82, 6.80, "MPU6050 / GY-521", ha="center", va="center",
            fontsize=9.2, fontweight="bold", color="#5b1a12", zorder=4)
    mpu_pins = [("VCC", 6.45), ("GND", 6.05), ("SDA", 5.65),
                ("SCL", 5.25), ("INT", 4.75), ("AD0", 4.42)]
    for lab, y in mpu_pins:
        ax.plot([3.10, 3.50], [y, y], color="#37474f", lw=1.3, zorder=3)
        ax.text(2.98, y, lab, ha="right", va="center", fontsize=7.4,
                zorder=4, family="DejaVu Sans Mono")
    ax.text(1.82, 4.12, "AD0 → GND (alamat 0x68)", ha="center", va="top",
            fontsize=6.6, color="#7f1d1d")

    # MPU wires: nested L routes into the ESP left edge. The INT link is
    # dashed because this build leaves it unconnected (IMU_USE_INT 0).
    mpu_wires = [
        (6.45, 6.90, 3.72), (6.05, 6.50, 3.86),
        (5.65, 6.10, 4.00), (5.25, 5.70, 4.14),
    ]
    for y_from, y_to, xmid in mpu_wires:
        wire(ax, [(3.50, y_from), (xmid, y_from), (xmid, y_to), (5.05, y_to)],
             color="#b03a2e", lw=1.15)
    wire(ax, [(3.50, 4.75), (4.28, 4.75), (4.28, 5.30), (5.05, 5.30)],
         color="#78909c", lw=1.05, ls="--")
    ax.text(4.30, 7.18, "I2C 400 kHz · INT opsional (tidak dipakai)",
            fontsize=6.8, color="#b03a2e", ha="center", va="center")

    # --- DRV8833 ----------------------------------------------------------
    box(ax, 10.10, 2.60, 2.55, 3.30, "", fc=BLUE, ec=BLUE_E, lw=1.6)
    ax.text(11.38, 5.60, "DRV8833", ha="center", fontsize=10.0,
            fontweight="bold", color="#173d66", zorder=4)
    ax.text(11.38, 5.34, "VM 6 V · STBY 3V3", ha="center", fontsize=6.9,
            color="#173d66", zorder=4)
    drv_pins = [("AIN1", 4.60), ("AIN2", 4.20), ("BIN1", 3.80),
                ("BIN2", 3.40), ("VM", 2.95), ("GND", 2.70)]
    for lab, y in drv_pins:
        ax.plot([9.75, 10.10], [y, y], color="#37474f", lw=1.3, zorder=3)
        ax.text(10.22, y, lab, ha="left", va="center", fontsize=7.2,
                zorder=4, family="DejaVu Sans Mono")

    for y in (4.60, 4.20, 3.80, 3.40):
        ax.plot([9.75, 10.10], [y, y], color="#2e7d32", lw=1.5, zorder=2)
    ax.text(10.22, 6.05, "AIN1/2 ← GPIO4/5    BIN1/2 ← GPIO6/7",
            fontsize=6.8, color="#2e7d32", ha="left", va="center")

    # --- motors -----------------------------------------------------------
    box(ax, 13.15, 4.05, 1.80, 0.72, "Motor kiri\nAO1/AO2", fc=ORANGE,
        ec=ORANGE_E, fs=7.6)
    box(ax, 13.15, 2.95, 1.80, 0.72, "Motor kanan\nBO1/BO2", fc=ORANGE,
        ec=ORANGE_E, fs=7.6)
    wire(ax, [(12.65, 4.41), (13.15, 4.41)])
    wire(ax, [(12.65, 3.31), (13.15, 3.31)])

    # --- power chain ------------------------------------------------------
    box(ax, 0.55, 0.55, 2.55, 0.90, "LiPo 2S 7.4 V\n+ fuse + saklar",
        fc=ORANGE, ec=ORANGE_E, fs=7.8, weight="bold")
    box(ax, 3.75, 0.45, 2.35, 0.95, "Buck A\nOUT 5.0 V",
        fc=ORANGE, ec=ORANGE_E, fs=7.6)
    box(ax, 7.20, 0.45, 2.15, 0.95, "Buck B\nOUT 6.0 V",
        fc=ORANGE, ec=ORANGE_E, fs=7.6)

    # LiPo + -> both bucks (branch above Buck A, below the ESP box)
    wire(ax, [(3.10, 1.10), (3.55, 1.10)], color="#b9770e")
    wire(ax, [(3.55, 1.10), (3.75, 1.10)], color="#b9770e")
    wire(ax, [(3.55, 1.10), (3.55, 1.58), (6.62, 1.58),
              (6.62, 1.10), (7.20, 1.10)], color="#b9770e")
    ax.text(5.10, 1.66, "+7.4 V", fontsize=6.4, color="#b9770e",
            ha="center", va="bottom")

    # Buck A 5 V -> ESP 5V pin
    wire(ax, [(4.92, 1.40), (4.92, 2.30), (5.05, 2.30)], color="#b9770e")
    ax.text(4.80, 2.42, "5 V", fontsize=6.8, color="#b9770e",
            ha="right", va="bottom")

    # Buck B 6 V -> DRV VM
    wire(ax, [(9.35, 1.10), (11.38, 1.10), (11.38, 2.60)], color="#b9770e")
    ax.text(11.52, 1.80, "VM 6 V", fontsize=6.8, color="#b9770e",
            rotation=90, va="center")

    # --- ground bus -------------------------------------------------------
    wire(ax, [(0.95, 0.28), (10.00, 0.28)], color="#546e7a", lw=1.5)
    wire(ax, [(1.82, 0.55), (1.82, 0.28)], color="#546e7a", lw=1.2)
    wire(ax, [(4.92, 0.45), (4.92, 0.28)], color="#546e7a", lw=1.2)
    wire(ax, [(8.27, 0.45), (8.27, 0.28)], color="#546e7a", lw=1.2)
    wire(ax, [(5.05, 1.90), (3.20, 1.90), (3.20, 0.28)], color="#546e7a",
         lw=1.2)
    wire(ax, [(9.75, 2.70), (9.75, 0.28)], color="#546e7a", lw=1.2)
    ax.text(5.60, 0.10, "common ground / star ground di baterai",
            fontsize=7.0, color="#455a64", ha="center", va="bottom")

    # --- notes ------------------------------------------------------------
    ax.text(10.45, 8.28,
            "Catatan keselamatan:\n"
            "• set 5.0 V & 6.0 V tanpa beban sebelum dihubungkan\n"
            "• STBY wajib HIGH, jika tidak motor diam\n"
            "• jangan USB + Buck A bersamaan\n"
            "• kapasitor 470 µF di VM wajib",
            fontsize=6.8, va="top", ha="left", color="#37474f",
            bbox=dict(boxstyle="round,pad=0.45", fc="#fffde7",
                      ec="#f9a825", lw=0.9))

    ax.text(0.55, 3.60,
            "Urutan bring-up:\n"
            "1. kalibrasi buck (tanpa beban)\n"
            "2. cek WHO_AM_I = 0x68/0x70/0x71/0x73\n"
            "3. check_axes.py + tilt test\n"
            "   (miring depan = pitch negatif)\n"
            "4. tekan 'a' dengan roda diangkat\n"
            "5. baru taruh di lantai",
            fontsize=6.8, va="top", ha="left", color="#37474f",
            bbox=dict(boxstyle="round,pad=0.45", fc="#e8f5e9",
                      ec="#66bb6a", lw=0.9))

    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "skema_wiring.png"),
                bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------------------
def serial_plotter():
    sys.path.insert(0, os.path.join(ROOT, "sim"))
    from model import Firmware, Sim                      # noqa: E402
    from tune import make_plant                          # noqa: E402

    p = make_plant(mass=1, cg=1, torque=1, speed=1)
    # Same gains / drive model as include/config.h. The sim's sensor model is
    # still the old axis convention, so this is an illustration, not a
    # validation of the robot's tuning.
    fw = Firmware(kp=0.120, ki=0.030, kd=0.012, i_limit=0.05,
                  motor_deadband=0.008, motor_kick=0.045,
                  motor_slew_per_s=25.0, lpf_tau=0.35,
                  gyro_bias_dps=0.3)
    s = Sim(p, fw, seed=5)
    s.th = math.radians(8.0)
    s.pitch = 8.0
    s.run(6.0, disturb=lambda t: 0.06 if 2.5 <= t < 2.58 else 0.0)

    t = [r[0] for r in s.log]
    pitch = [r[3] for r in s.log]
    rate = [r[4] for r in s.log]
    duty = [r[5] * 100.0 for r in s.log]

    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(9.6, 5.4), sharex=True,
                                  gridspec_kw={"height_ratios": [2.2, 1]})
    ax.plot(t, pitch, lw=1.6, color="#1e88e5", label="pitch (°)")
    ax.plot(t, rate, lw=1.1, color="#e53935", alpha=0.85,
            label="rate (°/s)")
    ax.axhline(0, color="#90a4ae", lw=0.8)
    ax.axvline(2.5, color="#f9a825", lw=1.0, ls="--")
    ax.text(2.56, 8.5, "ketuk 0.06 N·m", fontsize=7.2, color="#b9770e",
            va="top")
    ax.set_ylabel("sudut (°) / laju (°/s)")
    ax.set_ylim(-6, 10)
    ax.grid(alpha=0.35)
    ax.legend(loc="lower right", fontsize=8.5, framealpha=0.95)
    ax.set_title("Serial Plotter — perintah `v`  (tilt awal 8°)", fontsize=11)

    ax2.plot(t, duty, lw=1.0, color="#6d4c41")
    ax2.axhline(0, color="#90a4ae", lw=0.8)
    ax2.axvline(2.5, color="#f9a825", lw=1.0, ls="--")
    ax2.set_xlim(0, 6)
    ax2.set_xlabel("waktu (s)")
    ax2.set_ylabel("duty PWM (%)")
    ax2.grid(alpha=0.35)
    fig.text(0.012, 0.015,
             "format baris:  pitch:1.23,rate:-2.1,sp:0.00,out:0.043,L:0.03,R:0.05,jitter:84,hz:249.8\n"
             "ilustrasi: model tanaman sim/ dengan gain firmware "
             "(0.120/0.030/0.012); model sensor lama - ganti dengan "
             "tangkapan Serial Plotter asli saat pengujian.",
             fontsize=7.0, color="#546e7a", va="bottom")
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(os.path.join(OUT, "serial_plotter.png"),
                bbox_inches="tight", facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    block_diagram()
    wiring_diagram()
    serial_plotter()
    print("assets ->", OUT)
    for f in sorted(os.listdir(OUT)):
        print(" ", f)
