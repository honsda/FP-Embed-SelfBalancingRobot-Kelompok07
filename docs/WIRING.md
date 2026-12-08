# Wiring

## Power tree

```
  2S LiPo 7.4 V ──┬── DRV8833 VM  (+ 100 µF electrolytic across VM/GND)
                  │
                  └── Buck 5 V ── ESP32-S3 5V/VIN pin ── (onboard LDO) ── 3V3
                                                                         │
                                              MPU6050 VCC (3.3 V) ───────┤
                                              DRV8833 SLP (nSLEEP) ──────┘
```

**All grounds must be joined.** The DRV8833, the buck converter, the ESP32-S3
and the MPU6050 ground pins go to one node. A floating motor ground is the
single most common reason a balancing robot behaves randomly.

* DRV8833 VM range is **2.7 – 10.8 V**. A fully charged 2S pack is 8.4 V,
  which is fine; a 3S pack is not.
* `SLP` / `nSLEEP` **must be pulled HIGH**. On most red DRV8833 breakouts it
  is floating by default and the chip stays in sleep with outputs high-Z.
  Tie it to 3V3, optionally through 10 kΩ.
* Add a 0.1 µF ceramic across each motor's terminals if you have them —
  cheap insurance against brush noise upsetting the IMU.

## ESP32-S3 ↔ DRV8833

| DRV8833 | ESP32-S3 | note |
|---|---|---|
| AIN1 | GPIO 4 | left wheel, `PIN_L_IN1` |
| AIN2 | GPIO 5 | left wheel, `PIN_L_IN2` |
| BIN1 | GPIO 6 | right wheel, `PIN_R_IN1` |
| BIN2 | GPIO 7 | right wheel, `PIN_R_IN2` |
| AOUT1/AOUT2 | left motor | polarity decides "forward" |
| BOUT1/BOUT2 | right motor | mirrored — see notes |
| VM | 7.4 V battery + | |
| GND | common ground | |
| SLP | 3V3 | **required** |

The firmware mirrors the two channels in software, so wire both motors the
same way (AOUT1→M+, AOUT2→M− on the right, BOUT1→M+, BOUT2→M− on the left)
and let `MOTOR_L_INVERT` / `MOTOR_R_INVERT` in `config.h` fix the direction.

## ESP32-S3 ↔ MPU6050

| MPU6050 | ESP32-S3 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO 8 |
| SCL | GPIO 9 |
| INT | GPIO 10 |
| AD0 | GND (address 0x68) |

I2C runs at 400 kHz. If you see `[imu] ERROR: no answer on I2C`, that is
almost always: swapped SDA/SCL, a module that wants 5 V, or missing
pull-ups. Most MPU6050 breakouts already have 4.7 kΩ pull-ups fitted; if
yours does not, add them from SDA/SCL to 3V3.

### Mounting

* Flat, as high as practical, as close to the axle line as possible.
* **+X points forward** (the direction the robot drives).
* **+Z points up.**
* Soft-mount it (foam tape) — motor vibration is the enemy of an
  accelerometer-only angle estimate.
* If the robot drives *away* from a lean instead of into it, you mounted it
  rotated 180° or the sign is flipped. The fastest fix is `z` (zero
  setpoint) only if it is a small offset; a full flip needs the axis
  convention checked in `docs/ARCHITECTURE.md`.

## Encoders (when you add them)

The TT motors with the 6-pin headers output two quadrature channels plus
VCC/GND for the encoder board. Wire:

| Encoder | ESP32-S3 |
|---|---|
| left A | GPIO 11 |
| left B | GPIO 12 |
| right A | GPIO 13 |
| right B | GPIO 14 |
| VCC | 3V3 |
| GND | GND |

Then set `ENCODER_ENABLED` to `1` in `include/config.h` and verify
`ENC_PPR` / `ENC_GEAR` against your actual motors (11 poles is standard,
the yellow gearbox is usually 1:48).

## Pin budget check

| GPIO | use | safe on S3? |
|---|---|---|
| 1 | battery sense (ADC1_CH0) | yes |
| 4–7 | motor PWM | yes |
| 8–9 | I2C | yes |
| 10 | IMU INT | yes |
| 11–14 | encoders (spare) | yes |
| 48 | onboard LED | yes |

Avoided on purpose: 0/3/45/46 (strapping), 19/20 (native USB), 26–37
(flash + PSRAM on modules with octal PSRAM).
