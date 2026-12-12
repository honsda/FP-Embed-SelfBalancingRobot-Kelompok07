# Wiring

This matches the build as it is actually cabled: **2S LiPo → two buck
converters → ESP32-S3 (5 V) and DRV8833 (6 V)**, with an MPU6050 on I2C and
two TT yellow-gearbox motors on the DRV8833 outputs.

```
                                          ┌──────────────┐
   2S LiPo 7.4 V ──[switch]──┬───────────►│  Buck A 5.0 V│───► ESP32 5V pin
                             │            └──────┬───────┘
                             │                   └───► ESP32 GND
                             │
                             └───────────►┌──────────────┐
                                          │  Buck B 6.0 V│───► DRV8833 VM
                                          └──────┬───────┘
                                                 └───► DRV8833 GND
   LiPo (−) ────────────────────────────────┬──► Buck A IN−
                                             └──► Buck B IN−
```

## 1. Power

| From | To |
|---|---|
| LiPo 2S (+) | switch, then **IN+ of Buck A** and **IN+ of Buck B** |
| LiPo 2S (−) | **IN− of Buck A** and **IN− of Buck B** (common ground) |
| Buck A OUT+ (set **5.0 V**) | ESP32-S3 **5V** pin |
| Buck A OUT− | ESP32-S3 **GND** |
| Buck B OUT+ (set **6.0 V**) | DRV8833 **VM** |
| Buck B OUT− | DRV8833 **GND** |

Both buck outputs share one ground with the ESP32 and the DRV8833. Before
connecting anything to the ESP32, set both buck outputs **with a multimeter
and no load** — a buck that powers up at 12 V will kill the S3 instantly.

## 2. ESP32-S3 ↔ MPU6050

| MPU6050 | ESP32-S3 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO 8 |
| SCL | GPIO 9 |
| AD0 | GND (address 0x68) |
| INT | GPIO 10 — **optional**, not wired on this build |

### About the INT pin

This build has no INT wire: the GY-521 header does not break it out, and
`config.h` sets `IMU_USE_INT 0`. The IMU task then paces itself on a timer
and reads the sensor once per sample period. Measured on the actual board
(MPU6500-compatible, `WHO_AM_I 0x70`, no INT wire) that is **≈376 Hz**,
comfortably above the 250 Hz control loop. The estimate is not locked to
the sensor's own 500 Hz clock, which shows up as slightly more timestamp
jitter, but the loop does not care.

Wiring one jumper — **MPU6050 INT → GPIO 10** — and setting
`IMU_USE_INT 1` gives sensor-clocked sampling instead. Do not set the flag
to 1 with the wire absent: GPIO 10 floats, picks up noise, fires spurious
interrupts, and the task can read the same sample twice. The firmware
prints which mode it is in at boot.

### Mounting orientation — this matters more than the wiring

The mechanical drawing says the axle is along *X*, but the **measured**
frame is different: `check_axes.py` showed that tilting the robot forward
swings the accelerometer's **X** axis (`ax +0.49 g`, `ay` flat) and rings
the gyro's **Y** axis. So the wheel axle is parallel to **chip Y**, gravity
swings in the chip X–Z plane, and the firmware uses:

```text
pitch = atan2(-ax, az)     rate = gy
```

Keep `IMU_BALANCE_AXIS_Y 1` for this frame. Mount the MPU6050 flat; the
label on the silkscreen is less important than the axes you measure.

The sign of the angle term is not a label. The complementary filter
integrates the rate and only slowly trusts the accelerometer (~99 % gyro at
`tau` 0.35), so the angle and the rate must describe the *same* direction.
On a right-handed MPU frame the roll pair in `axisTilt()` shows the rule:
`atan2(+ay, az)` has derivative `+gx`, so it is paired with `+gx`. Pitch is
the mirror with the opposite X sign because `R_y` carries minus signs where
`R_x` does not: `atan2(-ax, az)` has derivative `+gy`, so it is paired with
`+gy`. Using `atan2(+ax, az)` with `+gy` makes the filter settle on `-theta`
while the accelerometer publishes `+theta`. The controller then gets a
sign-flipped angle and the robot is uncontrollable, no matter what the gains
are.

Check it before you ever arm it: power up, run `python check_axes.py`, and
tilt the robot forward, backward, then sideways when prompted. It prints
which accelerometer axis moves and which gyro axis rings, and compares
that with `IMU_BALANCE_AXIS_Y`. They must agree.

What must hold is that the angle and the rate point the **same** way. Which
absolute sign that is depends on how the module is physically oriented, so
`IMU_PITCH_SIGN` ships as a **runtime switch** (`y` / `y!`) rather than a
constant to reason about. This build defaults to `-1.0f`, which turns the
negative raw `atan2(-ax, az)` of a forward lean into **positive** pitch —
the convention `pid.h` expects.

Test it with the wheels off the ground: tilt the robot forward, then send
`m0.3`. The wheels must drive **toward** the lean. If they drive away, the
loop is inverted — send `y!`, then `z`, then `S`. If pitch barely moves while
the robot clearly tilts, the module is rotated 90°; change
`IMU_BALANCE_AXIS_Y` instead of the sign.

Getting this wrong is not a tuning problem: the controller drives the
wheels *away* from the fall and the robot is on the floor in ~0.2 s.

## 3. ESP32-S3 ↔ DRV8833

| DRV8833 (breakout silk) | Datasheet | ESP32-S3 / source |
|---|---|---|
| AIN1 | AIN1 | GPIO 4 |
| AIN2 | AIN2 | GPIO 5 |
| BIN1 | BIN1 | GPIO 6 |
| BIN2 | BIN2 | GPIO 7 |
| STBY | nSLEEP | 3V3 |
| NC | — | leave open |
| VM | VM | Buck B 6 V |
| GND | GND | common ground |

`STBY` (nSLEEP) **must be high** or the outputs stay high-impedance and the
motors never move. Tying it straight to 3V3 is fine; 10 kΩ in series is
marginally safer.

## 4. DRV8833 ↔ motors

| DRV8833 | Motor |
|---|---|
| AO1, AO2 | left motor (2 wires) |
| BO1, BO2 | right motor (2 wires) |

Wire both motors identically (AO1→M+, AO2→M−, and BO1→M+, BO2→M−). If a
wheel spins the wrong way, flip `MOTOR_L_INVERT` / `MOTOR_R_INVERT` in
`include/config.h` rather than re-soldering.

### Yaw sign check (one-wheel twist)

Balancing and steering are independent loops. A robot can balance perfectly
and still pivot on one wheel if the yaw feedback has the wrong sign or too
much gain, because the differential mixer can subtract more than the balance
term from one side. Check it before blaming the tilt axis:

1. Wheels off the ground, hold the robot upright. `a` to arm.
2. Twist the body **counter-clockwise seen from above** (a left turn).
3. The yaw damper should **resist** the twist: left wheel forward, right wheel
   backward. A correct damper always fights the motion you impose.
4. If the wheels **help** the twist, stop. Disarm (`d`), send `Y!` (or swap the
   two motor channel connectors), then `a` again and repeat.
5. Once it resists, if it still shivers or twists while balancing, lower the
   gain with `g0.0010` and/or the clamp with `G0.20`. Start from
   `TURN_KP 0.0018`, `TURN_MAX 0.25`.
6. Set the working sign as `IMU_YAW_SIGN` in `include/config.h`; `Y` is a
   runtime test and is not saved to flash.

**This build measured `IMU_YAW_SIGN = -1.0f`.** An armed flight log was fitted
as `d(yawRate)/dt = a·turn + c`: `a` came out negative (−504 at zero lag,
stronger with lag) over 462 samples with |pitch| and |roll| under 8°, so the
applied differential was accelerating the rotation instead of damping it. The
spin grew until `TURN_MAX` saturated, then the robot rolled over. The result is
only valid for the current wiring: re-run the twist test after any motor or IMU
remount and change the constant if it flips.

Do **not** flip both `MOTOR_*_INVERT` flags to fix a spin: that inverts the
whole balance loop. It also cannot fix a left/right channel swap — swapping
`AO1/AO2` with `BO1/BO2` inverts only the differential, which is exactly what a
wrong yaw sign looks like.

For a live view of the differential while it happens, connect to the robot's
AP and run `python observe_yaw.py --plot`; the `turn` and `L`/`R` columns show
the mixer output, and the `SPIN`/`CLAMP` flags show whether the steering loop
is fighting the rotation or driving it.

---

## Electrical review — read before powering up

These are the parts of the plan that work on paper but bite in practice.

### 1. Put a bulk capacitor on VM

The DRV8833 is a switching H-bridge. Every direction change and every PWM
edge pushes and pulls current in pulses. A **buck converter cannot sink
current** — if the motor's back-EMF tries to push energy back into VM, the
buck's output voltage rises, because there is nowhere for that charge to go.

Add **≥ 470 µF low-ESR electrolytic across VM and GND**, as close to the
DRV8833 as possible, plus a 0.1 µF ceramic. The cap absorbs the regen
spikes that would otherwise over-voltage the buck or trip it into
protection. This is the single most important addition to your list.

### 2. Buck B must supply real current

Two TT motors at 6 V pull roughly **1.2–1.5 A each under load**, and stall
current is higher. Size Buck B for **≥ 3 A continuous**. A 2 A module will
brown out VM the moment the robot corrects hard, and a brown-out on VM
looks exactly like a control bug — the robot sags, the PID fights it, and
the wheels stutter.

### 3. Star-ground at the battery

Motor current is pulsed and can be amperes. If it shares a wire with the
ESP32's ground return, every pulse becomes a voltage step on the S3's
ground and you get random resets or I2C glitches. Bring **all grounds to
one node near the battery** (or at least a thick common bus), with the
motor return and the logic return as separate branches meeting there.

### 4. No fuse, no reverse-polarity protection

The plan goes straight from the LiPo to a switch and the bucks. A LiPo can
deliver tens of amps into a short, and a reversed pack destroys everything.

* Inline **fuse** on the pack positive (5–10 A slow-blow is plenty here).
* A **P-MOSFET reverse-polarity guard** or a polarized connector (XT30/XT60
  with a keyed shell) costs almost nothing.

### 5. The pack can be over-discharged

`PIN_VBAT` (GPIO 1) exists in `config.h` but is **not wired and not read**.
Nothing stops the robot running a 2S pack below 3.0 V/cell, which
permanently damages it. Either:

* add a **2:1 divider from LiPo+ to GPIO 1** and enable the sense code, or
* use a pack with a **built-in BMS/low-voltage cutoff**, or
* at minimum, stop flying when the robot gets sluggish and put it on a
  balance charger.

### 6. 6 V VM means less authority

The DRV8833 accepts 2.7–10.8 V, so 6 V is legal. But torque scales with
voltage. A 2S pack straight to VM (7.4–8.4 V) gives noticeably more
corrective authority. If the robot feels weak or the PID saturates on
small disturbances, **raise VM toward 8.4 V** (feed VM from the pack through
the switch, and keep Buck B only for logic if you prefer). If you stay at
6 V, expect to raise `PID_KP` / `PID_KI` from the defaults.

### 7. Do not power Buck A and USB at the same time

Back-feeding the 5 V rail from USB while Buck A is also driving it can
damage either the buck or the S3's regulator. Flash and test over USB with
**Buck A disconnected**, or with the switch off. When running on battery,
USB should be unplugged.

---

## Encoders (optional — not used in this build)

This robot runs IMU-only (`ENCODER_ENABLED 0`). The section below is only
for a future upgrade; nothing in the current firmware depends on it.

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
| 1 | battery sense (ADC1_CH0) — **not wired** | yes |
| 4–7 | motor PWM → DRV8833 AIN1/2, BIN1/2 | yes |
| 8–9 | I2C → MPU6050 SDA/SCL | yes |
| 10 | IMU INT (optional; `IMU_USE_INT 0` on this build) | yes |
| 11–14 | encoders (spare) | yes |
| 48 | onboard LED | yes |

Avoided on purpose: 0/3/45/46 (strapping), 19/20 (native USB), 26–37
(flash + PSRAM on modules with octal PSRAM).

## Quick bring-up order

1. Set both bucks with no load; verify 5.0 V and 6.0 V on a meter.
2. Power only the ESP32 (Buck A). Confirm it boots and the serial log shows
   an accepted `WHO_AM_I`: `0x68` (MPU6050) or `0x70`/`0x71`/`0x73`
   (MPU6500/9250-compatible). The test board reads `0x70`.
3. With motors still disconnected, run `python check_axes.py` once, then
   watch `pitch` on the dashboard and tilt the board by hand: it should
   track smoothly and settle near 0. A forward tilt reads negative on this
   frame — that is correct.
4. Connect Buck B and the motors **with the robot propped up** (wheels off
   the ground). Send `a` and confirm both wheels respond to a small tilt.
   `m0.3` also checks direction without closing the loop.
5. Only then put it on the floor, hold it upright, send `z` (zero the
   setpoint), and send `a`. The shipped build does **not** auto-arm; set
   `AUTO_ARM 1` / `AUTO_TRIM 1` in `config.h` if you want that behaviour.
