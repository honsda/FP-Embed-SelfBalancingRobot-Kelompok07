# BalanceBot — 2-wheel self-balancing robot

ESP32-S3 · MPU6050 · DRV8833 · TT yellow-gearbox motors

A dual-core FreeRTOS firmware where **one core only reads sensors**, the
**other core only drives motors**, and a **self-hosted web dashboard** lets
you watch and tune it from a phone. Nothing real-time is done in `loop()`.

```
/project
├─ platformio.ini
├─ include/
│  ├─ config.h            pin map, gains, Wi-Fi credentials
│  ├─ state.h             cross-core snapshot
│  ├─ imu.h               MPU6050 + complementary filter
│  ├─ motor.h             DRV8833 driver
│  ├─ pid.h               PID with derivative-on-measurement
│  ├─ encoder.h           PCNT quadrature (disabled; IMU-only build)
│  ├─ control.h           balance law
│  ├─ cmd.h               one command language, serial + web
│  ├─ logq.h              non-blocking log ring
│  ├─ webui.h             Wi-Fi AP + HTTP API
│  ├─ dashboard_html.h    monitor page, 11 KB of flash
│  ├─ drive_html.h        joystick page
│  └─ telemetry.h         serial console
├─ src/                   matching .cpp files + main.cpp
└─ docs/
   ├─ WIRING.md           pin table and power tree
   └─ ARCHITECTURE.md     task/core/ISR design + tuning guide
```

## Quick start

```bash
pio run                  # build
pio run -t upload        # flash
pio device monitor       # 115200 baud
```

---

## Chassis

The printable two-tier chassis is in [`cad/`](cad/):

| file | what |
|---|---|
| `cad/params.py` | every dimension, mass and the CG target - the only file to edit |
| `cad/generate.py` | builds the meshes, solves the deck height for the CG, exports |
| `cad/design_notes.md` | mass budget, X/Y/Z CG, print settings, BOM, assembly order |
| `cad/stl/*.stl` | ready to slice (decks, clamp x2, clip, standoffs) |
| `cad/preview/*.png` | iso, top, side and lower-deck renders |

```bash
python cad/generate.py   # needs trimesh, manifold3d, shapely, matplotlib
```

Result with the stock numbers: 100 x 100 mm honeycomb lower deck, 4 mm webs,
10 mm chamfered bumper, integrated TT clamps, IMU bar on the axle, solid
85 x 56 mm board zone upstairs, battery cradle 18 mm up. **CG 57 mm above the
floor, 242 g all-up.** Change a mass in `params.py` and the upper deck height
re-solves to keep the CG on target.

Two things to read before printing: the caliper checklist and the electronics
stack-height caveat in [`cad/design_notes.md`](cad/design_notes.md).

---

## Dashboard

The robot is its own access point — no router, no phone app.

1. Power the robot.
2. Join Wi-Fi **`BalanceBot`** / **`balance123`**.
3. Open **http://192.168.4.1** (or **http://balancebot.local**).

### Opening it again later

The network only exists **while the robot is powered**, so every session is
the same three steps: power it, join `BalanceBot`, open `192.168.4.1`.

* **Phone:** Settings → Wi-Fi → `BalanceBot`. Android will complain that
  there is "no internet" and may offer to switch back to your home network —
  tap **Keep connection** / **Stay connected**, or the page will hang. iOS
  behaves the same once you accept the "no internet" warning.
* **Laptop:** join the same network in the Wi-Fi menu, then bookmark
  `http://192.168.4.1`.
* **The IP never changes** in access-point mode: it is always `192.168.4.1`.
  `balancebot.local` is an mDNS convenience and does not resolve on every
  phone/OS, so use the numeric address when in doubt.
* **`WIFI OFF`** on the dashboard shuts the radio down until the next reset.
  Power-cycle to get the page back.
* To rename the network or change the password, edit `WIFI_SSID` /
  `WIFI_PASS` in `include/config.h` and reflash. The password must be at
  least 8 characters.

Because the robot is the AP, your phone is **off the internet** while it is
connected. That is normal for this design — it is a direct link to the robot,
not a route through your home router. If you would rather keep your normal
Wi-Fi and reach the robot over the home network (station mode), that is a
different configuration; it is not enabled in this firmware.

```
┌──────────────────────────────────────────────┐
│ BALANCEBOT                          ● LIVE   │
├──────────────────────────────────────────────┤
│ PITCH          RATE              ┌─────────┐ │
│ +1.24°         +3.1°/s           │  ARMED  │ │
│          ├───────┼──█────┤                   │
├──────────────────────────────────────────────┤
│ PITCH — last 24 s      ╱╲    ╱╲___╱╲         │
├──────────────────────────────────────────────┤
│ HZ 249  JITTER 84us  LOOPS 91k  FAULTS 0     │
├──────────────────────────────────────────────┤
│ [ARM] [DISARM] [ZERO] [CALIBRATE] [WIFI OFF] │
├──────────────────────────────────────────────┤
│ SP ▬▬▬●▬▬▬ 0.0°    Kp ▬▬●▬▬ 0.30             │
│                    Ki ▬▬●▬▬ 1.20             │
│                    Kd ▬●▬▬▬ 0.0060           │
└──────────────────────────────────────────────┘
```

Everything on the page is live: pitch/rate, the mode badge, a 24-second
scope, loop health, and the tuning sliders. Moving a slider applies the
gain **immediately** — same command path as the serial console.

**JITTER** is the number to watch. It is the worst deviation from the 4 ms
control period over the last second. With Wi-Fi off it sits in the tens of
microseconds; with the dashboard running, expect a few hundred µs of
periodic spike.

### HTTP API (same origin, no auth)

| endpoint | purpose |
|---|---|
| `GET /` | monitor dashboard |
| `GET /drive` | joystick / remote control |
| `GET /api/state` | JSON snapshot, polled at 10 Hz |
| `GET /api/cmd?c=a` | run any console command, returns text reply |
| `GET /api/drive?l=3&y=0` | motion stream: lean ° and yaw rate °/s |

```bash
curl http://192.168.4.1/api/state
curl "http://192.168.4.1/api/cmd?c=a"
curl "http://192.168.4.1/api/cmd?c=p0.35"
curl "http://192.168.4.1/api/drive?l=2.5&y=0"    # lean 2.5° -> drive forward
```

---

## Remote control

**http://192.168.4.1/drive** — a page sized for one hand.

* Drag the circular pad, or use **WASD / arrow keys**. `space` stops.
* Stick **up** = lean forward = accelerate. Stick **sideways** = turn.
* **STOP** zeroes motion instantly. **DISARM** cuts the motors.

It is not a raw motor throttle. A balancing robot is steered by moving the
angle setpoint and the yaw-rate target:

```
stick Y  ->  lean offset   0 .. ±6°     (lean forward = accelerate)
stick X  ->  yaw target    0 .. ±140°/s (differential wheel speed)
```

Both are slewed, so a stick flick cannot step the setpoint.

### Dead-man timer

Every command carries an implicit "I am still here". If the control task
does not receive one for **400 ms**, it ramps lean and yaw back to zero on
its own — the robot settles upright and stops.

This runs on the control core, not in the web task, so it still fires if
the browser crashes, Wi-Fi drops, or the tab is backgrounded (mobile
browsers throttle timers there, which is exactly the case it exists for).

The page sends while the stick moves and at least every 150 ms otherwise,
so the timer stays fed during steady driving.

> Turning the robot requires no encoders, but it does assume the yaw sign
> is right. If it spins by itself with the stick centred, flip
> `IMU_YAW_SIGN` in `config.h`.

### No encoders: what that means

This build is **IMU-only**. The MPU6050 is the entire sensor suite: the
complementary filter gives pitch, and the gyro gives pitch/yaw *rate*.
`ENCODER_ENABLED` is 0 and the control code contains no encoder references
at all, so nothing can silently fall back on wheel feedback.

What that buys and costs:

| | with encoders | IMU-only (this build) |
|---|---|---|
| balance while still | yes | **yes** |
| hold a fixed speed | yes | no — lean = acceleration |
| hold a fixed position | yes | no |
| exact turn angle | yes (odometry) | no — turn rate only, slowly drifts |
| stops when you release the stick | yes | stops *accelerating*; keeps rolling |

Practically:

* **The stick is an accelerator, not a speed dial.** Lean forward and the
  robot keeps speeding up for as long as you hold it; centre it and it stops
  accelerating but coasts. Pull back to brake.
* **Straight-line heading drifts slowly** because there is no wheel
  odometry to cross-check the gyro. The yaw damping visibly limits it, but
  over tens of seconds the robot will wander. That is inherent to IMU-only,
  not a bug.
* **Startup calibration matters more.** The gyro bias measured while the
  robot sits still is what keeps the drift small; moving during the ~1.6 s
  calibration shows up as a constant rotation later.

If you later fit the encoder discs, set `ENCODER_ENABLED` to 1 and the
velocity-loop scaffold in `control.cpp` switches on — that is what makes
speed/position hold possible.

---

## Console commands

The serial port and the dashboard share one parser, so the syntax is
identical in both places.

| command | action |
|---|---|
| `a` / `d` | arm / disarm |
| `z` | zero setpoint — current lean becomes upright |
| `t1.5` | set target lean to +1.5° |
| `c` | re-calibrate gyro (hold still) |
| `s` | status dump |
| `p0.35` / `i1.2` / `k0.006` | live-tune Kp / Ki / Kd |
| `v` | toggle the serial plot stream |
| `x` | Wi-Fi off (robot keeps running) |
| `?` | help |

The plot stream is directly plottable in the Arduino IDE Serial Plotter:

```
pitch:1.23,rate:-2.1,sp:0.00,out:0.043,L:0.03,R:0.05,jitter:84,hz:249.8
```

## The core split you asked for

| | core | task | priority | rate | job |
|---|---|---|---|---|---|
| **input** | 1 | `imu` | 6 | 500 Hz | I2C burst read, complementary filter, publish |
| **output** | 0 | `control` | 20 | 250 Hz | PID, yaw-rate tracking, PWM to DRV8833 |
| housekeeping | 1 | `loop()` | 1 | 25 Hz + web | console, telemetry, HTTP |

The S3 only has core 0 and core 1, so "core 2 = output" is core 0 in code —
see `CORE_OUTPUT` in `include/config.h`.

## Interrupts

* **MPU6050 INT → GPIO 10.** The chip raises a 50 µs data-ready pulse at
  every sample. The ISR does exactly one thing: `vTaskNotifyGiveFromISR()`
  on the IMU task. No I2C inside the ISR, no flag polling, no timer drift —
  the sample rate *is* the chip's sample rate. This wire is optional (the
  firmware polls without it), but leaving it off costs sample-rate accuracy.
* **PCNT quadrature — not used here.** Encoder support is compiled out
  (`ENCODER_ENABLED 0`); the robot runs on the IMU alone. If you ever fit
  the discs, set it to 1 and quadrature decoding runs in silicon with zero
  CPU cost.
* **Timeouts everywhere.** If the interrupt stops (or INT is not wired), the
  IMU task falls back to polling on a 3-sample-period timeout and prints a
  `no INT pulse seen` warning; if the IMU task stops, the control task sees a
  stale timestamp and cuts the motors.

## Safety behaviour

| event | reaction |
|---|---|
| IMU data older than 30 ms | `FAILSAFE`, motors coast |
| tilt beyond ±45° | disarm, coast (it fell) |
| arm attempt while tilted/moving | refused, reason printed |
| PWM step demand | slew-limited to 8 units/s (protects the gearbox) |
| Wi-Fi hogging core 0 | control task is above lwIP, below the Wi-Fi driver |

Motors always come up **coasting** at boot.

## Tuning without a laptop

The intended workflow is: prop the robot upright on a stand, join the
Wi-Fi, open the dashboard on your phone, press `CALIBRATE`, then `ZERO`,
then drag `Kp` up until it oscillates. Full procedure in
`docs/ARCHITECTURE.md`.
