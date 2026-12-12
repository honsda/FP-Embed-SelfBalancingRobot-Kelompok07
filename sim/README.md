# sim/ — plant model and gain calibration

Offline model of the BalanceBot V3.6, built from
[`docs/Spesifikasi_Mekanik_BalanceBot_V3_6.pdf`](../docs/Spesifikasi_Mekanik_BalanceBot_V3_6.pdf).
Python 3 + numpy/matplotlib; no hardware, no PlatformIO.

> **This model is not in sync with the shipped firmware.**
> `include/config.h` now uses `Kp/Ki/Kd = 0.280/0.050/0.008`,
> `I_LIMIT 0.05`, `atan2(+ax, az)` with rate `+gy` on the measured Y-axis
> frame, the integrator band/leak gate, and
> `deadband/kick/slew = 0.008/0.045/25`.
> The numbers below describe the older 0.090/0.150/0.0060 calibration and
> the old `atan2(ay, az)` sensor model. Use them as history and as a
> teaching aid, not as a prediction of the current robot.

```bash
python sim/verify.py    # model == include/pid.h ?  (needs g++)
python sim/run.py       # full report + PNGs in sim/out/
python sim/tune.py      # re-sweep Kp / Ki / Kd
```

## Files

| file | what |
|---|---|
| `model.py` | `Plant` (physics + mass budget), `Firmware` (deadband/kick/slew), `Controller` (port of `Pid`), `Sim` |
| `tune.py` | grid sweep over Kp/Ki/Kd with plant mismatch |
| `run.py` | the report and the four plots |
| `verify_pid.cpp` | compiles the **real** `include/pid.h` and dumps its output |
| `verify.py` | feeds both implementations the same stream and diffs them |
| `out/` | generated report + plots (git-ignored) |

## The plant

Planar 2-DOF inverted pendulum on a driven wheel pair:

```
(M + m) x'' + m L th''  =  tau / r
m L x'' + J th''        =  m g L th
```

with `M` including wheel inertia and gearbox-reflected rotor inertia, and
the motor torque drooping linearly to zero at the no-load speed. Numbers
come from the mechanical spec (65 mm wheels, 1:48 TT gearboxes at 6 V) and
from the mass budget of the 12 printed parts, the 2S pack and the four M3
rods.

Every height in the budget uses the CAD datum printed on p.2 of the spec:
wheel axle `Z = 0`, base plate −15…−11, middle deck 65…69, top deck
107…111, floor at −32.5 (wheel radius). The motors hang with their shaft
11 mm above the bottom of a 70 mm body, so their CG is at +24 mm; the MPU
and DRV8833 sit on 8 mm risers on the base plate (+3 mm), the ESP32 on
10 mm rails and the LM2596 on 4 mm standoffs on the middle deck (+88 and
+79 mm), the battery in a 3 mm cradle on the top deck (+120.5 mm).

| quantity | value |
|---|---|
| all-up mass | 352 g |
| body CG above axle | 55.7 mm |
| body CG above floor | 88.2 mm |
| body inertia about CG | 5.0e-4 kg·m² |
| unstable pole | 13.1 rad/s = **2.09 Hz** |
| ground force per unit duty | 4.82 N |
| torque-speed droop | 6.44 N per m/s |
| **minimum Kp** | **0.0197 duty/deg** |

`Kp_min = A / (B · F_max)` is the gain at which the loop is exactly
neutrally stable — the robot "balances" at any angle forever. Below it the
pendulum wins; practically you want 3–5× that, which is where the
historical 0.09 sat. The shipped robot uses 0.120 after hand tuning.

The one number the PDF does not give is the battery mass; 64 × 16.5 × 13 mm
of LiPo is a ~35 g pack, and that is what is used. `python sim/run.py`
prints the whole budget, so changing one line of `model.py` and re-running
shows the effect on the CG directly.

## What the calibration found

Three configurations, all starting from 3° of tilt:

| configuration | result |
|---|---|
| original: X-axis read + `Kp(sp−pitch) − Kd·rate` | falls in **0.148 s** |
| Y-axis fixed, original gains (0.30 / 1.20 / 0.0060) | falls in **0.364 s** |
| Y-axis fixed + recalibrated (0.090 / 0.150 / 0.0060) | **balances**, settles in 0.08 s |

Recovery envelope (largest tilt that still recovers):

| | tilt | impulse |
|---|---|---|
| original | 0.5° | 0.000 N·m·s |
| Y-axis only, original gains | 0.9° | 0.046 N·m·s |
| recalibrated | **15.1°** | 0.072 N·m·s |

and it holds up under mismatch: 13.4° at 1.4× mass, 14.8° at 1.4× CG
height, 10.9° at 0.6× torque, 11.6° at 0.6× no-load speed.

Two things worth knowing:

* **Ki is not optional.** With `Ki = 0` the simulation falls even with good
  P and D gains, because a residual gyro bias or a CG offset leaves a
  standing angle error that nothing else removes. In this old model `Ki`
  between 0.1 and 0.6 is fine; above ~1.2 the loop starts to hunt. The
  shipped robot uses a much smaller 0.030 plus an integrator gate.
* **Drift is inherent.** With no encoders there is no velocity feedback, so
  after a disturbance the robot rolls to a new spot instead of returning.
  The integral trims the *angle*, not the position. `sim/run.py` plots this
  honestly rather than hiding it.

## Model limits

* Linearised about upright; only used to judge small-to-moderate tilts.
* Coulomb friction at the axle is a guess (20 mN·m·s + 20 mN·m), and the
  rotor inertia is an estimate — that is why every result above is also
  checked at ±40 % mismatch instead of a single nominal run.
* The motor is a linear torque-speed source. Real TT gearboxes have
  backlash and a breakaway region; `MOTOR_DEADBAND` / `MOTOR_KICK` model
  that as a duty offset, which is why the steady-state RMS sits around
  0.1° rather than zero.
* No wheel slip, no body flex, no battery sag.
