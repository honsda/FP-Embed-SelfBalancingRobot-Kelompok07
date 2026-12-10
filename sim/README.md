# sim/ — plant model and gain calibration

Offline model of the BalanceBot V3.6, built from
`Spesifikasi_Mekanik_BalanceBot_V3_6.pdf`, plus the calibration that
produced the gains in `include/config.h`. Python 3 + numpy/matplotlib;
no hardware, no PlatformIO.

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

| quantity | value |
|---|---|
| all-up mass | 357 g |
| body CG above axle | 54.1 mm |
| body inertia about CG | 8.1e-4 kg·m² |
| unstable pole | 11.4 rad/s = **1.81 Hz** |
| ground force per unit duty | 4.82 N |
| torque-speed droop | 6.44 N per m/s |
| **minimum Kp** | **0.0199 duty/deg** |

`Kp_min = A / (B · F_max)` is the gain at which the loop is exactly
neutrally stable — the robot "balances" at any angle forever. Below it the
pendulum wins; practically you want 3–5× that, which is where 0.09 sits.

## What the calibration found

Three configurations, all starting from 3° of tilt:

| configuration | result |
|---|---|
| original: X-axis read + `Kp(sp−pitch) − Kd·rate` | falls in **0.168 s** |
| Y-axis fixed, original gains (0.30 / 1.20 / 0.0060) | falls in **0.464 s** |
| Y-axis fixed + recalibrated (0.090 / 0.150 / 0.0050) | **balances**, settles in 0.08 s |

Recovery envelope (largest tilt that still recovers):

| | tilt | impulse |
|---|---|---|
| original | 0.5° | 0.000 N·m·s |
| Y-axis only, original gains | 1.0° | 0.044 N·m·s |
| recalibrated | **15.0°** | 0.069 N·m·s |

and it holds up under mismatch: 13.4° at 1.4× mass, 14.5° at 1.4× CG
height, 11.0° at 0.6× torque, 11.3° at 0.6× no-load speed.

Two things worth knowing:

* **Ki is not optional.** With `Ki = 0` the simulation falls even with good
  P and D gains, because a residual gyro bias or a CG offset leaves a
  standing angle error that nothing else removes. `Ki` between 0.1 and 0.6
  is fine; above ~1.2 the loop starts to hunt.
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
