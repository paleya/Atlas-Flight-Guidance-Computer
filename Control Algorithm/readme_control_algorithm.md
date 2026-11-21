# Control Algorithm

> Branch `ground-test`. This folder holds the fin-tab control for Atlas: an attitude controller with ADRC rate loops, which outputs desired moments and forces, and the CFD equations, which turn those into the four tab angles and servo pulses. Inputs come only from the [state-estimation contract](../State%20Estimation/readme_state_estimation.md), filled by the EKF. It contains **no flight stages**: Flight Stage Control only supplies `enable` (coast). The test flight uses roll only; pitch/yaw is built, tested and switched off by configuration.

## Source of Truth requirements

| Requirement | How it is met |
|---|---|
| Compare current state with desired state | Desired state: nose along a target direction (vertical by default), roll stopped (or held). Errors from the EKF attitude and rates |
| Output desired **moments and forces**, not fin angles | `AtlasWrench` (body axes, about the CG). Requested forces are 0, because four tabs cannot command lateral force apart from moment. The achieved forces and moments are reported |
| PID / ADRC / MPC with masses, moments of inertia, constants | **ADRC** rate loops under an attitude loop. M = I·a + ω×(I·ω) with the full inertia. The vehicle CG moves the CFD moments |
| CFD equations → fin angles | All six CFD loads of every fin, rotated to body axes. Four angles solved together within the limits |
| CFD equations and servo drivers in this folder | CFD model plus generated table; servo pulse map (the PWM hardware is the platform's) |

## Pipeline (every 10 ms)

```
AtlasStateEstimate ──► attitude loop ──► ADRC rate loops ──► desired wrench (N·m)
 (EKF: attitude, rates,  (tilt, roll)     (observer estimates    │
  airspeed, altitude,                      unknown torques)       ▼
  uncertainty)                                     CFD allocation over 4 fins ──► limits ──► 4 servo pulses
                                                   (all 6 loads, real CG)          ±10°, 400 °/s
                         ▲                                                  │
                         └──── moment the applied tabs produce (CFD) ◄──────┘
```

| File | Job |
|---|---|
| [`atlas_attitude_controller.h`](atlas_attitude_controller.h) / [`.c`](atlas_attitude_controller.c) | Control law → `AtlasWrench` |
| [`atlas_fin_control.h`](atlas_fin_control.h) / [`.c`](atlas_fin_control.c) | Gating, four-fin CFD allocation, limits, servo map; the one call: `AtlasFinControl_Step(&fins, &estimate, dt, enable, &out)` |
| [`atlas_fin_model.h`](atlas_fin_model.h) / [`.c`](atlas_fin_model.c) | CFD loads and slopes of one fin |
| [`atlas_fin_model_terms.h`](atlas_fin_model_terms.h) | CFD polynomials. **Generated** by [`CFD/gen_fin_model.py`](../CFD/gen_fin_model.py) |
| [`tests/`](tests/) | Host tests and a CFD-driven rocket simulator |
| [`GROUND_TEST.md`](GROUND_TEST.md) | How to test on the bench |

## Control law

**Outer loop** (body axes):

- tilt rate = k_tilt · Rᵀ(nose × target), with k_tilt = 1.5 /s and a 0.5 rad/s limit;
- roll rate = 0, or k_roll × roll angle error in angle-hold mode.

**Inner loop, per axis: linear ADRC.**

- The plant is ω̇ = a + f, where a is the angular acceleration the tabs apply and f is everything unknown: aerodynamic damping, fin misalignment, coupling, CFD error.
- An extended state observer (bandwidth ω_o) estimates ω and f from the measured rate and the acceleration the applied tabs actually produce (CFD). Saturation therefore cannot wind it up.
- The law is a = ω_c(ω_cmd − ẑ₁) − ẑ₂.

| | ω_c | ω_o |
|---|---|---|
| Roll | 6 rad/s | 20 rad/s |
| Pitch/yaw | 3 rad/s | 12 rad/s |

**Physics:** M = I·a + ω×(I·ω), with the full inertia: estimates 14 / 0.08 / 14 kg·m², **to be measured**.

**Roll first:** pitch/yaw authority fades out as the roll rate rises from 1 to 2 rad/s. A spinning rocket's gyroscopic coupling would otherwise use all the tab authority.

## CFD allocation

Fin i sits at azimuth 90° × i (counterclockwise from above). Its six CFD loads at the current airspeed and altitude are rotated into body axes. The moments are moved from the CFD CG (0.66 m) to the vehicle CG: M − Δr × F.

The four deflections minimise Σ w_k (M_k(d) − M_cmd,k)² + λ|d|², subject to |d| ≤ 10°.

- **Solver:** 3 projected Gauss-Newton steps with analytic CFD slopes, warm-started.
- **Weights:** w_k = 1/I_k, so roll wins when the tabs can't satisfy every axis.
- **Effort term λ:** keeps the one zero-moment tab pattern (fins 0+2 against 1+3) at zero.
- **Then:** a 400 °/s slew limit and the servo map (KST X10: 1500 µs = 0°, 10 µs/deg, a sign per servo).

Results:
- **Pure roll:** four equal tabs.
- **Pitch about X:** fins 0 and 2 opposite.
- **Achieved vs. requested:** within 2 %.

**CFD use:**

- Per step, the polynomials are collapsed in airspeed and altitude (189 multiply-adds). Each fin then needs only 5-term polynomials in d.
- Single-precision float is accurate to 0.0005 N.
- Only positive deflections were simulated, so a mirror-symmetric tab is assumed. Fz, Mx and My are odd in d; Fx, Fy and Mz are even.
- Airspeed is clamped to 50–330 m/s and altitude to 100–1400 m, and the clamp is flagged. Below 50 m/s there is no control.

## Gating

| State | When | Tabs |
|---|---|---|
| OFF | `enable` false | Slew to 0°, controller reset |
| INVALID_INPUT | Needed estimate bit missing, or bad time step | 0° |
| UNCERTAIN | Airspeed σ > 30 m/s, or tilt σ > 5.7° (when attitude is used) | 0° |
| LOW_AIRSPEED | < 50 m/s | 0° |
| ACTIVE | Otherwise | Controlled |

## Tests

```sh
sh "Control Algorithm/tests/run_tests.sh"                                         # Linux/macOS/Git Bash
powershell -ExecutionPolicy Bypass -File "Control Algorithm\tests\run_tests.ps1"  # Windows (gcc on PATH)
```

The run ends with `EKF and full-stack tests passed` and `fin control tests passed`. The simulator (`tests/sim_rocket.c`) uses the CFD loads as the real aerodynamics, with servo lag, a fin-cant torque, adjustable fin effectiveness, and noisy LSM6 / ADXL375 / MS5611 data with an arbitrary mounting.

| Test | Result |
|---|---|
| C model vs. the equation text (8 points), symmetry, slopes vs. numerical derivative | Pass |
| Allocation: roll, pitch, CG shift | Equal tabs / opposite pair / smaller tabs with forward CG |
| Gating | Every state |
| True state, 1 rev/s spin: 80–320 m/s, inertia ×0.5 to ×2, servo lag 30–60 ms, fin effect ×0.6 to ×1.4 | Stopped within 5 s every time |
| True state, 3 N·m pitch torque, tilt on | Nose held within 0.5° |
| **Full stack** (sensors → EKF → control → rocket), 2 rev/s spin, fins 20 % weaker than CFD | Stopped within 2.5 s; with tilt on, nose then held within 0.2° against 1 N·m |
| Bench tables (as `FinGroundTest` runs) | Printed; see [GROUND_TEST.md](GROUND_TEST.md) |

## Compute

The firmware times the EKF, the control step and a synthetic control step with the Cortex-M7 cycle counter, and sends all three to the ground station. The deepest new call chain uses about 600 bytes of stack.

## Before flight

Measure and set:

- inertia (`inertia_kg_m2`);
- CG height (`cg_y_m`).

Check on the pad:

- tab order and directions;
- the IMU axis toward fin 0;
- trim.

All of these are in [GROUND_TEST.md](GROUND_TEST.md).
