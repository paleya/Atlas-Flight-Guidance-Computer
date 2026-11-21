# Control Algorithm

> Branch `ground-test`. This folder holds the fin-tab roll controller and the CFD fin-load model, ready to run on Atlas. The first goal is to show, on the ground, that the controller works once activated. It contains **no flight stages**: deciding when to activate it (coast) belongs to Flight Stage Control. Its inputs come only through the state-estimation contract, so the EKF can be added later without changing this code.

## What it does

The rocket steers with **four fin tabs**, one KST X10 servo in each main fin. For the test flight the controller only **stops the roll**.

The Source of Truth document says the control algorithm must output desired forces and moments, not fin angles, and that the CFD equations turn those into fin angles. The code follows that:

```
state estimate ──► roll-rate PID ──► desired wrench (roll moment, N·m)
 (roll rate,        (uses roll                │  allocation: each fin gets 1/4 of the moment
  airspeed,          inertia)                 ▼
  altitude)                       CFD inverse: deflection that gives that moment
                                  at this airspeed and altitude
                                              │  limits: ±10°, 400 °/s; anti-windup
                                              ▼
                                  4 servo pulses (1000–2000 µs)
```

The PID's gains are angular-acceleration units, so they do not change with speed. The CFD inverse supplies all the speed and altitude dependence. That is why the fin-load equations are used rather than tuning a PID on fin angle.

## Files

| File | Job |
|---|---|
| [`atlas_roll_controller.h`](atlas_roll_controller.h) / [`.c`](atlas_roll_controller.c) | Control law: roll-rate PID → `AtlasWrench` (forces and moments, body frame). Replace it with ADRC or MPC without touching the rest |
| [`atlas_fin_model.h`](atlas_fin_model.h) / [`.c`](atlas_fin_model.c) | CFD model: six loads of one fin, and the roll-moment inverse |
| [`atlas_fin_model_terms.h`](atlas_fin_model_terms.h) | CFD polynomials as a term table. **Generated** by [`CFD/gen_fin_model.py`](../CFD/gen_fin_model.py); do not edit |
| [`atlas_fin_control.h`](atlas_fin_control.h) / [`.c`](atlas_fin_control.c) | Gate, allocation to four fins, limits, servo map; `AtlasFinControl_InputFromState()` reads the [state-estimation contract](../State%20Estimation/readme_state_estimation.md) |
| [`tests/`](tests/) | Host tests: model vs. equations, inverse, signs, gating, closed-loop roll simulations, stand-in, ground-test chain |
| [`GROUND_TEST.md`](GROUND_TEST.md) | How to test it on Atlas without flying |

Everything is plain C11, with no HAL, RTOS or dynamic memory. It depends only on `State Estimation/atlas_state_estimate.h`.

## Using it

```c
#include "atlas_fin_control.h"

static AtlasFinControl fins;
AtlasFinControlConfig cfg;
AtlasFinControl_DefaultConfig(&cfg);
cfg.servo_us_per_deg[2] = -10.0f;          /* a servo mounted the other way round */
AtlasFinControl_Init(&fins, &cfg);

/* every 10 ms, on the newest IMU sample: */
AtlasFinControlInput in;
AtlasFinControlOutput out;
AtlasFinControl_InputFromState(&estimate, dt_s, enable, &in);  /* enable: coast in flight, armed on the ground */
AtlasFinControl_Step(&fins, &in, &out);
/* send out.pulse_us[0..3] to the four servos */
```

`AtlasFinControl_Hold(&fins, deg, &out)` commands a fixed deflection on every fin, for neutral or a direction check.

**What the platform must provide:**

- a call every 10 ms;
- the elapsed time;
- four PWM outputs (KST X10: 1500 µs = 0°, 10 µs per degree);
- an `AtlasStateEstimate`.

## Signs (check these on the hardware)

- **Positive roll rate:** counterclockwise seen from above, nose up.
- **Positive deflection:** the CFD's sign. It gives lift toward each fin's +z, which is a **clockwise** roll moment seen from above.
  - For a trailing-edge tab, the trailing edge moves **counterclockwise** seen from above.
  - To stop a counterclockwise spin, all four tabs deflect positive. Their trailing edges move the same way the rocket spins.
- **Servo direction:** each servo has its own sign, the sign of `servo_us_per_deg[i]`, set from the direction check in [GROUND_TEST.md](GROUND_TEST.md).

## Defaults

| Setting | Value | Note |
|---|---|---|
| Kp | 6 /s | Rate error → angular acceleration |
| Ki | 9 /s² (0 in the ground test) | Ki = Kp²/4: critically damped, time constant about 0.33 s |
| Kd | 0 | Gyro derivative is noisy |
| Roll inertia | 0.08 kg·m² | **Estimate: measure it** (bifilar pendulum) |
| Moment limit | ±20 N·m | |
| Deflection limit | ±10° | CFD covers 30° |
| Slew limit | 400 °/s | Below the KST X10 speed at 8.4 V |
| Minimum airspeed | 50 m/s | Lowest CFD airspeed; below it the fins return to 0° |

Anti-windup: the integrator stops growing while the fins are at their limit in that direction.

## The CFD model in C

- **Per step:** `AtlasFinModel_At(V, h)` collapses all six polynomials into degree-4 polynomials in d (189 multiply-adds). Each later evaluation is a 5-term Horner sum.
- **Inverse:** `AtlasFinModel_DeflectionForRoll()` uses 20 bisection steps, a fixed cost resolving to 0.00003°. It is robust to the fit's flat spots. Across the envelope My falls steadily with d, so each moment has exactly one deflection.
- **Precision:** single-precision float is accurate to 0.0005 N on loads up to 120 N.
- **Range and symmetry:** see [CFD](../CFD/readme_CFD.md). Airspeed and altitude are clamped to the sampled range and the clamp is flagged. Odd loads (Fz, Mx, My) have the fit's 0° offset removed and are linear below 1°.

Roll authority of one fin at 1°, 700 m: about 0.03 N·m at 80 m/s, 0.10 N·m at 150 m/s, 0.29 N·m at 250 m/s.

## Compute

Per step: about 190 multiply-adds for the model, 20 bisection steps of two degree-4 polynomials, and six loads for logging. That is a few thousand cycles, under 0.1 % of the 480 MHz STM32H743 at 100 Hz, so no lookup table is needed.

The ground-test firmware measures the real number with the cycle counter. See [GROUND_TEST.md](GROUND_TEST.md#compute).

## Tests

```sh
sh "Control Algorithm/tests/run_tests.sh"                                   # Linux/macOS/Git Bash
powershell -ExecutionPolicy Bypass -File "Control Algorithm\tests\run_tests.ps1"   # Windows
```

Expected ending: `fin control tests passed`. The tests check:

- **The C model** against the equation text at eight points.
- **Symmetry and range clamping.**
- **Moment → deflection → moment** across 60–330 m/s and 100–1400 m. The worst error is 0.00001°.
- **The sign chain:** a counterclockwise spin gives a clockwise moment and a positive deflection.
- **Gating:** off, low airspeed and invalid input all return the fins to 0°.
- **Slew, saturation and anti-windup.**
- **Closed-loop roll simulations.** Each stops a 1 rev/s spin within 3 s, with a servo lag and a fin-cant torque:
  - 80–320 m/s;
  - half and twice the inertia;
  - a 60 ms servo lag.
- **The stand-in estimator.**
- **The ground-test chain.** It prints the expected deflections.

## Toward the final rocket

- **Control law:** pitch/yaw, ADRC or MPC filling the whole `AtlasWrench`.
- **Allocation:** solve the four deflections for roll, pitch and yaw together. Opposite fins deflected differentially give pitch/yaw through Mx; the model already evaluates all six loads.
- **Inputs:** the EKF fills `AtlasStateEstimate`.
- **Activation:** Flight Stage Control sets `enable` (coast only).
