# State Estimation

> Branch `ground-test`. This folder holds the **interface** between state estimation and control, plus a **stand-in** that fills it from raw sensors so control can be tested before the EKF exists. The EKF itself belongs to the state-estimation group and is not here yet.

## Contents

| File | What it is |
|---|---|
| [`atlas_state_estimate.h`](atlas_state_estimate.h) | **The contract.** `AtlasStateEstimate`: every value the estimator gives to control, with frame, unit and a validity bit |
| [`atlas_state_stand_in.h`](atlas_state_stand_in.h) / [`.c`](atlas_state_stand_in.c) | Stand-in estimator. Fills the contract straight from sensors, with no filtering |

Both are plain C11, with no HAL, RTOS or dynamic memory. They compile on a laptop and on the STM32H743.

## The contract: `AtlasStateEstimate`

**Frames.** These follow the Source of Truth document.

- Body frame origin: the centre of the rocket's base.
- **+Y** along the body toward the nose.
- **+X** along fin 0's span.
- **+Z** = X × Y.
- World frame: ENU (east, north, up).
- Rates follow the right-hand rule. A **positive roll rate** (about +Y) is **counterclockwise seen from above** with the nose up.

| Field | Unit | Valid bit | Used by roll control (ground test) | Notes |
|---|---|---|---|---|
| `timestamp_us` | µs (wraps) | always | — | Time of the newest measurement used |
| `body_rate_rad_s[1]` | rad/s | `ATLAS_STATE_ROLL_RATE` | **yes** | Roll rate about the nose |
| `body_rate_rad_s[0..2]` | rad/s | `ATLAS_STATE_BODY_RATES` | (pitch/yaw later) | Needs the full IMU-to-body axis map |
| `attitude_body_to_enu` | quaternion w, x, y, z | `ATLAS_STATE_ATTITUDE` | (later) | |
| `airspeed_m_s` | m/s | `ATLAS_STATE_AIRSPEED` | **yes** | True airspeed: the CFD equations need it |
| `altitude_msl_m` | m | `ATLAS_STATE_ALTITUDE` | **yes** | Above mean sea level: the CFD equations need it |
| `velocity_enu_m_s` | m/s | `ATLAS_STATE_VELOCITY` | (later) | |

**Rules for any producer (stand-in or EKF):**

- Set a field's bit in `valid` only when the field can be trusted.
- Control treats a missing bit as "no data" and returns the fins to 0°.
- Leave everything you do not estimate at 0, with its bit clear.

**How control consumes it** (once per control step, 100 Hz):

```c
AtlasStateEstimate est;          /* filled by the stand-in now, by the EKF later */
AtlasFinControlInput in;
AtlasFinControl_InputFromState(&est, dt_s, enable, &in);   /* Control Algorithm/atlas_fin_control.h */
AtlasFinControl_Step(&fins, &in, &out);
```

Swapping the stand-in for the EKF changes no control code. The EKF only has to fill `AtlasStateEstimate`.

## Stand-in: which sensor gives which input

This is how the ground test runs control **without state estimation**:

| Contract field | Sensor | Raw data | How the stand-in gets the value |
|---|---|---|---|
| Roll rate | **LSM6DSV16B** gyro (480 Hz FIFO, µs timestamps) | deg/s, IMU axes | (gyro − bias) projected on the nose axis, × π/180. The bias is the mean gyro while still. The nose axis is the mean accelerometer "up" while the rocket stands nose-up, so **the board may be mounted in any orientation** |
| Altitude MSL | **MS5611** barometer (10 Hz) | Pa | ISA pressure altitude: 44330.77 × (1 − (p / 101325)^0.190263). This is the air density the CFD's altitude stands for |
| Airspeed | — (none on the ground) | — | **Fixed test value** given by the caller (100 m/s in the ground test). On the bench the real airspeed is 0, and the CFD has no data below 50 m/s, so the test pretends to fly at 100 m/s |
| Body rates, attitude, velocity | — | — | Not provided (bits clear). Left for the EKF |

**Calibration** (the Source of Truth puts start-up calibration in the sensor layer):

- Every IMU sample goes to `AtlasStandIn_Calibrate(accel_g, gyro_dps, dt)`.
- A sample counts only when the rocket is still: |gyro| < 5 °/s and ||a| − 1 g| < 0.05 g.
- The bias and "up" are averaged over still samples: a running mean for 5 s, then a 5 s time constant.
- `AtlasStandIn_Ready()` is true after **2 s of still samples**.
- Then `AtlasStandIn_Estimate(...)` fills the contract.

## What the EKF should provide (and why)

| Need | Why | Sensors available |
|---|---|---|
| **Airspeed** (most important) | The CFD equations scale strongly with airspeed (load ∝ V² roughly). The stand-in has none in flight; the old firmware integrates the ADXL375, which drifts | ADXL375 ±200 g at 400 Hz (never saturates in boost), LSM6DSV16B ±16 g (saturates in boost), barometer, GNSS velocity |
| **Roll rate** | Feedback for the roll controller | LSM6DSV16B gyro, MMC5983MA magnetometer (100 Hz) for drift |
| **Altitude MSL** | Second CFD input (weaker effect) | MS5611 (10 Hz; errors near Mach 1), GNSS height |
| Attitude, body rates, velocity | Pitch/yaw control and the flight-stage logic later | All of the above |

Sensors on Atlas for this test: LSM6DSV16B, ADXL375, MMC5983MA, MS5611 and NEO-M9N GNSS. The BNO085 is not used.

## Tests

`Control Algorithm/tests/test_fin_control.c` covers the stand-in:

- calibration with the board on its side;
- moving samples are ignored;
- roll rate along the nose with the bias removed;
- ISA altitude;
- airspeed validity;
- the contract-to-controller-input mapping.

Run it from the repository root:

```sh
sh "Control Algorithm/tests/run_tests.sh"
```
