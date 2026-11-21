# State Estimation

> Branch `ground-test`. This folder holds the **contract** between state estimation and control, and a **reference EKF** that fills it from Atlas's sensors. The state-estimation group can adopt, extend or replace the EKF. Control reads only the contract, so a replacement changes no control code.

| File | What it is |
|---|---|
| [`atlas_state_estimate.h`](atlas_state_estimate.h) | **The contract.** `AtlasStateEstimate`: every value given to control, with frame, unit, validity bit and one-sigma uncertainty. `AtlasState_Polar()` gives the polar form |
| [`atlas_ekf.h`](atlas_ekf.h) / [`.c`](atlas_ekf.c) | Reference 15-state error-state EKF |

Plain C11, with no HAL, RTOS or dynamic memory. It compiles on a laptop and on the STM32H743. Tests are in [`Control Algorithm/tests/test_ekf.c`](../Control%20Algorithm/tests/test_ekf.c).

## The contract

**Frames** (Source of Truth):

- Body origin at the centre of the rocket's base.
- **+Y** along the body toward the nose, **+X** along fin 0's span, **+Z** = X × Y.
- Fins 0–3 are numbered **counterclockwise seen from above**.
- World frame: **ENU**, with the origin at the pad.
- A positive roll rate (about +Y) is counterclockwise seen from above.

| Field | Unit | Valid bit | Used by control |
|---|---|---|---|
| `attitude_body_to_enu` (w, x, y, z), `tilt_std_rad`, `heading_std_rad` | — / rad | `ATLAS_STATE_ATTITUDE` | Tilt (pitch/yaw) hold; roll-angle hold |
| `body_rate_rad_s[3]` (X, roll, Z) | rad/s | `ATLAS_STATE_BODY_RATES` | **Always** |
| `airspeed_m_s`, `airspeed_std_m_s` | m/s | `ATLAS_STATE_AIRSPEED` | **Always** (CFD input) |
| `altitude_msl_m`, `altitude_std_m` | m | `ATLAS_STATE_ALTITUDE` | **Always** (CFD input) |
| `position_enu_m`, `velocity_enu_m_s`, `velocity_std_m_s`, `acceleration_enu_m_s2` | m, m/s, m/s² | `POSITION`, `VELOCITY`, `ACCELERATION` | Flight stages, telemetry, log |
| — | — | `ATLAS_STATE_HEADING` | Set only when east/north are tied to real directions |

**Rules:**

- Set a field's bit only when it can be trusted. Control returns the fins to 0° when a needed bit is missing.
- Control also refuses to act when the **airspeed sigma exceeds 30 m/s**, or the **tilt sigma exceeds 5.7°** while attitude is in use.

```c
AtlasStateEstimate est;
AtlasEkf_GetState(&ekf, &est);                        /* or any other estimator */
AtlasFinControl_Step(&fins, &est, dt_s, enable, &out); /* Control Algorithm/atlas_fin_control.h */
```

## The reference EKF

**State.** The nominal state is attitude (IMU → ENU), velocity, position, gyro bias and accelerometer bias. The 15-dimensional error state is attitude error (IMU frame), velocity, position, gyro bias and accelerometer bias.

**Propagation, per IMU sample:**

- q ← q ⊗ Exp((ω − b_g) dt);
- v ← v + (R(f − b_a) + g) dt;
- p ← p + v dt.

The covariance P ← F P Fᵀ + Q uses F = I + A·Δt every 4 samples (120 Hz), with:

```
d(δθ)/dt = −[ω]× δθ − δb_g
d(δv)/dt = −R [f]× δθ − R δb_a
d(δp)/dt = δv          (biases: random walk)
```

**Updates.** Sequential scalar updates, each gated at 5σ (chi-square):

| Sensor | Rate | Use |
|---|---|---|
| **LSM6DSV16B** gyro + accel | 480 Hz FIFO | Propagation |
| **ADXL375** (±200 g) | each step | Replaces the acceleration along the nose while an LSM6 axis clips (±16 g, boost); its axes are learned from its pad reading |
| Still detector (IMU) | 120 Hz while still | Zero-velocity and gravity updates: tilt, gyro and accelerometer bias |
| **MS5611** | 10 Hz | Altitude; σ 1.5 m, 30 m above 200 m/s (transonic pressure error) |
| **NEO-M9N GNSS** | each 3D fix | Position and velocity with the receiver's accuracies (floors 2.5 m, 0.3 m/s); origin matched to the estimate at the first fix |
| **MMC5983MA** | 100 Hz | Heading; off until its axis map is verified |

**Alignment** happens on the pad after 1 s still, nose up:

- tilt from the mean accelerometer;
- gyro bias from the mean gyro;
- pad altitude from the barometer.

The body axes come from the mounting. **+Y = measured "up"**, so the board may be mounted any way round. **+X = `fin0_axis_imu`**, made perpendicular. Heading is arbitrary until the magnetometer or GNSS velocity provides it; tilt, rates, velocity, altitude and airspeed do not need it.

**Airspeed** = |velocity|, which assumes no wind. Its sigma comes from the velocity covariance along the velocity direction.

**Host results** (simulated noisy sensors, gyro bias, board on its side):

| Case | Result |
|---|---|
| Pad, 3.5 s | Nose error < 0.01°, roll rate 0.002 rad/s, altitude within 0.01 m |
| 8 g boost then coast | Speed 89.1 vs 89.1 m/s, altitude 0.2 m, nose 0.1°, roll rate within 0.001 rad/s |
| 20 g boost (LSM6 clips) | Speed 102.1 vs 102.1 m/s, nose 0.13° |
| Barometer +1000 m outlier | Rejected |
| EKF in the control loop | Spin from 2 rev/s stopped within 2.5 s of coast, with the fins 20 % weaker than the CFD |

## Open items for the state-estimation group

- **Wind:** airspeed currently equals ground speed.
- **Magnetometer:** verify the MMC5983MA-to-IMU axis map and hard-iron offset, then enable heading.
- **Rail tilt:** the pad "up" defines the nose axis, so a rail tilt becomes a mounting error of the same angle. Use the rail angle, or estimate it.
- **Validation:** validate on recorded flight data. The SD log holds the EKF state and the raw sensors.
