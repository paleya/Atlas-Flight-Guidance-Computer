New repository for Atlas Flight Guidance computer. 

Ensure documentation is detailed on how each component is used when you input new code (especially if it is AI'd).
Currently, interpretation on the original flight guidance computer code is being done to understand the file and have a more efficient code base.

Source: [`Atlas-Flight-Guidance-Computer`](https://github.com/smichaelson/Atlas-Flight-Guidance-Computer)

## Branch `ground-test`: fin-tab control and state estimation, testable on the bench

This branch adds the **control algorithm** for the fin tabs and a **reference EKF** for its inputs, in a form that can be tested on Atlas before the flight-stage logic exists (that is another group's work).

| Folder | Added here |
|---|---|
| [`Control Algorithm/`](Control%20Algorithm/readme_control_algorithm.md) | Attitude controller with ADRC rate loops, outputting desired moments and forces (vehicle inertia and CG); CFD allocation over the four tabs; servo pulses; host tests with a CFD-driven rocket simulator; the [bench test](Control%20Algorithm/GROUND_TEST.md) |
| [`State Estimation/`](State%20Estimation/readme_state_estimation.md) | The **contract** control reads (`AtlasStateEstimate`: attitude, rates, velocity, position, airspeed, altitude, uncertainties) and a 15-state **error-state EKF** fusing LSM6DSV16B, ADXL375, MS5611, GNSS and (optionally) MMC5983MA |
| [`CFD/`](CFD/readme_CFD.md) | The CFD fin-load fit and the script that generates its C table |

```
Sensors ──► EKF ──► AtlasStateEstimate ──► attitude + ADRC ──► desired moments ──► CFD allocation ──► 4 servo pulses
                    (contract)                                                     (4 fins, limits)
                                     ▲
              Flight Stage Control ──┘ enable (coast in flight; armed in the bench test)
```

Test flight configuration: **roll only** (stop the spin in coast); pitch/yaw is built, tested in simulation and on the bench, and switched off for flight.

All code here is plain C11 (no HAL, RTOS or dynamic memory) and passes its host tests: `sh "Control Algorithm/tests/run_tests.sh"`. The board firmware for the flight computer and the ground station is now in this branch: start at [README.md](README.md). [`Control Algorithm/roll_adrc.c`](Control%20Algorithm/roll_adrc.c) connects the control files above to it. The firmware's own estimator is [`State Estimation/eskf.c`](State%20Estimation/eskf.c), and its flight stages are in [`Flight State Control/phase.c`](Flight%20State%20Control/phase.c).
