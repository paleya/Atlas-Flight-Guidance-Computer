New repository for Atlas Flight Guidance computer. 

Ensure documentation is detailed on how each component is used when you input new code (especially if it is AI'd).
Currently, interpretation on the original flight guidance computer code is being done to understand the file and have a more efficient code base.

Source: [`Atlas-Flight-Guidance-Computer`](https://github.com/smichaelson/Atlas-Flight-Guidance-Computer)

## Branch `ground-test`: fin-tab control, testable on the ground

This branch adds the **control algorithm** for the fin-tab test flight (stop the roll), in a form that can be tested on Atlas **before** flight stages and state estimation exist. It contains no flight-stage logic; Flight Stage Control (another group) will decide when control is enabled.

| Folder | Added here |
|---|---|
| [`Control Algorithm/`](Control%20Algorithm/readme_control_algorithm.md) | Roll-rate PID → desired roll moment → CFD inverse → four fin-tab deflections and servo pulses; host tests; the [ground test procedure](Control%20Algorithm/GROUND_TEST.md) |
| [`CFD/`](CFD/readme_CFD.md) | The CFD fin-load fit and the script that generates its C table |
| [`State Estimation/`](State%20Estimation/readme_state_estimation.md) | The **contract** control reads (`AtlasStateEstimate`: roll rate, airspeed, altitude, …) and a sensor-direct **stand-in** that fills it until the EKF exists; which sensor gives which input |

How the pieces fit:

```
Sensors ──► State Estimation ──► AtlasStateEstimate ──► Control Algorithm ──► 4 servo pulses
            (stand-in now,        (contract: frames,        (PID → moment →
             EKF later)            units, valid bits)         CFD inverse)
                                                      ▲
                               Flight Stage Control ──┘ enable (coast only; armed on the ground test)
```

All code here is plain C11 (no HAL, RTOS or dynamic memory) and passes its host tests: `sh "Control Algorithm/tests/run_tests.sh"`. Until this repository has its own board platform, the flashable ground-test image is built from the original firmware (branch `fin-tab-control`, preset `FinGroundTest`), which compiles these same files.
