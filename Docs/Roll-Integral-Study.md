# Roll integral-control simulation study

The host test [test_roll_disturbance.c](../Tests/test_roll_disturbance.c) extends
the one-axis closed loop in `test_roll.c` to compare the production controller
with `Ki` of 0, 10, 40 and 100 s⁻³. These are **simulation points, not flight
recommendations**. The default flight configuration is unchanged.

## Method

Every run holds the controller in eligible Coast for a hypothetical eight
seconds. The plant uses the same neutral-relative mirrored roll coefficients as
the existing test, four fins, the production inverse, nominal gains and 0.18
kg m² controller inertia. It runs the controller at 960 Hz, applies its fin
travel and slew limits, and holds integer PWM values at 333 Hz. The plant is
integrated at the controller rate. The modeled attitude and gyro rate are fed
back exactly; the simulated 0.05 rad/s gyro bias is exactly compensated.

Each of these six scenarios runs in both roll directions for all four gains,
giving 48 runs. Airspeed and 700 m MSL altitude remain fixed within each run.
The torque values, extra lag and plant mismatch are illustrative; they are not
measurements or an estimate of actual flight disturbances.

| Scenario | Initial state and external torque | Plant or limit changes |
| --- | --- | --- |
| Constant | Starts at zero angle/rate; ±0.5 N·m throughout | 200 m/s; default ±30° fin limit |
| Mismatch | Starts at zero; ±0.5 N·m throughout | 150 m/s; 80% modeled fin effectiveness, actual inertia 0.22 kg m², additional 30 ms first-order servo lag |
| Reversal | Starts at zero; ±0.5 N·m reverses at 4 s | 300 m/s; 85% effectiveness, actual inertia 0.20 kg m², additional 30 ms servo lag |
| Limited | Starts at zero; ±0.5 N·m until 3 s, ±2.4 N·m until 3.4 s, then ∓0.5 N·m | 200 m/s; deliberately reduced ±3° fin cap. At that cap, the assumed plant supplies about 2.05 N·m, less than the brief applied torque. |
| Full limit | Starts at ±0.75 rad and zero rate; ±0.5 N·m throughout | 200 m/s; default ±30° limit and full CFD authority limit |
| Transient | Starts at ±0.25 rad and ±0.5 rad/s; no external torque | 200 m/s; default limits |

The CSV output reports the time-weighted RMS true roll error over eight seconds,
the mean absolute error during seconds 3–4 and 7–8, final and peak true roll,
peak rate, time flagged saturated, time at the CFD authority limit, time
software-slew-limited, mean cumulative modeled fin travel, and peak integral
state. The integral state can be nonzero even with `Ki = 0`; only `Ki × I`
contributes to the command.

## Results

Representative positive-direction results are below; the negative-direction
runs mirror them to the displayed precision. Error and peak values are degrees.

| `Ki` (s⁻³) | Constant: mean error, 3–4 s | Constant: mean error, 7–8 s | Reversal: peak absolute roll | Limited: peak absolute roll | Limited: mean error, 7–8 s |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | 1.066 | 1.066 | 1.544 | 17.139 | 1.066 |
| 10 | 0.848 | 0.641 | 1.883 | 16.917 | 1.051 |
| 40 | 0.417 | 0.131 | 2.493 | 16.481 | 0.708 |
| 100 | 0.087 | 0.004 | 2.841 | 16.144 | 0.176 |

For the constant disturbance, integral action reduces the late error, including
in the mismatch scenario: its 7–8 s error decreases from 1.396° with PD to
0.840°, 0.173°, and 0.005° for the three nonzero gains. However, the reversal
case reaches a larger peak as gain increases. The deliberately reduced-authority
case hits its fin cap for about 0.50 s and experiences a large excursion at all
gains. In the full-limit case the CFD inverse reports limited authority for about
0.051 s and software slew limiting is active for about 0.11 s.

These results show a benefit **for the assumed persistent torque**, not that an
integral gain is flight-ready or that 100 s⁻³ is preferable. The zero-noise,
one-axis plant uses the controller's own CFD shape; the mismatch cases only
scale its effectiveness and vary inertia and servo lag. No independent
aerodynamics, wind, changing trajectory, uncorrected gyro or attitude bias,
vibration, measured servo response, or flight data are modeled. The fixed
eight-second Coast is illustrative. Very small reported errors should not be
read as real-world accuracy.

## Sensitivity of the recorded comparison

The host study's `--readout` mode samples the original simulated roll at the
[SD recorder's 10 Hz cadence](../Logging/FORMAT.md#roll-control-diagnostics).
It samples exactly on the 100 ms marks. The interval after 7 s through 8 s
contains ten readings. Each reading starts with the **signed** displacement
from the roll reference. The check adds an illustrative residual angle bias
of 0° or ±0.20° and uniform readout noise between −0.10° and +0.10° before
taking its magnitude. The controller still receives the original attitude and
rate. These error magnitudes are assumptions.

The table gives expected last-second mean absolute indicated roll in degrees
for the positive constant-torque case. The expectation is calculated exactly
over the noise distribution at each sample.

| Readout | PD | Ki = 10 | Ki = 40 | Ki = 100 |
| --- | ---: | ---: | ---: | ---: |
| Clean 10 Hz samples | 1.0662 | 0.6385 | 0.1293 | 0.0038 |
| Noise only | 1.0662 | 0.6385 | 0.1293 | 0.0501 |
| Noise and −0.20° bias | 0.8662 | 0.4385 | 0.0756 | 0.1962 |
| Noise and +0.20° bias | 1.2662 | 0.8385 | 0.3293 | 0.2038 |

A negative bias swaps the apparent order of the two smallest errors. The
opposite bias does the same in the negative-torque run. The larger contrasts
remain distinguishable. In both roll directions, the clean PD versus Ki = 100
gap at 10 Hz is 1.062° for the constant-torque late error and 1.282° for the
reversal peak. A readout error bounded by 0.30° per sample shifts either a
mean absolute error or a peak absolute value by at most 0.30° at those same
sample times. A gap larger than 0.60° therefore retains its sign for any noise
realization within that bound.

Sixteen of the 48 original runs include the 30 ms first-order servo lag. The
late-error trend holds in the lagged mismatch case, and the peak-error trend
holds in the lagged reversal case. Airspeed, inertia and fin effectiveness also
differ across cases, so the study cannot isolate the effect of lag. Altitude
stays at 700 m MSL and airspeed stays fixed for the duration of each run.
Noise or residual bias in the feedback loop and changing conditions during a
trajectory remain open questions about physical performance.

A separate [host HIL regression](../Tests/test_hil.c) moves virtual altitude
and speed outside their allowed ranges one at a time with an integral already
accumulated. Each transition clears the integral and commands neutral on all
four outputs at the next simulated control sample. This checks inhibition
during a change of conditions.

## Reproduce

Configure the host preset as described in the main README, then run:

```powershell
cmake --build --preset host --target roll_disturbance_tests
ctest --preset host -R roll_disturbance_comparison -V
.\build\windows\host\roll_disturbance_tests.exe --readout
```

The test checks both signs, valid and finite controller operation, integral
bounds, freezing on saturation, actual cap/CFD-limit coverage, and reset to
neutral on Coast exit. It also checks that the highest tested integral gain
reduces late error in the constant-disturbance scenario. These checks do not
establish robustness across the unmodeled flight conditions above.
