# Apogee confirmation and pressure handling review

22 November 2026. This update covers the flight observer, ESKF pressure fusion,
delayed GNSS replay, recovery altitude consumers and ground display. It supersedes
the apogee and barometer sections of the earlier flight reference and its PDF/Word
exports. Current thresholds are in `Flight State Control/phase.c` and
`Helpers/baro_guard.h`.

Apogee confirmation now depends on downward **vertical** motion and falling
altitude. High horizontal speed and a nose-up attitude do not prevent confirmation.
Suspect pressure is excluded from navigation, phase evidence and recovery altitude;
fresh GNSS and inertial evidence can confirm apogee during that exclusion.

These changes qualify software behavior in the tested cases. They do not qualify
the assembled pressure installation, recovery timing or vehicle for supersonic
flight. In the pressure-excluded ballistic tests below, confirmation occurs
**1.3–3.1 seconds after the apex**. That delay is a material recovery-design input.

## What confirms apogee

The observer can confirm from Coast or the legacy Ascent state. Navigation uses
North-East-Down: upward velocity has negative `vD`, downward velocity positive.
Horizontal velocity is absent from the apogee decision.

The following conditions must all persist for 500 ms:

- Valid estimated motion no older than 100 ms, smoothed `vD > 0.5 m/s` and
  `aD > -2 m/s²`. Motion trends use a 150 ms time constant. A gap over 250 ms
  restarts persistence.
- A valid 3D GNSS fix no older than 300 ms with positive accuracy estimates:
  `hAcc ≤ 5 m`, `vAcc ≤ 8 m`, `sAcc ≤ 1 m/s`. Freshness also checks advancing
  receiver epochs; repeating an old epoch cannot renew its observation time.
- GNSS Down velocity greater than `max(0.5 m/s, 2 × sAcc)`. A descent window
  begins at this condition and resets when it ceases or the GNSS evidence fails.
  At least three distinct epochs spanning at least 200 ms are required.
- Current GNSS height plus its two-accuracy margin must be at least 0.5 m below
  both the historical peak's lower margin and the descent-window start's lower
  margin. Altitude must actually fall within the window. A stationary or rising
  position below an old peak cannot pass solely because its velocity reports down.
- If pressure is qualified, median height must be more than 1 m below its trusted
  peak and the smoothed barometric climb rate below 0.5 m/s. Missing or quarantined
  pressure is excluded from this conjunction; fresh GNSS and ESKF descent remain
  mandatory.

GNSS altitude changes are checked against displacement implied by adjacent
vertical velocities before updating the peak. Backward/out-of-range receiver
epochs, large jumps and stale evidence reset the descent window. A receiver gap
over one second establishes a new peak; an old peak does not certify an unobserved
trajectory. Minimum uncertainty floors are 0.5 m for altitude and 0.1 m/s for
speed. These margins are engineering checks using receiver accuracy estimates,
not a demonstrated probability of false deployment. GNSS and ESKF are correlated
because the ESKF also fuses GNSS.

The GNSS service discards completed packets whose last-byte capture is more than
100 ms old or future-dated, before publishing them or forwarding them to the
estimator. Rejections increment `gnss_bad`; discarded packet contents are not
archived as fresh GNSS observations. This bounds UART queue delay. The observer's
300 ms age is still measured from publication, so it can include up to 100 ms of
earlier queue delay plus receiver solution/transmission latency. The ESKF separately
uses PPS/receiver epochs for its delayed update. This guard does not establish a
300 ms end-to-end measurement-age guarantee.

The runtime publishes the Apogee phase event, apogee report and Descent transition
in order. If pressure stops arriving, the supervisor continues the observer every
20 ms once the last pressure is older than 200 ms. It never republishes old
pressure with a new timestamp.

## How nose direction is used

The primary gyroscope propagates the ESKF quaternion. The observer uses the body
nose axis projected onto navigation Down, `R_NB[2][0]`, rather than Euler pitch or
integrating a second independent gyro attitude.

After seeing a clearly upward nose (`nose_down < -0.5`), a projection above
`-0.1` for 200 ms latches `tilt_over=1` for diagnostics. This indicates an observed
change toward horizontal/downward orientation. It is not proof of the velocity
zero crossing: the airframe can tilt while still rising or descend nose-up.

Finite valid attitude and rate data are required. The previous arbitrary
20 rad/s angular-rate veto is removed. Tests include nose-up descent and 30 rad/s
roll; sensor saturation or an invalid navigation estimate still invalidates
motion evidence.

## Pressure quarantine and requalification

The previous noise-variance increase above 260 m/s reduced ESKF pressure weight
but left the phase observer and recovery altitude exposed. Increasing variance
alone also cannot establish that a static-port measurement represents ambient
pressure.

| Check | Current behavior |
| --- | --- |
| High speed | Block pressure at full three-dimensional speed ≥220 m/s. The observer uses the greater of fresh ESKF and valid fresh GNSS speed. The filter checks prediction and accepted GNSS-correction speeds. |
| Invalid evidence | Invalid speed, invalid pressure or an observation gap over 250 ms blocks qualification. Pressure outside 10,000–120,000 Pa is invalid. |
| Speed recovery | After blocking, require speed ≤180 m/s continuously for one second. A single slow reading or zero-duration update earns no recovery time. |
| Pressure jump | In flight, reject an altitude step exceeding `4 + 2*abs(vD)*dt + 25*dt²` metres between nearby observations. |
| Height disagreement | When qualified GNSS and pad references are available, reject pressure height differing from GNSS pad-relative displacement by more than `max(25 m, 3*(current_vAcc + pad_vAcc))`. |
| Airborne requalification | After any airborne exclusion, fresh GNSS agreement is mandatory, followed by fresh median priming. A stable but large pressure offset cannot recover on elapsed time alone. |
| Filtering | Only qualified samples enter the three-sample median and 150 ms barometric trend. Excluded samples cannot increase the trusted pressure peak or establish a landing window. |

These 220/180 m/s thresholds are conservative implementation choices below the
previous 260 m/s onset. They are **ground-speed guards, not Mach measurements**.
Mach depends on air-relative velocity and local speed of sound, which depends on
temperature. The available navigation velocity does not independently measure
wind or true airspeed. [NASA Mach number reference](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/role-of-the-mach-number/)

Static-port position, flow angle, chamber venting, pressure lag and leakage require
installation-specific characterization. Software cannot reconstruct ambient
pressure reliably from an arbitrary shock-disturbed port using this sensor alone.
The adopted strategy is to exclude suspect observations and preserve navigation
through the other sensors. [NASA pressure instrumentation and calibration reference](https://ntrs.nasa.gov/citations/19800015804)

## Consistent treatment through the system

- **ESKF:** the observer's physical qualification accompanies each pressure
  observation. A rejected pressure update changes neither nominal state nor
  covariance. The existing statistical innovation gate remains in addition to
  physical qualification.
- **GNSS replay:** cached pressure observations retain acquisition-time trust.
  A later corrected velocity cannot re-admit an observation originally excluded
  as physically suspect. Replay also retains the slower pending qualification
  window when merging with the live filter.
- **Duplicate timestamps:** rejected raw observations cannot inherit the previous
  trust flag. Publication and the asynchronous estimator mailbox both enforce
  this rule.
- **Recovery altitude:** a nonfuture pressure record no older than 200 ms must
  have both `relative_valid=1` and `filtered_valid=1`. Raw-only, stale and
  quarantined records cannot establish an above-threshold observation or cross
  below a configured altitude. Altitude channels wait for valid evidence;
  confirmed-apogee channels consume the event independently of pressure validity.
- **Logs and display:** raw pressure remains available for analysis. `pressure_trusted`,
  `filtered_valid` and `tilt_over` distinguish observations and evidence. Compact
  airborne height uses filtered height and its validity. The dashboard excludes
  explicitly unqualified pressure from its primary altitude fallback.
- **Peak reporting:** `peak_complete=0` marks any airborne pressure exclusion.
  The recorded pressure peak is then a partial observation, not a verified maximum
  altitude. The ground display labels it accordingly.

Confirmed apogee describes the vertical trajectory. It does not certify an
acceptable parachute airspeed. Configured apogee recovery remains eligible at high
horizontal velocity; the recovery design must accommodate the resulting speed.

## Confirmation latency

The regression uses 450 m/s constant horizontal velocity, unavailable pressure,
ideal ballistic vertical motion `h=H-g*t²/2`, GNSS at 10 Hz, observer updates at
50 Hz and GNSS speed accuracy 0.1 m/s. Measurements follow the ideal trajectory;
the listed vertical accuracies set the confidence margins. This is a controlled
logic test, not an aerodynamic flight prediction or a worst-case latency bound.

| Reported GNSS vertical accuracy | Confirmation after apex | Ballistic altitude lost by confirmation |
| --- | --- | --- |
| 0.5 m | 1.30 s | about 8.3 m |
| 2 m | 1.90 s | about 17.7 m |
| 8 m | 3.10 s | about 47.1 m |

The descent window starts with confidence-positive Down velocity, so the peak
and window-height checks overlap in time. They do not require two successive
large altitude drops. The final 500 ms persistence remains.

GNSS loss, unacceptable accuracy, a failed estimator or continuing disagreement
can delay confirmation indefinitely. There is no new barometer-only fallback.
Pressure-excluded flight, sensor error correlations and the maximum acceptable
confirmation delay need validation against the actual trajectory and recovery
hardware before relying on these thresholds in flight.

## Review and verification

Three separate reviewers traced the phase logic, pressure/filter/replay path and
recovery consumers, then cross-reviewed the combined implementation. The review
found and corrected raw-pressure recovery use, pressure-outage observer stalling,
GNSS peak contamination, redundant altitude-delay accumulation and inherited
trust on rejected duplicate samples.
The final transport review also added stale/future UART capture rejection.

Regression coverage includes:

- Apogee with 0–450 m/s horizontal motion, sustained zero vertical velocity,
  nose-up descent, high roll rate and tilt-over during continued ascent.
- Pressure spikes, offsets, complete outage, low-speed requalification and
  pressure/position disagreement; ESKF exclusion tested through 700 m/s.
- Frozen, backward, malformed and inaccurate GNSS epochs; isolated altitude
  outliers; stationary/rising altitude below an earlier peak; false downward
  velocity followed by resumed ascent; UART backlog, fresh recovery and timer wrap.
- Synchronous/asynchronous GNSS replay, runtime supervisor event ordering,
  recovery altitude validity, wire telemetry and dashboard display.

Build and package evidence is recorded in `build/apogee-final-build.log`:
**all 38 host test suites passed**, both STM32 firmware roles compiled and linked,
and both deployment packages passed their image/manifest validation after the
final fixes. Strict compilation and GCC static analysis also passed for the
phase observer. The startup kit was refreshed with these images, the current
dashboard and this review.
Image validation and host models establish software compatibility and regression
behavior. No physical board, servo or recovery output was exercised during this
review. Static-port/vent tests, sensor timing and dropout replay, acceptable
recovery latency and measured execution deadlines remain commissioning work.

## Source map

| Responsibility | Source |
| --- | --- |
| Phase evidence and qualification | [phase.c](<../Flight State Control/phase.c>), [baro_guard.h](../Helpers/baro_guard.h) |
| Observation publication and outage polling | [runtime.c](../Core/runtime.c), [ms5611.c](../Sensors/ms5611.c) |
| Filter and replay | [eskf.c](<../State Estimation/eskf.c>), [navigation.c](<../State Estimation/navigation.c>), [replay_async.c](<../State Estimation/replay_async.c>), [onboard.c](<../State Estimation/onboard.c>) |
| Recovery consumer | [pyro_service.c](../Interface/pyro_service.c) |
| Records and ground display | [FORMAT.md](../Logging/FORMAT.md), [link.c](../LoRa/link.c), [station.mjs](<../Ground Station/station.mjs>) |
| Flight evidence tests | [test_flight_phase.c](../Tests/test_flight_phase.c), [test_lifecycle.c](../Tests/test_lifecycle.c) |
