# Onboard 15-state ESKF

The recorder runs the estimator in `eskf.c`, with timestamped replay in
`navigation.c` and acquisition mailboxes in `onboard.c`. The nominal state is
`[pN(3), vN(3), qNB(4), bg(3), ba(3)]`; the covariance follows
`[dp(3), dv(3), dtheta_body(3), dbg(3), dba(3)]`.
Quaternions use Hamilton multiplication and `[w,x,y,z]` storage. Attitude errors
multiply on the right. Position and velocity use the fixed launch-pad NED frame;
AGL height is `-p[2]`.

## Timing and acquisition

The selected hardware rate is **960 Hz**, following the LSM6DSV16B INT1 signal.
ST's native ODR choices include 960 Hz and 1.92 kHz, rather than exactly 1 kHz.
The core also accepts 0.001-second steps for simulation. Firmware computes each
step from successive 1 MHz TIM2 timestamps, including 32-bit wrap, so the
sensor oscillator's actual rate does not accumulate a fixed-step timing error.
The onboard boundary independently requires 500..1500 microseconds between
IMU samples. Duplicate, reordered or delayed epochs restart unfinished alignment
and latch an aligned estimator invalid even if acquisition omitted a gap report.
Gyro values at either signed 16-bit rail also invalidate the estimate; no second
angular-rate sensor reconstructs the clipped interval. Acceleration saturation
continues to use the separate high-g handoff described below.
[LSM6DSV16B datasheet, Tables 48 and 51](https://www.st.com/resource/en/datasheet/lsm6dsv16b.pdf)

INT1 only timestamps the edge and wakes the high-priority motion task. The task
owns both SPI buses, prediction and barometer/magnetometer corrections. GNSS
matrix correction and replay run in the lower-priority GNSS task. The motion task
reads ADXL375 at each IMU cycle; that sensor runs at 1.6 kHz. Its right-justified
data retain the existing 49 mg/count scaling (the low bit is zero at this ODR).
MMC5983MA conversions are serviced every 5 ms, with occasional temperature
conversions. MS5611 alternates 10 ms pressure/temperature conversions, targeting
50 Hz subject to I2C service time. Its environment task posts a small mailbox.
[ADXL375 datasheet, data formatting](https://www.analog.com/media/en/technical-documentation/data-sheets/ADXL375.PDF)

The board clock and CubeMX IOC now select 480 MHz CPU, 240 MHz AHB, VOS0, and
four flash wait states. TIM2 and TIM15 prescalers retain their 1 MHz timebases.
Peripheral PLL2/PLL3 clocks stay at their existing frequencies. This clock
configuration targets the 480 MHz capable H743 silicon revision V.
[ST clock requirements](https://www.st.com/resource/en/datasheet/stm32h743vi.pdf)

## Alignment and sensor frames

Alignment starts in **On-Pad**, using 2,000 consecutive quiet samples
(approximately 2.083 seconds at 960 Hz). Motion resets the collection window;
per-axis sample variance also gates completion. The pressure and calibrated
magnetic references must be fresh. Position and velocity start at zero by default.
The pressure acquisition-valid flag must also be present; numerically plausible
values from a failed acquisition cannot establish the alignment reference.
When an initial state has been accepted in Calibration, the motion task applies
that position and velocity on successful alignment. Accelerometer bias starts at
zero, and averaged gyro measurements initialize the gyro bias. Leveling,
tilt-compensated heading, declination and the field norm follow the supplied
specification. The first valid 3D GNSS fix in On-Pad fixes the geographic origin.
No new origin or alignment is created after launch.

The estimator's body frame differs from the existing raw-log dashboard frame.
For the Rev. 0.1 mounting documented in `Core/BOARD.md`, the estimator uses
`[Xnew,Ynew,Znew] = [Yold,Xold,-Zold]`: X toward the nose, Y along the reference
fin span, and Z completing the right-handed frame.

| Input chip vector | Estimator body vector |
| --- | --- |
| LSM6 accel / gyro | `[x,-y,-z]` |
| ADXL375 accel | `[-x,y,-z]` |
| MMC5983 field, centered at 131072 counts | `[-y,-x,-z]` |

Raw records and existing dashboard axes retain their original definitions.
Hard-iron offsets and the soft-iron matrix operate in the **estimator body
frame**, after mounting conversion, in microteslas. The scalar 96-sample gyro
diagnostic in the recorder is separate from ESKF alignment.

Assembled-unit coefficients live in `airframe_calibration.h`: independent LSM/ADXL
accelerometer offsets and diagonal scales, magnetic hard/soft-iron correction and
site declination. Acceleration correction is `(body_SI - offset) * scale` after
mounting conversion and before ESKF bias correction. Raw logs retain chip counts.
These are compile-time coefficients, not values saved by the dashboard's sensor
setup command. The flight startup guide describes measurement and reflash steps.

## Numerical behavior

All filter, alignment, frame conversion and covariance arithmetic uses binary32
`float` and `*f` math functions. Integer coordinate differences precede float
conversion; stable WGS84 trigonometric differences avoid subtracting Earth-sized
float ECEF positions. Receiver-local NED velocity is rotated into pad NED.
Embedded builds reject implicit double promotion in the estimator sources.
There is no heap allocation. Matrix scratch storage belongs to each instance.

Prediction uses the supplied `p += v*dt + a*dt²/2`, `v += a*dt` equations and the
rotation at the start of the interval. These equations assume constant specific
force during a step; they are not an endpoint-averaged acceleration integrator.
The high-g transition is strictly above 14.5 g and returns strictly below
13.5 g. A required but unavailable ADXL sample is an error; clipped low-g data
are not used as a substitute.

The specified `Qv = accel_variance*dt²` and `Qtheta = gyro_variance*dt²` are
implemented literally. Their coefficients are **per-sample variances**, not
continuous-time noise densities. Convert a measured density using equivalent
noise bandwidth before populating these fields. Bias random-walk variance
coefficients multiply `dt` as specified. `EskfConfig` also contains initial
covariance, measurement variances, transonic gain, alignment limits and gates.

Updates use 99% NIS thresholds 6.634897 / 11.344867 / 16.811894 for dimensions
1 / 3 / 6. Cholesky solves replace explicit innovation-matrix inversion.
Joseph covariance updates, right-side quaternion injection and the
`I - skew(dtheta)/2` reset projection are applied in order. Candidate covariance
is symmetrized and checked by Cholesky before commit; invalid numerical results
leave the previous estimate intact. Barometric height uses the isothermal
hypsometric equation with pad temperature in kelvins. Physical pressure trust now
precedes the NIS test: full-vector speed >=220 m/s quarantines pressure, and
continuous speed <=180 m/s for at least one second permits requalification.
The shared policy is in `Helpers/baro_guard.h`. These conservative ground-speed
thresholds are not measured Mach or calibrated port limits. The legacy variance
schedule above 260 m/s remains present but cannot admit pressure through the
quarantine. Increasing measurement variance alone would also relax the NIS gate.

The pressure producer runs flight-observer qualification before sending the
timestamped ESKF mailbox. A physically rejected sample remains rejected during
GNSS replay even if the corrected trajectory has lower speed. Quarantine state
is part of saved/replayed estimates; the final commit cannot clear a still-active
live quarantine. Ordinary statistical outliers remain eligible for reevaluation.
See `Docs/Apogee-Pressure-Review.md` for all consumers and remaining physical limits.

## GNSS timing and replay

The RAM-only receiver configuration requests 10 Hz NAV-PVT, UBX-only UART1
output, and a rising GPS-aligned 1 PPS. The hardware PPS capture also latches
the IMU edge counter. A fully resolved, whole-second NAV-PVT packet arriving
within 65 ms associates iTOW with that capture. Fractional-second fixes use
their own iTOW offsets, including week rollover; they are not all assigned to
the preceding PPS. Packet validity, freshness, duplicates and ordering are
checked before fusion. `hAcc`, `vAcc`, and `sAcc` are converted from mm and mm/s
to SI standard deviations, then squared, with small positive floors.
After a timing-anchor outage beyond ten minutes or excessive clock drift, two
forward whole-second packets with coherent PPS spacing are required to replace
the stale anchor. One disagreeing packet cannot replace a fresh anchor; duplicate
and backwards GPS epochs remain rejected. This restores timed fusion after a
receiver outage when the IMU and pad origin remain valid; it does not recover an
estimator invalidated by missing inertial history.
[u-blox M9 interface description](https://content.u-blox.com/sites/default/files/u-blox-M9-SPG-4.04_InterfaceDescription_UBX-21022436.pdf)

UART1 timestamps each received byte on the same timer. Packet arrival uses the
final checksum byte's interrupt timestamp, preventing parser scheduling delays
from associating an old whole-second packet with a newer PPS edge.
The GNSS service rejects completed frames more than 100 ms behind that capture,
or future-dated captures, before estimator/publication updates. Rejections count
in `gnss_bad`; the stale payload is not archived as a fresh observation. Observer
freshness is publication-based and therefore additionally includes bounded UART
queue delay and receiver solution latency; it is separate from ESKF epoch timing.

The 64-slot SRAM ring retains state, covariance, timestamp, input IMU sample,
accelerometer selection and up to four barometer/magnetometer observations per
slot. At 960 Hz the oldest-to-newest span is about **65.6 ms**. A GNSS epoch is
matched to the nearest retained IMU timestamp, with a maximum 1.5 ms mismatch;
expired and future epochs are rejected. Fractional-step interpolation is not
performed. Both accepted and NIS-rejected local observations are retained and
re-evaluated during replay.

Firmware replay advances at most eight historical predictions per GNSS service
call in the lower-priority task, using `replay_async.c`. Its private scratch is
not touched by pad resets; generation checks discard interrupted old work.
Snapshot and final commit locks exclude task switches, while Kalman arithmetic
remains preemptible. Final commit copies up to about 62 KiB of retained history;
its duration needs board profiling. The synchronous four-step replay API remains
available to simulations.
New IMU data continue updating the live estimate. Corrected snapshots are staged
separately and committed once replay catches up, including local observations
received while replay was running. Already-replayed slots may age out; an unread
input overwritten by the ring aborts replay without changing the live estimate.
The next GNSS packet waits in its mailbox until replay completes. Both mailboxes
count overwrites. The `Navigation` instance is about 139 KiB and the separate
background worker adds about 67 KiB of static SRAM.

## Outputs and verification

`estimator_snapshot()` returns a coherent nominal-state copy and status.
`estimated_state` and `estimator_status` records are written at 10 Hz with
position/velocity in mm and mm/s, quaternion components multiplied by 1,000,000,
alignment/validity flags, update counts, misses and worst motion-service duration.
They are available on the recorder SD log. `estimated_motion`, `estimated_polar`
and `estimated_angular` add 10 Hz Cartesian acceleration, polar vectors and
bias-corrected angular motion. Angular acceleration uses a 20 Hz first-order
derivative filter with actual sample dt and explicit validity after gaps.
Cartesian navigation is NED; angular telemetry is transformed to MARC body
axes `[Ynew,Xnew,-Znew]`. The radio sends phase-selected estimates to the dashboard.
The flight observer now consumes fresh ESKF motion together with pressure/GNSS.

The calibration `INITIAL` command stores bounded starting NED position/velocity
for the next successful On-Pad alignment. It does not change the GNSS geographic
origin or covariance. `ZERO` restores zero seeds, resets sensor setup, and sets
the pressure reference. Alignment itself remains stationary and On-Pad only.

A missed IMU register sample or prediction failure invalidates the output until
a new pad setup/alignment. Acquisition/logging continue. Status distinguishes an
aligned but invalid estimate from an estimate still collecting alignment data.
Prediction/local-update APIs require the motion owner; asynchronous producers
use mailboxes, and the background worker follows the priority/lock contract in
`replay_async.h`.

`Build.ps1 -Role host` includes analytical trajectories, a double-precision
covariance oracle, Joseph/reset checks, positive-definiteness endurance,
stationary and vertical alignment, hysteresis, invalid-input rejection, live
mailbox integration, GNSS replay with intervening measurements, timer/week wrap,
and geographic precision checks. Recorder and ground builds check linkage and
SRAM use. Stack-usage reports are emitted for the estimator objects.

The defaults are bench starting values. Assembled-unit hard/soft-iron and
accelerometer calibration, local declination, sensor noise parameters, timing
under SD/radio load, and hardware sensor rates still require measurement. The
available host tests cannot establish the 960 Hz worst-case execution deadline.
Use `worst_step_us`, missed-sample counts, and an interrupt trace on the fitted
board. No firmware has been flashed as part of this implementation.

The estimator publishes a coherent state, corrected-input source data and pad MSL
origin to the [roll controller](<../Control Algorithm/IMPLEMENTATION.md>), which
runs after each fresh motion update. It independently gates four servo outputs.

Calibration-only HIL calls `estimator_bench_mode` from the motion owner to reset
the filter and permit real stationary alignment without entering On-Pad. The
first valid real quaternion and gyro feed the bench controller. Virtual airspeed
and MSL altitude are copied into the separate controller input, never into this
filter, GNSS/barometric corrections or flight-state evidence. Exiting HIL resets
the filter again and removes that alignment permission; normal On-Pad alignment
is still required. The dashboard's main navigation readings remain real and can
show ordinary bench integration drift; the HIL panel shows the virtual scenario.
