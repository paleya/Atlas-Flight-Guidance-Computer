# Roll control and four-fin actuation

The recorder runs `roll.c` immediately after each fresh ESKF step, at the selected
native **960 Hz** IMU rate. `roll_flight.c` connects the estimator, vehicle
configuration, CFD inverse and PWM driver. The ground image does not initialize
servo outputs. All filter/control arithmetic uses `float`; the embedded build
rejects implicit double promotion. No controller path allocates memory.

## Current vehicle configuration

The supplied settings are 1:1 linkages, +/-30 degree fin travel, and an estimated
constant roll inertia of **0.18 kg m^2**. Wet and dry inertia are both 0.18;
`burn_s=0` means unknown. A positive burn duration enables the specified linear
wet-to-dry interpolation. Firmware flight phases come from the multisensor
observer: sustained low axial force and falling estimated ascent speed identify
burnout without an invented motor time. **Only COAST permits active roll control**;
BOOST commands neutral under the latest flight-stage specification. The portable
controller retains its optional internal phase model for standalone simulations.

The firmware configuration in `flight_roll_init()` deliberately retains unknown
servo directions (`{0,0,0,0}` in PCB PWM3..6 order).
**Autonomous control commands 1520 us on all four channels** until the four
measured directions are configured. Both flight and HIL use the user-approved
mirrored CFD model; no separate signed-fit enable flag is required.
Zero mechanical trim and the 7.4 V loaded slew profile are the initial settings;
per-channel trim, horn limits and linkage ratios are configurable. Select 7.85
rad/s explicitly for the 8.4 V profile; 6.98 rad/s is the default.

## Controller and flight gating

Feedback uses the normalized Hamilton error `conj(qNB) * qref`, projected onto
body X as `wrap(2*atan2(qe.x,qe.w))`. The result is invariant to quaternion sign
and remains usable at vertical pitch. A degenerate twist at a 180-degree swing
about a perpendicular axis neutralizes output. Euler roll is diagnostic only.
The first aligned On-Pad quaternion becomes the runtime reference; the portable
`roll_set_reference()` API accepts a trajectory reference or body roll increment.

The outer loop uses `Kp=wn^2`, `Kd=2*zeta*wn`, defaults `wn=12`, `zeta=0.8`,
`Ki=0`. Corrected roll rate comes directly from `gyro_x - bg_x`. Optional Ki is
bounded by `0.1*wn^3`. The current command uses the previous integral; a successful
unsaturated allocation accumulates `error*dt` for the next command. This resolves
the specification's implicit dependency between current saturation and current I.

Firmware launch evidence requires axial specific force above 2.5 g for at least
20 ms of consecutive valid native-rate samples, followed by the corroborating
GNSS, barometer and ESKF conditions in [the audit](../Core/REQUIREMENTS.md).
It uses the selected low/high-g acceleration minus estimated bias. Flight gating
requires the observer's COAST state, speed >=20 m/s and vD < -5 m/s. Low speed or
vD reaching -5 neutralizes control without independently publishing apogee.
Pad-only sensor resets stop when the flight observer leaves On-Pad.

Invalid estimates, timing outside 500..1500 us, missing calibration/reference,
invalid quaternion twist, model failure or an ineligible flight state all set
the integrator and four servo commands to zero and request 1520 us immediately.
This neutral request bypasses trim and slew; hardware publishes it at the next
common timer update.

## Supplied CFD equations

`fin_load_equations.txt` preserves the complete supplied forward-load source;
`cfd_coefficients.inc` contains all six components as float literals, generated
by `Helpers/generate_cfd.py`. Diagnostic `cfd_loads()` accepts radians and returns
the raw CAD-axis forces in N and moments in Nm for source comparisons; it is not
a control API. `cfd_coefficients()` exposes each raw scalar polynomial.
Every current CFD control path uses the shared mirrored `My_new` roll inverse.
The equation pasted as the updated model has the same roll coefficients and
sample levels as the earlier file. It still lists **positive 1..30 degree** flap
samples, 50..330 m/s true airspeed, 100..1400 m MSL, and zero alpha/beta.

The source CAD Y axis is longitudinal, so **`My_new` is the body-X roll moment**.
`Mx_new` is a transverse moment and is not used for roll inversion. Each equation
is for one fin: the controller divides the total demanded moment by four exactly
once. Setting `single_fin=false` supports a future all-four-fin model. A separate
optional callback subtracts signed total-vehicle roll damping before that divide;
no damping coefficients were supplied, so it is absent by default.

The controller conditions AGL to 0..2200 m and speed to 20..320 m/s as specified.
Actual AGL outside 0..2200 m or actual speed above 320 m/s independently inhibits
output. The conditioned diagnostic inputs cannot turn an unsupported operating
point into permission to actuate.
The supplied-model adapter then converts AGL to MSL using the first valid On-Pad
NAV-PVT `hMSL`, independently of the ellipsoid altitude used for NED conversion.
It rejects conditioned values outside the source's environmental domain. Thus
20..50 m/s and much of a 2,000 m AGL flight are not covered by this fit. ESKF
ground speed is used as requested; equating it to CFD true airspeed assumes
negligible wind. No wind estimate is currently supplied.

The polynomial evaluator uses nested Horner evaluation in V, h and d. The
inverse checks the quartic derivative at both boundaries and its internal
extrema, then uses 24 bounded bisection iterations. Ambiguous/nonmonotonic curves
are rejected; unattainable moments on a valid monotonic curve clamp to the
nearest endpoint and freeze integration. For all flight/HIL control, the approved
model uses neutral-relative magnitude |P(d,V,h)-P(0,V,h)| on d=0..30 degrees,
then mirrors the inverse: f(-M)=-f(M), f(0)=0. The positive branch's moment
magnitude defines positive aerodynamic fin demand; electrical mounting signs are
applied separately by the four-channel allocator. The fit is never evaluated at
negative deflections by a controller. Subtracting its neutral intercept prevents
an artificial trim command at zero requested moment. The 0..1-degree segment and
negative side remain modeling assumptions rather than additional CFD samples.

`cfd_roll_inverse_msl()` implements that single shared model with 50..320 m/s and
100..1400 m MSL bounds. `cfd_roll_inverse()` only resolves the real pad MSL origin
and calls it; HIL passes its scenario MSL directly. Missing pad origin still
inhibits flight, and ambiguous branches or unsupported conditions inhibit both
paths. There is no remaining direct negative-polynomial or signed-fit flight mode.

For example, at 200 m/s and 700 m MSL, the source gives approximately -3.38 Nm
at +30 degrees and +25.54 Nm at -30 degrees. The latter is an extrapolation from
positive-only samples, which the control model does not use. At 50 m/s and
700 m MSL the fit is nonmonotonic near zero. The source-equivalence test preserves
the original diagnostic polynomials. Separate controller tests check the approved
mirrored model, zero demand, limits, domain rejection and equal/opposite flight
actuation, including agreement with HIL across the supported environmental grid.

## Allocation and timer output

All four aerodynamic fin angles share the same positive-roll convention. Each
horn demand is `direction * linkage * fin + trim`. Fin travel is bounded before
horn travel, so the fin limit remains centered on mechanical trim. Absolute horn
travel cannot exceed +/-50 degrees. PWM bounds are also included in saturation:
the specified 1520 +/-500 us mapping reaches 2020 us at +50 degrees, so the
2000 us cap limits positive travel to +48 degrees. A clamp on any channel, or a
CFD authority limit, freezes the common integral. Slew is applied independently
using actual dt; rate limiting alone does not freeze I under the supplied rule.

| PCB output | Connector | MCU pin | Timer channel |
| --- | --- | --- | --- |
| PWM3 | J21 | PE9 | TIM1 CH1 |
| PWM4 | J6 | PE11 | TIM1 CH2 |
| PWM5 | J15 | PE13 | TIM1 CH3 |
| PWM6 | J16 | PE14 | TIM1 CH4 |

This uses PCB labels from the reference project's routing table, not its older
generated PWM1..4 signal aliases. `Control Algorithm/servo_pwm.c` owns TIM1 and these pins;
it initializes them directly rather than adding a second Cube-generated owner.
PSC=239 gives 1 MHz from the 240 MHz timer clock; ARR=3002 gives 3003 us frames
(333.0003 Hz). All channels use PWM1 and OCxPE preload. Counter and channel
enables start together with neutral values already loaded.

Each publication masks the short competing watchdog ISR and sets TIM1 UDIS
across all four CCR writes. Preload alone cannot prevent a timer update between
those writes. UDIS prevents partial frame transfer; its prior state is restored
after the stores. UG is issued only during stopped initialization. The next
normal update transfers all four values together. [STM32H743 timer reference](https://www.st.com/resource/en/reference_manual/rm0433-stm32h742-stm32h743753-and-stm32h750-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)

The timer update ISR schedules neutral when the latest sample timestamp is more
than 4 ms old. Detection occurs at a frame boundary and neutral transfers at the
following boundary, so physical neutralization can take up to about 10 ms after
the last fresh command. The stale-command counter increments once per episode.
A late caller cannot publish an old active command. This guard protects against
a stalled motion task; it is not a separate processor watchdog.

Calibration and Landed accept bounded `SERVO` horn-angle leases on PCB PWM3–6
(±30 degrees, 1..2000 ms). They use 6.98 rad/s slew, expire to neutral and are
canceled on phase changes. Landed/Recovered disable TIM1 channel outputs unless
a Landed test lease is active. Signal removal does not prove that a particular
servo firmware releases mechanical holding torque; verify that on the unit.

The software does not configure KST firmware Soft Start or provision servo power.
The requested 1520 us / 333 Hz interface matches the vendor specification. The
latest airframe power design uses a single 4S battery and a regulated 8.4 V servo
rail capable of simultaneous servo
transients and at least 1000 uF local low-ESR bulk capacitance; these are hardware
integration items. [KST X10 V8.0](https://kstservos.com/products/x10-10-8kg-torque-servo-micro-digital-metal-gear-glider-servo-motor)

## Scheduling and verification

### Hardware-in-the-loop bench mode

`hil.c` owns a separate controller instance, selected only in Calibration. The
ground dashboard sets airspeed, altitude **MSL**, travel cap and all four measured
PWM3–6 signs explicitly. Linkage remains 1:1, inertia 0.18 kg m² and the production
PD gains/slew/PWM allocator are reused at native 960 Hz timing. The controller
receives the real ESKF quaternion and bias-corrected gyro. Only its private copy
of p/v is replaced: pD = -altitude_MSL, vD = -airspeed, other components zero;
its private phase is Coast. Actual phase, sensor records, estimator p/v and
deployment evidence never receive those virtual inputs. This tests roll feedback
and real actuator motion; it is not a closed-loop aerodynamic/6-DOF simulator.

HIL and flight both call `cfd_roll_inverse_msl` using the single-fin CAD My fit.
Neutral-relative magnitude is |P(d,V,h)-P(0,V,h)| for d ≥ 0; the inverse has odd
symmetry: f(-M) = -f(M). The request is divided by four by the normal allocator.
Subtracting the fitted neutral offset makes zero requested moment produce zero
deflection. The 0..1° segment is extrapolated, and negative deflections are the
user-authorized mirrored assumption. The entire 0..30° branch must be monotonic;
derivative extrema are checked before the bounded bisection. Inputs outside
50..320 m/s or 100..1400 m MSL, or non-monotonic branches, force neutral. Fin
demand is then clamped to the session cap (default UI 10°, maximum 30°), followed
by per-channel travel/slew/PWM limits. Raw fin telemetry can exceed the session
cap; target/servo fields show the conditioned output. Normal flight still needs
its four measured electrical directions; HIL session signs do not configure them.

Start resets the real estimator and permits stationary alignment in Calibration
(2000 real samples plus fresh pressure/magnetic data). The first valid attitude
becomes the reference; Capture current orientation replaces it without resetting
gyro bias. Stop or timeout resets this bench alignment so On-Pad must align anew.
Gyro/magnetic calibration and mounting still matter; GNSS origin is unnecessary
for HIL. A valid session is leased for 2000 ms; only the initiating input port
with its session token can set/refresh it. The UI sends 500 ms keepalives while
fresh own-session reports arrive, and never automatically reacquires a lost
session. Stop is accepted from either port even with an acknowledgement pending.
Motion faults, phase exit and reset cancel the session; TIM1's stale-output guard
also remains active. Start refuses armed/busy deployment; a service-level inhibit
blocks arming/firing throughout HIL and never restores prior arming afterward.
Normal manual-servo, setup, zero, initial-state and On-Pad commands are excluded.
RAM-only signs/settings expire with the session and do not qualify flight signs.
Every successful session ID remains retired for the rest of the boot, including
after reset of the control subsystem. The bounded table permits 32 HIL sessions
per boot and then rejects Start with `HIL_SESSION_LIMIT` until a power restart;
it never evicts an old ID to permit replay. Manual servo leases are also canceled
on a motion fault, so a recovered sensor cannot resume an old bench movement.

PPS uses existing TIM2 hardware capture at IRQ priority 0. IMU EXTI timestamps at
priority 1 and pends a software-only TIM6/DAC interrupt at priority 5 to wake the
motion task legally under FreeRTOS. TIM1's command watchdog is priority 2.
Prediction, local corrections, control and PWM publication run in the High
priority motion task. SPI register acquisition still uses the existing task
driver; it is not a newly implemented interrupt/DMA acquisition chain.

GNSS replay now runs in the lower-priority GNSS task, at most eight historical
ticks per service call. `replay_async.c` keeps private scratch and staged results,
copies each input under a task-switch lock, and performs matrix arithmetic with
that lock released. A reset generation discards interrupted old-session work.
Catch-up atomically copies the retained corrected history and state/P. That
bounded commit can copy about 62 KiB; its duration needs measurement on the board.
The portable synchronous replay API remains available for simulations.

The supplied 55 us / 180 us timing numbers are targets, not measured guarantees.
`estimator_timing` logs worst motion service and background replay service times
(the latter includes preemption). A GPIO/logic-analyzer trace is still needed for
IRQ latency, task dispatch, commit-lock duration, PWM synchronization and the
960 Hz deadline under SD/radio load. No firmware was flashed during this work.

Host verification covers vertical-pitch/sign-invariant error, the gain law and
bias feedback, launch duration and timer wrap, both model moment conventions,
inertia interpolation, flight latching, per-channel clamp/trim/slew, conditional
integration, invalid inputs, and a closed-loop rigid-body simulation. It also
checks PWM register behavior, 10248 evaluations of all six loads against an independent
double-precision source oracle, and 35/60-tick GNSS latency with simulated
preemption/reset and retained-history comparisons. Both firmware roles build.

The separate host `roll_disturbance_comparison` study compares PD and three
nonzero integral gains under hypothetical persistent torques, actuator limits,
and selected plant mismatch. Its scenarios, results and limitations are in the
[integral-control study](../Docs/Roll-Integral-Study.md); they do not validate a
flight gain or the assumed aerodynamics.
