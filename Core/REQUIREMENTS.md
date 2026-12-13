# MARC requirements audit

Audit date: 2026-11-22. This records what the current checkout implements and what
still requires airframe information or fitted-board evidence. The latest detailed
eight-stage behavior takes precedence over the earlier BOOST/COAST-active rule:
**BOOST is neutral; active roll control is eligible only during COAST.** The user
selected native **960 Hz** IMU timing, 1:1 linkages, ±30° fin travel, single-fin
CFD equations and constant estimated roll inertia **0.18 kg·m²**.

## Feature coverage

| Requirement | Implementation / evidence | Remaining limits |
| --- | --- | --- |
| Eight operational stages | `Flight State Control/phase.c`, `Core/runtime.c`; ordered Calibration, On-Pad, Boost, Coast, Apogee, Descent, Landed, Recovered. Apogee is a one-time event immediately followed by Descent. Lifecycle test verifies all events survive a full log queue. | Thresholds are provisional until evaluated against representative flight, vibration and sensor-dropout data. Stage ID 2 (the former Ascent) is retired and never reused. |
| Remote pad/recovery transitions | CRC-framed commands through the paired ground Atlas; firmware rejects these lifecycle commands on direct USB. | Modems must be paired/configured. No actual link-range test performed. |
| Phase actions | Camera start On-Pad, neutral Boost, coast-only roll eligibility, neutral Apogee/Descent, landing log closure and PWM release, recovery camera stop/telemetry stop/heartbeat off. | Camera UART acknowledgement is not proof of a saved video. PWM removal needs verification of servo holding behavior. |
| ESKF and derived motion | Existing float 15-error-state filter, 2000-sample alignment, calibrated frame transforms, high-g hysteresis, Joseph/reset updates, baro/mag/GNSS gates, 64-slot delayed-GNSS replay. New Cartesian acceleration, polar vectors and filtered angular acceleration. | Sensor calibration/noise/declination and timing need hardware data. Missed IMU samples invalidate navigation until a new pad alignment. |
| Roll control and allocation | Quaternion body-axis error, PD/conditional I, inertia × acceleration moment, single-fin moment /4, shared flight/HIL mirrored CFD inverse, four independent trim/direction/linkage/clamp/slew paths, TIM1 preload on PCB PWM3–6. | Electrical signs are unknown; autonomous actuation remains neutral. Mirrored negative response is the approved model assumption; environmental and monotonicity gates remain. |
| Six CFD components | All supplied Fx/Fy/Fz/Mx/My/Mz forward fits imported; reusable scalar monotonic inverse. Independent source oracle checks 10248 float evaluations. | Source equations map deflection to load, not load to deflection. Only the specified roll law is implemented; there is no supplied full six-axis plant/controller/allocation. Four tabs cannot independently command arbitrary six-component loads. |
| Servo calibration controls | Per-output bench leases, ±30° horn angle, 1..2000 ms; Calibration and Landed only; firmware rejects other phases. Timeout neutralizes and landing releases PWM. | Positive horn direction is not yet mapped to positive aerodynamic roll. No position feedback exists to prove mechanical movement. |
| Pyro population and event selection | Ground UI and firmware configure all five channels individually: unused, apogee, descending AGL altitude, manual only. Default unused/disarmed each boot. | Configuration is RAM-only and must be reapplied/read back after restart. Physical channel population cannot be inferred from firmware alone. |
| Pyro pulse/retry behavior | 200 ms ON, ≥500 ms OFF, 200 ms ON, ≥1000 ms OFF, 200 ms ON; at most three attempts. Fresh qualified closed continuity required before each pulse. TIM4/DMA writes both physical edges. Native tests exercise CPU stall, hardware fault, phase interlocks, wrap, open/unknown/stale sensing and per-channel triggers. | Drain voltage is unobservable during conduction. Continuity is checked after turn-off; no claim of continuous bridge detection while firing. Actual pulse timing and electrical behavior need a dummy-load board test. |
| Continuity / physical arm link | ADC PA1 armed feed and PA2/3/4/6, PC4 drains; 50 Hz service, three-scan qualification, transition blanking, freshness limits; J5 physical-link voltage proxy. | Divider gains and open/closed bands require fitted-board measurement. No independent digital arm-switch input exists in the available mapping. |
| All raw sensor data + GNSS | Five sensor packages, native raw outputs/temperature/PROM/SH-2 data, full configured NAV-PVT payload, PPS and sensor status logged. | “All available” means driver-configured output, not every optional report the chips can emit. Assembled-unit bias/scale/iron calibration is still required. |
| SD logging | 4-bit SDMMC, new create-only file each startup, uptime and accepted laptop UTC on every row, raw sensors/ADC/GNSS, estimates, requested fin/servo angles, phases, radio statistics, fault/drop/sync timing. Buffered sync/retry/rollover and final landing flush tested with a fault-injected FAT volume. | Finite buffering cannot preserve unlimited outage data. 1 MB/s and power-cut behavior have not been measured on a card. Latest detailed requirement stops recording after landing, superseding the earlier all-times wording. |
| Phase telemetry | Calibration all record groups decimated; On-Pad power/continuity/GNSS/motion; flight GNSS/ESKF/height; Landed latest/last-known coordinates; Recovered no scheduled vehicle stream. | Rates are eligibility intervals under UART bandwidth, not delivery guarantees. MAVLink RADIO_STATUS metrics appear only if configured modem firmware supplies them. RFD900x is FHSS/GFSK, despite the legacy `LoRa` directory name. |
| Ground station | Paired Atlas USB bridge and optional mirror log; local dashboard/replay; raw ADC/sensors/GNSS/ESKF Cartesian/polar/angular values, current phase/altitude/speed; new servo/seed/pyro controls and Questions view. | No live hardware was connected. UI command round trips are tested using memory-backed serial streams; browser layout checked locally. |
| Calibration commands/checks | Sensor setup, stationary gyro bias, rail/sensor plausibility, UTC sync, state/height zero, starting NED p/v, camera, buzzer, servos, pyro and radio round-trip test. | Firmware cannot measure linkage correctness, camera optics/video, active antenna placement, physical harness integrity, or magnetic/accelerometer calibration without reference measurements. |
| RTOS / ownership / code layout | Seven CMSIS-FreeRTOS tasks declared in `Core/Board/Atlas.ioc`; motion highest, deployment then GNSS, environmental/interface services, storage lowest. No dynamic allocation in filter/control steps. Requested source directories now separate phase/deployment and control/CFD/servo work. | Priority functions sharing sensor buses stay in one owner task rather than splitting into competing threads. 55 µs motion /180 µs replay budgets remain unmeasured. |
| Buzzer, ADC rails, RGB | Slow Calibration/Landed and fast On-Pad heartbeat, calibrated-duration manual tones; raw and scaled four power rails with plausibility bands. RGB unused. | Physical tones, divider accuracy and rail limits need bench checks. The documented reversed LED MOSFETs are hardware work. |
| Airframes, motor, recovery, harnesses, power/connectors | Pin and peripheral ownership documented in `Core/BOARD.md`; single 4S input and regulated servo supply reflected in documentation. | Motor/ejection delay, shear pins, chute/cord, antenna orientation, connectors/current ratings, BEC/capacitance, live-video supply, 7 general IO and spare headers are physical design/assembly items. They cannot be verified or repaired by this software checkout. |

## Phase evidence and persistence

Calibration also supports a ground-commanded HIL roll test. It uses the real IMU
and production roll controller with an isolated ascending-coast control input,
simulated speed/MSL altitude, explicit session servo signs and a travel cap.
The approved neutral-relative mirrored CFD model is shared by flight and HIL.
Normal flight/deployment evidence stays real; measured servo directions and
flight-control eligibility gates remain required.
Start requires deployment disarmed/idle; HIL blocks deployment, conflicting
calibration commands and On-Pad. Stop, two-second lease expiry, phase change or
motion fault returns neutral. Tests cover estimator reset/alignment, odd CFD
symmetry, physical-output clamping, ownership, protocol/UI routing and deployment
interlocks including preempted-start exclusion. Hardware timing/response remains
unmeasured. See the HIL sections of both startup guides.

The observer processes pressure arrivals and continues from the 20 ms supervisor
when pressure has been absent for over 200 ms. It uses a three-sample pressure
median and smooths vertical velocity, vertical acceleration, axial force and
qualified barometric height with a 150 ms first-order time constant. Gaps over
250 ms restart transition persistence. Motion evidence must be ≤100 ms old;
launch/apogee GNSS must be a valid 3D fix ≤300 ms old with positive accuracy
estimates bounded by hAcc ≤5 m, vAcc ≤8 m and sAcc ≤1 m/s. Unique advancing
receiver epochs, altitude/velocity consistency and descent persistence are checked.

Pressure is excluded at full 3D estimated or fresh GNSS speed ≥220 m/s. Clearing
requires speed ≤180 m/s continuously for one second, new median samples and,
after an airborne exclusion, fresh GNSS-relative-height agreement. These provisional
ground-speed thresholds are not a measured Mach limit. The ESKF, replay history,
phase observer and recovery service all preserve pressure qualification. See
[the apogee and pressure review](../Docs/Apogee-Pressure-Review.md) for timing,
failure cases and physical validation limits.

| Transition | Criteria |
| --- | --- |
| Power → Calibration | Startup default. Sensor setup and logging start. |
| Calibration → On-Pad | Radio command, three valid pressures and fresh pressure sample. On-Pad stationary alignment must complete before estimated-motion evidence is usable. |
| On-Pad → Boost | Axial selected/bias-corrected specific force >2.5 g for ≥20 ms of consecutive valid native-rate samples (no processing gap >3 ms), retained for up to 1.5 s for slower sensors; GNSS MSL rise >2 m from the first On-Pad fix and GNSS vD <−1 m/s; median barometric AGL >3 m; smoothed ESKF vD <−3 m/s; body nose has NED Down projection <−0.25. Combined evidence held ≥40 ms. |
| Boost → Coast | Smoothed axial specific force <g, NED aD >1 m/s², vD <−3 m/s, upward speed at least 1 m/s below its Boost peak; held ≥150 ms. |
| Coast → Apogee → Descent | Smoothed ESKF vD >0.5 m/s and aD >−2 m/s²; fresh qualified GNSS with ≥3 advancing descent epochs spanning ≥200 ms, confidence-positive vD and confidence-separated altitude decreases from both the peak and descent-window start. Combined evidence held ≥500 ms. Qualified pressure additionally requires climb rate <0.5 m/s and height >1 m below its peak; quarantined or missing pressure cannot veto the motion/GNSS path. Valid finite attitude/rates remain required, with no arbitrary spin-rate cutoff or horizontal-speed limit. Nose tilt is diagnostic only. Apogee report and Descent are emitted in order. |
| Descent → Landed | ≥20 s of quiet raw IMU (norm 1700..2400 counts, each gyro axis ±40 counts), barometric range ≤2.5 m, fresh advancing GNSS epochs with speed ≤1.5 m/s, horizontal displacement ≤5 m and MSL change ≤5 m. GNSS accuracy limits hAcc ≤5 m, vAcc ≤8 m, sAcc ≤1 m/s. Missing/unstable evidence resets the window. |
| Landed → Recovered | Radio command only. |

These are confirmation rules, so the Apogee event occurs after the physical
velocity zero crossing. They require validation against actual flight dynamics;
the code does not claim a recovery guarantee during GNSS or estimator failure.
The independently described commercial motor ejection is a physical mechanism,
not a software fallback implemented here.

## Deployment details

Each configured channel triggers once. An altitude channel must first have a
fresh qualified filtered AGL height above its selected threshold, then cross down through
it after a confirmed apogee in Apogee/Descent. Setting a threshold above the whole
flight does not cause an immediate fire at apogee. No automatic channel fires
while Calibration, On-Pad, Boost or Coast. Manual tests are Calibration only.
Raw pressure validity alone cannot establish or cross an altitude threshold;
`filtered_valid=1` and a nonfuture observation no older than 200 ms are required.
Quarantined altitude channels wait for requalification; apogee channels consume
the confirmed event independently of barometric height validity.

Arming requires every configured channel closed, a healthy idle hardware engine,
and an armed-feed sample no older than 150 ms. A 10–18 V feed and three successive
50 Hz ADC scans qualify supply; drain ≤20% of feed is open and ≥80% is closed.
Intermediate readings are unknown. Pulses blank continuity because an enabled
low-side MOSFET grounds the sense node; scans crossing either gate edge are also
blanked. After turn-off, retries require a qualified closed scan timestamped at
least 20 ms later. Open stops as soon as qualified; unknown at the retry deadline
also stops. Feed loss/staleness, hardware fault, disarm, landing or recovery
cancels the sequence. The exact 200 ms edges are hardware scheduled; task delays
may extend OFF intervals, never shorten them. No unbounded retry loop exists.

TIM4 + DMA1 Stream1 drive PD9..13 and are separate from servo TIM1 and the
software-only TIM6 deferred motion wakeup. Software arming does not replace the
physical J5 link. Configuration and arming are explicit operator actions, not
automatic responses to a channel appearing closed.

## Frames, CFD and limits

MARC/CAD geometry uses X span, Y nose, Z=X×Y with origin at the bottom center.
ESKF body coordinates are `[Ycad,Xcad,-Zcad]`; navigation origin is the launch
pad in NED. Body geometry origin and geographic displacement origin are separate.
No mechanical CG translation is applied twice: the supplied `*_new` moments
already refer to the stated shifted CG. Longitudinal roll is **CAD My**, not Mx.
All six fits are forward polynomials with degrees internally, true airspeed and
MSL altitude. Their floating-point evaluations are implemented exactly as supplied.

The data samples d=1..30°, V=50..330 m/s and h=100..1400 m MSL. The user approved
mirroring the neutral-relative positive roll response for all flight and HIL
control: equal/opposite moment demands produce equal/opposite deflections.
This includes an assumed extension from 1° to neutral; it is not measured CFD at
zero or negative deflection. The shared inverse rejects nonmonotonic curves and
conditions outside 50..320 m/s and 100..1400 m MSL. It does not cover the whole
requested 2 km AGL flight. Ground-speed use assumes negligible wind. Electrical
servo directions remain unmeasured and keep autonomous actuation inhibited.

## Verification and outstanding inputs

The subsequent [system audit](../Docs/System-Audit.md) records fixes for receiver
configuration/ACK handling, blocking sensor recovery, lost motion-fault telemetry,
and fatal-exception output shutdown, with the expanded verification evidence.

Run `.\Build.ps1 -Role host`, `recorder`, and `ground`. The host suite covers
filter math/history, flight evidence, the full logged lifecycle, actuator timing
models and leases, deployment interlocks/sequence, six CFD components, storage
fault recovery, both link roles, camera modes and dashboard command/replay flows.
Register models validate software setup, not physical output waveforms. No
firmware has been flashed and no servo or firing output has been energized.

Outstanding inputs are visible in the dashboard Questions view: four measured
servo directions; physical verification of the mirrored CFD model/domain; wet/dry inertia and burn time
if changing from constant 0.18; assembled-unit sensor calibration and measured
power/continuity behavior. Follow `Core/BOARD.md` for fitted-board timing, SD,
camera, sensor, ADC and interface checks. The 480 MHz/native-960 Hz design remains
subject to measured execution deadlines under simultaneous SD/radio load.
