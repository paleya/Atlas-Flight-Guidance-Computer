# Recorder data and radio protocol

Start with the [six-column CSV contract](#csv-contract) when reading an unfamiliar file. For a worked example, follow a pressure row through [firmware publication and storage](../Core/README.md#follow-one-pressure-observation) and [browser replay](<../Ground Station/README.md#follow-a-pressure-reading>). The [estimation guide](<../State Estimation/README.md>) identifies the separate CSV layouts written by the offline exporter.

## Resilience additions (22 November 2026)

`boot` retains schema 1 and adds `reset_flags`: the STM32 RCC RSR register
captured before clearing its sticky reset-cause flags. Treat the signed decimal
field as a 32-bit mask when decoding it. It is diagnostic evidence; reset still
starts a new Calibration session and does not restore flight state or arming.

Radio/USB control frames buffered for one second or longer are rejected with
`EXPIRED`, except `PYRO_DISARM` and `HIL_STOP`. Ground outgoing commands also
expire after one second, and STOP/DISARM purge the pending ground command queue.
USB reinitialization discards buffered input. A command acknowledgement confirms
software handling, not physical actuation or an end-to-end delivery deadline.

Successful HIL START session IDs are retained for the boot. After 32 successful
sessions, new starts return `HIL_SESSION_LIMIT`; old IDs cannot restart a session.
The [resilience audit](../Docs/Resilience-Audit.md) documents fault handling,
verification and limits, including the legacy protocol's lack of authentication.

## Fin mounting in the boot record

The recorder declares its installation once per boot. Looking from nose to tail, the Atlas board normal toward the reference fin defines 0°. Each field identifies the PCB output connected to the fin at that clockwise angle.

| Boot field | Recorder value |
| --- | --- |
| `fin0_pwm` | 3 |
| `fin90_pwm` | 4 |
| `fin180_pwm` | 5 |
| `fin270_pwm` | 6 |
| `crown_cw_horn_dir` | +1 for a clockwise horn turn when the crown turns clockwise. −1 denotes a counterclockwise horn turn in the same top view. |

The ground role reports zero in these fields. Earlier boot records omit them. The dashboard labels pulse readbacks by mounting angle when the session contains all four assignments. The mechanical direction and the electrical pulse-to-roll calibration are independent. [Mounting diagram](../Core/BOARD.md#fin-and-servo-orientation)

## Roll-control diagnostics

The recorder adds three 10 Hz SD record kinds after the existing schema IDs.
These records use the ESKF X-nose body frame. They describe commands and software
state, not measured servo position or confirmed mechanical motion.

| Record | Fields and units |
| --- | --- |
| `roll_control` | `roll_phase` 0=PAD, 1=BOOST, 2=COAST, 3=APOGEE_DESCENT; `active`; `inhibit` bitmask; `saturated`; `error_urad`; `rate_urad_s`; `accel_mrad_s2`; total `moment_uNm`; collective `fin_urad`; `integral_urad_s`; `model_result`; `pwm_timeouts` |
| `servo_output` | `pwm3_us` through `pwm6_us`; `servo3_urad` through `servo6_urad` after slew; `target3_urad` through `target6_urad` before slew |
| `estimator_timing` | `worst_motion_us`; `worst_replay_service_us` (includes preemption by higher-priority tasks) |

Inhibit bits are 1=invalid estimate, 2=invalid sample interval, 4=configuration,
8=missing reference, 16=flight envelope, 32=CFD model and 64=undefined attitude
twist. Model result values are 0=OK, 1=authority limit, 2=not ready, 3=outside
domain, 4=nonmonotonic and 5=invalid. The current configuration neutralizes all
four autonomous outputs until measured electrical directions are supplied.
Flight and HIL share the approved neutral-relative mirrored CFD inverse; model
readiness in flight requires the pad MSL origin, with domain/monotonicity gates.
Calibration/Landed bench leases are separate explicit commands. The controller's
four-value phase is now mapped from the recorder's eight operational phases.
Timer preloads take effect together at the next 3003 us update; these logs do not
measure that edge. See [implementation and configuration](<../Control Algorithm/IMPLEMENTATION.md>).

## Motion and deployment records

| Record | Fields and units |
| --- | --- |
| `estimated_motion` | NED `pn/pe/pd_mm`, `vn/ve/vd_mm_s`, `an/ae/ad_mm_s2`, `valid`, `sample_us32` |
| `estimated_polar` | Position `p_mm`, velocity `v_mm_s`, acceleration `a_mm_s2`; each has `_az_urad` and `_el_urad`; `valid`, `sample_us32` |
| `estimated_angular` | MARC body `wx/wy/wz_urad_s`, `ax/ay/az_urad_s2`, `valid`, `derivative_valid`, `sample_us32` |
| `pyro_status` | `armed`, `populated_mask`, `active_mask`, `supply_present`, `hardware_fault`, `sample_age_ms` |
| `pyro1` … `pyro5` | `mode`, `altitude_mm` AGL, `stage`, `attempts`, `continuity` |

Motion groups are published at 10 Hz. Current firmware writes `INT32_MIN`
(-2147483648) for an unavailable, nonfinite or unrepresentable state or motion
component. On older recordings, check `valid` and `derivative_valid` before using
numeric fields, since they can retain the preceding value or contain zero.
NED polar azimuth is North toward East and elevation is positive Up. Both angles
are unavailable for a zero vector. A vertical vector also lacks an azimuth. Body angular
vectors use the MARC/CAD axes (X span, Y nose, Z normal), distinct from the ESKF's
internal X-nose frame. Divide scaled integers by 1000 or 1,000,000 to obtain SI.
The dashboard shows SI; independent telemetry groups retain their sample IDs.
`ms5611.relative_valid` qualifies only the numeric raw relative height (`relative_mm`).
`filtered_valid=1` means this observation produced a physically qualified,
median-based filtered height in `filtered_mm`; recovery requires this flag.
High-speed quarantine, pressure jumps, GNSS disagreement, gaps and requalification
can leave raw `relative_valid=1` but `filtered_valid=0`. `pressure_trusted` reports
physical qualification; median priming can still leave `filtered_valid=0`.
`tilt_over` reports sustained quaternion nose tilt, not an apogee trigger.
Compact airborne `height` packets now carry the filtered height and its trust
validity. Raw pressure/height remain in the full SD records for diagnosis.
Older archives lacking these fields have unspecified physical qualification.

GNSS frames with a final UART byte more than 100 ms old at processing, or a
future capture timestamp, are discarded before publication/fusion. They increase
`gnss_bad`; their payload is not archived as a fresh fix. GNSS observation age
remains publication-based, separate from receiver measurement epoch timing.

`flight_status` also carries `pressure_trusted` and `tilt_over`, including during
pressure outages. `apogee_report.peak_complete=0` marks the reported barometric
peak as incomplete because pressure was excluded during flight; it must not be
presented as a verified maximum altitude. Missing flags in older files are unknown.

Pyro mode: 0 unused, 1 apogee, 2 descending altitude, 3 manual only. Stage:
0 idle, 1 pending, 2 pulsing, 3 waiting, 4 done, 5 continuity stopped, 6 canceled.
Continuity: 0 unknown, 1 open, 2 closed. Mask bit 0 means channel 1. These describe
electrical command/sense state, not confirmed deployment. The local service
publishes every 250 ms and on pulse starts/cancellation observed by the task. Loss of fresh
armed-feed sensing disarms; open/unknown continuity prevents subsequent pulses.

## CSV contract

```csv
sequence,uptime_ms,utc_ms,phase,record,measurements
1,28,,calibration,boot,schema=1 role=0
```

One row represents one measurement event. All fields in its final column share the acquisition record’s timestamps. Each field uses `name=integer`. The full GNSS payload uses hexadecimal. The authoritative field list lives in [record.c](../Core/record.c).

| Column | Meaning |
| --- | --- |
| sequence | Unsigned 32-bit event number within one boot. It wraps from 4294967295 to 0 while uptime keeps increasing. Radio decimation naturally creates gaps. The `health.log_drops` field counts recorder queue overflow. |
| uptime_ms | MCU elapsed milliseconds extended across 32-bit tick wraps. The firmware stamps each record on publication. |
| utc_ms | Unix epoch milliseconds from the most recently accepted laptop time. Before sync the cell is empty. One-way radio and USB latency affect accuracy. |
| phase | The observational phase at publication |
| record | Source or event type, such as `lsm6`, `ms5611`, `gnss`, `adc`, or `health` |
| measurements | Named raw, derived, or status fields for this event |

`pps.capture_us32` is the latched timer register in microseconds modulo 2³². This records the edge independently of scheduling latency. NAV-PVT carries the GNSS measurement epoch and its UTC validity fields. Accepted laptop UTC has its own source record and can change on a later sync.

`lsm6.sample_us32` records the 1 MHz hardware counter at the primary sensor interrupt. The raw gyro display differentiates successive counts over this capture interval, including through wrap. Older raw IMU rows only support the coarser publication-millisecond derivative, which the dashboard labels. The Cartesian, polar and angular diagnostic records also write `sample_us32` as unsigned decimal. To read an older negative value for that field, add 4294967296. Use modulo 2³² subtraction for short intervals.

The ADXL375 converts at 1,600 Hz. The recorder reads the latest ready XYZ once per observed 960 Hz IMU cycle. In each `adxl375` row, `read_count` counts successful data reads since boot and `overrun_reads` counts reads whose status reported at least one overwritten conversion. Both counters wrap modulo 2³². Several overwritten conversions can set the same flag. On a recorder card, count the `adxl375` rows in a half-open uptime interval and divide by its duration in seconds for the retained rate. Gaps in `read_count` show successful reads missing between retained rows. Sensor overwrites and recorder queue drops have separate counters. [ADXL375 overrun flag, p. 14](https://www.analog.com/media/en/technical-documentation/data-sheets/adxl375.pdf#page=14)

If the primary IMU fails or its interrupt stops, the motion task continues polling healthy SPI2 sensors. These `adxl375`, `mmc5983` and `mmc_temp` rows carry `archive_only=1`. They enter the archive independently of the estimator. With no primary interrupts, polling follows the task’s 20 ms wait and servicing time. A value of 0 identifies the normal acquisition path. Earlier logs omit these counters and flags.

For a full `gnss` row, the 92-byte NAV-PVT payload supplies position, velocity, fix validity and satellite count. The dashboard and exporter compare every supplied integer summary field against that payload and report discrepancies. Compact `location` and `nav_track` rows use their supplied fields. For full valid fixes, observation age runs from the first publication of each receiver epoch. Repeated time-of-week values keep that age, including through a loss of fix. A valid receiver date can identify the same time of week in a later week. Raw packets retain their own publication timestamps.

The postflight export adds `gnss_summary_mismatch` (1 for a conflicting source row) and `gnss_segment`. A new segment begins after an invalid or damaged GNSS record, a receiver interval outside 0.02–3 seconds, a recorder observation gap above 3.5 seconds, or an incompatible change in receiver date. Acceleration is empty and the vertical filter restarts on the first fix of the new segment. The dashboard keeps exported segment breaks when it reduces plot history. Earlier estimates files can only show gaps evidenced by their own rows.

Chip values use native axes. LSM6 acceleration is 0.488 mg/count and angular rate is 0.070 °/s/count at the configured ranges. ADXL375 acceleration is nominally 49 mg/count. MMC5983MA fields use an unsigned midpoint of 131072 and nominal 16384 counts/gauss. The SH-2 rotation fields use Q14 for the quaternion, milliradians for accuracy and the hub's quality code. Pressure uses Pa, temperature uses hundredths of °C, and rail values use mV. Device status code zero indicates a successful driver operation. A value of -999 in the aggregate device row indicates that initial setup is pending.

## Storage behavior

FatFs opens `A0000000.CSV`, `A0000001.CSV`, and subsequent names with create-new semantics. It skips names occupied by a file or directory, including read-only files. The ground bridge uses the `G` prefix and writes received vehicle rows with their original sequence and clocks. Its mirror-drop count includes empty, oversized and multiline rows as well as rows lost when its queue fills. Use a FAT12/16/32 card.

The writer batches up to 8 KiB. It normally syncs when it has at least 4 KiB or 250 ms have elapsed. It retains the batch in RAM until a successful sync. On failure it detaches, retries, and writes the retained batch into a new file. A partial old segment and its successor can contain matching sequence numbers. Replay ignores an unterminated final row. Post-flight reconstruction verifies and removes matching overlap between segments. The vehicle queue holds 384 records. A long outage exhausts that queue and increments the drop count. Power loss can discard the unsynced tail or interrupt the card's internal writes. Actual throughput and power-cut behavior depend on the card and hardware.

The writer closes a segment before a batch would exceed the FAT file size limit of 4,294,967,295 bytes. The entire pending batch starts the next numbered file. A clean rotation keeps the SD error count unchanged. On the recorder, seven queue slots are reserved for phase events and the apogee report. The landing event ends admission to the log. The writer drains all accepted rows and syncs the last batch before closing the file. A card failure during that drain uses the same retry and rollover path. The ground bridge continues mirroring the recovery traffic.

The recorder publishes an `sd` record approximately once per second. Its own timestamp is the time of the status observation. The following fields describe the writer at that point.

| Fields | Meaning |
| --- | --- |
| `online`, `file_no` | Whether the writer has an open file, and the numeric suffix of the most recently confirmed file. `file_bytes=0` means no header has been confirmed this boot. |
| `file_rows`, `file_bytes`, `last_seq` | Data rows, bytes including the header, and last row sequence in this file after a successful FatFs sync. A newly synced header has zero rows. |
| `pending_rows` | Rows staged in the writer's RAM batch. The acquisition queue is separate. |
| `batch_bytes`, `sync_ms`, `peak_sync_ms` | Size and elapsed time of the last successful data write plus sync, and the longest successful write plus sync this boot. Millisecond timing can report zero for a sub-tick operation. |
| `finalized` | 1 when the recorder has synced the final landing row and closed the file. The ground station can receive this status while Atlas is Landed. Older files omit this field. |

Use `health.log_drops` alongside these fields. Sequence numbers in a confirmed file can have gaps if the acquisition queue previously filled.

## Radio and USB

In `device` (`device_id=6`) and `devices.gnss`, GNSS status 0 means configuration
ACK received and recent NAV-PVT, 1 means missing/stale NAV-PVT, 2 means waiting for
CFG-VALSET acceptance, and 3 means a receiver NAK. A UART write alone does not mark
the receiver ready. Raw packets are still logged while setup is unconfirmed.
`PAD` returns `NOT_READY` for missing recent pressure or blocking calibration
still in progress. Wait for fresh pressure/setup completion, then issue a new request.

Each frame is printable ASCII. The CRC is CRC-16/CCITT-FALSE over the bytes of the payload. It starts at 0xFFFF with polynomial 0x1021 and has no final XOR. Its four hex digits follow an asterisk. Every frame ends in LF. A new at-sign restarts the receiver after a truncated frame.

### Local USB firmware update

Once this firmware is installed, leave BOOT0 low and keep USB connected. Close the dashboard's serial connection and send the matching line to the board's own CDC port from a serial terminal at 115200 baud. End the line with LF.

| Connected board | Complete request |
| --- | --- |
| Ground station | `@U1,DFU,GROUND*9886` |
| Flight computer | `@U1,DFU,FLIGHT*A4D9` |

The selected COM port disappears and the board reappears as STM32 DFU. Select its DFU serial in CubeProgrammer or `Flash.ps1 -Transport dfu`, write and verify the matching package, and leave automatic run disabled. Power-cycle that board's main supply once, keeping USB connected. Its application starts with CDC available for the next update. A board running earlier firmware needs its first installation through the existing BOOT0 or SWD procedure.

### Command and telemetry frames

```text
@D1,<vehicle CSV row>*<CRC><LF>
@C1,<request id>,<verb>[,<arguments>]*<CRC><LF>
@A1,<request id>,<result>*<CRC><LF>
@G1,<received frames>,<frame errors>,<USB drops>,<mirror drops>,<SD open>,<RSSI>*<CRC><LF>
```

The ground bridge forwards validated command frames to the recorder. The recorder enforces phase, port and numeric bounds. The last eight requests per input port are remembered for duplicate suppression. The laptop retries an unanswered `PAD` or `RECOVER` once with the original request ID. A timeout after the retry leaves delivery unknown. A repeated successful recovery request can retrieve its acknowledgement after location transmission has stopped.

The recorder remembers the last individual sensor query separately for each sensor and input port. Repeating that ID returns the original result. `SENSOR_OK` means the cached sample passed its plausibility check. `SENSOR_CHECK_READING` flags a reading for inspection. `SENSOR_NO_SAMPLE` and `SENSOR_STALE` distinguish absent and out-of-date data. `SENSOR_SAMPLE` confirms a fresh ADC sample. All five are recorder replies to a specific request, including the ones that report a problem. A transport-level `EXPIRED` can originate at either end and leaves recorder receipt unconfirmed.

| Phase | Vehicle telemetry | Accepted commands |
| --- | --- | --- |
| Calibration | Latest raw groups, GNSS, ADC/rails/continuity, sensor/rail checks, camera, estimates, servo commands, pyro status, clock and link diagnostics | `TIME`, `SETUP`, `ZERO`, `REF`, `BEEP`, `CAM`, `SERVO`, `INITIAL`, `PYRO_CFG`, `PYRO_ARM`, `PYRO_FIRE`, `PYRO_DISARM`; radio-only `PING` and `PAD`. Pad entry needs three valid pressure readings and a fresh latest sample. |
| On-pad | GNSS, pressure, primary IMU, rails/continuity, storage/health/camera, device status, Cartesian/polar/angular estimates, estimator, pyro and flight status | `TIME`, `PYRO_DISARM` |
| Boost, Coast and Descent | Compact GNSS, ESKF position/velocity/acceleration, barometric height, device, estimator, pyro and flight status. A retained apogee report is sent once per writable transport. | `PYRO_DISARM` |
| Landed | Flight status, final SD status and GNSS position (eligible every two seconds); a last-known position includes fix age when needed. | `SERVO`, `PYRO_DISARM`, radio-only `RECOVER` |
| Recovered | Scheduled telemetry stops. Recovery retry and disarm acknowledgements remain available. | Retry of the acknowledged `RECOVER`, `PYRO_DISARM` |

The supervisor publishes `flight_status` about once per second. In newer rows, `gnss_fix_ok` is -1 before the first receiver packet, 0 when the latest packet lacks a qualifying fix, and 1 when it qualifies. Packet validity alone does not tell the age. `gnss_fix_age_ms` is -1 before the first valid fix. Thereafter it measures time since the first observation of the most recently retained valid epoch and saturates at 2147483647 ms. Repeated epochs do not refresh the age. Older files omit both fields. Device and estimator status rows are also eligible for airborne telemetry once per second while the link is available. Recovered suppresses routine telemetry.

Additional command arguments (integers on the wire):

| Command | Contract |
| --- | --- |
| `SENSOR_CHECK,device` | Read the latest cached sample for one device during Calibration. Device IDs 1–7 select LSM6DSV16B, ADXL375, MMC5983MA, MS5611, BNO085, NEO-M9N, and ADC respectively. The reply carries the original request ID. |
| `SERVO,pcb,millidegrees,milliseconds` | PCB 3..6, horn angle −30000..30000, duration 1..2000; Calibration or Landed only. Returns `QUEUED`. |
| `INITIAL,pn,pe,pd,vn,ve,vd` | NED position in mm (±100000000) and velocity in mm/s (±500000). Applied after the next On-Pad alignment; does not redefine GNSS origin. |
| `PYRO_CFG,channel,mode,altitude_mm` | Channel 1..5, mode 0..3 above, altitude 0..2200000. Calibration and disarmed only; configuration resets that channel's attempt state. |
| `PYRO_ARM` | Calibration only; at least one configured channel, all configured channels freshly closed, fresh armed-feed supply, hardware healthy/idle. |
| `PYRO_FIRE,channel` | Calibration only; armed, populated, fresh closed continuity and channel idle. Queues the bounded three-pulse sequence. |
| `PYRO_DISARM` | Any phase. Cancels pending/retry sequences and requests immediate hardware shutoff. The dashboard allows this despite stale telemetry or another pending acknowledgement. |

The dashboard converts metres/degrees to the wire units. `PYRO_CFG` returns
`DISARM_FIRST` if configuration is locked; arm/fire failures return `INTERLOCK`.
The packet CRC detects corruption; it is not cryptographic authentication.
Pairing/access control belongs to the deployment's radio configuration.

### HIL commands and records

These use the same framed C1 command / A1 acknowledgement transport, directly
over flight USB or through the ground USB/radio bridge. HIL only starts in
Calibration, with deployment disarmed and idle. The Start command ID becomes
the session token; it is not an authentication secret.

| Command | Arguments and effect |
| --- | --- |
| `HIL_START,speed,altitude,limit,dir3,dir4,dir5,dir6` | speed 0..320000 mm/s, altitude 0..2200000 mm MSL, travel 1..30000 millidegrees, each sign exactly -1 or +1. Returns QUEUED; begins real stationary alignment. |
| `HIL_SET,session,speed,altitude` | Same scenario units/ranges; retains reference and renews lease. |
| `HIL_REF,session` | Captures the next fresh valid quaternion as roll reference and renews lease. |
| `HIL_PING,session` | Renews the 2000 ms lease. Only the initiating input port/session is accepted. |
| `HIL_STOP` | Any phase/input port; cancels HIL and returns neutral at the motion service. Does not wait for another command's acknowledgement. |

HIL uses the mirrored approximation only inside its supported CFD envelope.
Out-of-domain scenario values are accepted to exercise neutral gates; they do
not authorize extrapolation. Directions and travel are fixed until a new Start.
Responses include STATE, RANGE, DISARM_FIRST, HIL_ACTIVE, HIL_SESSION and
HIL_EXPIRED. While HIL owns motion, On-Pad, setup, zero, starting-state, pressure
reference, manual servo and deployment arm/config/fire commands return HIL_ACTIVE.
Disarm, UTC, radio ping, buzzer and camera commands retain their normal gates.

Appended `hil_status` fields are `enabled session speed_mm_s altitude_msl_mm
limit_mdeg dir3 dir4 dir5 dir6 lease_ms ready stop_reason`. Stop reasons are
0 none, 1 operator, 2 timeout, 3 sensor fault, 4 phase exit, 5 reset.
Ready means real attitude/reference available, not that CFD/envelope permits
motion. Use `roll_control.active`, `inhibit`, `model_result`, and `servo_output`
to see actual control eligibility. `fin_urad` is raw inverse demand; servo targets
and PWM reflect travel/slew. Controller integral telemetry belongs to the selected
controller. HIL status and roll/servo outputs are eligible at 200 ms intervals
with telemetry priority during a session. Other calibration streams are slowed
to one-second eligibility to leave radio capacity for keepalives/acknowledgements.
The true record phase remains Calibration, and normal navigation records remain
real. HIL records are logged/mirrored with the same uptime and UTC stamps.

Stage IDs in `phase.previous`, `phase.current` and `flight_status.current` are stable. IDs 0–6 are Calibration, On-Pad, unresolved Ascent, Apogee, Descent, Landed and Recovered. Boost and Coast use IDs 7 and 8. Existing logs retain their original labels. The recorder emits Apogee and Descent at the same observation, in sequence order. The separate `apogee_report` row preserves the median-filtered barometric peak and the receiver velocity **at confirmation**. A fresh valid fix sets `velocity_valid=1` and supplies `fix_age_ms`. A missing, invalid or old fix gives `velocity_valid=0` and `fix_age_ms=-1`. In this case the velocity fields are unavailable.

In completed CSV replay the dashboard examines the recorded upward-speed history across the whole Ascent interval. Centered three-fix medians and receiver speed uncertainty bound the peak. The rising side can be labeled Boost and the falling side Coast. The band around the peak stays unresolved. Incomplete traces, long gaps, invalid fixes and competing peaks also retain the Ascent label. This is an estimate of the powered/coasting split from motion. The motor itself supplies no measurement to Atlas.

The `rail_check` fields use 0 for unverified, 1 for low, 2 for in range and 3 for high. The `sensor_check` fields use 0 for missing or stale evidence, 1 for a plausible sample and 2 for a reading to inspect. The bench checks cover stationary inertial measurements, magnetic ADC range, compensated pressure, rotation-quaternion norm and quality, and GNSS fix validity. The separate device rows describe driver setup. [Voltage limits and sensor calibration](../Core/BOARD.md#adc-measurements)

Calibration camera commands use `CAM,START`, `CAM,STOP`, `CAM,CONFIRM_STANDBY` and `CAM,CONFIRM_RECORDING`. The latter two enter the mode observed on the camera and return `CAM_BUSY` while a mode transmission is in progress. The `camera` record reports connectivity, feature bits, desired mode, command status and assumed mode. Mode values are 0 unknown, 1 standby and 2 recording. Status values 0–6 mean offline, ready, pending, sent through the UART, observed mode needed, unsupported and operator-confirmed. A camera command can also return `NO_CAMERA`, `CAM_MODE_UNKNOWN` or `UNSUPPORTED`. `RADIO_ONLY` indicates a lifecycle or radio-check command arrived on direct USB. [Camera integration](../Core/BOARD.md#camera-recording)

`radio` records contain raw modem RSSI, remote RSSI, TX buffer availability, noise and packet correction counters when the modem injects valid MAVLink RADIO_STATUS. These fields are absent between reports. The ground diagnostic frame reports RSSI as -1 if unavailable. The dashboard shows stale fixes and distinguishes an unknown continuity indication from open or closed. [MAVLink RADIO_STATUS](https://mavlink.io/en/messages/common#RADIO_STATUS)

## Reconstructed values

### Onboard ESKF records

The recorder adds two named records at 10 Hz without changing existing record IDs:

| Record | Fields |
| --- | --- |
| `estimated_state` | `north_mm`, `east_mm`, `down_mm`; `vn_mm_s`, `ve_mm_s`, `vd_mm_s`; `qw_ppm`, `qx_ppm`, `qy_ppm`, `qz_ppm`; `valid`, `origin_set` |
| `estimator_status` | `samples`, `missed`, `aligned`, `valid`, `replaying`; `baro_accepted`, `mag_accepted`, `gnss_accepted`; combined `rejected`, `invalid`; `inbox_overruns`, `worst_step_us` |

Estimator status counters, estimator timing maxima, and the `roll_control.pwm_timeouts` counter use unsigned 32-bit decimal in new logs. The dashboard also reads the signed representation in earlier files.

Position and velocity use the fixed pad NED frame. Divide quaternion fields by
1,000,000 to obtain the unit Body-to-NED quaternion, in **X-nose** body axes.
`valid=0` marks an estimate that is unaligned or has lost IMU continuity; stale
coordinates must not be used as a current solution. `origin_set` reports whether
a valid On-Pad GNSS fix established the geographic reference. These rows are SD
outputs; the established radio navigation fields keep their existing meaning.
The `pps` record also appends `imu_tick`, captured on the PPS edge.
[Estimation equations, timing, calibration and replay](<../State Estimation/IMPLEMENTATION.md>)

### Sensor and body coordinates

Body vectors in Atlas use **X along the reference fin span, Y along the body toward the nose, and Z along X × Y**, normal to the fin. The recorder, radio mirror and existing CSV files carry the original device components. The ground station derives a separate body-frame table with each row's own sample uptime. Schema 1 omits a sensor mounting identifier, so this view assumes the illustrated sensor installation. [Axis signs and per-device mounting](../Core/BOARD.md#body-axes)

| Data | Frame and units in the ground station |
| --- | --- |
| LSM6 and ADXL375 acceleration | Raw rows retain chip counts. The body table uses specific force in m/s² at the configured nominal sensitivities. |
| LSM6 gyro, bias and angular acceleration | The chip-axis rows use the original component order. The body table projects angular velocity in °/s, angular acceleration in °/s², and bias in °/s. Positive body Y is positive roll. |
| MMC5983MA field | The body table subtracts the unsigned midpoint of 131072 before converting at the nominal 16384 counts/gauss and rotating the signed field into body µT. |
| BNO085 raw sensors and rotation vector | SH-2 report coordinates and component order. The package mounting and the hub's configured output frame are separate pieces of information. |
| Pressure, GNSS and replay positions | Pressure and temperature are scalars. GNSS velocity is NED. Default reconstruction is ENU at the first fix. The optional pad estimate is NED at the first on-pad fix. |

The dashboard also displays chip-frame angular velocity from the LSM6 gyro. It applies the measured stationary bias when available. Angular acceleration uses successive received gyro readings up to one second apart.

### Navigation coordinates

The offline tool reads full aircraft logs. Its reference origin is the first valid geodetic 3D fix, using WGS 84 ellipsoidal heights. GNSS-reported N/E/D velocity is rotated into the same fixed East–North–Up frame. Acceleration is the finite difference between valid velocity epochs. Invalid fixes and long gaps break the derivative interval. Spherical columns express each vector's magnitude, azimuth clockwise from north, and elevation above the horizontal plane. Undefined angles and unavailable derivatives are empty.

For gaps of half a GPS week or more, the exporter can use the receiver calendar and recorder uptime to distinguish a forward epoch from a replayed packet. Fixes missing the date leave the last valid receiver calendar reference available.

Full NAV-PVT records expose receiver time, horizontal and vertical accuracy, two-dimensional ground speed, course over ground, course accuracy and position DOP in the dashboard. Those details carry the age of their own sample. The estimates CSV additionally includes receiver fix type, satellite count and GPS time of week. The receiver calendar and accepted laptop UTC are independent clock sources. [u-blox M9 NAV-PVT field definitions](https://content.u-blox.com/sites/default/files/u-blox-M9-SPG-4.04_InterfaceDescription_UBX-21022436.pdf)

The vertical filter tracks MSL height and upward speed. It uses reported GNSS accuracy with lower variance bounds and a pressure-height measurement referenced to an overlapping GNSS fix. The pressure noise assumption is 3 m. The filter restarts after a gap. These are descriptive post-flight estimates, with explicit measurement assumptions and no actuator interface.

The default MSL filter and optional pad-relative filter exclude pressure marked `pressure_trusted=0`, including when establishing their pressure references. Older logs without a trust flag use the recorded pressure. The pressure-only export retains recorded samples for diagnosis.

Usable GNSS and pressure observations remain in the export when optional row metadata is damaged. Malformed UTC is empty and a malformed phase is `unknown`.

### Pressure history without GNSS

Use the `--pressure-only` export to recover measured pressure and changes in barometric height from full recorder logs, including sessions without a valid GNSS fix. For example, from the repository root run

```powershell
python "State Estimation/reconstruct.py" A0000000.CSV --pressure-only -o pressure-history.csv
```

The CSV contains one row per valid `ms5611` observation, with its original sequence, uptime, UTC if available, and phase. Only observations with a pressure between 10,000 and 120,000 Pa enter the export. Gaps retain their original duration and contain no interpolated rows.

| CSV field | Interpretation |
| --- | --- |
| `pressure_pa`, `temperature_c` | Recorded pressure and sensor temperature. Temperature is empty if missing or outside the supported −40 to 85 °C range. |
| `first_pressure_pa`, `height_change_from_first_m` | The first usable pressure in the supplied segments sets zero. For pressure P and first pressure P₀, the same approximation as the default replay gives 44330 × [1 − (P/P₀)^0.19029496] metres. Falling pressure produces positive height change. The first sample may occur at any phase. |
| `recorder_reference_pa`, `recorder_relative_height_m` | The reference recorded on that individual row and the recorder’s height relative to it. Height is empty unless the row contains a usable reference, a relative height and its validity flag. An operator reference change can shift this series. |

The pressure curve reflects both elevation and atmospheric pressure changes. Its zero has no geographic coordinates or known MSL elevation. This format can be opened in a spreadsheet. The original recorder CSV can also be opened in the ground dashboard to inspect the other recorded sensors. A GNSS export with no valid full fixes exits without writing an estimates file and identifies the pressure option when it finds usable samples.

### Pad-relative replay

`reconstruct.py --pad-ned` appends estimates at the recorded GNSS epochs. The first valid 3D fix labeled `on-pad` defines a fixed tangent frame with zero initial position and velocity. Earlier rows have empty pad fields. After an invalid fix or a gap in the replay, the next fix initializes a new estimate in the original pad frame. A log with no valid on-pad fix cannot establish this origin.

| CSV fields | Meaning |
| --- | --- |
| `pad_position_{north,east,down}_m`, `pad_velocity_{north,east,down}_m_s` | Filtered displacement and velocity along the fixed pad axes. Down is positive below the pad. |
| `pad_down_sigma_m` | Estimated one-standard-deviation uncertainty in Down, conditional on the chosen origin. |
| `pad_segment_start` | 1 at initialization or reacquisition, 0 on a continuous estimate. The GNSS gate fields are empty when a fix initializes a segment. |
| `pad_gnss_nis`, `pad_gnss_accepted` | Normalized innovation squared for the joint position and velocity observation. A decision of 1 means accepted, 0 means rejected. |
| `pad_baro_down_m`, `pad_baro_nis`, `pad_baro_accepted` | Pressure-derived Down, its innovation statistic, and its gate decision. Empty cells indicate that no pressure observation was tested at this epoch. |

The local filter uses float32 arithmetic. The geodetic conversion and Earth-centered coordinate subtraction use double precision to retain sub-meter displacements. The replay predicts constant velocity between fixes, using the existing white-acceleration spectral density of 4 m²/s³ on each axis. An observation that exceeds its gate contributes no correction. During sustained acceleration, the constant-velocity prediction can diverge from the recorded motion.

The replay treats NAV-PVT `hAcc` as the standard deviation on each horizontal axis, `vAcc` on Down, and `sAcc` on each velocity axis, with independent errors. Minimum standard deviations are 0.5 m and 0.1 m/s. The 99% chi-square gates are 16.812 for the joint six-component fix and 6.635 for pressure. Accepted updates use Joseph-form covariance arithmetic with a square-root factor. [NIST chi-square critical values](https://itl.nist.gov/div898/handbook/eda/section3/eda3674.htm)

The first on-pad pressure and valid temperature from the same record establish the pressure reference. Subsequent pressure observations use the dry, isothermal hypsometric approximation with that pad temperature. Lower pressure gives negative Down. At each GNSS epoch the replay considers the latest new pressure sample up to 1.5 s old, once, with a 3 m standard deviation. A missing pad temperature leaves the pressure fields empty until a valid on-pad reference is available. [Stull, Hypsometric Equation](https://www.eoas.ubc.ca/books/Practical_Meteorology/mse3/Ch01-Atmos.pdf)
