# Atlas system audit

Audit date: **22 November 2026**. Scope: flight firmware, ground firmware,
laptop dashboard, ESKF/navigation, roll/CFD/HIL, sensor services, flight phases,
deployment/continuity, logging, camera/buzzer, RTOS, packaging and upload tools.

## Result

This report describes an earlier snapshot. The [subsequent flight software review](Flight-Software-Review.md) covers the current corrections and clarifies that the model checks bounded inputs. A successful model calculation cannot establish that the original flight condition was within the source data range.

The software audit and corrective work are complete for this checkout. **All 28
automated suites pass**, both STM32 firmware images build and pass offline package
validation, and additional compiler analysis reports no diagnostics. Six findings
were corrected, as detailed below.

**This is not a flight-readiness certification or proof that all physical systems
work.** CubeProgrammer found no ST-LINK and no STM32 in DFU mode. No firmware was
flashed, board booted, servo moved or deployment output energized during this audit.
Autonomous roll is still deliberately neutral because the four electrical servo
directions are unknown. Other unresolved items include fitted-unit sensor calibration,
the limited CFD envelope, GNSS behavior during high-g boost, and recovery behavior
when required estimation/GNSS evidence is unavailable.

The latest accepted requirements remain in force: native 960 Hz IMU timing, eight
flight stages, neutral fins in Boost, eligible roll control only in Coast, estimated
constant inertia 0.18 kg·m², 1:1 linkages, ±30° fins, and mirrored negative CFD response
in both flight and HIL. No unmeasured calibration values were substituted.

## Corrected findings

| ID / priority | Finding and consequence | Correction and evidence |
| --- | --- | --- |
| A01 / High | GNSS configuration did not select an airborne dynamic model. A successful UART enqueue was treated as configuration success, so receiver rejection could remain invisible while older NAV-PVT output continued. | Added RAM-only `CFG-NAVSPG-DYNMODEL=AIR4` (key `0x20110021`, value 8). Recognize checksum-valid ACK/NAK specifically for CFG-VALSET; retry unconfirmed/rejected setup at 5 s intervals. Expose waiting, rejected and stale-packet statuses in telemetry/dashboard. Tests inject corrupted/unrelated ACKs, NAK, successful ACK, setup reset and subsequent data loss. |
| A02 / High | A failed BNO085 could repeatedly spend seconds booting/configuring in the task that also owns the MS5611. This could suppress pressure measurements and flight-phase evidence after On-Pad. | Blocking BNO startup/retry is Calibration-only. A shared calibration-work guard prevents the On-Pad transition during blocking startup. Healthy BNO polling continues; a failed hub is not repeatedly restarted after Calibration. Task-loop and lifecycle tests cover the exclusion and continuing barometer service. A single bounded I²C transaction failure can still delay that shared bus; physical latency is unmeasured. |
| A03 / Medium | Missing/failed ADXL375 or MMC5983MA devices were not retried while the primary IMU stayed healthy, leaving high-g acquisition or alignment unavailable until an operator reset. | Retry the motion sensor setup at 2 s intervals in Calibration when a secondary device is unavailable. Exclude active HIL and avoid secondary-only restarts after On-Pad. A scripted production motion-task test checks these boundaries and primary-IMU recovery on the pad. |
| A04 / Medium | After a primary SPI read failed, continuing IMU data-ready edges took an early branch that skipped invalid-estimator reports and actuator servicing. The ground station could retain an old status instead of receiving the fault. | Continue fault/neutral handling, bounded manual-lease service, and 10 Hz estimator reports while the primary is unavailable, regardless of whether DRDY edges continue. Regression test keeps DRDY running after SPI failure and checks continued reports/service. |
| A05 / High | Fatal CPU exception handlers and RTOS assertions looped indefinitely without removing actuator drive. TIM1's freshness ISR cannot execute beneath a fatal exception. Stack-overflow/allocation-failure hooks were disabled. | Added a direct-register fatal path used by NMI, HardFault, memory/bus/usage faults and Error_Handler. It disables servo pulse drive, changes deployment gates to inputs, clears gate latches and stops TIM4 requests without HAL/RTOS waits. Enabled FreeRTOS stack-overflow mode 2 and allocation-failure hooks in generated configuration and IOC. Register-model tests exercise all eight combinations of peripheral initialization. Signal shutdown does not establish a servo's mechanical position. |
| A06 / Medium | The requirements audit still stated that negative mirroring was disabled, contradicting the accepted model and deployed control implementation. | Reconciled the requirements/board/format documents, startup guides and dashboard status language. The shared control inverse remains odd-symmetric; diagnostic source-polynomial evaluation remains clearly separate. |

The GNSS model/key choices were checked against the manufacturer's
[NEO-M9N integration manual, dynamic platform models](https://content.u-blox.com/sites/default/files/NEO-M9N_Integrationmanual_UBX-19014286.pdf#page=11)
and [M9 SPG 4.04 interface description](https://content.u-blox.com/sites/default/files/u-blox-M9-SPG-4.04_InterfaceDescription_UBX-21022436.pdf).
AIR4 is the available high-dynamic profile; it does not establish tracking through
the rocket's high-g boost. LSM6 rate/range configuration was cross-checked against
the [ST LSM6DSV16B datasheet](https://www.st.com/resource/en/datasheet/lsm6dsv16b.pdf).

## Verification performed

Baseline: all 24 existing suites passed. The audit added four production-service/
fault suites and extended existing roll, lifecycle, packet and dashboard tests.

| Area | Software evidence | Boundary of that evidence |
| --- | --- | --- |
| ESKF and navigation | Prediction, alignment, gates, covariance updates/reset, high-g handoff, NED conversion, PPS timestamps, asynchronous replay/reset/preemption and kinematics tests pass. Float-only filter/control compilation enforced. | Noise, mounting, bias/scale/iron calibration and accuracy against a reference trajectory remain unmeasured. |
| Roll, CFD and HIL | Quaternion singularity cases, mirrored moment/angle/PWM checks, four-fin division/allocation, clamp/anti-windup/slew, phase gating, stale data, lease/ownership and deployment exclusion pass. The independent coefficient oracle checks 10,248 source evaluations. | Approved symmetry and the extension to neutral are modeling assumptions; real aerodynamic effectiveness, inertia and loaded servo response are not validated. |
| Closed-loop response | Added six five-second nonlinear simulations at 150/200/300 m/s, 700 m MSL, both roll signs, vertical attitude reference, gyro bias, supplied forward loads, integer PWM and 333 Hz output hold. All settle within 0.5° and 0.1 rad/s and neutralize on terminal phase. | This closes the loop around the assumed mirrored CFD plant; it does not validate flight stability against independent CFD or measured dynamics. |
| Flight phases | Launch persistence, multi-sensor evidence, stale/spike rejection, burnout/apogee/landing detection, explicit pad/recovery commands and full recorder lifecycle pass. | Sensor-outage recovery policy remains as specified; missing mandatory evidence can prevent automatic transitions. |
| Deployment/continuity | Qualified supply/drain bands, stale/open/unknown rejection, configured population/events, three-pulse sequence, minimum OFF intervals, phase/HIL/disarm races, hardware-timer/DMA model and fatal gate removal pass. | No actual ADC divider, continuity circuit, gate waveform, dummy load or supply transient has been measured. |
| Sensor services | Production GNSS/environment/motion loops run with scripted transport failures, ACKs and phase changes. PROM/pressure math, raw conversion and diagnostic checks pass. Shared-bus ownership reviewed. | Native mocks cannot establish electrical bus behavior, data-ready synchronization, sensor identity or BNO transport on the fitted unit. |
| Logging | Fault-injected FAT volume, interrupted writes, card loss/retry, create-only naming, rollover, overlap handling and final landing flush pass. | Actual SD throughput, scheduling load and power-cut behavior depend on the card/board. Finite buffering can lose data during an outage. |
| Ground station and links | Both firmware link roles, CRC/framing, command bounds/duplicate suppression, USB stream lifecycle, reconnect/staleness, replay, HIL controls and GNSS setup labels pass. Local assets and role separation reviewed. | Actual USB enumeration/polarity, modem pairing, RF range and live round-trip latency remain untested. CRC/request IDs are not authentication. |
| Camera and buzzer | Direct/toggle camera protocol cases and lifecycle buzzer behavior pass. Phase-owned requests reviewed. | Acknowledgement does not prove recording, a readable saved clip or an audible tone. |
| RTOS, memory and faults | IRQ/syscall priorities, ownership, timer/DMA allocations, watchdog paths, FPU port support and linker memory placement reviewed. All application sources now emit stack-usage files. Fatal shutdown register model passes. | Stack high-water marks, interrupt latency, timing budgets and actual watchdog/reset behavior require the board. |
| Upload/distribution | Flight/ground ELF, BIN and HEX agreement, ABI, identity, vectors, memory bounds and SHA-256 manifests verified. Uploader validation/dry-run paths and refreshed kit checked. | Package validity does not establish target silicon revision or a successful physical flash/boot. |

Final automated suite count: **28/28 passing**. The four new suites are
`gnss_configuration_recovery`, `shared_sensor_bus_recovery`, `fatal_output_shutdown`
and `motion_task_recovery`.

Additional analysis:

- Native GCC build with `-Wall -Wextra -fanalyzer`: no diagnostics.
- Arm GCC analysis of **46 application C sources**, using their actual Cortex-M7
  include paths/defines plus `-O0 -fanalyzer -Wextra -Wformat=2`: no diagnostics.
  Vendored SH-2/FatFs and generated board/HAL code were excluded from this separate
  analyzer pass; they were compiled in both firmware builds.
- Compiler-reported individual application stack frames are at most **600 bytes**
  in this build. This is not a whole-call-chain/interrupt stack bound. The motion
  task has 3,584 bytes; the GNSS task has 3,072 bytes. Hardware high-water checks remain.
- Tool versions: Arm GCC 14.3.1, native MinGW GCC 13.1.0, CMake 3.26.4,
  Python 3.11.9, Node 24.22.3, STM32CubeProgrammer 2.23.0.
- Build/test output: `build/audit-final-build.log`; native analyzer output:
  `build/audit-static.log`; Arm analyzer output: `build/audit-arm/diagnostics.txt`
  (empty means no diagnostics). These are local, generated evidence files.

## Built images

| Role | Flash image bytes | AXI SRAM reserved | Package |
| --- | ---: | ---: | --- |
| Flight / recorder | 228,928 | 409,872 / 524,288 (78.18%) | `build/deploy/flight/manifest.json` |
| Ground | 115,152 | 136,856 / 524,288 (26.10%) | `build/deploy/ground/manifest.json` |

Both images fit the uploader's bank-1 flash bound, use stack top `0x24080000`,
and retain `hardware_verified: false`. RAM figures include reserved static
allocations/heap/stack areas, not measured runtime stack peaks. The manifest
records exact hashes. The refreshed `output/Atlas-Startup-Kit.zip` includes both
packages, this report, uploader, dashboard, startup guides and vendor notices.

## Open items before claiming physical functionality

| Priority | Item | Required evidence / action |
| --- | --- | --- |
| High | Unknown servo directions | Measure PWM3–6 directions with small bench commands, record the mechanical mapping, configure the four ±1 values and rebuild. Compiled zeros currently inhibit autonomous roll. HIL session signs do not become permanent flight calibration. |
| High | Recovery depends on GNSS and estimation | Current launch/apogee rules require fresh GNSS and valid estimated motion; a flight-time IMU gap can latch the estimator invalid. No independent barometer-only deployment fallback is implemented. Validate outage behavior and resolve the recovery policy before relying on automatic deployment. This audit did not silently change firing criteria. |
| High | GNSS high-g operation | Confirm receiver accepts AIR4, PPS/PVT timing fits the approximately 66.7 ms history window, and fix validity/reacquisition matches the actual boost profile. A profile name does not qualify operation beyond its modeled dynamics. |
| High | Calibration and domain | Measure sensor offsets/scales, magnetic hard/soft-iron values, declination and mounting signs. CFD control is gated to 50–320 m/s, 100–1400 m MSL and a monotonic branch. That does not span an arbitrary 2,000 m AGL mission; controller neutralization outside it is intentional. |
| High | Power, continuity and actuator hardware | Verify regulated rails, the J5 feed proxy, ADC divider gains, open/closed fixture bands, gate pulldowns, synchronized PWM and TIM4 pulse edges with non-energetic loads. Check actual servo behavior when PWM disappears and supply behavior under simultaneous reversals. |
| High | Boot/USB/timing | Confirm revision-V H743 and crystals, resolve the documented USB D+/D− drawing discrepancy against continuity measurements, flash/verify both roles, and capture reset/boot logs. Measure 960 Hz processing, GNSS replay, IRQ latency, task stacks and missed samples under concurrent SD/radio/servo load. The requested microsecond budgets are not established by host tests. |
| Medium | Storage, radios and external devices | Exercise the actual SD card/removal/power interruption; pair modems and verify commands both ways; confirm camera files and buzzer. Validate antenna placement, harnesses and the physical recovery system independently of firmware. |

The RGB MOSFET issue, spare hardware headers, structural/mechanical connections,
motor/ejection hardware and power-rail provisioning are not repaired or proven by
this checkout. The implemented controller is longitudinal roll only; arbitrary
six-axis force/moment control was not specified by a complete plant/allocation.

Follow [Flight-Computer-Startup](Flight-Computer-Startup.md) and
[Ground-Station-Startup](Ground-Station-Startup.md) for the ordered commissioning
steps and recording the actual results. Their printable versions were regenerated
and the changed pages visually checked: nine flight pages and eight ground pages.

## Reproduce the software checks

From the repository root with the documented tools on PATH:

```powershell
.\Build.ps1 -Role all
python Tools/firmware.py verify build/deploy/flight/manifest.json --role flight
python Tools/firmware.py verify build/deploy/ground/manifest.json --role ground
.\Flash.ps1 -Role flight -Serial AUDITONLY -WhatIf
.\Flash.ps1 -Role ground -Transport dfu -Serial AUDITONLY -WhatIf
```

The two `-WhatIf` commands perform offline checks and print the intended upload
arguments; `AUDITONLY` is a placeholder, not a board serial. Use the startup guides
and the actual enumerated serial for a physical installation.
