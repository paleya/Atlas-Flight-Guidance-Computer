# Resilience audit — 22 November 2026

This review covers the current Atlas recorder, ground bridge, browser dashboard,
and offline/deployment tools. It preserves the changes already present at the
start of the review. It supersedes earlier audit statements about the failure
paths changed below; it does not replace the airframe configuration or the
apogee/pressure review.

The software has been hardened and exercised with fault injection. This is not
evidence that the assembled vehicle withstands power transients or completes
recovery after every failure. In particular, a processor reset returns to
Calibration with deployment disarmed; flight phase, alignment, deployment
configuration, and RAM-buffered records are not restored after loss of power.

## Review method

Four parallel reviews covered sensor acquisition, estimation/control/deployment,
communications/dashboard, and startup/runtime/storage. Each reviewer revisited
their changes. Independent cross-reviews then examined changes outside their
original ownership, followed by whole-project verification. The baseline passed
38 registered host tests before this work began.

The review followed data through acquisition, publication, freshness checks,
estimation, phase decisions, actuator commands, logs, telemetry, and display.
It included the bundled SH-2 parser and relevant HAL/RTOS paths, not only the
application interfaces. Vendor libraries were not formally verified.

## Corrected failure paths

| Area | Failure found | Resulting behavior |
| --- | --- | --- |
| Startup | Watchdog began only after oscillator/regulator and peripheral initialization. | IWDG starts immediately after HAL initialization, before clock setup. Failed scheduler initialization/start enters fatal shutdown. BOOT rows retain the RCC reset flags before the sticky register is cleared. |
| Runtime | Invalid kind/device/service indices could index static arrays. Older alternating GNSS epochs could renew a cached fix's age. | Publication/access boundaries reject invalid indices/pointers; the cached fix advances only for forward GPS-week epochs, including week rollover. Raw GNSS packets remain in the archive. |
| SH-2 packets | Untrusted channel number was indexed before validation; incomplete reports could consume previous buffer contents; orphan continuations could become new reports; signed timestamp arithmetic could overflow. | Validate channels and complete report lengths before use, reject unmatched continuations, widen timestamp arithmetic, and surface protocol/decode errors to sensor recovery. |
| Silent sensors | A responsive bus with no new LSM/ADXL data or a missing BNO stream could remain healthy indefinitely. | LSM/ADXL ready-data watchdogs expire after 100 ms; each requested BNO report stream must arrive within one second. Existing task recovery and phase restrictions govern reinitialization. |
| Delayed pressure | A task stall could make an old conversion pair look newly acquired. | A conversion more than 100 ms overdue is abandoned and a fresh temperature/pressure pair starts. |
| GNSS scheduling | An always-refilled input stream could monopolize the GNSS task. | Each pass consumes at most 256 bytes before replay/PPS work and a scheduler yield. Old buffered final-byte timestamps are rejected. |
| Alignment and prediction | Repeated/nonmonotonic IMU captures could depend on a caller reporting the gap. Invalid pressure or clipped gyro samples could enter alignment. | The estimator independently checks its 500–1500 us cadence envelope, raw pressure validity and signed-16 gyro limits. Invalid intervals break qualification and post-alignment faults inhibit control. |
| GNSS time recovery | An old PPS/time anchor could permanently prevent timed corrections after a long outage. | Reacquisition requires two mutually consistent forward PPS/time labels; a single jump, duplicate or backward epoch cannot replace the anchor. |
| Roll/servo control | A manual servo lease could survive a motion fault; clamped diagnostics could authorize an actual state outside the configured envelope. | Motion faults cancel manual leases. Actual speed/AGL must qualify before conditioned inputs reach the model. The existing CFD restrictions still apply. |
| HIL | Old successful START session IDs could regain authority after reply-cache turnover. | Retain successful START IDs for the boot. The bounded table rejects further starts after 32 sessions rather than forgetting old ones. STOP, timeout, sensor faults and phase changes retain their inhibit behavior. |
| Continuity/ADC | Duplicate timestamps could qualify continuity. Acquisition failures could preserve a preceding qualified state; a completion IRQ could overwrite an error. | Repeated/nonmonotonic scans break qualification. Failed scans immediately publish unknown continuity to deployment, clear qualification and request recalibration. ADC error dominates later completion. Failed ADC3 starts are stopped before retry. |
| SD transport | Invalid sector/count combinations could overflow the HAL's addition; failed initialization/removal could leave misleading state. | Validate spans using subtraction, reject missing ioctl outputs, invalidate before initialization, and require successful deinitialization. Busy-card waits remain bounded and wrap-safe. |
| Command queues | A busy ground radio could later forward obsolete actuator requests, including requests queued before STOP/DISARM. | Queued ground commands expire after one second; STOP/DISARM purge pending outgoing commands. HIL keepalives use a separate reply-cache bank. |
| Buffered input and reconnect | Complete control frames could survive a task stall or USB reinitialization; reset during a ring read could corrupt queue ownership. | Radio/USB bytes retain arrival times; old control frames return EXPIRED while STOP/DISARM remain accepted. CDC lifetime changes purge RX and increment a loss epoch. Ring reads commit atomically and framing rechecks that epoch before dispatch. |
| UART | A lost transmit completion could leave a UART busy forever. | A tracked transmission is aborted after 500 ms; receive state and other ports remain independent. Invalid API arguments are rejected. |
| Framing | Partial frames could survive byte loss or a long inter-byte gap; invalid modem lengths could hide following frames. | Loss/gap resets framing state and invalid modem lengths resynchronize. Parsing work per link poll remains bounded. |
| Browser | Stuck writes could accumulate stale HIL keepalives; unknown kinds or event-only streams could defeat memory bounds. | Writes are serialized without an unbounded promise backlog, stalled writes tear down the connection, and record-kind/history bounds apply even to malformed streams. |
| GNSS display | Alternating backward epochs and unsupported calendar jumps could make a recorded fix look current. | Display epoch progression uses forward GPS-week timing; a same-epoch week change must agree with recorder elapsed time. |
| Offline export | Backward epochs could reseed the filter and enter derivatives; a single physical CSV line could allocate unbounded memory before parsing. | Reject replayed/backward epochs, require coherent week progression, count rejections, and cap physical recorder lines at 4096 characters before CSV parsing. Failed processing leaves no claimed complete export. |
| Firmware validation | Malformed manifest types caused uncaught type errors; a reset vector inside the binary span could still point outside executable loaded code. | Validate manifest/nested object structure and require the reset address to belong to an executable flash load segment before packaging/upload verification succeeds. |

## Functionality and failure coverage

| Subsystem | Examined failure behavior | Evidence and limits |
| --- | --- | --- |
| Startup, clocks, RTOS | Clock loss/NMI, fatal CPU exceptions, failed allocation/stack checks, failed thread creation, missing task heartbeats, tick wrap. | Fatal paths disable servo drive and deployment gates. Runtime tests withhold watchdog refresh for a stale service. Board startup and ISR paths compile for both targets. No physical clock-loss/reset test was performed. |
| Primary and auxiliary motion | Read errors, missing interrupts/data-ready, clipped data, independent high-g/magnetic archive paths, partial sensor recovery. | Motion/capture tests exercise failure and return. Primary IMU loss can latch estimation invalid; secondary sensors preserve available raw recording rather than invent a substitute attitude solution. |
| Shared environmental bus | Failed BNO/MS5611, PROM/CRC rejection, old conversions, missing hub reports, packet fragmentation and malformed lengths. | Shared-bus and packet harnesses cover independent failures and subsequent valid data. A physically stuck common I2C bus can still remove both devices; no GPIO bus-clear/power-cycling capability is established. |
| GNSS/PPS | No fix, invalid coordinates, stale/backward/duplicate epochs, serial backlog, week/timer rollover, failed configuration, long timing-anchor outage, continuous input. | Driver/runtime/estimator tests cover these cases. The first good fix and a usable pad origin are still required for the corresponding navigation functions. Forward time alone cannot prove position accuracy. |
| Estimation/replay | Nonfinite inputs, invalid covariance/state, missing observations, IMU gaps, delayed/out-of-order corrections and replay queue overrun. | Estimator/onboard/asynchronous replay tests exercise containment. An estimate marked valid is not a bound on inertial drift during a long external-sensor outage. |
| Flight phases | All eight states, evidence persistence, missing evidence, pressure quarantine, pressure outage, high-horizontal-speed apogee, landing confirmation and event retention under a full log queue. | Phase/lifecycle/apogee tests remain required. Loss of required evidence can hold the last confirmed state and prevent automatic deployment/landing. Threshold and timing suitability require representative flight evidence. |
| Roll and PWM | Invalid/stale estimates, unsupported model inputs, saturation, manual leases, sensor failure, timer wrap, PWM timeout and phase inhibition. | Control/PWM/service/HIL tests pass through production logic. Actual servo directions remain unset, so autonomous flight roll remains inhibited. Timer protection depends on a working clock/interrupt path; removing pulse drive is not proof of mechanical neutral. |
| Deployment | Defaults disarmed/unused, fresh feed and continuity, duplicate scans, HIL exclusion, command races, timer/DMA pulse edges, retries and fatal shutdown. | Controller/service/DMA tests use simulated registers and loads. Output timing, wiring, gate pulldowns, continuity thresholds and behavior during power collapse need fitted-board measurement. |
| ADC and rails | DMA start/error/timeout/stop failure, ADC3 start failure, calibration failure, stale qualification and recovery. | New acquisition harness exercises production analog code. Calibration/reference faults invalidate scaled evidence. Electrical rail measurement accuracy and transient bandwidth remain unmeasured. |
| Logging | Card removal/reinsertion, write/sync failure, read-only/occupied names, full directory, size rollover, finite queues, landing drain/close and reset during synchronization. | Real FatFs runs against removable fault-injected memory media. Reset tests discard RAM at each failed sector-operation boundary and check that previously synchronized rows remain readable. This model does not simulate torn sectors or a card's internal flash translation/cache. |
| Radio/USB/camera | CRC/truncated/invalid packets, parser resynchronization, bounded queues, backpressure, lost transmit completion, disconnection, camera protocol/status and bounded command retry. | Both firmware roles run production link code with simulated transport. USB power and fatal-output tests cover selected register/API paths. Modem internal buffering, radio range, saved camera clips and host USB behavior remain hardware acceptance work. |
| Dashboard and offline export | Stale/no-fix display, stream boot changes, duplicate rows, malformed fields, missing derivatives, pressure-only recordings, CSV replay, write stalls and memory bounds. | Node/Python suites exercise parsing and exported values. Very large offline files still require memory appropriate to file size; no unbounded-file guarantee is made. |
| Build/package/upload | Wrong role, checksum/format/hash mismatch, vector/RAM/flash bounds, path traversal, damaged/missing startup assets, atomic ZIP publication. | Firmware/startup/launcher tests operate without device contact. Image hashes are integrity checks, not signed authentication. No firmware was flashed. |

## Verification

Final integration results:

- **45/45 registered CTest suites passed**, up from 38 at baseline. The new
  registrations cover SH-2 malformed packets, sensor stall boundaries, GNSS
  flood fairness, ADC acquisition recovery, SD transport recovery, serial
  recovery, and runtime fault containment. Existing suites gained additional
  regression cases rather than only adding new registrations.
- The replay suite includes **21 Python tests** with NumPy/SciPy enabled; the
  firmware suite includes **seven tests**. Launcher, atomic ZIP publication,
  dashboard, USB-command and 10,248-point CFD source checks also passed.
- **Clean recorder and ground firmware builds passed**, followed by role,
  vector/load segment, memory layout and ELF/BIN/HEX/hash package validation.
  Recorder static RAM allocation is **422,992 / 524,288 bytes (80.68%)**; ground
  is **145,256 / 524,288 bytes (27.71%)**. These totals include linker-reserved
  memory, not measured runtime stack headroom.
- The complete native host C build with **GCC `-fanalyzer` completed without
  diagnostics** after correcting a test-harness null-pointer ambiguity. Diff
  whitespace checks also passed.
- The startup kit was refreshed with the verified firmware, current dashboard,
  uploader/validator and this report. No board was flashed or output energized.

Reproduction commands:

```powershell
.\Build.ps1 -Role host
.\Build.ps1 -Role recorder
.\Build.ps1 -Role ground
python Tools/package_startup_kit.py
```

A separate native GCC `-fanalyzer` build checks the host-compiled C paths.
Static analysis and host mocks do not measure target execution deadlines,
interrupt ordering, electrical behavior, or worst-case stack use. Sanitizer
coverage is not claimed: the installed MinGW toolchain lacks the UBSan runtime.

Review/build evidence is retained locally in `build/resilience-baseline.log`,
`build/resilience-final-build.log`, `build/resilience-final-analysis.log`,
`build/resilience-clean-recorder.log`, and `build/resilience-clean-ground.log`.

## Remaining acceptance work and operating limits

1. **Power transients and brownout:** establish the fitted board's reset/BOR
   option settings, rail excursions, reset release behavior, output gate levels
   and SD behavior across power interruptions. This review does not program
   option bytes, add a calibrated voltage supervisor, or provide hold-up energy.
   Software cannot finish a write or drive recovery after its supply disappears.
2. **Reset during flight:** confirm the system-level response to restart into
   Calibration with outputs disarmed. No nonvolatile restoration of flight phase
   or armed deployment is introduced by this review.
3. **Processing stalls:** measure worst-case acquisition/replay/SD/USB timing and
   stack headroom under simultaneous load. The existing 12-second service-age
   gate plus approximately 32.8-second nominal IWDG period provides eventual
   processor recovery, not a fast actuator cutoff. LSI tolerance changes that
   interval. PWM freshness and deployment timer/DMA are separate protections.
4. **Common-cause and plausible wrong readings:** a shared supply/bus, frozen
   register stream with otherwise plausible timing, correlated sensor error,
   calibration error or physically plausible drift can defeat simple freshness
   and range checks. Replay representative vibration, aerodynamic pressure,
   dropout and fault records before treating phase thresholds as qualified.
5. **Data durability:** finite queues can overflow during long SD stalls; RAM
   backlog disappears on reset. Card controller caches, interrupted FAT-sector
   writes and damaged media require physical power-cut/readback tests. Preserve
   and examine damaged cards rather than assuming every log is recoverable.
6. **Command trust:** CRC detects ordinary corruption; it does not authenticate
   the sender or make the legacy command protocol immune to deliberate replay.
   General reply deduplication is finite (eight normal replies per port, plus a
   separate eight keepalive replies); HIL START has its own 32-entry boot-lifetime
   retention. Local expiry cannot measure time spent in opaque modem/OS buffers
   before MCU receipt. Modem pairing and the operational transport remain part
   of the trust boundary.
7. **Recovery availability:** fail-closed behavior prevents some unsafe output
   but can also prevent a needed automatic action when evidence is unavailable.
   This audit establishes the tested software behavior, not an independent
   recovery system or assurance of successful flight recovery.
8. **Interrupted packaging:** the startup ZIP is staged, CRC checked, and
   replaced atomically. The underlying three-file deployment package plus
   manifest is not a single filesystem transaction; an interrupted rebuild may
   need to be rerun. Verification refuses a mismatched or incomplete package.
