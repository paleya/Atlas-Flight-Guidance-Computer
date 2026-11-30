# Atlas flight recorder and ground station

Atlas has two build targets for the STM32H743ZIT6. The **recorder** reads the five sensor packages, GNSS, PPS, and board voltages. It writes a timestamped SD log and transmits a phase-dependent subset over the RFD900x. The **ground** image relays that stream over USB to a laptop and can mirror it to a second SD card.

The latest [resilience audit](Docs/Resilience-Audit.md) covers malformed packets, stale readings, sensor outages, processing stalls, output inhibition, restart behavior, storage failures and the remaining physical power-transient tests. It records the hardening and independent reviews performed after the earlier flight/apogee reviews. A reset still returns to Calibration with deployment disarmed; it does not restore flight state from nonvolatile memory.

The [flight software review](Docs/Flight-Software-Review.md) traces all eight states, their transitions, onboard estimation and roll feedback. It records the latest corrections, 38 passing host tests, and the limits of the hardware evidence. A [printable copy](output/pdf/Atlas-Flight-Software-Review.pdf) is available. The [earlier system audit](Docs/System-Audit.md) covers the previous firmware packages. The production configuration inhibits autonomous roll because the four servo directions are unset.

The subsequent [apogee and pressure review](Docs/Apogee-Pressure-Review.md) supersedes the earlier apogee/barometer descriptions, including those in the PDF/Word exports. It documents vertical-only confirmation at high horizontal speed, pressure quarantine across estimation and recovery, and measured confirmation delays of 1.3–3.1 seconds in the specified tests. Physical supersonic operation and acceptable recovery timing remain unverified.

On Windows, double-click `Ground Station/Start.cmd`, select **Open CSV**, and choose `Tests/synthetic-bench.csv`. The 53 synthetic bench records include all five sensor packages, GNSS and PPS, ADC counts, radio status and an SD write report. Drag the replay slider to see the readings at a particular time. Expand **GNSS receiver details** to inspect position accuracy, course over ground and the receiver clock. Live USB uses a browser with Web Serial support. The dashboard and CSV processing run locally.

## Build

Open **Atlas-Package-Manager.exe** in `output/Atlas-Package-Manager/` to review, save or upload firmware for either board. On a fresh checkout or another PC, extract the portable ZIP first. For a USB update, connect a powered Atlas with a USB-C data cable, review its package and choose **Upload over USB-C…**. Select the board and click **Upload and verify**. USB uploads use STM32CubeProgrammer and its DFU driver. [Windows app ZIP](output/Atlas-Package-Manager-Windows-x64.zip) · [Firmware update manual](Docs/Firmware-Updates.md#upload-over-usb-c) · [Printable PDF](output/pdf/Firmware-Updates.pdf)

For changes to the desktop app itself, the entry point is `Tools/package_manager.py`. Rebuild the app folder and portable ZIP on Windows x64 with Python, Tk and PyInstaller 6 using `python -m PyInstaller --workpath build/desktop --distpath output Tools/Atlas-Package-Manager.spec`. The specification bundles the PDF from `output/pdf`.

The **Hardware-in-the-loop roll test** panel runs a Calibration-only bench session through the paired ground station. Enter simulated airspeed/altitude MSL and measured PWM3–6 directions, then hold still for alignment before rolling the airframe. The real IMU feeds the existing roll controller; a separate control-state copy supplies simulated ascending-coast velocity and height. Flight and HIL share the approved mirrored CFD model: equal/opposite moment requests produce equal/opposite fin angles. HIL blocks deployment and returns neutral on Stop, a two-second keepalive timeout or sensor failure. Normal flight still requires measured servo directions and eligible state/model inputs. See the final HIL section in each startup guide.

For physical installation and operation, use the [flight startup guide](Docs/Flight-Computer-Startup.md) and [ground station startup guide](Docs/Ground-Station-Startup.md). Printable copies are in `output/pdf/`. They cover USB DFU and custom-header SWD programming, radio pairing, calibration, controls and first-boot checks.

`output/Atlas-Startup-Kit.zip` contains both checked firmware packages, the upload helper, dashboard, startup guides and the apogee/pressure and resilience reviews for a laptop without compilers. This November 22 release predates the servo mounting update. The current recorder source publishes the fin positions at boot, and the current dashboard reads them for live telemetry and CSV replay. [Fin and servo orientation](Core/BOARD.md#fin-and-servo-orientation)

The postflight exporter is available in this checkout. [Audit and verification](Docs/Resilience-Audit.md)

Extract the kit and read `START-HERE.txt`. To refresh it after a build, render the guides with `Tools/render_startup_guides.py` (ReportLab required), then run `python Tools/package_startup_kit.py`.

The checkout includes the generated STM32 support, FreeRTOS, FatFs, and SH-2 sources. The Windows build uses CMake 3.22 or newer, MinGW Makefiles, a native C compiler for tests, and Arm GNU Tools for STM32. The build script also finds ST's per-user Arm toolchain installation. Python 3 runs the dashboard launcher and reconstruction tool. Node 20 or newer runs the dashboard tests.

```powershell
.\Build.ps1
```

| Target | Output |
| --- | --- |
| Recorder | `build/windows/recorder/atlas-recorder.elf`, `.bin` and `.hex` |
| Ground bridge | `build/windows/ground/atlas-ground.elf`, `.bin` and `.hex` |
| Host verification | `ctest --preset host` |

For one target, run `.\Build.ps1 -Role recorder`, `ground`, or `host`. For another host OS, select its ordinary CMake generator. Configure embedded builds with `-DCMAKE_TOOLCHAIN_FILE=Core/arm.cmake -DATLAS_ROLE=recorder` or `ground`. Configure a native build without a toolchain file to run CTest.

`flight` is also accepted as a build-script alias for `recorder`. Each embedded build is checked and packaged under `build/deploy/flight/` or `build/deploy/ground/`, with an addressed HEX and SHA-256 manifest. `Tools/firmware.py` verifies the role, ARM executable/ABI, stack/reset vectors, flash/RAM bounds and agreement between all three formats. `Flash.ps1` requires the role and device/probe serial and verifies the package before invoking STM32CubeProgrammer. It supports `-Transport dfu` or default SWD. `-WhatIf` performs only offline verification; `-List` enumerates interfaces. Build commands do not flash. See the startup guides before connecting the custom J28 header or entering ROM DFU.

```powershell
.\Flash.ps1 -Role flight -Serial YOUR_STLINK_SERIAL -WhatIf
.\Flash.ps1 -Role ground -Transport dfu -Serial YOUR_DFU_SERIAL -WhatIf
```

No hardware was connected for programming or boot verification. Normal USB descriptors now distinguish **Atlas Flight Computer** and **Atlas Ground Station**. Fixed per-vehicle accelerometer offsets/scales, magnetic hard/soft-iron coefficients and site declination are centralized in `State Estimation/airframe_calibration.h`; defaults remain identity/zero until measured, and changes require rebuilding/reflashing.

## Where the code lives

| Directory | Start here | Responsibility |
| --- | --- | --- |
| Core | [runtime.c](Core/runtime.c) | Boot clock, timestamping, publication, task supervision, watchdog |
| Core/Board | [Atlas.ioc](Core/Board/Atlas.ioc) | CubeMX peripheral and FreeRTOS configuration, generated HAL and middleware |
| Sensors | [motion.c](Sensors/motion.c), [environment.c](Sensors/environment.c), [neo_m9n.c](Sensors/neo_m9n.c) | Per-chip drivers, shared-bus ownership, GNSS and PPS acquisition |
| Flight State Control | [phase.c](<Flight State Control/phase.c>), [pyro.c](<Flight State Control/pyro.c>) | Multisensor flight phases and continuity-gated deployment sequences |
| Control Algorithm | [roll.c](<Control Algorithm/roll.c>), [cfd.c](<Control Algorithm/cfd.c>), [servo_pwm.c](<Control Algorithm/servo_pwm.c>) | Quaternion roll control, six CFD forward-load components, roll inversion and four-fin actuation |
| Logging | [storage.c](Logging/storage.c), [journal.c](Logging/journal.c) | Exclusive file creation, batching, sync, recovery, and SDMMC disk I/O |
| LoRa | [link.c](LoRa/link.c) | RFD900x framing, traffic selection, command acknowledgements and link diagnostics |
| Ground Station | [bridge.c](<Ground Station/bridge.c>), [station.mjs](<Ground Station/station.mjs>) | Ground firmware bridge, laptop dashboard and CSV replay |
| State Estimation | [eskf.c](<State Estimation/eskf.c>), [navigation.c](<State Estimation/navigation.c>), [reconstruct.py](<State Estimation/reconstruct.py>) | Onboard 15-state ESKF, delayed GNSS replay, and offline reconstruction |
| Interface | [analog.c](Interface/analog.c), [serial.c](Interface/serial.c), [buzzer.c](Interface/buzzer.c) | Raw and scaled ADC measurements, USB/UART transport, recovery tones |
| Helpers | [boot_clock.h](Helpers/boot_clock.h), [spi_registers.c](Helpers/spi_registers.c) | Tick wrap handling and bounded register transactions |
| Tests | [test_storage.c](Tests/test_storage.c), [test_core.c](Tests/test_core.c) | Simulated removable card, protocol fixtures and sensor reference vectors |

The application and dashboard are new. The Rev. 0.1 board mapping comes from the desktop reference. The estimator integration configures the H743 for 480 MHz, with the peripheral and timestamp clocks documented in `Core/BOARD.md`. The BNO085 two-interrupt I²C adapter and its CEVA SH-2 sources were retained because the reference documents a held-low interrupt behavior on this board. Their notices are under `Sensors/BNO085/SH2`. CubeMX regenerated the board support with STM32CubeH7 1.13.0.

To follow one sensor reading, start in its driver under `Sensors`. The driver calls `publish` in `Core/runtime.c`, which applies the clocks and phase, queues the full record for the card, and exposes the latest reading to the radio task. The SD writer and the radio each consume their own copy. The ground bridge mirrors received rows and forwards frames to the laptop.

## Recording and analysis

Atlas body coordinates use **+X from the reference fin root to tip, +Y from tail to nose, and +Z normal to the fin in the direction +X × +Y**. In the ground station, expand **Body-frame sensor readings** to inspect measurements in those axes for the illustrated sensor layout. The sensor table labels native chip and SH-2 readings. The position and velocity plots use geographic directions. [Coordinate frames and sensor mounting](Core/BOARD.md#body-axes)

Each boot opens a new 8.3 filename. Recorder names start with `A` and ground mirror names start with `G`. UTC stays empty until the operator accepts the laptop clock using **Sync laptop UTC**. Every row has a recorder sequence number, uptime, phase, record type, and named measurements. The recorder card contains the acquired sensor rows and complete GNSS payloads. The ADXL375 converts at 1,600 Hz and the recorder reads the latest XYZ once per observed 960 Hz IMU cycle. Its rows report successful reads and observed overwrites. [Record and radio formats](Logging/FORMAT.md)

**SD recording** in the sensor table shows the file name, byte count, confirmed row count, and last synced sequence. Write times are measured on the card in use. If the radio goes quiet or GNSS loses its fix, the dashboard keeps the most recent valid coordinates with their timestamp and age. Fresh onboard estimates supply AGL altitude and speed; the labeled fallback uses GNSS MSL altitude and speed. **Onboard state estimate** displays Cartesian and polar vectors in SI units, with angles in radians.

To create a post-flight estimates CSV, give the analysis tool one recorder file or the ordered segments from one boot. It uses the first valid 3D fix as the East–North–Up origin. It exports position, velocity, acceleration, vector magnitudes and angles, receiver uncertainties, and a GNSS/barometer vertical estimate.

```powershell
python "State Estimation/reconstruct.py" Tests/synthetic-bench.csv -o bench-estimates.csv
```

For a recording without usable GNSS, `python "State Estimation/reconstruct.py" flight.csv --pressure-only -o pressure.csv` exports measured pressure and relative height history at the recorded sample times. [Sensor outage behavior and limits](Docs/Flight-Software-Review.md#behavior-during-sensor-outages)

Open the resulting estimates CSV in the dashboard. **Post-flight vectors** shows east, north, up, magnitude, azimuth and elevation side by side for position, velocity and acceleration. The history chart switches to filtered altitude. Missing derivatives and undefined directions appear as a dash.

For pad-relative North-East-Down position and velocity, run the optional replay with Python 3, NumPy and SciPy. The first valid 3D fix labeled `on-pad` establishes the origin. The `pad_*` columns begin at that fix. Height above the pad is the negative of `pad_position_down_m`.

```powershell
python "State Estimation/reconstruct.py" Tests/synthetic-bench.csv --pad-ned -o bench-ned.csv
```

The replay uses a six-state constant-velocity model at GNSS epochs. The CSV also records vertical uncertainty and the gate decision for each GNSS or pressure observation used or rejected. [Replay columns and assumptions](Logging/FORMAT.md#pad-relative-replay)

## Flight stages

Atlas starts in **Calibration**. Connect the laptop to the ground bridge and use **Check radio round trip** to verify both radio directions. Calibration telemetry includes fresh sensor checks, the four supply checks and the RunCam UART status. **Enter on-pad** takes effect on the recorder after its radio accepts the command. Direct USB supports the workstation controls.

| Stage | What the operator sees |
| --- | --- |
| Calibration | Recorder logging at each channel’s acquisition cadence, decimated sensor telemetry, a slow heartbeat and camera controls. A toggle-only camera needs its observed video mode entered while it is accessible. |
| On-Pad | A fast heartbeat, a camera start request, GNSS and barometric telemetry. An explicit pressure reference is retained. Otherwise Atlas takes the median of the latest three pressure readings as the pad reference. |
| Boost | Live Boost state requires qualified axial acceleration, estimated ascent, GNSS rise and barometric rise. Servos remain neutral. |
| Coast | Sustained low axial force and decreasing estimated ascent speed confirm coast. Active roll control is eligible only here, with speed ≥20 m/s and upward speed >5 m/s. |
| Apogee | A one-time event gives peak barometric height and current GNSS N/E/D velocity. Configured, armed apogee channels begin their deployment sequence; servos remain neutral. |
| Descent | Begins in the same recorder update as the apogee report. GNSS and barometric telemetry continue. |
| Landed | A slow locator heartbeat starts. The recorder writes the landing marker, drains its backlog, syncs and closes the SD file. Servo PWM is released, with bounded manual tests still available. Telemetry includes the latest valid position and its age. |
| Recovered | **Mark recovered** over the paired radio requests a camera stop and silences the heartbeat and location stream. |

The recorder combines filtered barometer, ESKF, GNSS and inertial evidence with persistence intervals. Closing the log requires 20 continuous seconds of stable barometric height, quiet acceleration/gyro and fresh, stable GNSS fixes. Missing evidence does not invent a transition. The firmware phase now controls roll eligibility. Legacy CSVs labeled Ascent retain the post-flight split estimator. Thresholds and remaining hardware checks are in the [requirements audit](Core/REQUIREMENTS.md).

In **Recovery deployment**, select each channel's population/trigger (unused, apogee, descending altitude or manual only), apply the settings while disarmed, then arm. The five output channels default to unused on every boot. Arming requires fresh closed continuity for every configured channel and a present armed feed. A trigger attempts 200 ms on, 500 ms off, 200 ms on, 1 s off, then 200 ms on. Each retry requires newly qualified continuity after turn-off; open, unknown or stale continuity stops the retries. TIM4/DMA owns both pulse edges. Hardware continuity thresholds and actual output timing still need fitted-board qualification. No outputs were energized during development.

The dashboard also provides bounded PWM3–6 bench tests, starting NED position/velocity, zeroing, camera controls and a **Questions** view for outstanding calibration inputs. Commands are phase-gated in firmware as well as in the UI. [Command and deployment details](Logging/FORMAT.md#radio-and-usb)

The onboard 15-state ESKF uses a pad-relative North–East–Down frame and the requested **X-nose** body convention. Prediction follows native 960 Hz IMU interrupts. It aligns from 2,000 stationary On-Pad samples, switches accelerometers with hysteresis, and fuses pressure, magnetic field and PPS-timed GNSS. A 64-slot history replays delayed GNSS corrections together with intervening IMU and local measurements in the lower-priority GNSS task. The SD log includes estimates and validity/timing counters at 10 Hz. Calibration defaults, frame conversions, numerical choices and hardware validation requirements are documented in [ESKF implementation](<State Estimation/IMPLEMENTATION.md>).

The [roll-control implementation](<Control Algorithm/IMPLEMENTATION.md>) adds quaternion feedback, moment inversion and four-channel TIM1 output on PCB PWM3–6. It uses the supplied single-fin `My_new` polynomial, constant 0.18 kg m² inertia, 1:1 links and ±30° fin limits. All CFD control uses the positive branch relative to neutral and mirrors it for negative demands. Autonomous control still holds **1520 µs** until the four measured servo directions are configured; explicit calibration/landed bench commands remain available. The mirrored model is an approved assumption applied to the positive-only samples. No firmware has been flashed as part of this implementation.

## Verification

```powershell
ctest --preset host
python Tests/test_replay.py
node Tests/test_dashboard.mjs
node Tests/test_usb_commands.mjs
```

The host preset runs the C tests and includes the replay and dashboard suites when Python 3 and Node are installed. Both firmware roles run their production radio loop against memory-backed serial ports. Tests cover forwarding, retries, direct and toggle-only RunCam devices, missing landing evidence, an apogee report delayed by a busy port, and location silence after recovery. Storage tests inject card and sync failures and read back closed and rolled-over files. Replay tests cover GNSS week rollover, malformed fixes, acceleration gaps, ambiguous stage labels and last-known location.

Hardware acceptance includes comparing rail readings with a meter, checking sensor calibration and mounting, verifying paired radio and USB operation, measuring SD and PPS timing, testing the heartbeat, and reading back a RunCam clip across On-Pad and Recovered. Landing confirmation also needs recorded motion and dropout data from the fitted hardware. [Board mapping and task ownership](Core/BOARD.md)
