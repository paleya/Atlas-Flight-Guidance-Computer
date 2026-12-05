# Atlas flight computer

Startup, firmware installation and calibration

MARC | STM32H743ZIT6 | Rev. 0.1 board | 22 November 2026

## 1. What this guide installs

Install the **flight** package on the Atlas carried by the rocket. Its historical build name is **recorder**; it includes the sensors, 960 Hz ESKF, flight-state logic, recovery outputs, camera control, logging and radio endpoint. The other Atlas uses the **ground** package. Label both boards before programming.

**Current release:** packages have passed software tests and offline image checks. No physical board was connected for programming or boot verification. This is a commissioning image. Flight and HIL share the approved mirrored CFD response for negative commands. Autonomous roll remains neutral until the four measured servo directions are configured. Manual servo commands and configured recovery outputs are real functions; they are not simulated.

| Item | Flight package |
| --- | --- |
| Directory | `build/deploy/flight/` |
| Preferred programming file | `atlas-recorder.hex` |
| Debug file / raw binary | `atlas-recorder.elf` / `atlas-recorder.bin` |
| Flash base | `0x08000000`; current image fits bank 1 |
| Required MCU / clocks | STM32H743ZIT6 revision V; 8 MHz HSE, 32.768 kHz LSE; 480 MHz application |
| Normal USB identity | Atlas Flight Computer; CDC COM port |

The HEX includes the application, FreeRTOS and linked drivers. Do not upload the `.ioc`, source code, dashboard or PDF. No additional application bootloader is required. The dashboard cannot upload this firmware over radio or CDC; use factory USB DFU or SWD.

## Prepare the laptop and bench

Install STM32CubeProgrammer with its ST-LINK and USB DFU drivers. For rebuilding, install CMake 3.22+, MinGW GCC/Make, Arm GNU Tools for STM32, Python 3.10+ and Node.js 20+. Put the tools on PATH; `Build.ps1` also discovers ST's per-user Arm toolchain. A prebuilt HEX can be installed with CubeProgrammer alone. The dashboard needs Python 3 and desktop Chrome or Edge.

Run PowerShell in the repository root. This builds both roles, runs all host suites and creates checked packages; it does not contact hardware:

```powershell
.\Build.ps1
python Tools/firmware.py verify build/deploy/flight/manifest.json --role flight
```

To rebuild only this board, use `./Build.ps1 -Role flight`. Keep the three image files and `manifest.json` together. The manifest records SHA-256 hashes, role, flash layout and stack address. It is an integrity check, not a signature or hardware qualification. Save a copy with the board's calibration record.

Prepare a meter, current-limited bench supply appropriate to the documented 4S LiPo input (14.8 V nominal, 16.8 V fully charged), USB data cable, FAT32 microSD and an ST-LINK if available. During firmware work keep **J5 open, J10-J14 energetic loads disconnected and servo loads disconnected**. Confirm polarity and rails before attaching loads. USB and ST-LINK target-reference connections do not power Atlas.

<!-- pagebreak -->

## 2. Install using factory USB DFU

On a flight computer running this firmware, leave BOOT0 low and send `@U1,DFU,FLIGHT*A4D9` followed by LF on its own COM port. After the verified DFU write, cycle main power once with USB connected. [USB request and transfer procedure](../Logging/FORMAT.md#local-usb-firmware-update)

For initial installation or recovery using BOOT0, follow these steps.

The following applies to the documented Rev. 0.1 board. Confirm the physical revision first. J1 pin 2 is VIN_RAW and pin 1 is ground; TP2 is ground. TP4 is the PWM supply, TP5 is 3V3_SYS, TP6 is 3V3_AUX and TP7 is 5V_SYS. Verify the main supply and regulated rails before attaching external loads. Nominal servo power is 8.4 V; assess tolerance and overshoot before connecting KST servos.

**Resolve the USB drawing discrepancy:** the reference schematic and manufacturing attributes disagree about D+/D-. With all power removed, verify J2 A6/B6 reaches MCU PA12 (D+) and A7/B7 reaches PA11 (D-), through the protection device. Firmware cannot swap these PHY pins. If the actual wiring differs, use SWD and resolve the board issue before USB commissioning.

1. Close serial tools. Back up any firmware or data that must be retained. Disconnect power and USB; leave J5 open and actuator loads disconnected.
2. STM32 **BOOT0 is TP8** (U6 pin 138), normally pulled low. **NRST is TP13** (U6 pin 25). TP12 is GNSS SAFEBOOT and is unrelated. With power off, connect TP8 to the board's 3.3 V through approximately 1 kohm. Never use USB 5 V on these pins.
3. Hold NRST low to ground, apply the checked main power supply, connect the USB data cable, then release reset with BOOT0 high. In the usual boot-option configuration, the laptop sees STM32 USB DFU, commonly `0483:DF11`, not a COM port. Normal boot options select system memory for BOOT0 high; altered option bytes require investigation, not blind rewriting.
4. In CubeProgrammer select **USB**, refresh and connect to the intended serial number. Confirm STM32H743, 2 MiB flash and revision V before using this 480 MHz image. Record the serial and revision. Keep only the intended DFU board connected if identification is uncertain.
5. Open `build/deploy/flight/atlas-recorder.hex`. Enable verification and leave automatic run disabled. Program the file and require successful download **and verification**. Necessary sector erasure replaces the existing application; do not request mass erase or option-byte/protection changes.
6. Disconnect the programmer and USB, turn main power off, remove the BOOT0-high jumper and let BOOT0 return low. Restore power, then connect USB. Use a full power cycle after DFU; do not depend on the ROM Go command. Different H743 ROM revisions have startup limitations.

The same write can be performed by the repository helper after the connection checks. Replace `YOUR_DFU_SERIAL` and, if necessary, `USB1` with the enumerated values:

```powershell
.\Flash.ps1 -List -Transport dfu
.\Flash.ps1 -Role flight -Transport dfu -DfuPort USB1 -Serial YOUR_DFU_SERIAL -WhatIf
.\Flash.ps1 -Role flight -Transport dfu -DfuPort USB1 -Serial YOUR_DFU_SERIAL
```

`-WhatIf` checks package contents and prints the command without contacting a device. The actual command writes and verifies; it does not start the application automatically. The serial selects a device, not a flight/ground role: match it to the label on your board. The helper does not certify the attached silicon revision. Reference: [ST bootloader application note AN2606](https://www.st.com/resource/en/application_note/an2606-introduction-to-system-memory-boot-mode-on-stm32-mcus-stmicroelectronics.pdf).

If Windows blocks `.ps1` scripts, use the CubeProgrammer GUI procedure above with the prebuilt HEX. No PowerShell execution-policy change is needed for that installation route.

<!-- pagebreak -->

## 3. SWD alternative and first boot

J28 is a **custom connector**, not a standard Cortex-debug cable pinout. Verify pin orientation and continuity with power off. Connect the probe's signal ground and target voltage reference; power Atlas through its main supply.

| J28 pin | Atlas net | ST-LINK connection |
| --- | --- | --- |
| A1 | 3V3_SYS | VTref / target voltage sense |
| A2 | SWDIO | SWDIO |
| A3 or A5 | Ground | GND |
| A4 | SWCLK | SWCLK |
| B5 | NRST | NRST, needed for connect-under-reset |

Leave BOOT0 low. In CubeProgrammer, select the intended ST-LINK serial, SWD, connect-under-reset and hardware reset at 1 MHz. Confirm the target and revision as in section 2. Then use the matching ELF or HEX with verification enabled, or use:

```powershell
.\Flash.ps1 -List
.\Flash.ps1 -Role flight -Serial YOUR_STLINK_SERIAL -WhatIf
.\Flash.ps1 -Role flight -Serial YOUR_STLINK_SERIAL
```

If CubeProgrammer is installed elsewhere, pass `-Programmer 'C:\path\STM32_Programmer_CLI.exe'`. If Python is not on PATH, pass `-Python 'C:\path\python.exe'`. After a successful write, disconnect, power-cycle with BOOT0 low and preserve the programming log. The script always verifies package hashes before opening the programmer. It never changes readout protection or boot option bytes. The installed CubeProgrammer 2.23.0 CLI was used to check these arguments.

## First-boot observations

1. With power off, insert a backed-up FAT32 card. Retain the disconnected actuator loads for these checks. Power the flight board and connect USB after the rails settle.
2. Launch `Ground Station/Start.cmd`; it serves the dashboard at `http://127.0.0.1:8765/`. Use Chrome or Edge. Select **Connect USB**, then **Atlas Flight Computer**. A previously cached Windows device name may still say STM32 Virtual ComPort; check the COM port/serial by disconnecting the intended device.
3. Expect **Calibration**, a slow heartbeat and changing sensor records. **SD recording** must show an `A` file with increasing confirmed rows/bytes. Logging starts automatically. An SD failure must remain visible; a moving dashboard alone does not prove storage.
4. Choose **Sync laptop UTC** after checking the laptop clock. Before that, objective UTC is unset. Require GNSS setup **ready**, then a fresh 3D fix. Check raw sensor freshness, pressure plausibility and all four measured power rails against a meter.
5. Estimator `aligned`/`valid` can remain false in Calibration. This is expected: alignment begins only in On-Pad. Do not declare a sensor fault from that indicator alone.

Direct flight USB supports bench controls, but **Check radio round trip**, **Enter on-pad** and **Mark recovered** require the paired ground radio path. Use the ground guide to connect the two radios before the On-Pad test.

**No COM port:** distinguish DFU from CDC, check main power, data cable and driver, return BOOT0 low and power-cycle. A clock fault can stop startup before USB exists; both fitted crystals and revision V matter. If USB polarity is wrong or the application repeatedly resets, use SWD diagnostics rather than changing random clock or option-byte settings.

<!-- pagebreak -->

## 4. Sensor calibration

**Calibrate sensors** restarts drivers and diagnostics; it does not fit or save accelerometer/magnetometer coefficients. Edit measured values in `State Estimation/airframe_calibration.h`, rebuild and reflash. Identity defaults are not measured calibration.

| Sensor / quantity | Automatic behavior | Operator work |
| --- | --- | --- |
| LSM6 gyro | 96-sample quiet diagnostic; separate 2,000-sample ESKF gyro-bias/tilt alignment in On-Pad | Keep stationary; verify mounting, sign, rate and repeatability after warm-up |
| LSM6 / ADXL375 accel | Register setup and nominal sensitivities; ESKF bias estimation | Six-position offset/scale checks; high-g range needs a suitable calibrated reference |
| MMC5983MA | Device setup; baseline field and heading at pad alignment | Hard/soft-iron calibration in assembled vehicle; local declination |
| MS5611 | PROM coefficients, CRC and temperature compensation | Verify pressure/venting; capture pad reference, not sea-level pressure |
| ADC | ADC offset calibration and internal-reference conversion | Compare actual rails/feed/drains with a meter; qualify continuity thresholds |
| GNSS | RAM AIR4, 10 Hz NAV-PVT/PPS; checks ACK | Require setup ready, fresh 3D fix/PPS and clear sky; validate high-g tracking |
| BNO085 | Hub setup and reports; secondary reference only | Inspect report accuracy and mounting; no operator-facing DCD save/calibration control is implemented |

## Accelerometer bench procedure

1. Warm the assembled electronics under the same power arrangement used for operation. Keep motors and energetic loads disconnected. In Calibration, log at least several seconds in each of six stable orientations, with each estimator body axis pointing vertically up and down. Avoid moving during each capture.
2. Use the flight SD raw records, not only decimated radio samples. Convert native counts to the **ESKF body frame** before fitting. Here +X is toward the nose; +Y is the reference fin; +Z completes the right-handed frame. This differs from the MARC drawing's +Y-longitudinal frame.

| Sensor | Uncalibrated estimator-body specific force, m/s2 |
| --- | --- |
| LSM6 | `[raw_x, -raw_y, -raw_z] * 0.000488 * 9.80665` |
| ADXL375 | `[-raw_x, raw_y, -raw_z] * 0.049 * 9.80665` |

3. For each axis, let `a_plus` be its mean reading when that axis points up (+g specific force), and `a_minus` when it points down. Compute `offset=(a_plus+a_minus)/2` and `scale=2*9.80665/(a_plus-a_minus)`. Apply `corrected=(uncalibrated-offset)*scale`.
4. Put the three offsets and scales into `atlas_lsm_accel_offset/scale` and `atlas_adxl_accel_offset/scale` in the calibration header. Use finite `float` literals with `f` suffixes. Rebuild/reflash and repeat independent orientations; verify approximately 9.80665 m/s2 magnitude and correct signs. Raw logs remain uncorrected counts for auditing.

Diagonal corrections do not estimate cross-axis misalignment, and static gravity cannot qualify the ADXL's +/-200 g response. Compare both accelerometers over their shared measured range before accepting the 14.5 g handoff and 13.5 g return; a one-g test cannot establish high-g calibration.

<!-- pagebreak -->

## 5. Magnetic, mechanical and electrical setup

### Magnetometer and North reference

With the vehicle assembled, record slow rotations covering all orientations away from steel benches, magnets and strong current sources. Collect a separate validation run and test representative servo activity afterward. Convert MMC raw 18-bit counts to estimator-body microteslas:

```text
mx = -(raw_y - 131072) * 100 / 16384
my = -(raw_x - 131072) * 100 / 16384
mz = -(raw_z - 131072) * 100 / 16384
calibrated_m = A * (m - b)
```

Fit a hard-iron center `b` and a 3x3 soft-iron matrix `A` from the rotation data, preserving microtesla units. Store them as `atlas_mag_offset` and `atlas_mag_softiron`. An axis-aligned initial estimate uses `b_i=(max_i+min_i)/2`, `r_i=(max_i-min_i)/2` and diagonal `A_ii=mean(r)/r_i`; this cannot correct cross-axis soft iron. If residual norm/heading changes with orientation, use a full ellipsoid calibration instead of accepting that approximation.

Enter the site's measured/model-derived east-positive declination in **radians** as `atlas_declination_rad`. Zero intentionally uses magnetic North. Rebuild/reflash; verify an independent rotation sweep has a stable corrected norm and check heading against a known direction. The default field-norm rejection tolerance is 10 microteslas; passing it alone does not establish heading accuracy. A stationary pad sample cannot remove hard/soft-iron errors.

### Four servos

| PCB label | Connector / MCU | Controller index |
| --- | --- | --- |
| PWM3 | J21 / PE9 / TIM1 CH1 | 0 |
| PWM4 | J6 / PE11 / TIM1 CH2 | 1 |
| PWM5 | J15 / PE13 / TIM1 CH3 | 2 |
| PWM6 | J16 / PE14 / TIM1 CH4 | 3 |

Verify each cable and supply polarity before connection; older Cube signal names do not match PCB numbering. Configure KST servo firmware for the intended 1520 us center / 333 Hz input with Soft Start disabled using the servo manufacturer's equipment. Atlas does not configure servo firmware.

In Calibration, use **Move selected servo** for a small command such as +2 degrees for 500 ms, one channel at a time. Check the matching fin, center and clearance; then test the negative direction. This command is a **servo-horn angle**, before any unknown aerodynamic sign calibration. It expires after at most 2 seconds and returns neutral. There is no position feedback, so an acknowledgement is not proof of movement.

Record which positive pulse movement produces positive roll for each fin. Put verified +1/-1 values into `direction[4]` in `Control Algorithm/roll_flight.c`, in PWM3-6 order. Record trims and linkage ratios there; the confirmed defaults are 1:1 and +/-30 degrees. Mechanically align zero at 1520 us, since disarmed neutral ignores trims. Loaded slew defaults to 6.98 rad/s. Test actual PWM and mechanical travel with instruments before full movement.

**Flight and HIL use the same mirrored CFD model.** The supplied single-fin CAD `My_new` positive branch is measured relative to its fitted neutral moment, then mirrored for negative commands: equal/opposite moments give equal/opposite fin angles. No separate signed-fit enable flag is required. Control still requires a monotonic branch, 50-320 m/s, 100-1400 m MSL and the real pad MSL origin. The mirror is an approved assumption, not additional CFD data. Inertia remains an estimated constant 0.18 kg m2.

<!-- pagebreak -->

## 6. Configure functions before On-Pad

Use the paired ground station for the operational sequence. Radio pairing is external to Atlas: both RFD900x modems must have compatible peer-to-peer firmware/settings and a 57600 8N1 host UART without hardware flow control. Atlas J9 connects MCU PD8 TX to modem RX and modem TX to PB11 RX, with common ground and the specified 5 V supply. Confirm connector orientation from the harness, not wire color. Follow the ground guide for modem setup.

| Dashboard control | Use / persistence |
| --- | --- |
| Sync laptop UTC | Accept laptop time in Calibration or On-Pad; lost at reset |
| Calibrate sensors | Restart setup and diagnostics in Calibration; not a permanent coefficient fit |
| Zero state / height | Calibration only: capture current pressure, clear starting offsets and restart estimator setup |
| Set reference | Calibration: explicit local pressure in Pa for barometric phase height; ESKF separately captures pad pressure |
| Set starting values | Calibration: seed N/E/D position (m) and velocity (m/s) for next pad alignment; normally zero; no GNSS-datum change |
| Camera Apply | Calibration start/stop or confirm observed video state; check a real saved clip |
| Buzzer Play | Calibration: 300-10,000 Hz, 1-2,000 ms |
| Move selected servo | Calibration or Landed; PWM3-6, +/-30 degrees, lease up to 2,000 ms |

There is no general power-rail toggle, arbitrary GPIO command, in-flight servo override or RGB control. Camera recording is requested on On-Pad and stopped on Recovered. Toggle-only cameras need observed state confirmation. **NOT_READY** on an On-Pad request means pressure/setup is not ready; wait for fresh pressure and completed calibration, then send a new request. BNO restarts are Calibration-only.

## Recovery deployment configuration

Every reset starts with five **Unused**, disarmed channels. In **Recovery deployment**, choose each populated channel as **Apogee**, **Descending altitude** (0-2200 m AGL), or **Manual only**. Select **Apply channel N** and require both acknowledgement and matching channel readback. Local form selections are not onboard configuration. Configure while in Calibration and disarmed; settings are RAM-only and must be reapplied after every reset.

For electrical commissioning, use a suitable non-energetic test load and instruments. Qualify feed and drain voltages before relying on **Closed** continuity. J5 is the physical armed-feed link; it has no independent digital switch sensor and its feed bypasses the main input eFuse. Software reports feed voltage as a proxy, not physical-switch position. With J5 open, continuity can correctly be **Unknown**.

**Arm configured channels** requires fresh closed continuity on every configured channel, a qualified 10-18 V armed feed and healthy idle hardware. Three consecutive ADC scans qualify a state; readings older than 150 ms are invalid. **Fire channel N** is a real, Calibration-only manual trigger. **Disarm all channels** works in every phase. Do not use a live charge to discover polarity, thresholds or timing.

At a trigger, the sequence is 200 ms ON, 500 ms OFF, 200 ms ON, 1,000 ms OFF, 200 ms ON. Retries need freshly qualified closed continuity after turn-off. Open, unknown/stale continuity, power loss, a hardware fault or disarming stops further pulses. Continuity is blanked during a pulse because the low-side drain is then unobservable. A descending-altitude channel must first have been observed above its threshold; it does not fire merely because the rocket never reached that altitude.

<!-- pagebreak -->

## 7. Operational startup, recovery and acceptance

1. Complete sensor, power, radio, storage, camera and actuator commissioning with the vehicle accessible. Save the flashed manifest and coefficients. On every reset recheck the role, Calibration state, sensor freshness, SD file, clock and any recovery configuration/readback.
2. Connect the laptop to **Atlas Ground Station**, not flight USB. Power the paired radio endpoints and verify fresh vehicle data. **Check radio round trip** must receive a vehicle acknowledgement. This proves both directions; received telemetry alone proves only one.
3. Place the assembled vehicle stationary on the rail with clear GNSS reception. Confirm pressure is fresh, a 3D fix is available, cameras are ready and all intended settings are applied. **Enter on-pad** is the operational transition; bench controls then lock out.
4. Expect fast heartbeat, neutral servos and a camera-start request. Allow at least 2.083 seconds of uninterrupted quiet IMU data; movement or missing magnetic/pressure references restarts alignment. Require estimator **aligned**, **valid** and **origin_set**, fresh position and rising accepted sensor counts. Check that missed-sample counters do not grow and measured worst-step time stays below the approximately 1.042 ms sampling interval. Validate timing margin on the actual hardware under full logging/radio load.
5. Boost keeps neutral servos. Coast alone permits eligible roll control; this package still has the calibration/model inhibits described in section 5. Apogee is a one-time event followed immediately by Descent. Recovery firing depends on the applied configuration and arming. Missing sensor evidence can prevent phase transitions, including apogee and landing; do not treat simulation tests as proof of deployment timing.
6. Landed needs 20 seconds of stable multisensor evidence. Expect a slow locating heartbeat and newest valid GNSS position with its age. Wait for SD **finalized=1**: the landing marker and backlog are synced and the flight file closes. PWM is released in Landed; that does not guarantee a servo removes holding torque or loses supply power.
7. Once recovered, use **Mark recovered** through the paired ground station. Expect acknowledgement, camera-stop request, silent heartbeat and stopped location transmission. Disconnect power before card removal and wiring changes. Copy flight `A*.CSV` files, ground `G*.CSV` files and the camera clip. Verify the files open and retain the original logs.

There is no command to return from On-Pad to Calibration. During a bench rehearsal, disarm, make the hardware safe and power-cycle to restart; doing so loses the RAM settings and time anchor. There is no calibration-state manual log-stop command. A bench power-off can lose the unsynced tail; preserve the file and check it afterward.

<!-- pagebreak -->

## 8. Troubleshooting and commissioning record

| Symptom | Check next |
| --- | --- |
| On-Pad rejected | Paired radio path, Calibration state, three valid recent pressure samples |
| Alignment never completes | Stationarity, 960 Hz IMU, fresh pressure/magnetic data, mounting/calibration |
| Origin unset / GNSS updates absent | Fresh 3D fix in On-Pad, PPS timing and packet latency; no origin is created after launch |
| Estimate becomes invalid | Missed IMU samples/timing faults; inspect logs rather than clearing a live-flight fault |
| Servo stays neutral | Phase, speed/ascent eligibility, direction and CFD inhibits; bench lease expiry |
| Pyro arm rejected | Applied population, feed voltage, all configured continuity states, freshness and phase |
| SD has no file / drops rise | FAT32 card, detect contact, confirmed writes, task timing and power integrity |

| Commissioning item | Measured result / evidence file |
| --- | --- |
| MCU serial / revision / image SHA-256 | ________________________________________ |
| Main input / 8.4 V / 5 V / 3.3 V rails | ________________________________________ |
| Sensor coefficients / independent validation | ________________________________________ |
| PWM3 / PWM4 / PWM5 / PWM6 directions | ________________________________________ |
| Servo center, travel and pulse timing | ________________________________________ |
| Radio settings / round-trip result | ________________________________________ |
| SD soak, drops and finalization | ________________________________________ |
| PPS latency / IMU worst-step timing | ________________________________________ |
| Camera clip / continuity / pulse scope traces | ________________________________________ |
| Operator / date / unresolved issues | ________________________________________ |

These physical results remain to be completed. The current software verification passed **24 host suites** and checked both images' roles, ARM ABI, vectors, flash bounds and HEX/BIN/ELF agreement. Keep this record with the original raw logs and manifest; a successful upload alone does not qualify flight operation.

Sources and maintenance: `Core/BOARD.md`, `Core/REQUIREMENTS.md`, `Logging/FORMAT.md`, `State Estimation/IMPLEMENTATION.md` and `Control Algorithm/IMPLEMENTATION.md` describe this checkout. Rev. 0.1 pin details were checked against the local reference repository's `docs/startup.md` and `docs/reference/HARDWARE.md`; confirm against the actual assembly. Manufacturer references: [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html), [LSM6DSV16B](https://www.st.com/resource/en/datasheet/lsm6dsv16b.pdf), [ADXL375](https://www.analog.com/media/en/technical-documentation/data-sheets/ADXL375.PDF).

<!-- pagebreak -->

## 9. Hardware-in-the-loop roll test

This mode moves the real PWM3–6 servos using real IMU attitude and angular rate, with a virtual airspeed and altitude. It runs the same roll gains, 0.18 kg m² inertia, four-fin allocation, travel/slew limits and synchronized PWM as the flight controller. It remains in **Calibration**; the main navigation displays and recorded sensor values remain real.

1. Upload the current flight and ground packages, then connect through the paired ground station as in the companion guide. Leave the physical pyro arm link open and disconnect deployment loads. Secure the airframe with clearance for fin motion. Apply regulated servo power and confirm real sensor readings and logging.
2. Verify each servo's positive-roll direction using small bounded **Move selected servo** commands. Choose +1 if increasing PWM makes that fin generate positive roll, or -1 for decreasing PWM. Positive roll follows the right-hand rule about the nose-pointing longitudinal axis. The four signs must be measured; mirrored installations need not share a sign.
3. In **Hardware-in-the-loop roll test**, enter **200 m/s**, **700 m MSL**, **10° travel cap**, and the measured directions for PWM3–6. These are scenario inputs, not the actual room altitude. Press **Disarm all channels** if armed, then **Start HIL**. Do not enter On-Pad.
4. Hold still until the panel says **Ready**. Start resets the estimator and collects 2000 stationary real IMU samples (about 2.1 s minimum at 960 Hz), with fresh magnetic and pressure data. Its first valid attitude becomes the target. GNSS is unnecessary for this test. Gyro bias is measured; existing accelerometer/magnetic calibration still applies.
5. Rotate the airframe gently about its length. Fins should oppose the roll error and roll rate. Hold at an offset and compare fin demand at different airspeeds using **Apply airspeed / altitude**. At a fixed small error, higher speed generally requires less deflection. **Capture current orientation** sets a new target. Travel/sign changes require Stop and a new session.
6. Press **Stop HIL / neutral**. Require Inactive status and all four outputs at **1520 µs**. Repeat a controlled link-loss check: after movement, disconnect USB and verify neutral within two seconds plus PWM update latency. Reconnect and explicitly start a new session; a reconnect never resumes one automatically.

### Model and exit behavior

Flight and HIL share the supplied positive single-fin CAD My fit, subtract its fitted neutral moment, and mirror the resulting magnitude for negative commands. Neutral and negative deflections are approved approximations, not additional CFD samples. Coverage is **50–320 m/s, 100–1400 m MSL**; a non-monotonic branch or unsupported point forces neutral. Requested values outside coverage can test those gates. The panel distinguishes Ready from active control and reports model inhibition. Raw fin demand may exceed the travel cap; conditioned servo/PWM fields show actual requests.

Keep the dashboard in the foreground: 500 ms keepalives renew a two-second lease. Stop, timeout, motion fault, phase exit or restart neutralizes HIL. Deployment and conflicting calibration/On-Pad commands are inhibited throughout; exiting never rearms deployment. Estimator alignment resets on exit, so normal On-Pad alignment is still required. Session directions do not configure flight directions.

This is a roll-feedback/actuator test. Hand motion supplies the angular dynamics; there is no aerodynamic restoring torque in still air, independent pitch/yaw control or simulated flight/deployment sequence. Normal flight control still requires measured flight servo directions and eligible flight/model inputs.
