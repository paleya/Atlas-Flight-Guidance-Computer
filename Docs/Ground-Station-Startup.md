# Atlas ground station

Firmware installation, radio pairing and operator controls

MARC | STM32H743ZIT6 | Rev. 0.1 board | 22 November 2026

## 1. System layout and preparation

```text
Laptop browser -- USB data -- GROUND Atlas -- UART -- RFD900x
                                                       )) radio ((
                            FLIGHT Atlas -- UART -- RFD900x
```

Both Atlas boards need main power from their documented 4S LiPo input (14.8 V nominal, 16.8 V full) or a suitable checked bench supply. USB does not power the rails. The laptop runs a local browser dashboard. The ground board bridges commands/telemetry, reports link/storage counters and optionally mirrors received vehicle rows to a FAT card. It does not run vehicle sensor acquisition, servo actuation or deployment.

**Current release:** both firmware images passed software tests and package checks. No physical board was connected for uploading or boot verification. Flight and HIL share the approved mirrored CFD response for negative commands. Autonomous roll remains inhibited pending measured flight servo directions; the dashboard does not configure them. Manual servo and recovery commands affect real hardware when their firmware conditions are met.

| Component | What to install / connect |
| --- | --- |
| Ground Atlas MCU | `build/deploy/ground/atlas-ground.hex` |
| Flight Atlas MCU | `build/deploy/flight/atlas-recorder.hex`; use the companion flight guide |
| Both radios | Compatible RFD900x peer-to-peer modem firmware and matching link settings; configured separately |
| Laptop | Python 3; current desktop Chrome or Edge with Web Serial; repository dashboard files |
| USB programmer | STM32CubeProgrammer and its DFU/ST-LINK drivers |

Label each board **GROUND** or **FLIGHT**. The ground normal-boot USB product is **Atlas Ground Station** and the flight product is **Atlas Flight Computer**. Windows may retain an older generic STM32 Virtual ComPort label. Use device serial/COM identity and a deliberate disconnect to distinguish them.

## Build and verify

From the repository root in PowerShell:

```powershell
.\Build.ps1
python Tools/firmware.py verify build/deploy/ground/manifest.json --role ground
```

Building requires CMake 3.22+, MinGW GCC/Make, Arm GNU Tools for STM32, Python 3.10+ and Node.js 20+. `Build.ps1` discovers ST's per-user Arm toolchain. It runs the host suites and builds both images without contacting hardware. `./Build.ps1 -Role ground` rebuilds only this role. Python's executable path can be supplied with `-Python`.

The package contains ELF, BIN, HEX and a SHA-256 manifest. Keep these together; use HEX for addressed programming and ELF for debugging. Raw BIN needs base address `0x08000000`. The application includes FreeRTOS and drivers; no separate RTOS image is needed. A prebuilt HEX can be uploaded directly in CubeProgrammer without installing compilers.

**Ground-board calibration:** no inertial or magnetic calibration is needed for the bridge role. Its display shows vehicle measurements. Clicking **Calibrate sensors** sends a command to the flight board; it does not calibrate the ground board. Still verify the ground power rails, USB path, radio connection and SD operation.

<!-- pagebreak -->

## 2. Upload the ground firmware

Target: **STM32H743ZIT6 revision V**, with 8 MHz HSE and 32.768 kHz LSE. The application runs at 480 MHz. Confirm the part and revision in CubeProgrammer before programming; offline package validation does not inspect the attached MCU. Keep J5 open and actuator/energetic loads disconnected during firmware work on either board.

### USB DFU route

On a ground board running this firmware, leave BOOT0 low and send `@U1,DFU,GROUND*9886` followed by LF on its own COM port. After the verified DFU write, cycle main power once with USB connected. [USB request and transfer procedure](../Logging/FORMAT.md#local-usb-firmware-update)

For initial installation or recovery using BOOT0, follow these steps.

1. With all power off, check the Rev. 0.1 USB wiring. The reference schematic and manufacturing attributes disagree: expected J2 A6/B6 (D+) reaches PA12 and A7/B7 (D-) reaches PA11 through protection. Resolve any actual reversal before USB use. Verify J1 pin 2 positive VIN_RAW, pin 1 ground and the regulated rails using the reviewed main supply.
2. STM32 BOOT0 is **TP8**, normally low; reset is **TP13 / NRST**. TP12 is GNSS SAFEBOOT, not the MCU boot pin. With power off, connect TP8 to board 3.3 V through approximately 1 kohm. Hold NRST low, apply main power, connect USB data and release reset. Never apply 5 V to a 3.3 V logic pin.
3. Refresh CubeProgrammer's **USB** device list. Select the intended DFU serial, connect and confirm STM32H743, 2 MiB flash and revision V. DFU commonly appears as `0483:DF11`, not a COM port. Under ordinary boot options BOOT0 high selects the ROM loader; changed option bytes need investigation.
4. Select `build/deploy/ground/atlas-ground.hex`, enable verification and disable automatic run. Program and require successful write and verification. Do not request mass erase, protection changes or option-byte edits.
5. Disconnect USB and main power, remove the BOOT0-high jumper, then power on with BOOT0 low. Use a full power cycle rather than ROM Go. Connect USB; expect the ground CDC COM device. The dashboard cannot perform firmware updates over CDC or radio.

Equivalent scripted write after those connection checks:

```powershell
.\Flash.ps1 -List -Transport dfu
.\Flash.ps1 -Role ground -Transport dfu -Serial YOUR_DFU_SERIAL -WhatIf
.\Flash.ps1 -Role ground -Transport dfu -Serial YOUR_DFU_SERIAL
```

Replace the serial from enumeration; use `-DfuPort USB2` if needed. The dry run validates the package without device access. The actual command writes and verifies but does not auto-start the application.

### SWD route

J28 is custom: **A1 = 3V3_SYS / VTref**, **A2 = SWDIO**, **A3 or A5 = GND**, **A4 = SWCLK**, **B5 = NRST**. Confirm orientation and continuity before attaching the probe. Atlas uses main power; VTref is a sense connection. Leave BOOT0 low.

```powershell
.\Flash.ps1 -List
.\Flash.ps1 -Role ground -Serial YOUR_STLINK_SERIAL -WhatIf
.\Flash.ps1 -Role ground -Serial YOUR_STLINK_SERIAL
```

The helper uses SWD at 1 MHz, hardware connect-under-reset and verification. First confirm the physical target/revision in CubeProgrammer. After programming, disconnect and power-cycle. Use `-Programmer 'C:\path\STM32_Programmer_CLI.exe'` for a nonstandard installation. Keep the manifest and programmer log with the board record. Reference: [ST AN2606 bootloader behavior](https://www.st.com/resource/en/application_note/an2606-introduction-to-system-memory-boot-mode-on-stm32-mcus-stmicroelectronics.pdf).

If Windows blocks `.ps1` scripts, use CubeProgrammer's GUI with the prebuilt HEX. This route needs no compiler or execution-policy change.

<!-- pagebreak -->

## 3. Pair the radios and open the dashboard

RFD900x is a transparent serial FHSS modem. The repository's **LoRa** name is historical; Atlas does not send Semtech LoRa register commands or automatically configure the modem. The two modems need compatible peer-to-peer firmware and matching air-link settings.

Use RFDesign's configuration tools with a suitable modem USB/UART adapter, one modem at a time. The Atlas dashboard connection is a framed application bridge, not an AT-command terminal. Save each modem's configuration and firmware version before changing it. Set both host serial ports to **57600 baud, 8 data bits, no parity, 1 stop bit**, with **RTS/CTS off** because Atlas does not route those lines. Match NETID, air rate, permitted frequency/hopping settings and encryption settings/key if used. Use transparent serial framing (MAVLink framing off for initial Atlas operation). Write/save settings, reconnect and read them back. Attach the specified antenna before powering a radio.

Use the same compatible peer-to-peer firmware family on both radios; do not mix mesh/multipoint settings into this two-board setup. A matched NETID is pairing, not application authentication. Atlas commands use CRC and request IDs, not cryptographic authorization. Reference: [RFDesign peer-to-peer manual](https://files.rfdesign.com.au/Files/documents/RFD900x%20Peer-to-peer%20V3.X%20User%20Manual%20V1.3.pdf).

| Atlas connection, on each board | Radio connection |
| --- | --- |
| J9, MCU PD8 / USART3 TX | Modem UART RX |
| J9, MCU PB11 / USART3 RX | Modem UART TX |
| J9 ground | Modem ground |
| J9 specified 5 V supply | Modem power input; verify actual harness pinout |

Use logic-level UART, not an RS-232 voltage interface. J9 draws from 5V_SYS; evaluate radio current demand and rail stability. The pin table identifies nets, not an assumed connector orientation. Do not connect an adapter's driven TX at the same time as the Atlas TX during standalone radio configuration.

### Connect the application

1. Insert optional FAT32 ground storage with power off. Power the ground board and its modem, then the flight board and its modem. Both should run their correctly labeled images.
2. Run `Ground Station/Start.cmd`. It starts a localhost-only server and opens `http://127.0.0.1:8765/`. Leave its terminal running. If the default browser lacks Web Serial, paste the URL into desktop Chrome or Edge. No internet connection or cloud service is required for the dashboard.
3. Click **Connect USB**, grant serial access and select **Atlas Ground Station**. Only one dashboard/terminal can own the port. The ground bridge should publish its local bridge status even before valid vehicle packets arrive.
4. Confirm fresh vehicle rows and flight state **Calibration**. Ground counters report received frames, framing/CRC errors, USB drops, mirror drops and SD status. `G` files mirror received vehicle rows. The recorder’s `A` files contain raw acquisitions at each channel’s recording cadence.
5. Choose **Check radio round trip** and require the vehicle acknowledgement. Receive-only telemetry is insufficient. Choose **Sync laptop UTC** after checking the laptop clock; accepted objective time is volatile and must be set after a flight-board reset.

RSSI/noise can remain unavailable in transparent mode. The firmware accepts injected MAVLink RADIO_STATUS if present, but the basic Atlas protocol does not produce the heartbeat some modem modes require for injection. Do not interpret an unknown RSSI as zero signal or as a failed pair; use fresh data and the round-trip test.

<!-- pagebreak -->

## 4. Operator controls

Commands need live data. UI and firmware enforce allowed states. An acknowledgement means accepted/queued, not proven movement or saved footage. PAD and RECOVER retry once with the same request ID; firing commands do not. Do not repeat a timed-out firing request blindly.

| Control | Allowed state / effect |
| --- | --- |
| Check radio round trip | Calibration; paired ground radio path only |
| Sync laptop UTC | Calibration or On-Pad; accept the laptop clock |
| Calibrate sensors | Calibration; restart flight sensor setup/diagnostics |
| Zero state / height | Calibration; reset starting offsets and current pressure reference |
| Set reference | Calibration; local pressure in Pa, not sea-level weather pressure |
| Set starting values | Calibration; next-alignment N/E/D position in m and velocity in m/s |
| Move selected servo | Calibration or Landed; PCB PWM3-6, +/-30 degrees, duration 1-2,000 ms |
| Buzzer Play | Calibration; 300-10,000 Hz, duration 1-2,000 ms |
| Camera Apply | Calibration; start/stop or confirm observed standby/recording |
| Enter on-pad | Calibration, radio only; recent pressure and no blocking sensor setup; starts pad sequence |
| Mark recovered | Landed, radio only; stops location stream and heartbeat, requests camera stop |
| Disarm all channels | Every phase; cancel deployment activity |

Bench servo commands specify horn angle; verify small movements physically. The lease expires to neutral; Landed releases PWM. No power/GPIO/RGB toggle or autonomous-roll override exists. **NOT_READY** on On-Pad means pressure/setup is not ready; wait for fresh pressure and completed calibration, then send a new request. GNSS **awaiting configuration ACK** or **configuration rejected** must clear before operation.

### Recovery deployment controls

1. In Calibration, choose **Disarm all channels** before changing configuration. Each channel starts **Unused** after a reset. Set population/trigger to **Unused**, **Apogee**, **Descending altitude** or **Manual only**. Altitude is metres AGL, 0-2200.
2. Select **Apply channel N** for every edited channel. Require acknowledgement and the matching readback beneath the channel. An edited dropdown alone changes nothing onboard. These settings and arming are lost on reset.
3. Review armed-feed voltage and each configured channel's continuity. **Arm configured channels** requires all populated channels to report fresh Closed continuity, healthy idle hardware and a qualified 10-18 V feed. J5's voltage is only a supply-present proxy; there is no independent switch-contact input. With its feed off, Unknown continuity is expected.
4. **Fire channel N** is a real manual trigger, available only in Calibration when armed. Electrical commissioning uses an appropriate non-energetic load. Confirm pulse timing and open/closed detection on the actual board before operational deployment use. Applied automatic triggers need no radio command at the event.

The programmed sequence is **200 ms on / 500 ms off / 200 ms on / 1,000 ms off / 200 ms on**. Each retry needs freshly qualified closed continuity after turn-off. Open or unavailable continuity stops retries; sensing is blanked while a low-side pulse is active. **Disarm all channels** remains the cancellation control in every phase, but a radio command still requires a working link.

Descending-altitude firing occurs only after confirmed apogee and after the channel has observed altitude above its configured threshold. A threshold above the attained altitude will not cause immediate firing. Arming and readback cannot replace validation of physical wiring, supply, thresholds and the complete flight-state detection chain.

<!-- pagebreak -->

## 5. Startup through recovery

### Before the rocket becomes inaccessible

Confirm both board identities, fresh vehicle telemetry, successful radio round trip, flight `A`-file writes and optional ground `G`-file writes. Accept laptop UTC. Inspect raw sensor and power-rail readings, camera status and all intended configuration readbacks. Per-unit sensor fitting is performed using the flight guide; **Calibrate sensors** does not save magnetic or accelerometer coefficients.

For a toggle-only camera, visually confirm video standby or recording in Calibration and select that observed state under camera controls. Check a real saved clip during commissioning. The flight board will request recording on entry to On-Pad and standby on Recovered.

Once the assembled vehicle is stationary on the rail, choose **Enter on-pad**. Expect its acknowledgement, On-Pad state, fast heartbeat and neutral servos. Wait for 2,000 uninterrupted quiet IMU samples (at least 2.083 s at 960 Hz). Require the estimator's aligned/valid flags and GNSS origin before treating pad setup as complete. This transition is not a proof of flight readiness by itself.

| State | Expected operation |
| --- | --- |
| Calibration | Detailed checks, logging, slow heartbeat, bench controls |
| On-Pad | Alignment/origin, camera-start request, fast heartbeat, neutral servos |
| Boost | Estimation and compact telemetry; neutral servos |
| Coast | Estimation; roll control eligible subject to validity and all calibration/model/envelope gates |
| Apogee | One-off peak-height/velocity event, neutral servos, eligible configured deployment |
| Descent | Immediate after apogee event; neutral servos, telemetry and eligible altitude triggers |
| Landed | Latest valid location and age, slow heartbeat, flight log finalized, PWM released |
| Recovered | Camera-stop request, heartbeat off, location transmission stops |

The current release retains roll-direction, model-domain and flight-eligibility checks. Flight and HIL use the same mirrored CFD inverse; a separate signed fit is no longer required. A stationary bench test cannot reproduce the multisensor launch, burnout, apogee and landing conditions. There is no arbitrary force-state command. Missing evidence can hold a state. Returning from On-Pad to Calibration requires making the system safe and restarting the flight board, then reapplying volatile settings.

### Data and shutdown

GNSS altitude is measured above mean sea level. The onboard estimate gives height above the pad as minus the estimated Down position. Barometric height is relative to the recorder's pressure reference, which can be set independently of the pad. Raw body displays use MARC's Y-longitudinal axes, while the onboard quaternion uses X-nose axes. Compare components after converting them into the same frame.

On landing, monitor the latest valid position's timestamp/age rather than assuming repeated coordinates are fresh. Require flight SD **finalized=1** before removing its power. After retrieval, choose **Mark recovered**, require acknowledgement and verify the camera-stop result. Stopped location transmission is expected afterward; the ground bridge can remain connected.

Power down before removing cards. Preserve flight `A*.CSV`, ground `G*.CSV`, image manifest and camera files. Ground mirror files retain vehicle timestamps and sequence numbers for received telemetry. Use the recorder’s card to measure retained sensor rates. Ground logging has no operator flush/stop control. Cutting ground power may lose its unsynced tail.

Use **Open CSV** for offline review. If a ground mirror contains multiple confirmed recorder boots, choose one with **Recorder boot**. The newest boot opens by default. `Tests/synthetic-bench.csv` is a synthetic practice dataset. Replayed data are not evidence of the currently attached vehicle's status. Close the server terminal when finished; reconnect live USB deliberately for a new session.

<!-- pagebreak -->

## 6. Troubleshooting

| Symptom | Action |
| --- | --- |
| Flash validation fails | Rebuild the selected role. Keep ELF/BIN/HEX and manifest together; do not edit hashes to bypass a mismatch. |
| No DFU device | Confirm main power, USB data wiring/driver, TP8 BOOT0 high at reset and actual MCU boot options. Use SWD if USB hardware is unresolved. |
| No COM device after upload | Remove BOOT0-high jumper and power-cycle. Check rail stability, HSE/LSE clocks, silicon revision and CDC driver. |
| Connect USB unavailable | Use desktop Chrome/Edge and the localhost URL; grant serial permission. Close any other process owning the COM port. |
| Server will not start | Check Python 3; run `python "Ground Station/serve.py" --port 8766` if port 8765 is occupied. Keep its terminal open. |
| Ground status but no vehicle data | Verify the flight board is powered, modem host baud is 57600, UART TX/RX routing, common ground, antennas and matching saved radio settings. |
| Data arrive but PING fails | Inspect the return UART/radio path, recorder Calibration state and command acknowledgement. Ensure the laptop is attached to the ground role. |
| RADIO_ONLY | A lifecycle/radio command reached direct flight USB; reconnect through the ground board and radio. |
| PHASE / rejected control | Read the actual flight state and allowed-control table. Do not keep retrying a disallowed action. |
| Command timeout | Delivery is unknown. Read back state/configuration and inspect the link before deciding whether another command is appropriate. |
| Unknown RSSI | Normal if the modem does not inject RADIO_STATUS; use timestamps, counters and round trip. |
| Unknown continuity | Feed absent, blanked during firing, stale ADC data or voltage between qualified open/closed windows; inspect measured feed/drains. |
| Mirror missing / drops grow | Check FAT32 card, detection and confirmed writes. Compare radio load and link error/drop counters with the original recorder SD files. |

Preserve the original command result, current state and timestamp when diagnosing a problem. If a serial link reconnects after a vehicle restart, previous RAM settings, arming and time acceptance no longer apply. Recheck the new boot's state/readbacks instead of relying on the old UI values.

<!-- pagebreak -->

## 7. Record the actual installation

| Record | Enter after the physical check |
| --- | --- |
| Ground / flight labels and MCU serials | ________________________________________ |
| Silicon revisions / verified rails | ________________________________________ |
| Firmware SHA-256 / programming logs | ________________________________________ |
| Radio firmware, NETID, saved settings | ________________________________________ |
| Ground USB COM port / round-trip result | ________________________________________ |
| Flight and ground SD filenames / writes | ________________________________________ |
| Camera verification / calibration record | ________________________________________ |
| Operator, date and unresolved issues | ________________________________________ |

The **Questions** tab lists outstanding project inputs; it does not send a message or create a persistent remote issue. Save the commissioning record with the logs. The present software checks passed **24 host suites** and validated both packages, including role, image hashes, ARM hard-float ABI, vector table and memory bounds. Neither physical programming nor RF, power, sensor or deployment performance was measured in this session.

Source of truth for this checkout: `README.md`, `Core/BOARD.md`, `Core/REQUIREMENTS.md`, `Logging/FORMAT.md`, and the companion flight startup guide. The custom J28 and USB/boot pin details come from the local reference repository's Rev. 0.1 `docs/startup.md` and `docs/reference/HARDWARE.md`; check them against the assembly. Manufacturer tools: [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html) and [RFDesign documentation](https://files.rfdesign.com.au/docs/). The upload helper's arguments were checked against installed CubeProgrammer 2.23.0.

<!-- pagebreak -->

## 8. Command a hardware-in-the-loop test

Use the **Hardware-in-the-loop roll test** panel in the Flight view. The laptop sends commands through ground Atlas and the radio to flight Atlas. Both boards should use this package. Direct flight USB can also run HIL for local diagnosis; it is not a radio-path test. HIL uses real servo outputs: first prepare the airframe as described in section 9 of the flight guide, with deployment loads disconnected and the physical arm link open.

| Control | Meaning |
| --- | --- |
| Airspeed | Simulated speed in m/s, treated as ascending coast by the private HIL controller. Start at 200. |
| Altitude | Simulated metres MSL for the CFD fit. Start at 700; this is not AGL or the real bench elevation. |
| Travel cap | Maximum fin angle each way; 10° default, 30° maximum, with 1:1 linkages. |
| PWM3–6 direction | +1 for increasing pulse producing positive roll, -1 for decreasing. Unknown defaults must be replaced with measured signs. |
| Start HIL | Calibration/disarmed only. Starts real stationary alignment and a leased bench session. |
| Apply airspeed / altitude | Changes those scenario values during the session; preserves the roll target. |
| Capture current orientation | Uses the next fresh real quaternion as the target orientation. |
| Stop HIL / neutral | Available even while another command is pending or telemetry is stale. Ends keepalives and requests neutral. |

1. Connect live USB to ground Atlas, require fresh vehicle Calibration and deployment status, and confirm a radio round trip. In the HIL panel, enter the scenario and measured signs. An acknowledgement is not proof of physical movement; use readback and observe the fins.
2. Press **Start HIL**. Hold the airframe still for at least 2.1 seconds and wait for **Ready**. The current orientation becomes the reference. Fresh pressure/magnetometer data and a quiet IMU are required; a GNSS fix is not. The banner explicitly identifies the bench session.
3. Rotate around the nose-to-tail axis. Watch roll error, bias-corrected roll rate, raw fin demand and PWM3–6 readback. Change speed/altitude and apply; capture a new orientation if needed. The main altitude/speed cards remain real navigation measurements, so they will not show your virtual scenario.
4. Stop and verify **Inactive** plus neutral 1520 µs outputs. Use the flight guide's link-loss check. To change travel or signs, Stop and start again. The firmware clears these session settings on restart; they do not set flight calibration.

Keep this page in the foreground. It sends keepalives every 500 ms while fresh reports confirm its own session. Firmware expires the lease after two seconds without a valid refresh. Closing/disconnecting the page, stale session telemetry or a sleeping browser ends refresh; it never resumes automatically. A sensor fault also cancels HIL. If readback is stale, neutralization is unconfirmed until observed or fresh inactive status returns. Stop is always available on a live connection.

The mirrored neutral-relative CFD model is shared by flight and HIL, with 50–320 m/s and 100–1400 m MSL coverage. Outside coverage or on a non-monotonic branch, the controller stays neutral. Ready means aligned, not necessarily active. Look at model status and inhibit flags; common flags are 1 estimate, 2 timing, 4 config, 8 reference, 16 envelope, 32 model, 64 attitude. HIL blocks On-Pad, manual servo, setup/zero/seed and deployment controls. Disarm remains available; exiting HIL never rearms anything.

This tests roll feedback and real actuation using hand-imposed motion. It is not a full aerodynamic simulator. Normal flight still requires measured servo directions and eligible flight/model inputs. Logs retain Calibration with `hil_status`, `roll_control` and `servo_output` records so a bench run is distinguishable from flight.
