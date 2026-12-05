# Testing Atlas on a workstation

Start in the repository root. To check that the browser and the Python exporter can both read the example log, run these two commands. They use the same [53-record synthetic bench log](synthetic-bench.csv) and need no board, browser or C compiler.

```sh
node Tests/test_dashboard.mjs
python -B Tests/test_replay.py -v
```

## Run the host suite

On Windows, put CMake 3.22+, MinGW GCC and `mingw32-make`, Python 3.10+ and Node.js 20+ on PATH, then run the following in PowerShell. The script configures a native Debug build in `build/windows/host`, compiles the test programs and runs CTest. To choose a particular Python environment, pass its executable path with `-Python`. [Build script](../Build.ps1) · [CMake presets](../CMakePresets.json)

```powershell
.\Build.ps1 -Role host
```

After a C change, rebuild before rerunning its test. The following example lists the configured tests, then runs the case that reads records back from simulated removable storage.

```sh
cmake --build --preset host
ctest --preset host -N
ctest --preset host -R "^fatfs_recovery$" --output-on-failure
```

For a native single-configuration generator on another OS, use a separate build directory. Use a host C11 compiler, such as GCC or Clang, and its native build tool. Debug keeps the assertions enabled.

```sh
cmake -S . -B build/native-tests -DCMAKE_BUILD_TYPE=Debug
cmake --build build/native-tests --parallel
ctest --test-dir build/native-tests --output-on-failure
```

CTest is the suite index. In the native section of the root CMake file, each `add_test(NAME … COMMAND …)` associates a test name with an executable or script and any arguments. Find the executable's `add_executable` and `target_link_libraries` entries to see which production files it exercises. For example, `fatfs_recovery` and `recorder_lifecycle` run the same `storage_tests` binary with different arguments. Use `ctest --preset host -V -R "^recorder_lifecycle$"` to see the command and its output. Register new standalone test programs in this same native section so they appear in the test list. [Root CMake file](../CMakeLists.txt)

## Find the test for a change

| Area | Test sources in this directory | What the host exercises |
| --- | --- | --- |
| Record and sensor formats | [test_core.c](test_core.c), [test_sh2_packets.c](test_sh2_packets.c) | Shared record, time, protocol and sensor contracts, including the SH-2 packet parser |
| Sensor acquisition | [test_sensor_services.c](test_sensor_services.c), [test_motion_service.c](test_motion_service.c), [test_recorder_capture.c](test_recorder_capture.c) | Task loops with scripted clocks and buses, sensor read failures, conversion of simulated samples into archived rows |
| Storage and runtime | [test_storage.c](test_storage.c), [test_lifecycle.c](test_lifecycle.c), [test_sd_disk.c](test_sd_disk.c), [test_fault.c](test_fault.c) | File creation, recovery, rollover, runtime events and fault handling |
| Radio, USB and board I/O | [test_link.c](test_link.c), [test_serial.c](test_serial.c), [test_usb_vbus.c](test_usb_vbus.c), [test_analog.c](test_analog.c) | Recorder and ground builds of the same link harness, simulated serial ports, USB device lifetime and analog acquisition |
| Onboard estimates and phases | [test_estimation.c](test_estimation.c), [test_kinematics.c](test_kinematics.c), [test_onboard.c](test_onboard.c), [test_replay_async.c](test_replay_async.c), [test_flight_phase.c](test_flight_phase.c) | Numerical cases, simulated observations, delayed data and state transitions |
| Control and output services | [test_roll.c](test_roll.c), [test_roll_disturbance.c](test_roll_disturbance.c), [test_servo_service.c](test_servo_service.c), [test_pwm.c](test_pwm.c), [test_hil.c](test_hil.c), [test_pyro.c](test_pyro.c), [test_pyro_service.c](test_pyro_service.c), [test_pyro_hw.c](test_pyro_hw.c) | Software models, service boundaries, simulated registers and interlocks. The CTest entry named `hardware_in_loop` also runs entirely on the workstation. |
| Coefficient consistency | [test_cfd_source.py](test_cfd_source.py), [cfd_probe.c](cfd_probe.c) | Python compares a compiled probe's output against the checked-in equation source. Use the CTest entry `cfd_source_equivalence`, which passes the probe path to the script. |
| Desktop dashboard and replay | [test_dashboard.mjs](test_dashboard.mjs), [test_usb_commands.mjs](test_usb_commands.mjs), [test_ground_launcher.py](test_ground_launcher.py), [test_replay.py](test_replay.py) | CSV parsing and display logic, a simulated browser with in-memory serial streams, a loopback HTTP request and the postflight CSV exporter |
| Desktop tools and publication | [test_firmware.py](test_firmware.py), [test_package_manager.py](test_package_manager.py), [test_startup_kit.py](test_startup_kit.py) | Synthetic firmware files, package validation, GUI and archive handling. The startup kit test also reads the tracked ZIPs and update guide in `output/` and `Docs/`. |
| Windows build and update scripts | [test_flash.ps1](test_flash.ps1), [test_update_build.py](test_update_build.py) | Temporary checkouts with a simulated programmer for the update contract and an inert two-role project for the cross-build check |

## Fixtures and scope

The C harnesses link selected production files into native executables. [host/](host/) supplies common board and RTOS declarations. The `analog_host`, `dfu_host`, `fault_host`, `pwm_host`, `pyro_host`, `sd_host` and `serial_host` directories supply narrower substitutes selected by each target's include paths. A test typically defines its scripted inputs and simulated time in the test source. [memory_card.c](memory_card.c) supplies a RAM-backed disk shared by the archive and storage harnesses, so those tests can exercise the real FatFs code and read the results back.

For a record-format change, follow the row from [record formatting](../Core/record.c) through the [CSV format reference](../Logging/FORMAT.md) to the two consumers of the bench fixture, the dashboard and the postflight exporter. The fixture captures a short synthetic session. Board timing, wiring, physical media and radio behavior require separate hardware evidence.

## When a suite is missing or skipped

- Raw CMake discovers Python and Node at configure time. Python enables the packaging, replay, launcher and coefficient suites. Node enables `dashboard_replay` and `usb_commands`. After adding a runtime, reconfigure and check `ctest -N` in that build directory. The Windows build script checks both runtime versions before configuring.
- The pad-relative cases inside `postflight_replay` require NumPy and SciPy. The GUI case inside `desktop_package_manager` requires Tk and a working display, and its Windows device-discovery case is platform-specific. These Python suites can pass with individual cases marked skipped. Run the Python script directly with `-v` to see each case and its skip reason.
- `usb_host_power` is registered only for GNU or Clang compiler configurations outside MSVC mode. Windows CMake adds the two script checks when it finds Python and PowerShell. `firmware_update_cross_build` reports a CTest skip when the Arm GNU toolchain is missing.
