# Atlas flight recorder and ground station

Atlas records sensor data on a flight computer and displays it on a laptop. Two boards use the same STM32H743ZIT6 processor. The **recorder** acquires measurements, writes a timestamped SD log and sends selected readings over the radio. The **ground bridge** receives those readings, forwards them over USB and can mirror them to its own SD card. The **dashboard** is the browser application on the laptop. You can develop the dashboard, analyze recordings and run the host tests with both boards disconnected.

## First run

From the repository root, start the dashboard with Python 3.10 or newer. On Windows, double-clicking [Ground Station/Start.cmd](<Ground Station/Start.cmd>) also starts it.

Choose **Enter simulator** at the top of the dashboard for direct access to simulated HITL, individual servos, sensor inputs, and calibration. The amber simulator runs without either board. [Simulator controls](<Ground Station/README.md#software-simulator>)

```sh
python "Ground Station/serve.py"
```

1. In the browser, choose **Open CSV** and select [Tests/synthetic-bench.csv](Tests/synthetic-bench.csv).
2. Check that **Sensor readings** shows **53 records**. Move **Replay position** from the first snapshot to the last. The phase changes from **Calibration** to **On-Pad**.
3. Move the slider to its second position (one step right from the start). The **MS5611** row shows `pressure_pa=101325`. Open the fixture in a text editor and find that sample at sequence 14 and uptime 500 ms. Follow it from the driver to the SD file in the [firmware guide](Core/README.md#follow-one-pressure-observation), then from the file to the chart in the [dashboard guide](<Ground Station/README.md#follow-a-pressure-reading>).

The launcher prints the local address. Keep its terminal open for the session and press `Ctrl+C` to stop it. CSV replay uses a local file picker. The live connection additionally requires a browser with Web Serial support.

## Where the code lives

| I want to understand or change… | Start here |
| --- | --- |
| Either firmware image | [Core/README.md](Core/README.md) traces boot, task registration, sensor acquisition, record publication, SD storage and the radio bridge. It maps `Core/Board`, `Sensors`, `Helpers`, `Interface`, `Logging` and `LoRa` to their owners. |
| The laptop dashboard or launcher | [Ground Station/README.md](<Ground Station/README.md>) maps the Python server, HTML and JavaScript modules, replay model and plots. The C bridge in this directory runs on the ground board. |
| A recorded or reconstructed value | [State Estimation/README.md](<State Estimation/README.md>) distinguishes the onboard C estimator from the offline Python exporter and identifies the inputs, units and output of each mode. |
| Flight phases and control | `Flight State Control/` owns the phase and deployment models. `Control Algorithm/` owns roll control and servo services. The [requirements audit](Core/REQUIREMENTS.md) and [implementation notes](<Control Algorithm/IMPLEMENTATION.md>) give the design context. |
| The desktop Package Manager, build scripts or release files | [Tools/README.md](Tools/README.md) follows a package through review and export, identifies the owner of each release artifact and gives a compiler-free exercise using the checked-in ZIP. |
| Automated checks | [Tests/README.md](Tests/README.md) lists prerequisites by suite, maps production code to tests, and explains how simulated devices and the sample recording are used. |
| Manuals, field definitions or past findings | The [documentation index](Docs/README.md) separates implementation references, operator manuals and revision-specific reviews. |

## Recording and analysis

Recorder files (`A*.CSV`) contain the rows accepted by the recorder's logging queue. Ground mirror files (`G*.CSV`) keep the original timestamps and sequence numbers of telemetry received over the radio. The ground stream is sampled, so the two files can cover the same interval with different row counts. `uptime_ms` counts from recorder boot. `utc_ms` can be empty until the recorder has a wall-clock reference. [Record and radio formats](Logging/FORMAT.md#csv-contract)

To create a postflight estimates CSV, give the analysis tool one recorder file or the ordered segments from one boot. Run from the repository root and choose a new output name.

```sh
python "State Estimation/reconstruct.py" Tests/synthetic-bench.csv -o bench-estimates.csv
```

The fixture yields **8 valid GNSS epochs** (distinct satellite-receiver observations). Open the resulting file in the dashboard to inspect **Post-flight vectors**. For pressure-only data or the optional pad-relative reconstruction, see the [export walkthrough](<State Estimation/README.md#reproduce-an-export>). For differences between sensor axes, altitude references and coordinate origins, see the [coordinate reference](Docs/Coordinate-Frames.md).

## Build

The two board images share the checked-in STM32 support, FreeRTOS, FatFs and SH-2 libraries. To include a new application C file in the firmware, add it to the shared list in [Core/application.cmake](Core/application.cmake). Each native test target selects its own production sources in the root [CMakeLists.txt](CMakeLists.txt). The [Windows presets](CMakePresets.json) define the build directories for both kinds of build.

| Target | Output or purpose |
| --- | --- |
| `host` | Native test programs and CTest registration under `build/windows/host/`. |
| `recorder` | `atlas-recorder.elf`, `.bin` and `.hex` under `build/windows/recorder/`. The corresponding package directory is `build/deploy/flight/`. |
| `ground` | `atlas-ground.elf`, `.bin` and `.hex` under `build/windows/ground/`. The corresponding package directory is `build/deploy/ground/`. |

[Build.ps1](Build.ps1) configures, builds and tests or packages the selected role. Its default is all three targets, and it accepts `flight` as an alias for `recorder`. The Windows build uses CMake 3.22+, MinGW Make and Python 3.10+. Native tests use a host C compiler and Node.js 20+. Board builds use the Arm GNU toolchain. [Flash.ps1](Flash.ps1) is the separate device-update program. The [Package Manager manual](Docs/Firmware-Updates.md) covers package review and board updates.

The checked-in [Windows desktop app](output/Atlas-Package-Manager-Windows-x64.zip) and [startup kit](output/Atlas-Startup-Kit.zip) are separate release snapshots. The November 22 kit includes the two board packages, dashboard, startup guides and fixture. It predates source fingerprinting and the bundled desktop app. For dashboard changes, launch the server from your working checkout. [Release file inputs](Tools/README.md#find-the-source-of-a-release-file)

## Flight stages

Atlas starts in Calibration. The recorder writes phase names into its records, and the dashboard uses those names when replaying a session. Eight live states span Calibration through Recovered. Older CSVs can use the single label `ascent` for Boost and Coast. The [flight software review](Docs/Flight-Software-Review.md) explains the states and points to subsequent revisions. Board-specific operating instructions are in the [flight startup guide](Docs/Flight-Computer-Startup.md) and [ground startup guide](Docs/Ground-Station-Startup.md).

## Verification

On Windows, run the host build from the repository root in PowerShell.

```powershell
.\Build.ps1 -Role host
```

After configuration, `ctest --preset host -N` lists the tests available with your installed tools. The [test guide](Tests/README.md) includes a native build for other operating systems, focused test commands and the conditions under which coverage is skipped. Recorded test counts in the [audit reports](Docs/README.md#reviews-and-release-snapshots) belong to the revisions those reports examined.
