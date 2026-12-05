# Ground station contributor guide

Two programs share this directory. The laptop runs a static web dashboard that can replay a file on its own. The ground board runs the C bridge, which forwards vehicle telemetry to the laptop and can mirror received rows to its own card. The Python launcher only serves the dashboard assets. The browser reads the selected CSV locally.

## First replay

From the repository root, run the following with Python 3.10+ and open the printed address in a desktop browser. Leave the terminal running while using the page. `Ctrl+C` stops the server. Windows users can also double-click [Start.cmd](Start.cmd) to launch the server and open the default browser.

```powershell
python "Ground Station/serve.py" --no-browser
```

1. Choose **Open CSV** and select [Tests/synthetic-bench.csv](../Tests/synthetic-bench.csv) from your checkout. The header switches to **CSV replay**. The **Sensor readings** table reports **53 records**, and the final snapshot shows **On-Pad**.
2. Drag **Replay position** to the left. The first snapshot shows **Calibration** and **Objective UTC unavailable**. UTC stands for Coordinated Universal Time. Scrub forward to see when pressure, receiver fixes and UTC first appear. A snapshot combines the latest reading from each source, so rows in the same table can have different sample ages.
3. At the final snapshot, expand **GNSS receiver details** to see the global navigation satellite system (GNSS) receiver's measurements. The fixture reports horizontal and vertical accuracy of **1.00 m / 1.50 m**. Switch **Measurement history** between barometric height relative to the pressure reference and GNSS altitude above mean sea level. The two series use different zeros.

CSV replay needs only Python's standard library and a browser. Web Serial is used for a live connection. The default server port is `8765`. If it is occupied, append `--port 0` to the command to let the operating system choose an available port.

## Follow a pressure reading

| Step | Where to look |
| --- | --- |
| Produce the row | Firmware formats a `Record` into a six-column CSV row in [Core/record.c](../Core/record.c). In the fixture, sequence 14 at uptime 500 ms contains `pressure_pa=101325`. Recorder card files use the `A` prefix. Ground card files use `G` and contain only the telemetry rows that arrived at the bridge, with the original sequence and timestamps. [CSV contract](../Logging/FORMAT.md#csv-contract) · [Storage behavior](../Logging/FORMAT.md#storage-behavior) |
| Read the file | The file-input handler in [station.mjs](station.mjs) streams complete lines from the browser's file picker. It recognizes the header, then calls `parseRow` for recorder or mirror files and `parseEstimate` for navigation exports. A missing newline at the end counts as an incomplete final row. |
| Build the view | In [protocol.mjs](protocol.mjs), `parseRow` extracts the measurement names and values, and `Session.add` updates the latest reading for that source. `Session` retains snapshots at intervals and reduces older history as it grows. The slider selects one of these snapshots. A mirror spanning several confirmed recorder boots gets a separate timeline for each. |
| Display it | `render` and `reading` in [station.mjs](station.mjs) select the snapshot and format the sensor table. `drawCharts` in [plots.mjs](plots.mjs) reads the selected series from snapshot history, using each observation's own uptime and marking gaps. The **Barometric height** plot reads the relative height field on the pressure row. |

## Live test results

In the live dashboard, the message beside **Start HIL** explains the current block. Ground-bridge status alone establishes that the laptop is hearing the bridge. The flight computer supplies its own telemetry and interlock reports.

In the hand-rotation test, the captured orientation is **0° demanded roll**. **IMU-derived roll** shows the signed rotation from that reference, calculated from the controller's reported error while control is active. **Fin command** shows each servo's reported horn angle after travel and slew limits. Compare that angle with movement at the fin. Missing or stale values appear as dashes in both live telemetry and CSV replay.

Each servo test, grouped sensor calibration, and individual sensor check gets a request ID. The live results identify the requested channel or sensor and show whether a matching reply arrived. A queued servo or calibration request confirms acceptance for scheduling. Physical movement and calibration completion require separate evidence. A timeout leaves delivery unknown. Replay rows and unrelated telemetry cannot acknowledge a request.

An individual sensor check asks the recorder to evaluate its latest sample. It can report a plausible reading, a reading to inspect, a missing sample, or a stale sample. The ADC reports fresh acquisition only. Both the ground bridge and recorder need support for the individual query. An older installation may continue streaming sensor measurements without answering that query.

The standalone STM32 build of the sensor evaluator is a relocatable object with its public headers and SHA-256 manifest in `build/usb-dfu/deploy/sensor-diagnostics/`. This component is used at link time. The board images in `flight/` and `ground/` have their own release manifests and version history. [Diagnostics component builder](../Tools/build_sensor_diagnostics.py)

## Software simulator

Choose **Enter simulator** in the dashboard header. An amber page with a persistent **Simulator mode** header opens with two virtual devices. Entering ends the dashboard's USB connection. All simulator inputs stay in browser memory. Radio telemetry from the connected flight computer belongs to the live dashboard, where the ground bridge relays it to the laptop.

Choose an **Angle input**, **Sensor condition** and **Reference profile**, then press **Start simulated HITL**. The chart compares the reference angle, the input before disturbance, the received reading and a three-sample median. Each tick advances scenario time by half a second. **Stop** preserves the chart and counters. Starting again clears them and restarts the disturbance schedule. The virtual servo controls remain independent of these traces.

| Try this scenario | What to look for |
| --- | --- |
| Choose **Virtual BNO085 sensor**, set its inclination to 5° in **Individual sensor & calibration**, and use **Intermittent spikes**. | The input holds at 5°. The received reading jumps to 29° at 2 s and −15° at 6 s. The median stays at 5°. Applying a different sensor value during a run changes the next input. |
| Choose **Synthetic rotation** and **Noise, spikes and dropouts**. | From 3.0 through 4.0 s the received trace has a gap while the input continues. Reception resumes at 4.5 s, and the median reappears at 5.5 s after three consecutive readings. **Disturbed** counts received readings with injected noise or a spike. **Missing** counts samples that never supplied a reading. |
| Choose **Repeating step** with 12° amplitude and a 4 s cycle. Repeat with **Ramp up and down** or **Sine wave** and a different cycle duration. | The step reference moves from 0° to 12° at 2 s. The ramp reaches 12° gradually. The sine wave spans −12° to +12°. The reference is a comparison trace. The selected angle input supplies the observed motion throughout. |
| On a device with a motion sensor, choose **This device’s tilt**. Optionally enter fixed speed and altitude under **Assumed speed and altitude**, then start and tilt the browser device sideways. | The input follows the browser device’s side-to-side angle. Speed and altitude label the run. Permission refusal or missing sensor support is reported on the page. A reading older than 1.5 seconds leaves a gap until a fresh event arrives. |

Each virtual servo retains its own requested position. The individual sensor controls work while the stream is stopped or running. Each sensor can use a sample sequence or a value you supply. **Calibrate sensor** stores a value for comparison in that sensor’s readout. The virtual BNO085 stream accepts inclinations from −180° to +180°.

**Exit simulator** clears the exercise and returns to the disconnected dashboard. Live **Start HIL** is a separate hardware control. When disabled, the live panel displays the reason beside the button.

The deployable dashboard includes its own launcher. From the repository root, build it with `python -B Tools/build_dashboard.py`, then open `build/usb-dfu/deploy/Ground Station/Start.cmd`. The repository-wide delivery instructions cover validation and staging. [Build and delivery](../AGENTS.md)

## Other places to edit

| Change | Source |
| --- | --- |
| Page structure, labels or layout | [index.html](index.html) defines the controls, tables and canvases. [station.css](station.css) styles them. The browser entry point is the module script `station.mjs`. |
| Offline simulator scenarios | [simulator.mjs](simulator.mjs) samples the selected input, updates reception statistics and draws the chart. [sensor-scenarios.mjs](sensor-scenarios.mjs) supplies the repeatable reference and disturbance schedules. [device-tilt.mjs](device-tilt.mjs) owns permission, sample freshness and listener cleanup for local tilt. |
| Sensor or navigation displays | [body-axes.mjs](body-axes.mjs) converts device readings into the body-frame table. [onboard.mjs](onboard.mjs) interprets recorded onboard motion and sample freshness. [ascent-review.mjs](ascent-review.mjs) can refine an unresolved ascent label during completed-file replay. [Coordinate conventions](../Docs/Coordinate-Frames.md) |
| Offline navigation export | [reconstruct.py](../State%20Estimation/reconstruct.py) produces an estimates CSV from full recorder logs. Opening that export shows post-flight vectors at valid receiver epochs. Its separate `--pressure-only` output is a spreadsheet table. To view pressure in the dashboard, open the original recorder CSV. [Export formats](../Logging/FORMAT.md#reconstructed-values) |
| Live telemetry input | [bridge.c](bridge.c) and [bridge.h](bridge.h) run on the ground board. [storage.c](../Logging/storage.c) queues received rows for the ground card. In the browser, `handleLine` in [station.mjs](station.mjs) routes validated live frames and feeds telemetry into the same `Session` as replay. |
| New dashboard asset | Add its filename to [dashboard-assets.txt](dashboard-assets.txt). The local server, deployed application and startup-kit builder use this public file list. |

## Focused tests

Run from the repository root. The JavaScript suites use Node.js 20+ and its built-in modules. All four checks run locally without a board.

```powershell
python -B Tests/test_ground_launcher.py
node Tests/test_dashboard.mjs
node Tests/test_usb_commands.mjs
node Tests/test_simulator.mjs
```

The [launcher test](../Tests/test_ground_launcher.py) fetches the real index over loopback. The [dashboard tests](../Tests/test_dashboard.mjs) exercise parsing, ordering, conversions and chart gaps. The [station integration tests](../Tests/test_usb_commands.mjs) load the browser entry point with simulated page elements and serial streams. They cover file selection, replay scrubbing, source labels and transitions between live and replay views.
