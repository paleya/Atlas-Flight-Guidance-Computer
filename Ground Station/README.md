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

## Other places to edit

| Change | Source |
| --- | --- |
| Page structure, labels or layout | [index.html](index.html) defines the controls, tables and canvases. [station.css](station.css) styles them. The browser entry point is the module script `station.mjs`. |
| Sensor or navigation displays | [body-axes.mjs](body-axes.mjs) converts device readings into the body-frame table. [onboard.mjs](onboard.mjs) interprets recorded onboard motion and sample freshness. [ascent-review.mjs](ascent-review.mjs) can refine an unresolved ascent label during completed-file replay. [Coordinate conventions](../Docs/Coordinate-Frames.md) |
| Offline navigation export | [reconstruct.py](../State%20Estimation/reconstruct.py) produces an estimates CSV from full recorder logs. Opening that export shows post-flight vectors at valid receiver epochs. Its separate `--pressure-only` output is a spreadsheet table. To view pressure in the dashboard, open the original recorder CSV. [Export formats](../Logging/FORMAT.md#reconstructed-values) |
| Live telemetry input | [bridge.c](bridge.c) and [bridge.h](bridge.h) run on the ground board. [storage.c](../Logging/storage.c) queues received rows for the ground card. In the browser, `handleLine` in [station.mjs](station.mjs) routes validated live frames and feeds telemetry into the same `Session` as replay. |
| New dashboard asset | [serve.py](serve.py) has an explicit list of served paths. [package_startup_kit.py](../Tools/package_startup_kit.py) has a separate list of dashboard files shipped in the ZIP. Include a new imported module in both lists. |

## Focused tests

Run from the repository root. The JavaScript suites use Node.js 20+ and its built-in modules. All three checks run locally without a board.

```powershell
python -B Tests/test_ground_launcher.py
node Tests/test_dashboard.mjs
node Tests/test_usb_commands.mjs
```

The [launcher test](../Tests/test_ground_launcher.py) fetches the real index over loopback. The [dashboard tests](../Tests/test_dashboard.mjs) exercise parsing, ordering, conversions and chart gaps. The [station integration tests](../Tests/test_usb_commands.mjs) load the browser entry point with simulated page elements and serial streams. They cover file selection, replay scrubbing, source labels and transitions between live and replay views.
