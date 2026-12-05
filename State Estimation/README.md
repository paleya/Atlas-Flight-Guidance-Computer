# Recorded estimates and postflight replay

This directory contains two programs with different inputs. The C estimator runs on the recorder and publishes its results in the raw log. The Python exporter runs after recording and derives another set of estimates from saved GNSS (satellite navigation) and pressure observations. The dashboard can display either source. Start by identifying the file and field you are looking at.

| What you see | Where the value originates |
| --- | --- |
| `estimated_state`, `estimated_motion`, `estimated_polar` or `estimated_angular` in a raw CSV | The onboard error-state Kalman filter (ESKF) and its derived motion records. [onboard.c](onboard.c) connects acquisition to the filter, [navigation.c](navigation.c) and [replay_async.c](replay_async.c) handle observation history and delayed updates, and [kinematics.c](kinematics.c) derives motion quantities. The estimator math is in [eskf.c](eskf.c). [Onboard implementation](IMPLEMENTATION.md) |
| `position_east_m` or `filtered_msl_m` in an estimates CSV | The desktop exporter reads full receiver position/velocity/time packets (NAV-PVT), establishes an East–North–Up origin at the first accepted 3D fix, and writes a row for each accepted receiver epoch. `filtered_msl_m` is height above mean sea level and can include pressure observations. [reconstruct.py](reconstruct.py) |
| `pad_position_down_m` in an estimates CSV | The exporter's optional `--pad-ned` mode appends North–East–Down estimates from an independent filter. The first accepted 3D fix labeled `on-pad` establishes this origin. Earlier epochs have empty pad columns. [pad_ned.py](pad_ned.py) · [Pad-relative columns](../Logging/FORMAT.md#pad-relative-replay) |
| `height_change_from_first_m` in a pressure CSV | The `--pressure-only` export takes valid raw pressure measurements at their own sample times. Its zero is the first valid pressure in the input. The recorder's pressure reference and relative height, when available, have separate columns. [Pressure column definitions](../Logging/FORMAT.md#pressure-history-without-gnss) |

## Reproduce an export

Run these commands from the repository root with Python 3.10 or newer. Each output name must be new. The default and pressure-only exports use the Python standard library.

```powershell
python "State Estimation/reconstruct.py" Tests/synthetic-bench.csv -o bench-estimates.csv
python "State Estimation/reconstruct.py" Tests/synthetic-bench.csv --pressure-only -o bench-pressure.csv
```

The fixture contains 53 raw records. The first command reports **8 valid GNSS epochs**. Its first result has sequence 22 and uptime 1530 ms. Position starts at zero, and acceleration is empty until a second suitable velocity observation exists. Open this export with **Open CSV** in the [dashboard](<../Ground Station/README.md>) to inspect **Post-flight vectors**.

The second command reports **9 pressure samples**. Open that CSV in a spreadsheet or text editor. Its first sample has sequence 14, uptime 500 ms and pressure 101325 Pa. In the dashboard, open the original fixture to inspect pressure in **Sensor readings** or plot **Barometric height**.

With NumPy and SciPy installed in the Python environment used to run the exporter, the following produces eight epochs with the additional pad columns.

```powershell
python "State Estimation/reconstruct.py" Tests/synthetic-bench.csv --pad-ned -o bench-ned.csv
```

## Trace the Python reader

1. `main` selects the output columns and mode. `read_segments` reads one or more recorder files in supplied order. Use files from a single boot. It checks the six-column header and row ordering, ignores an unterminated tail, and removes matching overlap within its recent-sequence window. Contradictory overlap produces an error.
2. `reconstruct` decodes the full `pvt_hex` receiver payload. Repeated receiver epochs produce a single observation. Missing fixes and long gaps break the velocity derivative, so a blank acceleration field can carry information about the input. Ground mirrors may contain compact location rows without sufficient data for this export. For a pressure-only analysis, `pressure_history` reads the raw `ms5611` rows directly.
3. Output is staged while the input is being checked. After the export succeeds, the program creates the requested file. A message about a missing full NAV-PVT epoch calls for checking the raw input and its record kinds. A message about an existing output file calls for choosing a fresh name.

The [replay tests](../Tests/test_replay.py) exercise the same command-line entry point with synthetic records, including damaged segments and optional pad estimates. The [coordinate reference](../Docs/Coordinate-Frames.md) gives the units, axis order and origin for each source. These distinctions matter when comparing a board estimate, a dashboard plot and a Python column from the same recording.
