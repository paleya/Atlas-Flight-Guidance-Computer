# Atlas documentation index

For a first run with the sample recording, start at the [repository README](../README.md#first-run). For example, if a height on a plot looks unexpected, identify the input row and its coordinate reference before comparing the number with an estimate.

## Implementation references

| Question | Reference |
| --- | --- |
| Which board or laptop program owns this behavior? | [Firmware and task ownership](../Core/README.md) · [Browser and ground bridge](<../Ground Station/README.md>) · [Onboard and postflight estimates](<../State Estimation/README.md>) |
| Which sensor, timestamp, axis or height reference produced this value? | [CSV and telemetry field definitions](../Logging/FORMAT.md) · [Coordinate frames and origins](Coordinate-Frames.md) · [Board integration and sensor mounting](../Core/BOARD.md) |
| Where are the design assumptions recorded? | [Requirements and outstanding inputs](../Core/REQUIREMENTS.md) · [Estimator implementation](<../State Estimation/IMPLEMENTATION.md>) · [Roll-control implementation](<../Control Algorithm/IMPLEMENTATION.md>) |
| Where are the supporting programs and tests? | [Desktop and release tooling](../Tools/README.md) · [Host test map](../Tests/README.md) |

## Operator manuals

| Manual | Audience | Published copy |
| --- | --- | --- |
| [Ground station startup](Ground-Station-Startup.md) | Ground board and dashboard operators | [PDF](../output/pdf/Ground-Station-Startup.pdf) |
| [Flight computer startup](Flight-Computer-Startup.md) | Recorder board operators | [PDF](../output/pdf/Flight-Computer-Startup.pdf) |
| [Firmware updates](Firmware-Updates.md) | Package Manager users and release maintainers | [PDF](../output/pdf/Firmware-Updates.pdf) |

The Markdown files above are the inputs to the PDF renderer. The ground station PDF predates the [clarification of barometric height](Ground-Station-Startup.md#data-and-shutdown) in the Markdown guide. A ZIP contains the versions selected when it was assembled. The [release file guide](../Tools/README.md#find-the-source-of-a-release-file) lists each artifact's inputs and how it is rebuilt.

## Reviews and release snapshots

Use a review to answer what was checked, against which source revision and with what evidence. For the tests registered by your own checkout, run the discovery command in the [host test guide](../Tests/README.md#run-the-host-suite).

| Review | What to read it for |
| --- | --- |
| [System audit](System-Audit.md) | Earlier cross-system audit, package measurements and remaining physical acceptance items. |
| [Flight software review](Flight-Software-Review.md) | Eight flight states, recorded events, estimation and software verification at the audited revision. A [printable report](../output/pdf/Atlas-Flight-Software-Review.pdf) is also available. |
| [Apogee and pressure review](Apogee-Pressure-Review.md) | Revisions to the handling of pressure and apogee that supersede the corresponding sections in the earlier report and exported references. |
| [Resilience audit](Resilience-Audit.md) | Failure-path changes, fault-injection evidence and remaining hardware acceptance work as of November 22, 2026. |
| [Recorder and ground-system review](Recorder-and-Ground-Review.md) | The passive data path from acquisition to recorded rows, dashboard and exporter. Read “Corrections and verification” before interpreting findings from the baseline revision. |
| [Roll integral-control simulation study](Roll-Integral-Study.md) | A workstation simulation and its assumptions. |

The [Word reference](../output/docx/Atlas-Flight-States-Estimation-and-Control.docx) has its own dated document source. The archives, printable reports and source patch under `output/` are stored artifacts. Local compiler products, test binaries and working packages go under the ignored `build/` directory. Local paths such as `build/*.log` cited by past audits belong to the work environment in which the audit ran. The schematic cited in the recorder review belongs to the separate `Atlas-Flight-Guidance-Computer` checkout. The [board mapping](../Core/BOARD.md) is available in this repository.
