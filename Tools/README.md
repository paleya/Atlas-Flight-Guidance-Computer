# Desktop tools and release files

The Windows Package Manager opens a board package, checks its contents, and lets you save the reviewed files. The startup kit combines packages for both boards with the laptop dashboard and manuals. For dashboard code, start in [Ground Station](<../Ground Station/>). For the Package Manager's user interface, start in [package_manager.py](package_manager.py).

## Try an offline package review

On Windows, double-click **Atlas Package Manager** in the repository root. If the executable is missing, the shortcut extracts the bundled Windows x64 ZIP before opening the app. To run the current source directly, use Python 3.10 or newer with Tk.

```powershell
python Tools/package_manager.py
```

Choose **Ground station** under **Board**, select **Package ZIP**, and browse to [output/Atlas-Startup-Kit.zip](../output/Atlas-Startup-Kit.zip). The app shows the selected role, its four filenames and the HEX digest. The kit's November 22 images show **Unrecorded** because their manifests and images predate source tracking. This exercise works on a fresh checkout with no compiler or connected board.

## Trace a review through the code

| Where | What happens |
| --- | --- |
| [package_manager.py](package_manager.py) | `PackageManager` owns the selected project, board, input and last reviewed package. A worker does file I/O while Tk handles input and displays the result. |
| [package_files.py](package_files.py) | `load_package` accepts a package folder, a folder of compiled files or a ZIP. For a ZIP it reads just the manifest and three named files for the selected role. For raw build files it stages a manifest. If one already exists, it checks that manifest. |
| [firmware.py](firmware.py) | `read_verified_package` checks the target, role, filenames, digests and agreement among the ELF (linked program), BIN (raw bytes) and HEX (addressed bytes). It returns the manifest and the exact bytes it checked. The command-line `verify` and `review` use the same verifier. |
| [package_files.py](package_files.py) | `export_package` uses the captured bytes. A later rebuild can replace the input files while the reviewed copy stays available. The ZIP writer checks the staged archive before replacing the destination. |
| [usb_dialog.py](usb_dialog.py), [usb_upload.py](usb_upload.py), [windows_usb.py](windows_usb.py) | These own the optional device dialog, programmer integration and Windows device discovery. The desktop tests exercise the interactions with simulated devices. |

The **HEX SHA-256** identifies one exact file. **Source status** compares the fingerprint embedded in the image to selected firmware and build inputs in the project folder, including local edits. An edit to dashboard JavaScript or Markdown leaves this fingerprint unchanged. The source status meanings and examples are in the [Package Manager manual](../Docs/Firmware-Updates.md#match-a-package-to-your-work).

## Find the source of a release file

| File or folder | Inputs and owner |
| --- | --- |
| `build/deploy/flight/`, `build/deploy/ground/` | [Build.ps1](../Build.ps1) calls the verifier and packager after the embedded build. Each directory holds one role's manifest and three image formats. The `recorder` CMake preset produces `atlas-recorder.*` for the `flight` package. [Flash.ps1](../Flash.ps1) is the separate device-maintenance entry point. |
| `output/pdf/` startup and update guides | [render_startup_guides.py](render_startup_guides.py) reads the two startup Markdown guides and the firmware update manual in [Docs](../Docs/). It requires ReportLab. To refresh only the desktop manual, run `python Tools/render_startup_guides.py Firmware-Updates`. |
| `output/Atlas-Package-Manager/` and the [Windows x64 ZIP](../output/Atlas-Package-Manager-Windows-x64.zip) | [Atlas-Package-Manager.spec](Atlas-Package-Manager.spec) bundles the desktop app, [icon](atlas-package.ico), generated firmware-update PDF and runtime notices. Use an x86-64 Python interpreter on Windows with Tk and PyInstaller 6 installed. Run `python -m PyInstaller --workpath build/desktop --distpath output Tools/Atlas-Package-Manager.spec` to produce the app folder and ZIP. |
| [Atlas startup kit](../output/Atlas-Startup-Kit.zip) | [package_startup_kit.py](package_startup_kit.py) assembles two existing, verified role packages, the desktop ZIP, selected manuals and reviews, dashboard assets, the synthetic CSV, maintenance files and third-party notices. Its explicit file list is where to add a new dashboard module for kit distribution. The checked-in November 22 kit predates inclusion of the desktop ZIP and firmware-update manual. |
| `output/docx/` reference | [create_flight_reference.py](create_flight_reference.py) contains the dated reference text and tables. Running it with `python-docx` generates the Word document and writes source hashes to `build/flight-reference-qa/source-manifest.json`. A later source edit requires an editorial review of the text. |

To refresh the manuals, run `python Tools/render_startup_guides.py` from the repository root. If the firmware-update manual changed, rebuild the desktop bundle so the app includes the new PDF. Once both role packages, the manuals and the desktop ZIP are ready, `python Tools/package_startup_kit.py` assembles the startup kit from those files.

## Check a change on your laptop

Run these from the repository root. They create temporary fixtures and work with the standard Python library. The desktop suite also exercises the actual widgets when Tk and a display are available. The kit test reads the checked-in release archives and assembles its test kit in a temporary directory.

```powershell
python -B Tests/test_firmware.py
python -B Tests/test_package_manager.py
python -B Tests/test_startup_kit.py
```

The first suite checks image consistency, source tracking and preservation of the previous package after a failed rebuild. The second follows review through export, reopens the saved bytes and exercises the simulated device integration. The third checks interrupted ZIP publication and proves that the kit contains the bytes originally reviewed. The Windows host suite also registers the [offline PowerShell checks](../Tests/test_flash.ps1) and a [cross-build fixture](../Tests/test_update_build.py) for two inert test programs when PowerShell is available. The fixture skips when the Arm toolchain is missing.
