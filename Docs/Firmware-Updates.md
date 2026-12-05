# Atlas Package Manager

Open `output/Atlas-Package-Manager` in this project and double-click **Atlas-Package-Manager.exe**. On a fresh checkout or another Windows x64 PC, use **Extract All** on `Atlas-Package-Manager-Windows-x64.zip` in `output`. Open the executable inside the extracted folder. Keep it together with its `_internal` folder, which contains the runtime and this manual.

The app reviews compiled firmware, saves packages, and uploads them to a local Atlas board over USB-C. Packaging works offline. USB uploads use STM32CubeProgrammer and its Windows DFU driver.

## Make a package

1. Select **Flight computer** or **Ground station** under **Board**. Ground station means the radio/USB board. For laptop dashboard edits, launch `Ground Station/Start.cmd` from the updated checkout and refresh the browser.

2. Select an **Input**. The app fills in the usual project path. Use **Browse…** for files stored elsewhere. If the app is outside the project, use **Change…** beside **Project folder** to choose the checkout for source comparison.

| Input | What to select |
| --- | --- |
| **Package folder** | A published folder containing `manifest.json`, ELF, BIN and HEX. The project default is `build/deploy/flight` or `build/deploy/ground`. |
| **Compiled files** | The folder with the board's existing ELF, BIN and HEX. Flight files are under `build/windows/recorder` and ground files under `build/windows/ground`. The app validates the three formats and creates a manifest. If one already exists, it checks that manifest. |
| **Package ZIP** | A previously saved board ZIP or an Atlas startup kit. For a startup kit, select the board you want to review. |

3. Look for **package verified** beside the selected board name. Review the source status and the four filenames. If files changed while the window was open, select **Review again** to load the new bytes.

4. Select **Save ZIP…** and choose a filename, or select **Save folder…** and choose a parent directory. The folder name includes the board role and the first 12 characters of its HEX digest. **Open saved folder** takes you to the result.

To install the reviewed package directly, choose **Upload over USB-C…**. Saving and uploading both use the bytes captured during review, even if a later build replaces the files on disk.

<!-- pagebreak -->

# Upload over USB-C

Install STM32CubeProgrammer with its USB DFU driver on the Windows PC. Version 2.23 supports selecting a DFU device by serial. The app finds the standard installation or one on PATH. For a custom installation, use **Locate programmer…** to select `STM32_Programmer_CLI.exe`. [STM32CubeProgrammer download](https://www.st.com/en/development-tools/stm32cubeprog.html)

1. Apply the board's normal bench power and connect it to the PC using a USB-C **data** cable. Close the dashboard's serial connection or any terminal using the board. For a flight board, follow the bench preparation in the flight computer startup guide.

2. Review the package for **Flight computer** or **Ground station**. Check the source status and HEX digest, then choose **Upload over USB-C…**. A package folder, compiled files or a ZIP can all be uploaded directly.

3. Select the physical board in **USB board**. Running Atlas firmware shows its role, COM port and USB serial. A board already in factory update mode shows **STM32 bootloader (DFU)** and its serial. In that mode, confirm the role from the board's physical label.

4. Choose **Upload and verify**. The app requests update mode on the selected COM port when needed. Keep the cable and main power connected while it identifies the bootloader, writes the reviewed HEX and verifies the flash. The window shows the programmer output.

5. Wait for **Write verified** and record the DFU serial and HEX digest. Return BOOT0 low if you raised it for factory DFU. Cycle the board's main power with USB connected. Reopen the upload window to check for the expected Atlas role on a COM port.

## If the board does not upload

| What you see | What to do |
| --- | --- |
| No board listed | Check main power and the USB data cable. The list refreshes automatically. For first installation or older firmware, use the board's startup guide to enter factory DFU, then select its serial here. |
| Wrong role or busy COM port | Choose the package that matches the connected board and release its COM port in the dashboard or terminal. |
| Bootloader not found | Check the DFU driver. Use **Refresh** after the device appears. If Windows reports a different identity, select the bootloader by its physical board and serial. |
| Upload unverified | Keep the programmer output. The installed image is unknown. Restore the connection, identify the board in DFU mode and repeat the upload to obtain a verified write. |

<!-- pagebreak -->

# Match a package to your work

Package verification checks the board role, target, memory layout, checksums and agreement between the three image formats. Source status answers a separate question about the revision used to produce those files.

| Source status | What it tells you |
| --- | --- |
| **Match** | The fingerprint embedded in the image matches the firmware and build inputs in the selected project. Local, uncommitted edits count. |
| **Changed** | At least one covered input differs. For today's edits, review the output of a fresh build for the affected board. |
| **Unrecorded** | The image has no source fingerprint. An archived HEX digest can establish that it is a particular release. Its relationship to today's checkout is unknown. |
| **NoCheckout** | The image has a fingerprint. Choose the full Atlas source folder with **Change…** to compare it. An extracted startup kit contains only part of the project. |

## Compare an exact release

Use **Copy** beside **HEX SHA-256** and store the full digest with the role in your release record. To check another copy, paste the recorded digest into **Expected (optional)**. The app enables saving and uploading when the full 64-character value matches. Clear the field when you finish checking that release.

For current development work, select **Require a match to the current source before saving or uploading**. The app checks the source again when you save or write the board. The fingerprint covers the repository's native firmware and build inputs. Dashboard files, tests, documentation and external compilers are outside its scope. Two builds of the same source can have different HEX digests.

## If a review or save fails

| What you see | What to do |
| --- | --- |
| Missing file or role mismatch | Check **Board**, **Input** and **Input path**. Keep all three image files and the published manifest together. Use **Review again** after restoring a complete set. |
| Checksum error or expected digest differs | Check your trusted release record and the selected files. A different valid package for the same board can have a different HEX digest. |
| Source match required | Check the project folder. For an intentional archived release, use its recorded HEX digest. The existing November 22 startup ZIP predates source tracking and the servo mounting update. |
| Export failed | Read the message at the bottom of the window. Choose a writable destination with enough space. Opening **Save folder…** again creates a separately named folder. |

<!-- pagebreak -->

# Firmware builds and board updates

The desktop app works on compiled files. An edit to firmware source takes effect in a package after a build of the affected role. The examples on this page use PowerShell 7 from the project folder.

## Produce fresh build files

Set the role to `'ground'` or `'flight'`. If a change affects shared firmware, build each role. The Windows build uses Python 3.10 or newer, CMake 3.22 or newer, MinGW Make and the Arm GNU toolchain.

```powershell
$role = 'ground'
.\Build.ps1 -Role $role
```

A release build recompiles the selected role and verifies its source identity before publishing to `build/deploy`. After a successful build, choose **Package folder** and **Review again** in the app. If the build failed, the previous valid package can still be present.

## Command-line uploader

`Flash.ps1` accepts the same board role and a package folder. A ZIP can be opened in the app and saved as a folder. The uploader can use a recorded HEX digest and require a current source match. This example reviews a package, then previews the programmer request using a placeholder serial.

```powershell
$review = .\Flash.ps1 -Check -Role $role -RequireCurrentSource
.\Flash.ps1 -Role $role -Serial TESTONLY -ExpectedHexSha256 $review.HexSha256 -WhatIf
Get-Help .\Flash.ps1 -Full
```

Supply `-Package` with the full folder path to select an archived package. Both boards use the STM32H743ZIT6. A serial identifies the selected interface. Confirm the physical board separately. Record programmer verification and application boot against the board and HEX digest. If the programmer fails or communication is interrupted, keep the output and exit code and mark the installed image as unknown.

## Software verification

```powershell
.\Build.ps1 -Role host
```

The Windows host suite exercises package integrity, source checks, the desktop workflow and programmer handoff with test files. With the Arm toolchain installed, it also builds inert images for both roles. The native compiler and Node.js 20 or newer are used by the wider host suite.
