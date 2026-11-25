"""Bundle validated prebuilt images, uploader, dashboard and startup guides."""
from pathlib import Path
from tempfile import TemporaryDirectory
import zipfile

from firmware import read_verified_package

ROOT = Path(__file__).resolve().parents[1]


def write_kit(destination, contents):
    """Publish the archive only after every member has been written and checked."""
    with TemporaryDirectory(dir=destination.parent) as staging:
        candidate = Path(staging) / destination.name
        with zipfile.ZipFile(candidate, "w", compression=zipfile.ZIP_DEFLATED) as archive:
            for name, data in contents:
                archive.writestr(name, data)
        with zipfile.ZipFile(candidate) as archive:
            if archive.testzip() is not None:
                raise ValueError("Startup kit CRC verification failed")
        candidate.replace(destination)


def main():
    files = [ROOT / "Flash.ps1", ROOT / "Tools/firmware.py", ROOT / "Docs/System-Audit.md",
             ROOT / "Docs/Apogee-Pressure-Review.md", ROOT / "Docs/Resilience-Audit.md"]
    deployment = []
    for role in ("flight", "ground"):
        manifest = ROOT / "build/deploy" / role / "manifest.json"
        _, verified = read_verified_package(manifest, role)
        deployment.extend(((manifest.parent / name).relative_to(ROOT).as_posix(), data)
                          for name, data in verified.items())
    for stem in ("Flight-Computer-Startup", "Ground-Station-Startup"):
        files.extend((ROOT / "Docs" / f"{stem}.md", ROOT / "output/pdf" / f"{stem}.pdf"))
    for name in ("Start.cmd", "serve.py", "index.html", "station.css", "station.mjs", "protocol.mjs",
                 "plots.mjs", "body-axes.mjs", "ascent-review.mjs", "onboard.mjs"):
        files.append(ROOT / "Ground Station" / name)
    files.append(ROOT / "Tests/synthetic-bench.csv")
    files.extend(ROOT / name for name in (
        "Sensors/BNO085/SH2/NOTICE.txt", "Sensors/BNO085/SH2/LICENSE.txt",
        "Core/Board/Middlewares/Third_Party/FreeRTOS/Source/LICENSE",
        "Core/Board/Middlewares/ST/STM32_USB_Device_Library/LICENSE.txt",
        "Core/Board/Drivers/STM32H7xx_HAL_Driver/LICENSE.txt",
        "Core/Board/Drivers/CMSIS/LICENSE.txt",
        "Core/Board/Drivers/CMSIS/Device/ST/STM32H7xx/LICENSE.txt",
        "Logging/FatFs/ff.h"))  # FatFs includes its notice in the header.
    destination = ROOT / "output/Atlas-Startup-Kit.zip"
    # Read everything before replacing an existing kit, so a missing guide/asset fails early.
    contents = [(p.relative_to(ROOT).as_posix(), p.read_bytes()) for p in files]
    readme = """ATLAS STARTUP KIT - 22 November 2026

Extract the ZIP before use. Start with output/pdf/Flight-Computer-Startup.pdf
and output/pdf/Ground-Station-Startup.pdf. Both target STM32H743ZIT6 revision V.

PREBUILT INSTALLATION
Use STM32CubeProgrammer with the matching build/deploy/flight or ground HEX.
Or install Python 3.10+ and run Flash.ps1 from this extracted root; the role and
device/probe serial are required. -WhatIf validates without device contact.
Example: .\\Flash.ps1 -Role ground -Serial YOUR_STLINK_SERIAL -WhatIf
For USB DFU add -Transport dfu, using the DFU serial rather than an ST-LINK serial.
Read the guides for BOOT0, power, custom debug-header and verification steps.
If Windows blocks PowerShell scripts, use the CubeProgrammer GUI with the HEX;
that route does not require changing an execution policy.

DASHBOARD
With Python 3 installed, run Ground Station/Start.cmd and use Chrome or Edge.
Connect the laptop to the ground Atlas. Tests/synthetic-bench.csv is demo data.
The Hardware-in-the-loop roll test panel accepts virtual airspeed/altitude while
using real IMU feedback and real PWM3-6 outputs. Read the final HIL section of
each guide first; choose measured servo directions and keep deployment disconnected.

This kit contains prebuilt firmware, not the complete source/toolchain.
Build.ps1 and source-calibration changes described in the guides require the
full Atlas repository. No firmware is uploaded by opening the kit or dashboard.
The manifests validate image integrity; they are not signed authentication.
Bundled third-party notices retain their original Sensors/Core/Logging paths.

SOFTWARE VERIFIED; HARDWARE COMMISSIONING STILL REQUIRED
Read Docs/Resilience-Audit.md for the latest failure-path changes and limits.
Reset returns to Calibration with deployment disarmed; flight state is not restored.
HIL permits at most 32 successful sessions per boot. Old queued operator commands
expire, and a stalled browser write disconnects rather than building a backlog.
Read Docs/System-Audit.md for audit findings, test evidence and remaining checks.
Read Docs/Apogee-Pressure-Review.md for current apogee confirmation, pressure
quarantine and confirmation-delay limits. It supersedes earlier flight-reference
pressure/apogee descriptions. Software exclusion is not supersonic hardware qualification.
No physical board was programmed or boot-tested during kit preparation.
Flight and HIL share the approved mirrored CFD model for negative commands.
Autonomous roll remains neutral pending measured servo directions.
Manual servo/deployment functions are real outputs, subject to firmware gating.
"""
    write_kit(destination, [("START-HERE.txt", readme), *deployment, *contents])
    print(f"Verified kit: {destination} ({destination.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
