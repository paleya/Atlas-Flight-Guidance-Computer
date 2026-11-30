"""Run the Windows release build against an inert two-role project, without a board."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "Tools"))
import firmware


def build(root, role, shell):
    command = [shell, "-NoProfile", "-NonInteractive", "-File", str(root / "Build.ps1"),
               "-Role", role, "-Python", sys.executable]
    result = subprocess.run(command, cwd=root, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if result.returncode:
        raise RuntimeError(result.stdout)
    manifest = root / "build/deploy" / role / "manifest.json"
    return firmware.review(manifest, role, root, require_current=True)


def exercise(root, shell):
    for relative in ("Build.ps1", "CMakePresets.json", "Core/arm.cmake", "Core/application.cmake",
                     "Core/Board/STM32H743XX_FLASH.ld", "Tools/firmware.py"):
        target = root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / relative, target)

    # Use the repository's stamp, linker options and objcopy rules. Link only the
    # generated data and a fixture that loops forever without touching peripherals.
    (root / "CMakeLists.txt").write_text("""\
cmake_minimum_required(VERSION 3.22)
project(Atlas LANGUAGES C ASM)
add_executable(Atlas)
add_library(stm32cubemx INTERFACE)
include(Core/application.cmake)
get_target_property(stamp_sources Atlas SOURCES)
list(FILTER stamp_sources INCLUDE REGEX "atlas_source_stamp[.]c$")
set_property(TARGET Atlas PROPERTY SOURCES fixture.c ${stamp_sources})
target_link_options(Atlas PRIVATE -nostdlib "LINKER:--undefined=fixture_name" "LINKER:--undefined=fixture_revision")
""", encoding="utf-8")
    source = root / "fixture.c"
    source.write_text("""\
#include <stdint.h>
void Reset_Handler(void) { for (;;) {} }
__attribute__((section(".isr_vector"), used))
const uintptr_t fixture_vectors[] = {0x24080000u, (uintptr_t)&Reset_Handler};
const char fixture_revision[] = "fixture-version-one";
#if ATLAS_GROUND
const char fixture_name[] = "Atlas Ground Station";
#else
const char fixture_name[] = "Atlas Flight Computer";
#endif
""", encoding="utf-8")
    flight = build(root, "flight", shell)
    ground = build(root, "ground", shell)
    assert flight["HexSha256"] != ground["HexSha256"]
    assert flight["ImageSourceSha256"] == ground["ImageSourceSha256"]

    # A restored timestamp must not allow a new stamp to vouch for a stale object.
    original = source.stat()
    source.write_bytes(source.read_bytes().replace(b"fixture-version-one", b"fixture-version-two"))
    os.utime(source, ns=(original.st_atime_ns, original.st_mtime_ns))
    revised = build(root, "ground", shell)
    binary = (root / "build/deploy/ground/atlas-ground.bin").read_bytes()
    assert b"fixture-version-two" in binary and b"fixture-version-one" not in binary
    assert revised["HexSha256"] != ground["HexSha256"]
    assert revised["ImageSourceSha256"] != flight["ImageSourceSha256"]
    old = firmware.review(root / "build/deploy/flight/manifest.json", "flight", root)
    assert old["SourceStatus"] == "Changed" and old["HexSha256"] == flight["HexSha256"]


if __name__ == "__main__":
    bundled = Path(os.environ.get("LOCALAPPDATA", ".")) / "stm32cube/bundles/gnu-tools-for-stm32"
    if not shutil.which("arm-none-eabi-gcc") and not any(bundled.glob("*/bin/arm-none-eabi-gcc.exe")):
        print("Arm GNU Toolchain unavailable. Skipping the cross-compiled release fixture.")
        sys.exit(77)
    shell = sys.argv[1] if len(sys.argv) > 1 else "pwsh"
    with TemporaryDirectory(prefix="atlas inert build ") as directory:
        exercise(Path(directory), shell)
    print("Both inert ARM packages retained their source fingerprints. A restored-timestamp edit rebuilt correctly.")
