"""Build the read-only sensor snapshot evaluator as a Cortex-M7 relocatable object."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

from firmware import package_writer, publish_package


ROOT = Path(__file__).resolve().parents[1]
SOURCES = ("Sensors/sensor_query.c", "Sensors/diagnostics.c", "Sensors/stationary.c", "Core/record.c")
PUBLIC_HEADERS = ("Sensors/sensor_query.h", "Core/record.h")
HEADERS = (*PUBLIC_HEADERS, "Sensors/diagnostics.h", "Sensors/stationary.h")
PUBLIC = ("sensor_query_kind", "sensor_query_result")
TARGET = ("-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard")
OBJECT = "atlas-sensor-diagnostics.o"


def output(command):
    return subprocess.check_output(command, text=True).strip()


def build(gcc, destination):
    tool = shutil.which(gcc)
    if not tool:
        raise ValueError("Specify an Arm GNU compiler with --gcc or put arm-none-eabi-gcc on PATH.")
    compiler = Path(tool).absolute()

    def companion(name):
        return compiler.with_name("arm-none-eabi-" + name + compiler.suffix)

    snapshot = {name: (ROOT / name).read_bytes() for name in (*SOURCES, *HEADERS)}
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent, prefix=".sensor-diagnostics-") as directory:
        work = Path(directory)
        for name, data in snapshot.items():
            path = work / name
            path.parent.mkdir(exist_ok=True)
            path.write_bytes(data)
        objects = []
        for name in SOURCES:
            obj = Path(name).stem + ".o"
            subprocess.run([compiler, *TARGET, "-Os", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                            "-ffunction-sections", "-fdata-sections", "-ICore", "-ISensors",
                            "-c", name, "-o", obj], cwd=work, check=True)
            objects.append(obj)
        # Keep just the evaluator and the pure helpers it calls. Localize the helpers
        # so the object can coexist with a consumer's existing record utilities.
        roots = ["-Wl,--undefined=" + name for name in PUBLIC]
        subprocess.run([compiler, *TARGET, "-nostdlib", "-r", "-Wl,--gc-sections", *roots,
                        *objects, "-o", "combined.o"], cwd=work, check=True)
        keep = ["--keep-global-symbol=" + name for name in PUBLIC]
        subprocess.run([companion("objcopy"), "--strip-unneeded", *keep, "combined.o", OBJECT],
                       cwd=work, check=True)
        obj = work / OBJECT
        abi = output([companion("readelf"), "-hA", obj])
        symbols = output([companion("nm"), "-g", "--defined-only", "--format=posix", obj])
        exports = sorted(row.split()[0] for row in symbols.splitlines())
        undefined = output([companion("nm"), "-u", obj])
        if exports != sorted(PUBLIC) or undefined:
            raise ValueError(f"Unexpected diagnostics symbols: exports={exports}, unresolved={undefined!r}")
        if not all(tag in abi for tag in ("REL (Relocatable file)", "v7E-M", "VFP registers")):
            raise ValueError("Expected a relocatable ARMv7E-M hard-float diagnostics object.")
        for name in PUBLIC_HEADERS:
            (work / Path(name).name).write_bytes(snapshot[name])
        files = [OBJECT, *(Path(name).name for name in PUBLIC_HEADERS)]
        manifest = {
            "component": "read-only sensor snapshot diagnostics",
            "format": "ELF32 relocatable object", "target_flags": list(TARGET), "exports": exports,
            "compiler": output([compiler, "--version"]).splitlines()[0],
            "source_sha256": {name: hashlib.sha256(data).hexdigest() for name, data in snapshot.items()},
            "file_sha256": {name: hashlib.sha256((work / name).read_bytes()).hexdigest() for name in files},
        }
        (work / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        with package_writer(destination):
            if any((ROOT / name).read_bytes() != data for name, data in snapshot.items()):
                raise RuntimeError("Sensor diagnostics sources changed during compilation.")
            destination.mkdir(exist_ok=True)
            publish_package(work, destination, files + ["manifest.json"])
            delivered = json.loads((destination / "manifest.json").read_bytes())
            if delivered != manifest or any(
                hashlib.sha256((destination / name).read_bytes()).hexdigest() != digest
                for name, digest in manifest["file_sha256"].items()
            ):
                raise OSError("Deployed sensor diagnostics package failed verification.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gcc", default="arm-none-eabi-gcc")
    parser.add_argument("--output-dir", type=Path,
                        default=ROOT / "build" / "usb-dfu" / "deploy" / "sensor-diagnostics")
    args = parser.parse_args()
    build(args.gcc, args.output_dir)
    print(f"Verified Cortex-M7 sensor diagnostics in {args.output_dir}")
