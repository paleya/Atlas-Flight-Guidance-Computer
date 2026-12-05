"""Build the standalone laptop dashboard and verify the deployed files."""
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory

from firmware import package_writer, publish_package

ROOT = Path(__file__).resolve().parents[1]
INVENTORY = "dashboard-assets.txt"
HASHES = "dashboard-sha256.json"


def dashboard_files(source):
    assets = (source / INVENTORY).read_text(encoding="utf-8").splitlines()
    if any(not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*", name) for name in assets):
        raise ValueError(f"Invalid public asset filename in {INVENTORY}")
    names = ["Start.cmd", "serve.py", *assets, INVENTORY]
    if len({name.casefold() for name in [*names, HASHES]}) != len(names) + 1:
        raise ValueError(f"Duplicate or reserved filename in {INVENTORY}")
    return names


def build_dashboard(source, destination):
    names = dashboard_files(source)
    snapshot = {name: (source / name).read_bytes() for name in names}
    sums = {name: hashlib.sha256(data).hexdigest() for name, data in snapshot.items()}
    snapshot[HASHES] = (json.dumps(sums, indent=2, sort_keys=True) + "\n").encode("utf-8")
    node = shutil.which("node")
    if not node:
        raise RuntimeError("Install Node.js to check dashboard modules during the build.")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".dashboard-build-", dir=destination.parent) as directory:
        staged = Path(directory)
        for name, data in snapshot.items():
            (staged / name).write_bytes(data)
        compile(snapshot["serve.py"], "serve.py", "exec")
        for name in names:
            if name.endswith(".mjs"):
                subprocess.run([node, "--check", str(staged / name)], check=True)

        with package_writer(destination):
            if dashboard_files(source) != names or any((source / name).read_bytes() != snapshot[name] for name in names):
                raise RuntimeError("Dashboard sources changed during the build. Run the build again.")
            destination.mkdir(exist_ok=True)
            publish_package(staged, destination, list(snapshot))
            for name, data in snapshot.items():
                if (destination / name).read_bytes() != data:
                    raise OSError(f"Deployed dashboard file failed verification: {name}")
    return len(names)


if __name__ == "__main__":
    output = ROOT / "build" / "usb-dfu" / "deploy" / "Ground Station"
    count = build_dashboard(ROOT / "Ground Station", output)
    print(f"Built and verified {count} dashboard files in {output}")
