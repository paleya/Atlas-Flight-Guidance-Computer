"""File operations for the offline Atlas desktop package manager."""
from dataclasses import dataclass
import errno
from itertools import count
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from types import MappingProxyType
import zipfile

import firmware
import project_build


def write_zip(destination, contents):
    """Publish only after every member has been written and its CRC verified."""
    with TemporaryDirectory(dir=destination.parent) as staging:
        candidate = Path(staging) / destination.name
        with zipfile.ZipFile(candidate, "w", compression=zipfile.ZIP_DEFLATED) as archive:
            for name, data in contents:
                archive.writestr(name, data)
        with zipfile.ZipFile(candidate) as archive:
            if archive.testzip() is not None:
                raise ValueError("ZIP archive CRC verification failed")
        candidate.replace(destination)


@dataclass(frozen=True)
class Package:
    manifest: dict
    files: MappingProxyType
    report: dict

    @property
    def name(self):
        return f"Atlas-{self.report['Role']}-{self.report['HexSha256'][:12]}"


def default_folder(root, role, kind):
    if kind == "project":
        return root
    if kind == "build":
        return root / "build/windows" / ("recorder" if role == "flight" else "ground")
    return root / "build/deploy" / role


def read_archive(path, role, directory):
    """Read just the four known files, even when opening a complete startup kit."""
    names = ["manifest.json", *(f"{firmware.STEMS[role]}.{ext}" for ext in ("elf", "bin", "hex"))]
    with zipfile.ZipFile(path) as archive:
        members = archive.infolist()
        prefixes = [prefix for prefix in ("", f"build/deploy/{role}/")
                    if any(info.filename == prefix + "manifest.json" for info in members)]
        if len(prefixes) != 1:
            raise ValueError(f"Expected one package manifest for {role} at the ZIP root or in build/deploy/{role}.")
        total = 0
        for name in names:
            matches = [entry for entry in members if entry.filename == prefixes[0] + name]
            if len(matches) != 1:
                raise ValueError(f"Expected one copy of {name} in the selected package. Check the board and ZIP.")
            entry = matches[0]
            total += entry.file_size
            if total > 128 * 1024 * 1024:
                raise ValueError("The selected ZIP members exceed 128 MiB. Review the original folder instead.")
            with archive.open(entry) as source, (directory / name).open("wb") as target:
                shutil.copyfileobj(source, target)


def load_package(root, role, kind, source):
    """Take ownership of verified bytes. A later rebuild cannot change an export."""
    if role not in firmware.STEMS:
        raise ValueError("Choose a board.")
    with TemporaryDirectory(prefix="atlas-package-review-") as temporary:
        staging = Path(temporary)
        manifest = source / "manifest.json"
        if kind == "zip":
            read_archive(source, role, staging)
            manifest = staging / "manifest.json"
        elif kind == "build" and not manifest.exists():
            missing = [f"{firmware.STEMS[role]}.{ext}" for ext in ("elf", "bin", "hex")
                       if not (source / f"{firmware.STEMS[role]}.{ext}").is_file()]
            if missing:
                raise ValueError(f"Missing {', '.join(missing)}. Choose the compiled files folder for this board.")
            manifest = firmware.package(role, source, staging / "package", source_root=root)
        elif kind == "project":
            manifest = project_build.build_project(source, role)
        elif kind not in ("folder", "build"):
            raise ValueError("Unknown package input.")
        if not manifest.is_file():
            raise ValueError("Missing manifest.json. Choose a package folder, or select Compiled files for raw build outputs.")
        info, contents = firmware.read_verified_package(manifest, role)
        report = firmware.describe_verified(info, root)
        return Package(info, MappingProxyType(contents), report)


def export_package(package, root, destination, kind, expected_hex="", require_current=False):
    """Publish the reviewed files only after rechecking the operator's selections."""
    firmware.describe_verified(package.manifest, root, expected_hex.strip() or None, require_current)
    if kind == "zip":
        if destination.suffix.lower() != ".zip":
            raise ValueError("Choose a file with the .zip extension.")
        write_zip(destination, package.files.items())
        return destination
    if kind != "folder":
        raise ValueError("Unknown export format.")
    # Publish the whole directory at once. Repeated exports get separate folders.
    with TemporaryDirectory(prefix=".atlas-package-", dir=destination) as temporary:
        staged = Path(temporary) / "package"
        staged.mkdir()
        for name, data in package.files.items():
            (staged / name).write_bytes(data)
        for index in count(1):
            name = package.name if index == 1 else f"{package.name} ({index})"
            target = destination / name
            if target.exists():
                continue
            try:
                return staged.rename(target)
            except OSError as error:
                if error.errno not in (errno.EEXIST, errno.ENOTEMPTY):
                    raise
