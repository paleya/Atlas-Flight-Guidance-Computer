"""Validate and package STM32H743 Atlas images. Standard library; no device I/O."""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
from tempfile import TemporaryDirectory, mkdtemp

FLASH = 0x08000000
FLASH_END = FLASH + 1024 * 1024  # Current application must fit bank 1.
RAM = 0x24000000
RAM_END = RAM + 512 * 1024
PRODUCTS = {"flight": b"Atlas Flight Computer\0", "ground": b"Atlas Ground Station\0"}
STEMS = {"flight": "atlas-recorder", "ground": "atlas-ground"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_hex(contents):
    memory, upper, ended = {}, 0, False
    for line in contents.decode("ascii").splitlines():
        require(line.startswith(":") and not ended, "Invalid HEX record or data after EOF")
        row = bytes.fromhex(line[1:])
        require(len(row) >= 5 and row[0] + 5 == len(row) and sum(row) % 256 == 0,
                "HEX length/checksum mismatch")
        count, address, kind = row[0], int.from_bytes(row[1:3], "big"), row[3]
        data = row[4:-1]
        if kind == 0:
            start = upper + address
            require(FLASH <= start and start + count <= FLASH_END, "HEX writes outside flash bank 1")
            for offset, byte in enumerate(data):
                require(start + offset not in memory, "Overlapping HEX records")
                memory[start + offset] = byte
        elif kind == 1:
            require(count == 0 and address == 0, "Invalid HEX EOF")
            ended = True
        elif kind == 4:
            require(count == 2 and address == 0, "Invalid HEX address extension")
            upper = int.from_bytes(data, "big") << 16
        elif kind == 5:
            require(count == 4 and address == 0, "Invalid HEX start address")
            require(FLASH <= (int.from_bytes(data, "big") & ~1) < FLASH_END, "HEX entry outside flash")
        else:
            raise ValueError(f"Unsupported HEX record type {kind}")
    require(ended and memory and min(memory) == FLASH, "HEX lacks EOF or flash vector table")
    result = bytearray(max(memory) - FLASH + 1)
    for address, byte in memory.items():
        result[address - FLASH] = byte
    return bytes(result), memory.keys()


def required_flash_ranges(raw, section_table, segments):
    offset, size, count = section_table
    if offset == count == 0:
        return [(flash, flash + length) for _, _, flash, length in segments]
    require(offset >= 52 and size == 40 and count and offset + size * count <= len(raw),
            "Invalid ELF section table")
    ranges = []
    for i in range(count):
        _, kind, flags, address, start, length = struct.unpack_from("<IIIIII", raw, offset + size * i)
        if not flags & 2 or kind == 8 or not length:  # Ignore non-allocated and NOBITS sections.
            continue
        for segment_start, runtime, flash, segment_length in segments:
            delta = start - segment_start
            if 0 <= delta <= segment_length - length and address == runtime + delta:
                ranges.append((flash + delta, flash + delta + length))
                break
        else:
            raise ValueError("File-backed ELF section is outside load segments")
    return ranges


def inspect(elf, binary, hexfile, role):
    return inspect_images(elf.read_bytes(), binary.read_bytes(), hexfile.read_bytes(), role)


def inspect_images(raw, blob, hex_data, role):
    require(len(raw) >= 52 and raw[:7] == b"\x7fELF\x01\x01\x01", "Expected little-endian ELF32")
    fields = struct.unpack_from("<HHIIIIIHHHHHH", raw, 16)
    kind, machine, version, entry, phoff, shoff, flags, _, phsize, phcount, shsize, shcount, _ = fields
    require(kind == 2 and machine == 40 and version == 1 and flags & 0x400,
            "Expected executable ARM hard-float ELF")
    require(phsize == 32 and phcount and phoff + phcount * phsize <= len(raw), "Invalid ELF load table")
    require(8 <= len(blob) <= FLASH_END - FLASH, "Binary size exceeds flash bank 1")
    sp, reset = struct.unpack_from("<II", blob)
    require(RAM < sp <= RAM_END and sp % 8 == 0, "Initial stack is not aligned in AXI SRAM")
    require(reset & 1 and FLASH <= (reset & ~1) < FLASH + len(blob), "Invalid Thumb reset vector")
    require((entry & ~1) == (reset & ~1), "ELF entry and reset vector disagree")
    require(PRODUCTS[role] in blob, f"Image does not identify as {role}")
    require(all(v not in blob for k, v in PRODUCTS.items() if k != role), "Conflicting image roles")
    image, covered, ram_end = bytearray(len(blob)), set(), RAM
    segments = []
    executable_reset = False
    for i in range(phcount):
        ptype, offset, vaddr, paddr, filesz, memsz, permissions, _ = struct.unpack_from("<IIIIIIII", raw, phoff + 32*i)
        if ptype != 1:
            continue
        require(filesz <= memsz and offset + filesz <= len(raw), "Truncated ELF load segment")
        if memsz:
            if RAM <= vaddr < RAM_END:
                require(vaddr + memsz <= RAM_END, "ELF exceeds AXI SRAM")
                ram_end = max(ram_end, vaddr + memsz)
            else:
                require(FLASH <= vaddr and vaddr + memsz <= FLASH_END, "Unexpected ELF runtime address")
        if filesz:
            require(FLASH <= paddr and paddr + filesz <= FLASH + len(blob), "ELF load outside image")
            segments.append((offset, vaddr, paddr, filesz))
            start = paddr - FLASH
            require(not any(j in covered for j in range(start, start + filesz)), "Overlapping ELF load segments")
            covered.update(range(start, start + filesz))
            image[start:start + filesz] = raw[offset:offset + filesz]
            if permissions & 1 and vaddr == paddr and vaddr <= (reset & ~1) < vaddr + filesz:
                executable_reset = True
    require(all(i in covered for i in range(8)), "ELF lacks flash vector table")
    require(executable_reset, "Reset vector is not in an executable flash load segment")
    require(bytes(image) == blob, "ELF and binary contents differ")
    hex_image, hex_addresses = read_hex(hex_data)
    require(hex_image == blob, "HEX and binary contents differ")
    required = required_flash_ranges(raw, (shoff, shsize, shcount), segments)
    required.append((FLASH, FLASH + 8))
    require(all(address in hex_addresses for start, end in required for address in range(start, end)),
            "HEX omits bytes required by the ELF load image")
    return {"flash_base": f"0x{FLASH:08X}", "flash_bytes": len(blob),
            "initial_stack": f"0x{sp:08X}", "reset_vector": f"0x{reset:08X}",
            "axi_ram_reserved_bytes": ram_end - RAM}


def digest(contents):
    return hashlib.sha256(contents).hexdigest()


@contextmanager
def package_writer(destination):
    lock_path = destination.parent / f".{destination.name}.lock"
    with lock_path.open("a+b") as lock:
        lock.seek(0)
        if os.name == "nt":
            import msvcrt

            msvcrt.locking(lock.fileno(), msvcrt.LK_LOCK, 1)
        else:
            import fcntl

            fcntl.flock(lock, fcntl.LOCK_EX)
        yield


def publish_package(staged, destination, names):
    backup = Path(mkdtemp(prefix=f".{destination.name}-previous-", dir=destination.parent))
    retain_backup = False
    try:
        previous = set()
        for name in names:
            existing = destination / name
            if existing.exists():
                shutil.copyfile(existing, backup / name)
                previous.add(name)
        attempted = []
        try:
            # The manifest is the last member, so any reader sees either a verified
            # snapshot or a checksum failure while the artifacts are changing.
            for name in names:
                attempted.append(name)
                (staged / name).replace(destination / name)
        except (OSError, KeyboardInterrupt):
            try:
                for name in reversed(attempted):
                    if (staged / name).exists():
                        continue  # The replacement did not consume this file.
                    if name in previous:
                        (backup / name).replace(destination / name)
                    else:
                        (destination / name).unlink()
            except (OSError, KeyboardInterrupt) as rollback_error:
                retain_backup = True
                raise OSError(f"Package rollback failed. Remaining previous files are at {backup}") from rollback_error
            raise
    finally:
        if not retain_backup:
            shutil.rmtree(backup)


def package(role, build_dir, output_dir):
    stem = STEMS[role]
    output_dir.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=f".{output_dir.name}-", dir=output_dir.parent) as staging:
        staged = Path(staging)
        inputs = [staged / f"{stem}.{ext}" for ext in ("elf", "bin", "hex")]
        for path in inputs:
            shutil.copyfile(build_dir / path.name, path)
        info = inspect(*inputs, role)
        manifest = {"schema": 1, "role": role, "target": "STM32H743ZIT6", "silicon": "revision V (480 MHz)",
                    "created_utc": datetime.now(timezone.utc).isoformat(), "verified_offline": True,
                    "hardware_verified": False, **info,
                    "files": {p.suffix[1:]: {"name": p.name, "sha256": digest(p.read_bytes())} for p in inputs}}
        dest = staged / "manifest.json"
        dest.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        verify(dest, role)
        with package_writer(output_dir):
            publish_package(staged, output_dir, [p.name for p in inputs] + [dest.name])
        return output_dir / dest.name


def verify(path, role):
    manifest, _ = read_verified_package(path, role)
    return manifest


def read_verified_package(path, role):
    """Return the manifest and exact file bytes validated against it."""
    manifest_bytes = path.read_bytes()
    m = json.loads(manifest_bytes.decode("utf-8"))
    require(isinstance(m, dict), "Manifest must be a JSON object")
    require(m.get("schema") == 1 and m.get("role") == role and m.get("target") == "STM32H743ZIT6",
            "Manifest schema, target or role mismatch")
    contents = {path.name: manifest_bytes}
    inputs = []
    require(isinstance(m.get("files"), dict), "Manifest files must be an object")
    for ext in ("elf", "bin", "hex"):
        f = m["files"].get(ext)
        require(isinstance(f, dict), f"Manifest {ext} entry must be an object")
        require(f.get("name") == f"{STEMS[role]}.{ext}", "Unexpected package filename")
        p = path.parent / f["name"]
        data = p.read_bytes()
        require(digest(data) == f.get("sha256"), f"SHA-256 mismatch: {p.name}")
        contents[p.name] = data
        inputs.append(data)
    info = inspect_images(*inputs, role)
    require(all(m.get(k) == v for k, v in info.items()), "Manifest memory layout differs from image")
    require(m.get("verified_offline") is True, "Manifest lacks completed offline validation")
    return m, contents


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    build = commands.add_parser("package")
    build.add_argument("--role", choices=PRODUCTS, required=True)
    build.add_argument("--build-dir", type=Path, required=True)
    build.add_argument("--output-dir", type=Path, required=True)
    check = commands.add_parser("verify")
    check.add_argument("manifest", type=Path)
    check.add_argument("--role", choices=PRODUCTS, required=True)
    args = parser.parse_args()
    try:
        if args.command == "package":
            path = package(args.role, args.build_dir, args.output_dir)
        else:
            path = args.manifest
            verify(path, args.role)
        print(f"Verified {args.role} package: {path.resolve()}")
    except (ValueError, OSError, KeyError, struct.error) as error:
        parser.exit(1, f"Firmware validation failed: {error}\n")


if __name__ == "__main__":
    main()
