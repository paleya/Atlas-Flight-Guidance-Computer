"""Exercise deployment rejection paths without any connected hardware."""
import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("firmware", ROOT / "Tools/firmware.py")
fw = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fw)


def record(address, kind, data):
    b = bytes([len(data), address >> 8, address & 255, kind]) + data
    return ":" + (b + bytes([-sum(b) & 255])).hex().upper() + "\n"


def fixture(directory, role="flight", sp=0x24080000, reset=0x08000009, ram_size=0x1000):
    blob = struct.pack("<II", sp, reset) + b"\0\xbf" * 4 + fw.PRODUCTS[role]
    ident = b"\x7fELF\x01\x01\x01" + bytes(9)
    header = struct.pack("<HHIIIIIHHHHHH", 2, 40, 1, reset, 52, 0, 0x5000400, 52, 32, 2, 0, 0, 0)
    program = struct.pack("<IIIIIIII", 1, 128, fw.FLASH, fw.FLASH, len(blob), len(blob), 5, 4)
    program += struct.pack("<IIIIIIII", 1, 128+len(blob), fw.RAM, fw.RAM, 0, ram_size, 6, 4)
    paths = [directory / f"{fw.STEMS[role]}.{ext}" for ext in ("elf", "bin", "hex")]
    paths[0].write_bytes((ident + header + program).ljust(128, b"\0") + blob)
    paths[1].write_bytes(blob)
    paths[2].write_text(record(0, 4, b"\x08\x00") + record(0, 0, blob) + record(0, 1, b""))
    return paths


class PackageTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)

    def test_roles_round_trip_and_hash_corruption(self):
        for role in ("flight", "ground"):
            paths = fixture(self.root, role)
            dest = fw.package(role, self.root, self.root / role)
            manifest = fw.verify(dest, role)
            self.assertFalse(manifest["hardware_verified"])
            self.assertEqual(manifest["axi_ram_reserved_bytes"], 0x1000)
            with self.assertRaises(ValueError):
                fw.verify(dest, "ground" if role == "flight" else "flight")
            binary = dest.parent / paths[1].name
            binary.write_bytes(binary.read_bytes() + b"\0")
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                fw.verify(dest, role)

    def test_wrong_image_role(self):
        with self.assertRaisesRegex(ValueError, "identify"):
            fw.inspect(*fixture(self.root), "ground")

    def test_vector_and_ram_rejection(self):
        for kwargs in ({"sp":0x20020000}, {"sp":0x2407ffff}, {"reset":0x08000008},
                       {"reset":0x09000001}, {"ram_size":0x80001}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                fw.inspect(*fixture(self.root, **kwargs), "flight")

    def test_hex_data_checksum_and_address_rejection(self):
        for bad in (record(0,4,b"\x08\x10") + record(0,0,b"\x00") + record(0,1,b""),
                    ":0100000000FE\n:00000001FF\n", ":00000001FF\n:00000001FF\n"):
            paths = fixture(self.root)
            paths[2].write_text(bad)
            with self.assertRaises(ValueError):
                fw.inspect(*paths, "flight")
        paths = fixture(self.root)
        paths[1].write_bytes(paths[1].read_bytes().replace(b"\x00\xbf",b"\x01\xbf",1))
        with self.assertRaisesRegex(ValueError, "ELF and binary"):
            fw.inspect(*paths, "flight")

    def test_manifest_paths_cannot_escape_package(self):
        fixture(self.root)
        dest = fw.package("flight", self.root, self.root / "flight")
        manifest = json.loads(dest.read_text())
        manifest["files"]["hex"]["name"] = "../../escape.hex"
        dest.write_text(json.dumps(manifest))
        with self.assertRaisesRegex(ValueError, "filename"):
            fw.verify(dest, "flight")

    def test_manifest_structure_rejected(self):
        fixture(self.root)
        dest = fw.package("flight", self.root, self.root / "flight")
        good = json.loads(dest.read_text())
        malformed = [None, [], 7, {**good, "files": None}, {**good, "files": []},
                     {**good, "files": {"elf": None}}, {**good, "files": {"elf": []}}]
        for value in malformed:
            with self.subTest(value=value):
                dest.write_text(json.dumps(value))
                with self.assertRaises(ValueError):
                    fw.verify(dest, "flight")

    def test_reset_must_point_to_executable_code(self):
        paths = fixture(self.root)
        elf = bytearray(paths[0].read_bytes())
        struct.pack_into("<I", elf, 52 + 24, 4)  # Read-only data, not executable code.
        paths[0].write_bytes(elf)
        with self.assertRaisesRegex(ValueError, "executable"):
            fw.inspect(*paths, "flight")


if __name__ == "__main__":
    unittest.main()
