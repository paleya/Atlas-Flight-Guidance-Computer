"""Exercise deployment rejection paths without any connected hardware."""
import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("firmware", ROOT / "Tools/firmware.py")
fw = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fw)


def record(address, kind, data):
    b = bytes([len(data), address >> 8, address & 255, kind]) + data
    return ":" + (b + bytes([-sum(b) & 255])).hex().upper() + "\n"


def fixture(directory, role="flight", sp=0x24080000, reset=0x08000009, ram_size=0x1000, extra=b""):
    blob = struct.pack("<II", sp, reset) + b"\0\xbf" * 4 + fw.PRODUCTS[role] + extra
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

    def checkout(self):
        root = self.root / "source tree"
        (root / "Core").mkdir(parents=True)
        (root / "CMakeLists.txt").write_text("project(example)\n")
        (root / "Core/application.cmake").write_text("# test inputs\n")
        return root

    def test_source_fingerprint_tracks_dirty_code_and_normalizes_line_endings(self):
        root = self.checkout()
        source = root / "Core/device.c"
        source.write_bytes(b"int a;\n")
        original = fw.source_fingerprint(root)
        source.write_bytes(b"int a;\r\n")
        for folder, name in (("build", "temporary.c"), ("output", "old.c"),
                             ("Tests", "mock.c"), ("Ground Station", "station.mjs")):
            (root / folder).mkdir()
            (root / folder / name).write_text("unrelated change\n")
        self.assertEqual(fw.source_fingerprint(root), original)
        for name in ("Core/device.h", "Core/startup.s", "Core/map.ld", "Core/constants.inc",
                     "Core/options.cmake", "Ground Station/bridge.c", "Build.ps1"):
            path = root / name
            path.write_text("changed\n")
            self.assertNotEqual(fw.source_fingerprint(root), original, name)
            path.unlink()
        source.write_bytes(b"int b;\n")
        self.assertNotEqual(fw.source_fingerprint(root), original)
        source.write_bytes(b"int a;\n")
        source.rename(root / "Core/renamed.c")
        self.assertNotEqual(fw.source_fingerprint(root), original)

    def test_review_binds_current_sources_and_exact_hex_for_both_roles(self):
        root = self.checkout()
        fingerprint = fw.source_fingerprint(root)
        for role in fw.PRODUCTS:
            fixture(self.root, role, extra=fw.SOURCE_MARK + fingerprint.encode() + b"\0")
            dest = fw.package(role, self.root, self.root / role, expected_source=fingerprint, source_root=root)
            image_hash = fw.digest((dest.parent / (fw.STEMS[role] + ".hex")).read_bytes())
            report = fw.review(dest, role, root, image_hash.upper(), require_current=True)
            self.assertEqual((report["SourceStatus"], report["HexSha256"]), ("Match", image_hash))
            self.assertEqual(report["ImageSourceSha256"], report["CheckoutSourceSha256"])
            with self.assertRaisesRegex(ValueError, "reviewed image"):
                fw.review(dest, role, root, "0" * 64)
            self.assertEqual(fw.review(dest, role, self.root)["SourceStatus"], "NoCheckout")
            with self.assertRaisesRegex(ValueError, "NoCheckout"):
                fw.review(dest, role, self.root, require_current=True)
            new_source = root / "Core/added.h"
            new_source.write_text("/* new revision */")
            self.assertEqual(fw.review(dest, role, root)["SourceStatus"], "Changed")
            with self.assertRaisesRegex(ValueError, "Changed"):
                fw.review(dest, role, root, require_current=True)
            new_source.unlink()
            forged = json.loads(dest.read_bytes())
            forged["source_sha256"] = "0" * 64
            dest.write_text(json.dumps(forged))
            with self.assertRaisesRegex(ValueError, "differs from the image"):
                fw.review(dest, role, root)

    def test_legacy_and_changed_builds_cannot_acquire_a_current_source_label(self):
        root = self.checkout()
        fingerprint = fw.source_fingerprint(root)
        fixture(self.root)
        dest = fw.package("flight", self.root, self.root / "deploy")
        previous = {f.name: f.read_bytes() for f in dest.parent.iterdir()}
        self.assertEqual(fw.review(dest, "flight", root)["SourceStatus"], "Unrecorded")
        with self.assertRaisesRegex(ValueError, "Unrecorded"):
            fw.review(dest, "flight", root, require_current=True)
        with self.assertRaisesRegex(ValueError, "expected source fingerprint"):
            fw.package("flight", self.root, dest.parent, expected_source=fingerprint, source_root=root)
        fixture(self.root, extra=fw.SOURCE_MARK + fingerprint.encode() + b"\0")
        (root / "Core/device.c").write_text("int changed;\n")
        with self.assertRaisesRegex(ValueError, "changed during the build"):
            fw.package("flight", self.root, dest.parent, expected_source=fingerprint, source_root=root)
        self.assertEqual(previous, {f.name: f.read_bytes() for f in dest.parent.iterdir()})

    def test_stamp_is_unambiguous_and_an_unchanged_stamp_keeps_its_timestamp(self):
        fingerprint = "a" * 64
        valid = fw.SOURCE_MARK + fingerprint.encode() + b"\0"
        self.assertEqual(fw.image_source(b"other data" + valid), fingerprint)
        for invalid in (valid[:-1], valid + valid, fw.SOURCE_MARK + b"wrong\0"):
            with self.assertRaisesRegex(ValueError, "embedded source fingerprint"):
                fw.image_source(invalid)
        source = self.root / "stamp.c"
        fw.write_source_stamp(source, fingerprint)
        original = source.stat().st_mtime_ns
        fw.write_source_stamp(source, fingerprint)
        self.assertEqual(source.stat().st_mtime_ns, original)
        fw.write_source_stamp(source, "b" * 64)
        self.assertIn(fw.SOURCE_MARK + b"b" * 64, source.read_bytes())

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

    def test_hex_must_write_zero_valued_vector_bytes(self):
        elf, binary, hexfile = fixture(self.root)
        blob = binary.read_bytes()
        hexfile.write_text(record(0, 4, b"\x08\x00") + record(0, 0, blob[:1])
                           + record(2, 0, blob[2:5]) + record(7, 0, blob[7:]) + record(0, 1, b""))
        with self.assertRaisesRegex(ValueError, "HEX omits bytes"):
            fw.inspect(elf, binary, hexfile, "flight")

    def test_failed_rebuild_preserves_previous_package(self):
        fixture(self.root)
        destination = self.root / "deploy"
        manifest = fw.package("flight", self.root, destination)
        keep = destination / "commissioning.txt"
        keep.write_text("existing package notes")
        original = {path.name: path.read_bytes() for path in destination.iterdir()}
        fixture(self.root, sp=0x24070000)
        copyfile, replace = fw.shutil.copyfile, Path.replace

        def interrupted_copy(src, dst):
            if src.parent == self.root and src.suffix == ".bin":
                raise OSError("simulated build input copy failure")
            return copyfile(src, dst)

        def interrupted_publish(src, dst):
            if dst.parent == destination and src.suffix == ".bin":
                raise OSError("simulated publication failure")
            return replace(src, dst)

        for failure in (patch.object(fw.shutil, "copyfile", interrupted_copy),
                        patch.object(Path, "replace", interrupted_publish)):
            with failure, self.assertRaisesRegex(OSError, "simulated"):
                fw.package("flight", self.root, destination)
            self.assertEqual({path.name: path.read_bytes() for path in destination.iterdir()}, original)
            self.assertEqual(fw.verify(manifest, "flight")["initial_stack"], "0x24080000")

        def interrupted_after_replace(src, dst):
            result = replace(src, dst)
            if dst.parent == destination and src.suffix == ".bin" and "-previous-" not in src.parent.name:
                raise KeyboardInterrupt
            return result

        with patch.object(Path, "replace", interrupted_after_replace), self.assertRaises(KeyboardInterrupt):
            fw.package("flight", self.root, destination)
        self.assertEqual({path.name: path.read_bytes() for path in destination.iterdir()}, original)
        self.assertEqual(fw.verify(manifest, "flight")["initial_stack"], "0x24080000")

        fw.package("flight", self.root, destination)
        self.assertEqual(fw.verify(manifest, "flight")["initial_stack"], "0x24070000")
        self.assertEqual(keep.read_bytes(), original[keep.name])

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
        malformed = [None, [], 7, {**good, "schema": True}, {**good, "files": None}, {**good, "files": []},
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
