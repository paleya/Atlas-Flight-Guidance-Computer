import sys
import shutil
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "Tools"))
import package_startup_kit as kit
from firmware import package, verify
from test_firmware import fixture


class KitTest(unittest.TestCase):
    def test_publish_only_verified_archive(self):
        with tempfile.TemporaryDirectory() as directory:
            destination = Path(directory) / "kit.zip"
            kit.write_kit(destination, [("old.txt", "previous release")])
            old = destination.read_bytes()

            def interrupted_contents():
                yield "first.txt", "complete member"
                raise OSError("simulated interruption")

            with self.assertRaises(OSError):
                kit.write_kit(destination, interrupted_contents())
            self.assertEqual(destination.read_bytes(), old)
            with patch.object(zipfile.ZipFile, "testzip", return_value="new.txt"):
                with self.assertRaisesRegex(ValueError, "CRC"):
                    kit.write_kit(destination, [("new.txt", "new release")])
            self.assertEqual(destination.read_bytes(), old)
            self.assertEqual(list(destination.parent.iterdir()), [destination])

            kit.write_kit(destination, [("new.txt", "new release")])
            with zipfile.ZipFile(destination) as archive:
                self.assertEqual(archive.namelist(), ["new.txt"])
                self.assertEqual(archive.read("new.txt"), b"new release")

    def test_archive_contains_the_verified_deployment_snapshot(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "source"
            extracted = Path(directory) / "extracted"
            destination = root / "output/Atlas-Startup-Kit.zip"
            with zipfile.ZipFile(ROOT / "output/Atlas-Startup-Kit.zip") as archive:
                for member in archive.namelist():
                    if not member.startswith("build/deploy/"):
                        archive.extract(member, root)
            for relative in ("output/Atlas-Package-Manager-Windows-x64.zip", "Tools/firmware.py", "Flash.ps1",
                             "Docs/Firmware-Updates.md", "output/pdf/Firmware-Updates.pdf"):
                shutil.copyfile(ROOT / relative, root / relative)
            dashboard = ROOT / "Ground Station"
            for name in kit.dashboard_files(dashboard):
                shutil.copyfile(dashboard / name, root / "Ground Station" / name)
            for role in ("flight", "ground"):
                fixture(root, role)
                package(role, root, root / "build/deploy" / role)
            snapshot = kit.read_verified_package

            def change_source_after_read(manifest, role):
                info, files = snapshot(manifest, role)
                if role == "flight":
                    name = info["files"]["hex"]["name"]
                    (manifest.parent / name).write_bytes(files[name][:len(files[name]) // 2])
                return info, files

            with patch.object(kit, "ROOT", root), patch.object(kit, "read_verified_package", change_source_after_read):
                kit.main()

            with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
                verify(root / "build/deploy/flight/manifest.json", "flight")
            with zipfile.ZipFile(destination) as archive:
                self.assertIsNone(archive.testzip())
                for name in kit.dashboard_files(dashboard):
                    self.assertEqual(archive.read("Ground Station/" + name), (dashboard / name).read_bytes())
                for relative in ("output/Atlas-Package-Manager-Windows-x64.zip", "Docs/Firmware-Updates.md", "output/pdf/Firmware-Updates.pdf"):
                    self.assertEqual(archive.read(relative), (ROOT / relative).read_bytes())
                archive.extractall(extracted)
            for role in ("flight", "ground"):
                verify(extracted / "build/deploy" / role / "manifest.json", role)


if __name__ == "__main__":
    unittest.main()
