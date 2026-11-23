import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools"))
from package_startup_kit import write_kit


class KitTest(unittest.TestCase):
    def test_publish_only_verified_archive(self):
        with tempfile.TemporaryDirectory() as directory:
            destination = Path(directory) / "kit.zip"
            write_kit(destination, [("old.txt", "previous release")])
            old = destination.read_bytes()

            def interrupted_contents():
                yield "first.txt", "complete member"
                raise OSError("simulated interruption")

            with self.assertRaises(OSError):
                write_kit(destination, interrupted_contents())
            self.assertEqual(destination.read_bytes(), old)
            with patch.object(zipfile.ZipFile, "testzip", return_value="new.txt"):
                with self.assertRaisesRegex(ValueError, "CRC"):
                    write_kit(destination, [("new.txt", "new release")])
            self.assertEqual(destination.read_bytes(), old)
            self.assertEqual(list(destination.parent.iterdir()), [destination])

            write_kit(destination, [("new.txt", "new release")])
            with zipfile.ZipFile(destination) as archive:
                self.assertEqual(archive.namelist(), ["new.txt"])
                self.assertEqual(archive.read("new.txt"), b"new release")


if __name__ == "__main__":
    unittest.main()
