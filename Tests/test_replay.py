import csv
from collections import Counter
import io
import math
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "State Estimation"))
import reconstruct as postflight

try:
    import numpy as np
    import pad_ned
except ModuleNotFoundError as exc:
    if exc.name not in {"numpy", "scipy"}:
        raise
    np = None

class Reconstruction(unittest.TestCase):
    def sample(self, ms, tow, velocity=1000, valid=True):
        p = bytearray(92)
        struct.pack_into("<I", p, 0, tow)
        p[20:24] = bytes([3, int(valid), 0, 11])
        struct.pack_into("<iiiiIIiii", p, 24, 0, 0, 100000, 80000, 1000, 2000, 0, velocity, -100)
        struct.pack_into("<I", p, 68, 150)
        return dict(sequence=str(ms+1), uptime_ms=str(ms), utc_ms="", phase="calibration",
                    record="gnss", measurements="pvt_hex="+p.hex())

    def test_wrap_and_gap(self):
        rows = [self.sample(0,604799000), self.sample(1000,0,2000),
                self.sample(1000,0,2000), self.sample(7000,6000,4500)]
        out = list(postflight.reconstruct(rows))
        self.assertEqual(len(out),3)
        self.assertEqual(out[0]["utc_ms"], "")
        self.assertNotIn("position_azimuth_deg",out[0])
        self.assertAlmostEqual(out[1]["acceleration_east_m_s2"],1)
        self.assertNotIn("acceleration_east_m_s2",out[-1])
        self.assertAlmostEqual(out[1]["velocity_azimuth_deg"],90)

    def test_invalid_fix(self):
        out = list(postflight.reconstruct([self.sample(0,1000),
                   self.sample(1000,2000,valid=False),self.sample(2000,3000)]))
        self.assertEqual(len(out),2)
        self.assertEqual([row["gnss_segment"] for row in out], [0, 1])
        self.assertNotIn("acceleration_east_m_s2",out[-1])

    def test_frozen_epoch_through_fix_loss_and_week_rollover(self):
        rows = [self.sample(i*1000, 604799000) for i in range(7)]
        rows.extend([self.sample(7000, 604799900, valid=False), self.sample(8000, 604799000),
                     self.sample(9000, 0)])
        output = list(postflight.reconstruct(rows))
        self.assertEqual([int(r["uptime_ms"]) for r in output], [0, 9000])
        self.assertEqual([r["gnss_segment"] for r in output], [0, 1])
        self.assertNotIn("acceleration_east_m_s2", output[-1])

    def test_same_tow_in_separate_dated_weeks(self):
        def dated(ms, day):
            row = self.sample(ms, 0)
            raw = bytearray.fromhex(row["measurements"].split("=")[1])
            struct.pack_into("<HBB", raw, 4, 2026, 11, day)
            raw[11] = 1
            return {**row, "measurements": "pvt_hex=" + raw.hex()}
        rows = [self.sample(0, 0), dated(1000, 20), dated(6000, 20), dated(604800000, 27)]
        self.assertEqual([int(r["uptime_ms"]) for r in postflight.reconstruct(rows)], [0, 604800000])

    def test_receiver_payload_wins_and_invalid_conflicts_are_counted(self):
        good, bad = self.sample(0, 1000), self.sample(1000, 2000, valid=False)
        good["measurements"] += " lat_e7=9876543 sv=1 ok=0"
        bad["measurements"] += " ok=1"
        diagnostics = Counter()
        output = list(postflight.reconstruct([good, bad], diagnostics=diagnostics))
        self.assertEqual(len(output), 1)
        self.assertEqual((output[0]["lat_deg"], output[0]["satellites"]), (0, 11))
        self.assertEqual(output[0]["gnss_summary_mismatch"], 1)
        self.assertEqual(diagnostics["summary_mismatches"], 2)
        with tempfile.TemporaryDirectory() as tmp:
            source, destination = Path(tmp) / "invalid.csv", Path(tmp) / "out.csv"
            with source.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=bad)
                writer.writeheader()
                writer.writerow(bad)
            run = subprocess.run([sys.executable, "-B", postflight.__file__, str(source), "-o", str(destination)],
                                 capture_output=True, text=True)
            self.assertEqual(run.returncode, 2)
            self.assertIn("GNSS summary discrepancies: 1", run.stderr)
            self.assertFalse(destination.exists())

    def test_malformed_fix_breaks_the_derivative(self):
        short = {**self.sample(1000, 2000), "measurements": "pvt_hex=01"}
        for bad in (short, self.sample(1000, 604800000)):
            with self.subTest(bad=bad):
                output = list(postflight.reconstruct([
                    self.sample(0, 1000), bad, self.sample(2000, 3000)]))
                self.assertEqual(len(output), 2)
                self.assertNotIn("acceleration_east_m_s2", output[-1])

    def test_retry_segment_overlap(self):
        def segment(name, rows, tail=""):
            content = io.StringIO()
            writer = csv.DictWriter(content, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
            content.write(tail)
            source = Mock()
            source.name = name
            source.open.side_effect = lambda *args, **kwargs: io.StringIO(content.getvalue())
            return source

        rows = [self.sample(0,1000), self.sample(1000,2000), self.sample(2000,3000)]
        first = segment("first.csv", rows[:2], "2001,2000,,calibration,gnss,pvt_hex=01")
        second = segment("second.csv", rows[1:])
        self.assertEqual(len(list(postflight.read_segments([first,second]))),3)
        overlap = {**rows[1], "phase": "landed"}
        with self.assertRaises(ValueError):
            list(postflight.read_segments([first,segment("different.csv",[overlap])]))

        wrapped = [{**self.sample(t, 1000+t), "sequence": str(seq)} for t, seq in
                   [(5000, 0xfffffffe), (5001, 0xffffffff), (5001, 0), (5002, 1)]]
        paths = [segment("before.csv", wrapped[:3]), segment("after.csv", wrapped[1:])]
        self.assertEqual(list(postflight.read_segments(paths)), wrapped)
        for different in ({**wrapped[1], "phase": "landed"},
                          {**wrapped[-1], "sequence": "4294967293"},
                          {**wrapped[-1], "sequence": "2", "uptime_ms": "5"}):
            with self.subTest(different=different), self.assertRaises(ValueError):
                list(postflight.read_segments([*paths, segment("conflict.csv", [different])]))

    def test_fixture(self):
        out = list(postflight.reconstruct(postflight.read_segments([ROOT/"Tests"/"synthetic-bench.csv"])))
        self.assertGreaterEqual(len(out),4)
        self.assertTrue(all(row["height_sigma_m"]>0 for row in out))
        self.assertNotEqual(out[-1]["utc_ms"],"")
        self.assertEqual(out[-1]["satellites"], 12)
        self.assertEqual(out[-1]["fix_type"], 3)
        self.assertAlmostEqual(out[-1]["course_deg"], 37.12)
        self.assertAlmostEqual(out[-1]["course_accuracy_deg"], 2.0)
        self.assertAlmostEqual(out[-1]["pdop"], 1.11)

@unittest.skipIf(np is None, "optional pad-relative replay needs NumPy and SciPy")
class PadReplay(unittest.TestCase):
    def setUp(self):
        self.pad = pad_ned.PadNedReplay(postflight.REPLAY_ACCEL_PSD)
        self.accuracy = dict(hacc=1.0, vacc=2.0, speed_acc=0.15)
        self.axes = postflight.basis(0, 0)

    def fix(self, ms, phase="on-pad", dt=None, offset=(0, 0, 0), velocity=(0, 0, 0)):
        # At the equator and Greenwich, ECEF X is Up, Y is East, and Z is North.
        position = (postflight.A + offset[0], offset[1], offset[2])
        return self.pad.record_fix(ms, phase, position, self.axes, velocity, self.accuracy, dt)

    def test_origin_frame_and_reacquisition(self):
        self.assertEqual(self.fix(0, "calibration", offset=(15, 0, 5)), {})
        origin = self.fix(1000, velocity=(0.05, -0.02, 0.01))
        self.assertEqual([origin[key] for key in pad_ned.STATE_COLUMNS], [0] * 6)
        self.assertEqual(origin["pad_segment_start"], 1)
        self.assertNotIn("pad_gnss_nis", origin)
        row = self.fix(9000, "landed", offset=(0.125, 3, 4), velocity=(1.5, -0.25, 0.75))
        self.assertEqual([row[key] for key in pad_ned.STATE_COLUMNS],
                         [4, 3, -0.125, 0.75, -0.25, -1.5])
        self.assertEqual(row["pad_segment_start"], 1)
        self.assertNotIn("pad_gnss_accepted", row)

    def test_pressure_reference_sign_age_and_single_use(self):
        self.pad.record_pressure(0, "calibration", 95000, "2000")
        for bad_temp in (None, "bad", "-27315"):
            self.pad.record_pressure(50, "on-pad", 98000, bad_temp)
        self.pad.record_pressure(100, "on-pad", 100000, "2000")
        self.fix(100)
        self.assertNotIn("pad_baro_down_m", self.fix(200, dt=0.1))
        self.pad.record_pressure(205, "on-pad", 99975, None)
        first = self.fix(300, dt=0.1)
        truth = 287.05 * 293.15 / 9.80665 * math.log(99975 / 100000)
        self.assertAlmostEqual(first["pad_baro_down_m"], truth, places=5)
        self.assertEqual(first["pad_baro_accepted"], 1)
        self.assertNotIn("pad_baro_nis", self.fix(400, dt=0.1))
        self.pad.record_pressure(401, "on-pad", 100025, None)
        self.assertNotIn("pad_baro_nis", self.fix(2000, dt=1.6))
        self.pad.record_pressure(2001, "on-pad", 110000, "3000")
        spike = self.fix(2100, dt=0.1)
        self.assertGreater(spike["pad_baro_down_m"], 0)
        self.assertEqual(spike["pad_baro_accepted"], 0)
        self.assertGreater(spike["pad_baro_nis"], 6.635)
        self.assertNotIn("pad_baro_nis", self.fix(2200, dt=0.1))

    def test_gnss_spike_leaves_prediction_intact(self):
        self.fix(0)
        peer = pad_ned.PadNedReplay(postflight.REPLAY_ACCEL_PSD)
        peer.state, peer.root = self.pad.state.copy(), self.pad.root.copy()
        peer._predict(0.25)
        row = self.fix(250, dt=0.25, offset=(0, 100, 0))
        self.assertEqual(row["pad_gnss_accepted"], 0)
        self.assertGreater(row["pad_gnss_nis"], 16.812)
        np.testing.assert_array_equal(self.pad.state, peer.state)
        np.testing.assert_array_equal(self.pad.root, peer.root)
        self.assertEqual(self.fix(500, dt=0.25)["pad_gnss_accepted"], 1)

    def test_gate_uses_observation_dimension(self):
        self.fix(0)
        # NIS of 9 lies between the 1D and 6D 99% critical values.
        one_sigma = np.ones((1, 1), dtype=np.float32)
        down = np.array([math.sqrt(9 * (4 + 1))], dtype=np.float32)
        nis, accepted = self.pad._measure(down, pad_ned.I6[2:3], one_sigma, pad_ned.CHI2_99_BARO)
        self.assertAlmostEqual(nis, 9, places=4)
        self.assertEqual(accepted, 0)
        fix = np.zeros(6, dtype=np.float32)
        fix[2] = down[0]
        nis, accepted = self.pad._measure(fix, pad_ned.I6, pad_ned.I6, pad_ned.CHI2_99_GNSS)
        self.assertAlmostEqual(nis, 9, places=4)
        self.assertEqual(accepted, 1)

    def test_binary32_prediction_and_joseph_update_against_dense_reference(self):
        self.fix(0)
        dt = 0.75
        eye = np.eye(3)
        transform = np.block([[eye, dt * eye], [np.zeros((3, 3)), eye]])
        noise = postflight.REPLAY_ACCEL_PSD * np.kron(
            [[dt**3 / 3, dt**2 / 2], [dt**2 / 2, dt]], eye)
        cov = np.diag([1, 1, 4, 0.15**2, 0.15**2, 0.15**2])
        cov = transform @ cov @ transform.T + noise
        self.pad._predict(dt)
        mean = np.zeros(6)
        obs = np.array([0.3, -0.1, 0.5, 0.1, -0.2, 0.3], dtype=np.float32)
        for h, z, sigmas, gate in (
            (pad_ned.I6, obs, [1, 1, 1.5, 0.5, 0.5, 0.5], pad_ned.CHI2_99_GNSS),
            (pad_ned.I6[2:3], np.array([1.0], dtype=np.float32), [3], pad_ned.CHI2_99_BARO),
        ):
            r = np.diag(np.square(sigmas))
            residual = z - h @ mean
            s = h @ cov @ h.T + r
            gain = np.linalg.solve(s, h @ cov).T
            mean += gain @ residual
            project = np.eye(6) - gain @ h
            cov = project @ cov @ project.T + gain @ r @ gain.T
            nis, accepted = self.pad._measure(z, h, np.diag(np.float32(sigmas)), gate)
            self.assertEqual(accepted, 1)
            self.assertAlmostEqual(nis, float(residual @ np.linalg.solve(s, residual)), places=5)
            np.testing.assert_allclose(self.pad.state, mean, rtol=2e-5, atol=2e-6)
            np.testing.assert_allclose(self.pad.root @ self.pad.root.T, cov, rtol=2e-5, atol=2e-6)
            self.assertEqual(self.pad.state.dtype, np.float32)
            self.assertEqual(self.pad.root.dtype, np.float32)

    def test_repeated_fixes_with_changing_uncertainty(self):
        self.fix(0)
        for i in range(1, 201):
            self.accuracy.update(hacc=0 if i % 2 else 10, speed_acc=0 if i % 3 else 0.25)
            row = self.fix(i * 100, dt=0.1)
            self.assertEqual(row["pad_gnss_accepted"], 1)
            self.assertGreater(row["pad_down_sigma_m"], 0)
            np.linalg.cholesky(self.pad.root @ self.pad.root.T)

    def test_cli_fixture_and_missing_origin(self):
        fixture = ROOT / "Tests" / "synthetic-bench.csv"
        command = [sys.executable, "-B", str(ROOT / "State Estimation" / "reconstruct.py"), "--pad-ned"]
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "estimates.csv"
            subprocess.run([*command, str(fixture), "-o", str(output)], capture_output=True, check=True)
            with output.open(newline="") as stream:
                reader = csv.DictReader(stream)
                self.assertEqual(reader.fieldnames, [*postflight.OUTPUT, *pad_ned.COLUMNS])
                rows = list(reader)
            self.assertEqual([r["pad_segment_start"] for r in rows], [""] * 4 + ["1", "0", "0", "0"])
            self.assertEqual(rows[-1]["pad_gnss_accepted"], "1")
            self.assertEqual(rows[-1]["pad_baro_accepted"], "1")
            self.assertEqual(float(rows[4]["pad_position_down_m"]), 0)
            missing = Path(tmp) / "no-pad.csv"
            missing.write_text(fixture.read_text().replace(",on-pad,", ",landed,"))
            no_output = Path(tmp) / "missing.csv"
            run = subprocess.run([*command, str(missing), "-o", str(no_output)], capture_output=True, text=True)
            self.assertEqual(run.returncode, 2)
            self.assertIn("GNSS fix labeled on-pad", run.stderr)
            self.assertFalse(no_output.exists())


if __name__ == "__main__":
    unittest.main()
