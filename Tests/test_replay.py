import csv
from collections import Counter
from datetime import date, timedelta
import io
import math
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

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
        self.assertEqual([r["gnss_segment"] for r in out], [0, 0, 1])

    def test_receiver_and_recorder_time_breaks(self):
        rows = [self.sample(0, 1000), self.sample(100, 5000), self.sample(200, 4900),
                self.sample(4000, 5000), self.sample(4100, 5100), self.sample(4200, 5200)]
        output = list(postflight.reconstruct(rows))
        self.assertEqual([int(r["uptime_ms"]) for r in output], [0, 100, 4100, 4200])
        self.assertEqual([r["gnss_segment"] for r in output], [0, 1, 2, 2])
        self.assertEqual(["acceleration_east_m_s2" in r for r in output],
                         [False, False, False, True])

        def dated(row, day):
            raw = bytearray.fromhex(row["measurements"].split("=")[1])
            struct.pack_into("<HBB", raw, 4, 2026, 11, day)
            raw[11] = 1
            return {**row, "measurements": "pvt_hex=" + raw.hex()}
        rows = [dated(self.sample(i * 100, i * 100), day) for i, day in enumerate([7, 14, 13])]
        output = list(postflight.reconstruct(rows))
        self.assertEqual([r["gnss_segment"] for r in output], [0, 1])
        self.assertTrue(all("acceleration_east_m_s2" not in r for r in output))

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
        # A corrupt calendar jump cannot make a frozen fix fresh in milliseconds.
        self.assertEqual([int(r["uptime_ms"]) for r in postflight.reconstruct(
            [dated(0, 20), dated(100, 27), dated(200, 27)])], [0])

    def test_coherent_receiver_gap_longer_than_half_a_week(self):
        day_ms = 86400000
        monday = date(2026, 11, 23)
        saturday_ms = 5 * day_ms

        def dated(ms, receiver_ms):
            row = self.sample(ms, (day_ms + 18000 + receiver_ms) % postflight.WEEK_MS)
            raw = bytearray.fromhex(row["measurements"].split("=")[1])
            day = monday + timedelta(days=receiver_ms // day_ms)
            struct.pack_into("<HBB", raw, 4, day.year, day.month, day.day)
            raw[11] = 1
            return {**row, "measurements": "pvt_hex=" + raw.hex()}

        diagnostics = Counter()
        rows = [dated(0, 0), self.sample(100, day_ms + 18100),
                dated(saturday_ms - 100, -100), dated(saturday_ms - 50, 4 * day_ms),
                dated(saturday_ms, saturday_ms), dated(saturday_ms + 100, saturday_ms + 100)]
        output = list(postflight.reconstruct(rows, diagnostics=diagnostics))
        self.assertEqual([int(row["uptime_ms"]) for row in output], [0, 100, saturday_ms, saturday_ms + 100])
        self.assertEqual([row["gnss_segment"] for row in output], [0, 0, 1, 1])
        self.assertNotIn("acceleration_east_m_s2", output[2])
        self.assertIn("acceleration_east_m_s2", output[3])
        self.assertEqual(diagnostics["rejected_epochs"], 2)

    def test_undated_fix_keeps_calendar_evidence_for_replay_rejection(self):
        def dated(ms, tow, day, velocity=1000):
            row = self.sample(ms, tow, velocity=velocity)
            raw = bytearray.fromhex(row["measurements"].split("=")[1])
            struct.pack_into("<HBB", raw, 4, 2026, 11, day)
            raw[11] = 1
            return {**row, "measurements": "pvt_hex=" + raw.hex()}

        monday_tow = 86400000 + 18000
        rows = [dated(0, monday_tow, 23), self.sample(100, monday_tow + 100),
                dated(200, monday_tow + 200, 16, velocity=30000), dated(300, monday_tow + 300, 23)]
        diagnostics = Counter()
        output = list(postflight.reconstruct(rows, diagnostics=diagnostics))
        self.assertEqual([int(row["uptime_ms"]) for row in output], [0, 100, 300])
        self.assertEqual([row["gnss_segment"] for row in output], [0, 0, 1])
        self.assertNotIn("acceleration_east_m_s2", output[-1])
        self.assertEqual(diagnostics["rejected_epochs"], 1)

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

    def test_oversized_physical_line_is_bounded(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, destination = Path(tmp) / "oversized.csv", Path(tmp) / "out.csv"
            source.write_text(",".join(postflight.INPUT_COLUMNS) + "\n" +
                              "x" * (postflight.MAX_RECORD_CHARS + 1) + "\n")
            run = subprocess.run([sys.executable, "-B", postflight.__file__, str(source), "-o", str(destination)],
                                 capture_output=True, text=True)
            self.assertEqual(run.returncode, 2)
            self.assertIn("recorder row exceeds", run.stderr)
            self.assertFalse(destination.exists())

    def test_malformed_fix_breaks_the_derivative(self):
        short = {**self.sample(1000, 2000), "measurements": "pvt_hex=01"}
        for bad in (short, self.sample(1000, 604800000)):
            with self.subTest(bad=bad):
                output = list(postflight.reconstruct([
                    self.sample(0, 1000), bad, self.sample(2000, 3000)]))
                self.assertEqual(len(output), 2)
                self.assertNotIn("acceleration_east_m_s2", output[-1])

    def test_duplicate_measurement_fields(self):
        first, middle, last = [self.sample(i * 100, i * 100) for i in range(3)]
        for duplicate in (self.sample(100, 110)["measurements"], "sv=11 sv=10"):
            with self.subTest(duplicate=duplicate):
                damaged = {**middle, "measurements": middle["measurements"] + " " + duplicate}
                rows = list(postflight.reconstruct([first, damaged, last]))
                self.assertEqual([r["gnss_segment"] for r in rows], [0, 1])
                self.assertNotIn("acceleration_east_m_s2", rows[-1])

        reference = {**first, "record": "ms5611", "measurements": "pressure_pa=100000"}
        valid = {**last, "record": "ms5611", "measurements": "pressure_pa=99990"}
        damaged = {**middle, "record": "ms5611", "measurements": "pressure_pa=99990 pressure_pa=90000"}
        baseline = list(postflight.reconstruct([reference, first, middle, valid, last]))
        self.assertEqual(list(postflight.reconstruct([reference, first, damaged, middle, valid, last])),
                         baseline)

    def test_untrusted_pressure_remains_available_without_biasing_height(self):
        def pressure(ms, pa, trusted=None):
            trust_field = f" pressure_trusted={trusted}" if trusted is not None else ""
            return {**self.sample(ms, 0), "record": "ms5611",
                    "measurements": f"pressure_pa={pa}{trust_field}"}

        rows = [pressure(0, 90000, 0), self.sample(0, 0),
                pressure(80, 100000, 1), self.sample(100, 100),
                pressure(140, 99900, 1), pressure(180, 85000, 0), self.sample(200, 200),
                pressure(280, 99900), self.sample(300, 300)]
        output = list(postflight.reconstruct(rows))
        gnss_only = list(postflight.reconstruct(row for row in rows if row["record"] == "gnss"))
        self.assertEqual(output[:3], gnss_only[:3])
        self.assertGreater(output[3]["filtered_msl_m"], gnss_only[3]["filtered_msl_m"])
        self.assertEqual([row["pressure_pa"] for row in postflight.pressure_history(rows)],
                         [90000, 100000, 99900, 85000, 99900])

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

    def test_damaged_csv_through_exporter(self):
        rows = [self.sample(i * 100, i * 100) for i in range(3)]
        lines = [",".join(r.values()) for r in rows]
        header = ",".join(postflight.INPUT_COLUMNS)
        prefix, _ = lines[1].rsplit(",", 1)
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "card.csv"
            destination = Path(tmp) / "output.csv"
            bad_sequence = {**rows[1], "sequence": "bad"}
            nondecimal_sequence = {**rows[1], "sequence": "1_01"}
            bad_time = {**rows[1], "uptime_ms": ""}
            nondecimal_time = {**rows[1], "uptime_ms": "+100"}
            for damaged in (prefix, prefix + ",", lines[1] + ",unexpected",
                            ",".join(bad_sequence.values()), ",".join(bad_time.values()),
                            ",".join(nondecimal_sequence.values()), ",".join(nondecimal_time.values())):
                with self.subTest(damaged=damaged):
                    source.write_text("\n".join([header, lines[0], damaged, lines[2], ""]))
                    result = list(postflight.reconstruct(postflight.read_segments([source])))
                    self.assertEqual([r["uptime_ms"] for r in result], ["0", "200"])
                    self.assertEqual([r["gnss_segment"] for r in result], [0, 1])
                    self.assertNotIn("acceleration_east_m_s2", result[1])
                    self.assertEqual(result[1]["height_sigma_m"], 2)
            source.write_text("\n".join([header, lines[0], prefix + ',"unterminated', lines[2], ""]))
            run = subprocess.run([sys.executable, "-B", postflight.__file__, str(source), "-o", str(destination)],
                                 capture_output=True, text=True)
            self.assertEqual(run.returncode, 2)
            self.assertIn("card.csv line 3", run.stderr)
            self.assertFalse(destination.exists())

            for uptime in (-1, 1 << 64):
                row = {**rows[0], "uptime_ms": str(uptime)}
                source.write_text("\n".join([header, ",".join(row.values()), ""]))
                with self.subTest(uptime=uptime), self.assertRaisesRegex(ValueError, "uint64"):
                    list(postflight.read_segments([source]))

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

    def test_exports_keep_valid_measurements_when_optional_metadata_is_malformed(self):
        def pressure(ms):
            return {**self.sample(ms, 0), "record": "ms5611", "measurements": "pressure_pa=100000"}

        def write_log(path, rows):
            with path.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=postflight.INPUT_COLUMNS)
                writer.writeheader()
                writer.writerows(rows)

        rows = [self.sample(0, 100), {**pressure(40), "utc_ms": "1795broken", "phase": "c0ast"},
                {**self.sample(100, 200), "utc_ms": "1795broken"},
                {**self.sample(200, 300), "phase": "c0ast"},
                {**pressure(240), "utc_ms": "1795132800240", "phase": "coast"},
                self.sample(300, 400)]
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "card.csv"
            write_log(source, rows)
            for options, expected in (([], [("", "calibration"), ("", "calibration"),
                                              ("", "unknown"), ("", "calibration")]),
                                      (["--pressure-only"], [("", "unknown"), ("1795132800240", "coast")])):
                with self.subTest(options=options):
                    export = Path(tmp) / ("pressure.csv" if options else "estimates.csv")
                    subprocess.run([sys.executable, "-B", postflight.__file__, str(source), "-o", str(export),
                                    *options], capture_output=True, check=True)
                    with export.open(newline="") as stream:
                        output = list(csv.DictReader(stream))
                    self.assertEqual([(row["utc_ms"], row["phase"]) for row in output], expected)

            conflicting = Path(tmp) / "conflicting.csv"
            write_log(conflicting, [{**rows[2], "utc_ms": "still-broken"}])
            with self.assertRaisesRegex(ValueError, "Sequence overlap differs"):
                list(postflight.read_segments([source, conflicting]))

    def test_pressure_only_without_valid_gnss(self):
        def pressure(ms, data):
            return {**self.sample(ms, 0), "record": "ms5611", "measurements": data}
        records = [
            pressure(0, "pressure_pa=0"),
            pressure(1, "pressure_pa=100000 temp_centi_c=2000 reference_pa=100010 relative_valid=1 relative_mm=842"),
            self.sample(2, 0, valid=False),
            pressure(5, "pressure_pa=99900 pressure_pa=90000"),
            pressure(6, "pressure_pa=10_000"),
            pressure(7, "pressure_pa=+10000"),
            pressure(4000, "pressure_pa=99000 temp_centi_c=-1_25 reference_pa=100010 relative_valid=0 relative_mm=123"),
            {**pressure(4001, "pressure_pa=101000 temp_centi_c=-125 relative_valid=1 relative_mm=123"),
             "utc_ms": "1795132804001", "phase": "landed"},
        ]
        with tempfile.TemporaryDirectory() as tmp:
            log, out = Path(tmp) / "pressure.csv", Path(tmp) / "out.csv"
            with log.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=postflight.INPUT_COLUMNS)
                writer.writeheader()
                writer.writerows(records)
            command = [sys.executable, "-B", "-S", postflight.__file__, str(log), "-o", str(out)]
            failed = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(failed.returncode, 2)
            self.assertIn("--pressure-only", failed.stderr)
            self.assertIn("3 recorded pressure sample", failed.stderr)
            self.assertFalse(out.exists())
            success = subprocess.run([*command, "--pressure-only"], capture_output=True, text=True, check=True)
            self.assertIn("3 pressure samples", success.stdout)
            with out.open(newline="") as stream:
                reader = csv.DictReader(stream)
                self.assertEqual(reader.fieldnames, postflight.PRESSURE_OUTPUT)
                self.assertTrue({"lat_deg", "lon_deg", "msl_m", "velocity_up_m_s"}.isdisjoint(reader.fieldnames))
                first, second, third = list(reader)
            self.assertEqual([first["uptime_ms"], second["uptime_ms"], third["uptime_ms"]], ["1", "4000", "4001"])
            self.assertEqual((third["utc_ms"], third["phase"]), ("1795132804001", "landed"))
            self.assertEqual(first["first_pressure_pa"], third["first_pressure_pa"])
            self.assertEqual(float(first["height_change_from_first_m"]), 0)
            self.assertAlmostEqual(float(second["height_change_from_first_m"]), 44330 * (1 - 0.99**0.19029496))
            self.assertLess(float(third["height_change_from_first_m"]), 0)
            self.assertEqual((first["temperature_c"], third["temperature_c"]), ("20.0", "-1.25"))
            self.assertEqual((first["recorder_relative_height_m"], second["recorder_reference_pa"]), ("0.842", "100010"))
            self.assertEqual(second["temperature_c"], "")
            self.assertEqual(second["recorder_relative_height_m"], "")
            self.assertEqual(third["recorder_reference_pa"], "")
            self.assertEqual(third["recorder_relative_height_m"], "")

            before = out.read_bytes()
            existing = subprocess.run([*command, "--pressure-only"], capture_output=True, text=True)
            self.assertEqual(existing.returncode, 2)
            self.assertEqual(out.read_bytes(), before)

    def test_pressure_only_no_usable_pressure_and_incompatible_modes(self):
        with tempfile.TemporaryDirectory() as tmp:
            log, out = Path(tmp) / "events.csv", Path(tmp) / "out.csv"
            log.write_text(",".join(postflight.INPUT_COLUMNS) + "\n1,0,,landed,ms5611,pressure_pa=9999\n")
            command = [sys.executable, "-B", "-S", postflight.__file__, str(log), "-o", str(out), "--pressure-only"]
            failed = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(failed.returncode, 2)
            self.assertIn("No valid MS5611 pressure", failed.stderr)
            self.assertFalse(out.exists())
            conflict = subprocess.run([*command, "--pad-ned"], capture_output=True, text=True)
            self.assertEqual(conflict.returncode, 2)
            self.assertIn("not allowed with argument", conflict.stderr)
            self.assertFalse(out.exists())

    def test_output_is_removed_when_close_fails(self):
        open_path = Path.open

        class FailingOutput:
            def __init__(self, output, flush_fails):
                self.output = output
                self.flush_fails = flush_fails

            def __enter__(self):
                return self

            def __exit__(self, *_):
                self.close()

            def write(self, data):
                return self.output.write(data)

            def flush(self):
                if self.flush_fails:
                    raise OSError("injected output flush failure")
                self.output.flush()

            def close(self):
                self.output.close()
                raise OSError("injected output close failure")

        fixture = ROOT / "Tests" / "synthetic-bench.csv"
        for flush_fails in (False, True):
            with self.subTest(flush_fails=flush_fails), tempfile.TemporaryDirectory() as tmp:
                output = Path(tmp) / "out.csv"

                def open_with_failure(path, mode, *args, **kwargs):
                    stream = open_path(path, mode, *args, **kwargs)
                    return FailingOutput(stream, flush_fails) if path == output and mode == "x" else stream

                with patch.object(Path, "open", open_with_failure), patch.object(
                        sys, "argv", [postflight.__file__, str(fixture), "-o", str(output)]), patch.object(
                        sys, "stderr", io.StringIO()) as error:
                    with self.assertRaises(SystemExit) as raised:
                        postflight.main()
                    self.assertEqual(raised.exception.code, 2)
                    self.assertIn("injected output close failure", error.getvalue())
                self.assertFalse(output.exists())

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

    def test_replay_does_not_send_untrusted_pressure_to_pad_filter(self):
        sample = Reconstruction().sample

        def pad_row(ms):
            return {**sample(ms, ms, velocity=0), "phase": "on-pad"}

        def pressure(ms, pa, trusted):
            return {**pad_row(ms), "record": "ms5611",
                    "measurements": f"pressure_pa={pa} temp_centi_c=2000 pressure_trusted={trusted}"}

        rows = [pressure(0, 90000, 0), pad_row(0),
                pressure(80, 100000, 1), pad_row(100),
                pressure(140, 99975, 1), pressure(180, 99980, 0), pad_row(200),
                pressure(280, 99975, 1), pad_row(300)]
        output = list(postflight.reconstruct(rows, pad=self.pad))
        self.assertEqual(self.pad.reference_pa, 100000)
        self.assertTrue(all("pad_baro_nis" not in row for row in output[:3]))
        self.assertEqual(output[3]["pad_baro_accepted"], 1)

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
