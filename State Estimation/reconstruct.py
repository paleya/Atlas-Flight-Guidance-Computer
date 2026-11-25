"""Export recorded GNSS estimates or a pressure-only height history from one boot."""
import argparse
from collections import Counter, OrderedDict
import csv
from datetime import date
import math
import re
import shutil
import struct
import tempfile
import sys
from pathlib import Path

A = 6378137.0
E2 = 6.6943799901413165e-3
DAY_MS = 86400000
WEEK_MS = 604800000
MAX_RECORD_CHARS = 4096  # Firmware rows are <=640 bytes; leave room for older extensions.
MAX_DISPLAY_UTC_MS = 8640000000000000  # Dashboard clock limit.
REPLAY_ACCEL_PSD = 4.0  # White-acceleration spectral density in m²/s³
GROUPS = ("position", "velocity", "acceleration")
INPUT_COLUMNS = ["sequence", "uptime_ms", "utc_ms", "phase", "record", "measurements"]
EVENT_COLUMNS = INPUT_COLUMNS[:4]
PRESSURE_OUTPUT = [*EVENT_COLUMNS, "pressure_pa", "temperature_c", "first_pressure_pa",
                   "height_change_from_first_m", "recorder_reference_pa", "recorder_relative_height_m"]
VECTOR_COLUMNS = [f"{g}_{axis}_{unit}" for g, unit in zip(GROUPS, ("m", "m_s", "m_s2"))
                  for axis in ("east", "north", "up", "magnitude")]
ANGLE_COLUMNS = [f"{g}_{name}_deg" for g in GROUPS for name in ("azimuth", "elevation")]
OUTPUT = ["sequence", "uptime_ms", "utc_ms", "phase", "lat_deg", "lon_deg",
          "ellipsoid_m", "msl_m", "h_accuracy_m", "v_accuracy_m", "speed_accuracy_m_s",
          *VECTOR_COLUMNS, *ANGLE_COLUMNS, "filtered_msl_m", "filtered_up_m_s", "height_sigma_m",
          "gnss_tow_ms", "fix_type", "satellites", "ground_speed_m_s", "course_deg",
          "course_accuracy_deg", "pdop", "gnss_summary_mismatch", "gnss_segment"]

def basis(latitude, longitude):
    phi, lam = map(math.radians, (latitude, longitude))
    sp, cp, sl, cl = math.sin(phi), math.cos(phi), math.sin(lam), math.cos(lam)
    return ((-sl, cl, 0), (-sp*cl, -sp*sl, cp), (cp*cl, cp*sl, sp))

def ecef(lat, lon, height):
    up = basis(lat, lon)[2]
    n = A / math.sqrt(1-E2*up[2]*up[2])
    return ((n+height)*up[0], (n+height)*up[1], (n*(1-E2)+height)*up[2])

def dot(a, b):
    return sum(x*y for x, y in zip(a, b))

def fields(text):
    parsed = {}
    for item in text.split():
        key, value = item.split("=", 1)
        if key in parsed:
            raise ValueError(f"Duplicate measurement field {key}")
        parsed[key] = value
    return parsed

def measurement_int(measurements, key, minimum, maximum):
    raw = measurements.get(key, "")
    if not re.fullmatch(r"-?[0-9]+", raw):
        return None
    try:
        value = int(raw)
    except ValueError:
        return None
    return value if minimum <= value <= maximum else None

def pressure_height(pressure, reference):
    return 44330 * (1 - (pressure / reference)**0.19029496)

def export_event_fields(row):
    result = {key: row[key] for key in EVENT_COLUMNS}
    utc = result["utc_ms"]
    if utc and (not re.fullmatch(r"[0-9]+", utc) or int(utc) > MAX_DISPLAY_UTC_MS):
        result["utc_ms"] = ""
    if not re.fullmatch(r"[a-z-]+", result["phase"]):
        result["phase"] = "unknown"
    return result

def pressure_history(rows):
    first = None
    for row in rows:
        if row["record"] != "ms5611":
            continue
        try:
            measurements = fields(row["measurements"])
        except ValueError:
            continue
        pressure = measurement_int(measurements, "pressure_pa", 10000, 120000)
        if pressure is None:
            continue
        if first is None:
            first = pressure
        result = export_event_fields(row)
        result.update(pressure_pa=pressure, first_pressure_pa=first,
                      height_change_from_first_m=pressure_height(pressure, first))
        temperature = measurement_int(measurements, "temp_centi_c", -4000, 8500)
        if temperature is not None:
            result["temperature_c"] = temperature / 100
        reference = measurement_int(measurements, "reference_pa", 10000, 120000)
        if reference is not None:
            result["recorder_reference_pa"] = reference
            relative = measurement_int(measurements, "relative_mm", -(1 << 31), (1 << 31) - 1)
            if measurements.get("relative_valid") == "1" and relative is not None:
                result["recorder_relative_height_m"] = relative / 1000
        yield result

def decode_pvt(raw, reported=None, diagnostics=None):
    if len(raw) != 92:
        raise ValueError("NAV-PVT length")
    lon, lat, height, msl, hacc, vacc, vn, ve, vd = struct.unpack_from("<iiiiIIiii", raw, 24)
    tow, = struct.unpack_from("<I", raw)
    valid_coords = abs(lat) <= 900000000 and abs(lon) <= 1800000000
    fix_ok = raw[20] in (3, 4) and bool(raw[21] & 1) and not raw[78] & 1
    summary = dict(fix=raw[20], ok=int(fix_ok and valid_coords and tow < WEEK_MS), sv=raw[23],
                   lat_e7=lat, lon_e7=lon, msl_mm=msl, vn_mm_s=vn, ve_mm_s=ve, vd_mm_s=vd)
    try:
        mismatch = any(int(reported[k]) != value for k, value in summary.items() if reported and k in reported)
    except ValueError:
        mismatch = True
    if mismatch and diagnostics is not None:
        diagnostics["summary_mismatches"] += 1
    if not fix_ok:
        return None
    if not valid_coords:
        raise ValueError("coordinate range")
    if tow >= WEEK_MS:
        raise ValueError("GNSS time of week outside its range")
    epoch_day = None
    if raw[11] & 1:
        year, month, day = struct.unpack_from("<HBB", raw, 4)
        try:
            epoch_day = date(year, month, day).toordinal()
        except ValueError:
            pass
    ground_speed, course, speed_acc, course_acc, pdop = struct.unpack_from("<iiIIH", raw, 60)
    return dict(tow=tow, epoch_day=epoch_day, summary_mismatch=int(mismatch), lat=lat/1e7, lon=lon/1e7,
                ellipsoid=height/1000, msl=msl/1000, hacc=hacc/1000, vacc=vacc/1000,
                speed_acc=speed_acc/1000, ground_speed=ground_speed/1000,
                course=course/1e5, course_acc=course_acc/1e5, pdop=pdop/100,
                fix_type=raw[20], satellites=raw[23],
                enu=(ve/1000, vn/1000, -vd/1000))

def vector_columns(prefix, vector, unit):
    east, north, up = vector
    horizontal = math.hypot(east, north)
    length = math.hypot(horizontal, up)
    values = {f"{prefix}_{axis}_{unit}": val for axis, val in
              zip(("east", "north", "up", "magnitude"), (*vector, length))}
    if horizontal > 1e-9:
        values[f"{prefix}_azimuth_deg"] = math.degrees(math.atan2(east, north)) % 360
    if length > 1e-9:
        values[f"{prefix}_elevation_deg"] = math.degrees(math.atan2(up, horizontal))
    return values

class VerticalFilter:
    """Two-state covariance filter for retrospective height and vertical-speed plots."""
    def __init__(self, pvt):
        self.h, self.v = pvt["msl"], pvt["enu"][2]
        self.hh = max(0.5, pvt["vacc"])**2
        self.hv = 0.0
        self.vv = max(0.1, pvt["speed_acc"])**2

    def predict(self, dt):
        q = REPLAY_ACCEL_PSD
        self.h += dt*self.v
        self.hh += 2*dt*self.hv + dt*dt*self.vv + q*dt**3/3
        self.hv += dt*self.vv + q*dt*dt/2
        self.vv += q*dt

    def measure(self, z, sigma, height):
        residual = z - (self.h if height else self.v)
        ph, pv = (self.hh, self.hv) if height else (self.hv, self.vv)
        innovation = (ph if height else pv) + sigma*sigma
        self.h += ph*residual/innovation
        self.v += pv*residual/innovation
        self.hh -= ph*ph/innovation
        self.hv -= ph*pv/innovation
        self.vv -= pv*pv/innovation

def long_receiver_interval(advance, elapsed):
    # Find the GPS week nearest recorder uptime. Allow 0.1% clock drift plus
    # the normal 3.5 s publication gap.
    weeks = (elapsed - advance + WEEK_MS // 2) // WEEK_MS
    receiver_elapsed = advance + weeks * WEEK_MS
    if receiver_elapsed >= WEEK_MS // 2 and abs(elapsed - receiver_elapsed) <= 3500 + elapsed // 1000:
        return receiver_elapsed
    return None

def reconstruct(rows, pad=None, diagnostics=None):
    origin = axes = prior = vertical = baro_reference = None
    last_pressure = last_baro_used = None
    last_fix_ms = None
    last_tow = last_epoch_day = None
    last_dated_epoch = None
    gnss_segment = 0
    for row in rows:
        try:
            ms = int(row["uptime_ms"])
            if row["record"] == "ms5611":
                measurements = fields(row["measurements"])
                p = measurement_int(measurements, "pressure_pa", 10000, 120000)
                if p is not None and diagnostics is not None:
                    diagnostics["pressure_samples"] += 1
                if measurements.get("pressure_trusted", "1") != "1":
                    p = None
                elif p is None:
                    continue
                last_pressure = (ms, p) if p is not None else None
                if pad is not None:
                    temperature = measurement_int(measurements, "temp_centi_c", -4000, 8500)
                    pad.record_pressure(ms, row["phase"], p, temperature)
                continue
            if row["record"] != "gnss":
                continue
            reported = fields(row["measurements"])
            pvt = decode_pvt(bytes.fromhex(reported["pvt_hex"]), reported, diagnostics)
        except (KeyError, TypeError, ValueError):
            if row.get("record") != "gnss":
                continue
            pvt = None
        if pvt is None:
            if prior is not None:
                gnss_segment += 1
            prior = None
            continue
        day = pvt["epoch_day"]
        day_delta = day - last_epoch_day if day is not None and last_epoch_day is not None else None
        elapsed = ms - last_fix_ms if last_fix_ms is not None else 0
        advance = (pvt["tow"] - last_tow) % WEEK_MS if last_tow is not None else 0
        long_gap = calendar_backward = False
        if day is not None and last_dated_epoch is not None:
            dated_day, dated_tow, dated_ms = last_dated_epoch
            calendar_delta = day - dated_day
            calendar_backward = calendar_delta < 0
            if calendar_delta >= 3 and long_receiver_interval(advance, elapsed) is not None:
                dated_interval = long_receiver_interval((pvt["tow"] - dated_tow) % WEEK_MS, ms - dated_ms)
                long_gap = dated_interval is not None and abs(calendar_delta * DAY_MS - dated_interval) < DAY_MS
        if pvt["tow"] == last_tow and not long_gap:
            if last_dated_epoch is None and day is not None and elapsed <= 3500:
                last_dated_epoch = day, last_tow, last_fix_ms
            continue
        if last_tow is not None and not long_gap and (advance >= WEEK_MS // 2 or calendar_backward):
            # A replayed/backward receiver epoch cannot seed a new filter or
            # become a fresh trajectory point. Break derivatives across it.
            if prior is not None:
                gnss_segment += 1
            prior = None
            if diagnostics is not None:
                diagnostics["rejected_epochs"] += 1
            continue
        last_tow, last_epoch_day = pvt["tow"], day
        if day is not None:
            last_dated_epoch = day, last_tow, ms
        pos = ecef(pvt["lat"], pvt["lon"], pvt["ellipsoid"])
        local = basis(pvt["lat"], pvt["lon"])
        if origin is None:
            origin, axes = pos, local
        position = [dot(unit, [p-o for p, o in zip(pos, origin)]) for unit in axes]
        earth_velocity = [dot(pvt["enu"], xyz) for xyz in zip(*local)]
        velocity = [dot(unit, earth_velocity) for unit in axes]
        dt = ((pvt["tow"]-prior[0]) % WEEK_MS)/1000 if prior else None
        ok_dt = (dt is not None and 0.02 <= dt <= 3 and 0 <= ms-last_fix_ms <= 3500
                 and day_delta in (None, 0, 1))
        if prior is not None and not ok_dt:
            gnss_segment += 1
        result = export_event_fields(row)
        result.update(lat_deg=pvt["lat"], lon_deg=pvt["lon"], ellipsoid_m=pvt["ellipsoid"],
                      msl_m=pvt["msl"], h_accuracy_m=pvt["hacc"], v_accuracy_m=pvt["vacc"],
                      speed_accuracy_m_s=pvt["speed_acc"], gnss_tow_ms=pvt["tow"],
                      fix_type=pvt["fix_type"], satellites=pvt["satellites"],
                      ground_speed_m_s=pvt["ground_speed"], course_deg=pvt["course"],
                      course_accuracy_deg=pvt["course_acc"], pdop=pvt["pdop"],
                      gnss_summary_mismatch=pvt["summary_mismatch"], gnss_segment=gnss_segment)
        result.update(vector_columns("position", position, "m"))
        result.update(vector_columns("velocity", velocity, "m_s"))
        if ok_dt:
            accel = [(v-old)/dt for v, old in zip(velocity, prior[1])]
            result.update(vector_columns("acceleration", accel, "m_s2"))
            vertical.predict(dt)
            vertical.measure(pvt["msl"], max(0.5, pvt["vacc"]), True)
            vertical.measure(pvt["enu"][2], max(0.1, pvt["speed_acc"]), False)
        else:
            vertical = VerticalFilter(pvt)
        if last_pressure and 0 <= ms-last_pressure[0] <= 1500 and last_pressure != last_baro_used:
            if baro_reference is None:
                baro_reference = last_pressure[1], pvt["msl"]
            else:
                p0, h0 = baro_reference
                baro_height = h0 + pressure_height(last_pressure[1], p0)
                vertical.measure(baro_height, 3.0, True)
            last_baro_used = last_pressure
        result.update(filtered_msl_m=vertical.h, filtered_up_m_s=vertical.v,
                      height_sigma_m=math.sqrt(max(0, vertical.hh)))
        if pad is not None:
            result.update(pad.record_fix(ms, row["phase"], pos, local, earth_velocity,
                                         pvt, dt if ok_dt else None))
        prior, last_fix_ms = (pvt["tow"], velocity), ms
        yield result

def csv_records(path, stream):
    # Recorder CSV uses one LF-terminated physical line per record. A damaged
    # quote must never absorb valid rows that follow, and a torn tail may look valid.
    line_number = 0
    while True:
        line = stream.readline(MAX_RECORD_CHARS + 1)
        if not line:
            break
        line_number += 1
        if len(line) > MAX_RECORD_CHARS:
            raise ValueError(f"{path.name} line {line_number}: recorder row exceeds {MAX_RECORD_CHARS} characters")
        if line.endswith("\n"):
            try:
                yield next(csv.reader([line], strict=True))
            except csv.Error as exc:
                raise ValueError(f"{path.name} line {line_number}: {exc}") from exc

def read_segments(paths):
    # A failed card sync can replay the most recent batch in a new segment.
    last_sequence = None
    last_time = -1
    recent = OrderedDict()
    for path in paths:
        with path.open("r", encoding="ascii", errors="replace", newline="") as stream:
            reader = csv_records(path, stream)
            if next(reader, None) != INPUT_COLUMNS:
                raise ValueError(f"{path.name} has an unknown CSV header")
            for values in reader:
                if len(values) < 5 or not values[4]:
                    continue
                damaged = len(values) != len(INPUT_COLUMNS) or not values[5]
                if damaged and values[4] != "gnss":
                    continue
                row = dict(zip(INPUT_COLUMNS, values))
                try:
                    if not all(re.fullmatch(r"-?[0-9]+", part) for part in values[:2]):
                        raise ValueError("Nondecimal sequence or uptime")
                    seq, ms = int(values[0]), int(values[1])
                except ValueError:
                    if values[4] == "gnss":
                        row["measurements"] = ""
                        yield row
                    continue
                signature = (ms, *values[2:])
                if not 0 <= seq <= 0xffffffff:
                    raise ValueError("Sequence outside the recorder's uint32 range")
                if not 0 <= ms < (1 << 64):
                    raise ValueError("Uptime outside the recorder's uint64 range")
                if seq in recent:
                    if recent.get(seq) != signature:
                        raise ValueError("Sequence overlap differs between files; select segments from one recorder boot")
                    continue
                if last_sequence is not None and (seq - last_sequence) % (1 << 32) >= (1 << 31):
                    raise ValueError("Sequence moved backwards outside the retained overlap")
                if ms < last_time:
                    raise ValueError("Uptime moved backwards; use segments from one recorder boot")
                recent[seq] = signature
                if len(recent) > 512:
                    recent.popitem(last=False)
                last_sequence, last_time = seq, ms
                if damaged:
                    # Preserve a recognizable GNSS interruption for derivative and filter resets.
                    row["measurements"] = ""
                row.update(sequence=str(seq), uptime_ms=str(ms))
                yield row

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", metavar="LOG", type=Path, nargs="+", help="recorder files from one boot, in order")
    parser.add_argument("-o", "--output", required=True, type=Path, help="new CSV file")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--pad-ned", action="store_true",
                      help="include pad-relative GNSS/pressure estimates (requires NumPy and SciPy)")
    mode.add_argument("--pressure-only", action="store_true",
                      help="export pressure and relative height at barometer sample times, without GNSS")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output filename")
    pad = None
    columns = PRESSURE_OUTPUT if args.pressure_only else OUTPUT
    if args.pad_ned:
        try:
            from pad_ned import COLUMNS, PadNedReplay
        except ModuleNotFoundError as exc:
            if exc.name not in {"numpy", "scipy"}:
                raise
            parser.error("--pad-ned requires NumPy and SciPy in this Python environment")
        pad = PadNedReplay(REPLAY_ACCEL_PSD)
        columns = [*OUTPUT, *COLUMNS]
    count = 0
    diagnostics = Counter()
    try:
        with tempfile.TemporaryFile(mode="w+", newline="", encoding="utf-8") as work:
            writer = csv.DictWriter(work, fieldnames=columns)
            writer.writeheader()
            rows = read_segments(args.logs)
            values_to_write = pressure_history(rows) if args.pressure_only else reconstruct(rows, pad, diagnostics)
            for values in values_to_write:
                writer.writerow({k: round(v, 7) if isinstance(v, float) else v for k, v in values.items()})
                count += 1
            if diagnostics["summary_mismatches"]:
                print(f"GNSS summary discrepancies: {diagnostics['summary_mismatches']}", file=sys.stderr)
            if diagnostics["rejected_epochs"]:
                print(f"GNSS backward/replayed epochs rejected: {diagnostics['rejected_epochs']}", file=sys.stderr)
            if count == 0:
                if args.pressure_only:
                    raise ValueError("No valid MS5611 pressure samples in input")
                if diagnostics["pressure_samples"]:
                    raise ValueError("No valid full NAV-PVT epochs in input. Use --pressure-only to export "
                                     f"the {diagnostics['pressure_samples']} recorded pressure sample(s).")
                raise ValueError("No valid full NAV-PVT epochs in input")
            if pad is not None and pad.origin is None:
                raise ValueError("--pad-ned requires a valid 3D GNSS fix labeled on-pad")
            work.seek(0)
            destination = args.output.open("x", newline="", encoding="utf-8")
            try:
                with destination:
                    shutil.copyfileobj(work, destination)
                    destination.flush()
            except (OSError, KeyboardInterrupt):
                args.output.unlink(missing_ok=True)
                raise
    except (OSError, ValueError) as exc:
        parser.exit(2, f"{exc}\n")
    records = "pressure samples" if args.pressure_only else "valid GNSS epochs"
    print(f"{count} {records} written to {args.output}")
    return 0 if count else 1

if __name__ == "__main__":
    sys.exit(main())
