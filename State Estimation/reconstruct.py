"""Reconstruct a recorded session in ENU, with optional pad-relative NED estimates."""
import argparse
from collections import Counter, OrderedDict
import csv
from datetime import date
import math
import shutil
import struct
import tempfile
import sys
from pathlib import Path

A = 6378137.0
E2 = 6.6943799901413165e-3
WEEK_MS = 604800000
REPLAY_ACCEL_PSD = 4.0  # White-acceleration spectral density in m²/s³
GROUPS = ("position", "velocity", "acceleration")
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
    return dict(item.split("=", 1) for item in text.split())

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

def reconstruct(rows, pad=None, diagnostics=None):
    origin = axes = prior = vertical = baro_reference = None
    last_pressure = last_baro_used = None
    last_fix_ms = None
    last_tow = last_epoch_day = None
    gnss_segment = 0
    for row in rows:
        try:
            ms = int(row["uptime_ms"])
            if row["record"] == "ms5611":
                measurements = fields(row["measurements"])
                p = int(measurements["pressure_pa"])
                if 10000 <= p <= 120000:
                    last_pressure = ms, p
                    if pad is not None:
                        pad.record_pressure(ms, row["phase"], p, measurements.get("temp_centi_c"))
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
        new_week = day is not None and last_epoch_day is not None and day - last_epoch_day >= 7
        if pvt["tow"] == last_tow and not new_week:
            if last_epoch_day is None:
                last_epoch_day = day
            continue
        last_tow, last_epoch_day = pvt["tow"], day
        pos = ecef(pvt["lat"], pvt["lon"], pvt["ellipsoid"])
        local = basis(pvt["lat"], pvt["lon"])
        if origin is None:
            origin, axes = pos, local
        position = [dot(unit, [p-o for p, o in zip(pos, origin)]) for unit in axes]
        earth_velocity = [dot(pvt["enu"], xyz) for xyz in zip(*local)]
        velocity = [dot(unit, earth_velocity) for unit in axes]
        dt = ((pvt["tow"]-prior[0]) % WEEK_MS)/1000 if prior else None
        ok_dt = dt is not None and 0.02 <= dt <= 3 and last_fix_ms is not None and 0 <= ms-last_fix_ms <= 3500
        result = {key: row[key] for key in ("sequence", "uptime_ms", "utc_ms", "phase")}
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
                baro_height = h0+44330*(1-(last_pressure[1]/p0)**0.19029496)
                vertical.measure(baro_height, 3.0, True)
            last_baro_used = last_pressure
        result.update(filtered_msl_m=vertical.h, filtered_up_m_s=vertical.v,
                      height_sigma_m=math.sqrt(max(0, vertical.hh)))
        if pad is not None:
            result.update(pad.record_fix(ms, row["phase"], pos, local, earth_velocity,
                                         pvt, dt if ok_dt else None))
        prior, last_fix_ms = (pvt["tow"], velocity), ms
        yield result

def read_segments(paths):
    # A failed card sync can replay the most recent batch in a new segment.
    last_sequence = None
    last_time = -1
    recent = OrderedDict()
    for path in paths:
        with path.open("r", encoding="ascii", errors="replace", newline="") as stream:
            # The recorder terminates every committed row with LF. A power cut can
            # leave a valid-looking prefix of a number at the end of an old segment.
            reader = csv.DictReader(line for line in stream if line.endswith("\n"))
            if reader.fieldnames != ["sequence", "uptime_ms", "utc_ms", "phase", "record", "measurements"]:
                raise ValueError(f"{path.name} has an unknown CSV header")
            for row in reader:
                if None in row or not row.get("measurements") or not row.get("record"):
                    continue
                try:
                    seq, ms = int(row["sequence"]), int(row["uptime_ms"])
                except (KeyError, ValueError, TypeError):
                    continue
                signature = (ms, row.get("utc_ms"), row.get("phase"), row.get("record"), row.get("measurements"))
                if not 0 <= seq <= 0xffffffff:
                    raise ValueError("Sequence outside the recorder's uint32 range")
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
                yield row

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", metavar="LOG", type=Path, nargs="+", help="recorder files from one boot, in order")
    parser.add_argument("-o", "--output", required=True, type=Path, help="new CSV file")
    parser.add_argument("--pad-ned", action="store_true",
                        help="include pad-relative GNSS/pressure estimates (requires NumPy and SciPy)")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output filename")
    pad = None
    columns = OUTPUT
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
            for values in reconstruct(read_segments(args.logs), pad, diagnostics):
                writer.writerow({k: round(v, 7) if isinstance(v, float) else v for k, v in values.items()})
                count += 1
            if diagnostics["summary_mismatches"]:
                print(f"GNSS summary discrepancies: {diagnostics['summary_mismatches']}", file=sys.stderr)
            if count == 0:
                raise ValueError("No valid full NAV-PVT epochs in input")
            if pad is not None and pad.origin is None:
                raise ValueError("--pad-ned requires a valid 3D GNSS fix labeled on-pad")
            work.seek(0)
            with args.output.open("x", newline="", encoding="utf-8") as destination:
                try:
                    shutil.copyfileobj(work, destination)
                    destination.flush()
                except OSError:
                    destination.close()
                    args.output.unlink(missing_ok=True)
                    raise
    except (OSError, ValueError) as exc:
        parser.exit(2, f"{exc}\n")
    print(f"{count} valid GNSS epochs written to {args.output}")
    return 0 if count else 1

if __name__ == "__main__":
    sys.exit(main())
