export const header = 'sequence,uptime_ms,utc_ms,phase,record,measurements';

export function crc(text) {
  let crc = 0xffff;
  for (let i = 0; i < text.length; i++) {
    crc ^= text.charCodeAt(i) << 8;
    for (let bit = 0; bit < 8; bit++)
      crc = (crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1) & 0xffff;
  }
  return crc;
}
export function frame(payload) {
  return '@' + payload + '*' + crc(payload).toString(16).padStart(4, '0').toUpperCase() + '\n';
}
export function unframe(line) {
  const m = /^@([^@*\r\n]{1,632})\*([0-9A-F]{4})\r?$/i.exec(line);
  return m && crc(m[1]) === parseInt(m[2], 16) ? m[1] : null;
}
function eventClock(seq, tick, utc) {
  for (const field of [seq, tick])
    if (!/^\d+$/.test(field))
      return false;
  return /^\d*$/.test(utc) && Number(seq) <= 0xffffffff && Number(tick) <= 8.64e15 &&
      Number(utc) <= 8.64e15;
}

export function estimateHeader(line) {
  const cols = line.trim().split(',');
  if (cols.slice(0, 4).join(',') !== 'sequence,uptime_ms,utc_ms,phase')
    return null;
  const required =
      ['lat_deg', 'lon_deg', 'msl_m', 'velocity_magnitude_m_s', 'filtered_msl_m', 'height_sigma_m'];
  return required.every(key => cols.includes(key)) && cols.length <= 64 ? cols : null;
}

export function parseEstimate(line, cols) {
  if (line.length > 3072)
    return null;
  const data = line.trimEnd().split(',');
  if (data.length !== cols.length || !eventClock(...data.slice(0, 3)) || !/^[a-z-]+$/.test(data[3]))
    return null;
  const v = Object.create(null);
  for (let i = 4; i < cols.length; i++) {
    if (data[i] === '')
      continue;
    const n = Number(data[i]);
    if (!Number.isFinite(n))
      return null;
    v[cols[i]] = n;
  }
  if (!Number.isFinite(v.lat_deg) || !Number.isFinite(v.lon_deg) || Math.abs(v.lat_deg) > 90 ||
      Math.abs(v.lon_deg) > 180)
    return null;
  return {
    seq: Number(data[0]),
    ms: Number(data[1]),
    utc: data[2] ? Number(data[2]) : null,
    phase: data[3],
    kind: 'estimate',
    v
  };
}

// UBX-NAV-PVT, u-blox M9 SPG 4.04. Keep receiver time separate from accepted recorder UTC.
function decodeReceiver(hex) {
  const bytes = Uint8Array.from(hex.match(/../g), pair => parseInt(pair, 16));
  const view = new DataView(bytes.buffer);
  const valid = bytes[11];
  const pad = n => String(n).padStart(2, '0');
  const date = [String(view.getUint16(4, true)).padStart(4, '0'), pad(bytes[6]), pad(bytes[7])].join('-');
  const midnight = (valid & 1) ? Date.parse(date) : NaN;
  const validDate = Number.isFinite(midnight) && new Date(midnight).toISOString().slice(0, 10) === date;
  const towMs = view.getUint32(0, true);
  const lon = view.getInt32(24, true), lat = view.getInt32(28, true);
  const valid3d = [3, 4].includes(bytes[20]) && Boolean(bytes[21] & 1) && !(bytes[78] & 1) &&
      towMs < 604800000 && Math.abs(lat) <= 900000000 && Math.abs(lon) <= 1800000000;
  return {
    towMs,
    date: validDate ? date : null,
    epochDay: validDate ? midnight / 86400000 : null,
    time: valid & 2 ? [bytes[8], bytes[9], bytes[10]].map(pad).join(':') : null,
    resolved: Boolean(valid & 4),
    timeAccuracyNs: view.getUint32(12, true),
    fractionNs: view.getInt32(16, true),
    valid3d,
    summary: {
      fix: bytes[20], ok: Number(valid3d), sv: bytes[23], lat_e7: lat, lon_e7: lon,
      msl_mm: view.getInt32(36, true), vn_mm_s: view.getInt32(48, true),
      ve_mm_s: view.getInt32(52, true), vd_mm_s: view.getInt32(56, true)
    },
    ellipsoidM: view.getInt32(32, true) / 1000,
    horizontalAccuracyM: view.getUint32(40, true) / 1000,
    verticalAccuracyM: view.getUint32(44, true) / 1000,
    groundSpeed: view.getInt32(60, true) / 1000,
    courseDeg: view.getInt32(64, true) / 100000,
    speedAccuracy: view.getUint32(68, true) / 1000,
    courseAccuracyDeg: view.getUint32(72, true) / 100000,
    pdop: view.getUint16(76, true) / 100
  };
}

export function parseRow(line) {
  if (line.length > 640)
    return null;
  const columns = line.trimEnd().split(',');
  if (columns.length !== 6)
    return null;
  const [seq, tick, utc, phase, kind, data] = columns;
  if (!eventClock(seq, tick, utc))
    return null;
  if (!/^[a-z-]+$/.test(phase) || !/^[a-z][a-z0-9_]*$/.test(kind))
    return null;
  const v = Object.create(null);
  for (const pair of data.split(' ')) {
    const field = /^([a-z][a-z0-9_]*)=(-?\d+|[0-9a-f]+)$/i.exec(pair);
    if (!field)
      return null;
    if (field[1] === 'pvt_hex') {
      if (field[2].length !== 184 || !/^[0-9a-f]+$/i.test(field[2]))
        return null;
      v.pvt_hex = field[2];
    } else {
      if (!/^-?\d+$/.test(field[2]))
        return null;
      v[field[1]] = Number(field[2]);
    }
  }
  const record = {seq: Number(seq), ms: Number(tick), utc: utc ? Number(utc) : null, phase, kind, v};
  if (v.sample_us32 !== undefined) {
    if (!Number.isInteger(v.sample_us32) || v.sample_us32 < -0x80000000 || v.sample_us32 > 0xffffffff)
      return null;
    v.sample_us32 >>>= 0; // Older firmware emitted the same counter as signed int32.
  }
  if (kind === 'gnss' && v.pvt_hex) {
    record.receiver = decodeReceiver(v.pvt_hex);
    const summary = record.receiver.summary;
    record.summaryMismatch = Object.keys(summary).some(k => k in v && v[k] !== summary[k]);
    Object.assign(v, summary);
  }
  return record;
}

export function position(record) {
  const v = record?.v;
  if (record?.kind === 'estimate')
    return {lat: v.lat_deg, lon: v.lon_deg, msl: v.msl_m, speed: v.velocity_magnitude_m_s};
  if (!v || v.ok !== 1 || record.receiver?.valid3d === false ||
      ![3, 4].includes(v.fix) || !Number.isFinite(v.lat_e7) ||
      !Number.isFinite(v.lon_e7) || Math.abs(v.lat_e7) > 9e8 || Math.abs(v.lon_e7) > 18e8)
    return null;
  return {
    lat: v.lat_e7 / 1e7,
    lon: v.lon_e7 / 1e7,
    msl: Number.isFinite(v.msl_mm) ? v.msl_mm / 1000 : null,
    speed: [v.ve_mm_s, v.vn_mm_s, v.vd_mm_s].every(Number.isFinite) ?
        Math.hypot(v.ve_mm_s, v.vn_mm_s, v.vd_mm_s) / 1000 : null
  };
}

function laterSequence(candidate, previous) {
  const distance = (candidate - previous) >>> 0;
  return distance > 0 && distance < 0x80000000;
}

export class Session {
  constructor() {
    this.latest = {};
    this.samples = [];
    this.interval = 500;
    this.next = 0;
    this.last = null;
    this.lastFix = null;
    this.lastGnssPacket = null;
    this.lastReceiverTow = null;
    this.lastReceiverDay = null;
    this.gnssSegment = 0;
    this.summaryMismatches = 0;
    this.pendingBoot = null;
    this.startupTimes = new Map();
    this.records = 0;
    this.bad = 0;
    this.generation = 0;
  }
  add(r) {
    let slot = r.kind;
    if (r.kind === 'nav_track' || r.kind === 'location')
      slot = 'gnss';
    if (r.kind === 'height')
      slot = 'ms5611';
    const existing = slot === 'gnss' ? this.lastGnssPacket : this.latest[slot];
    const behind = this.last && r.ms < this.last.ms;
    const boot = r.kind === 'boot' && r.seq === 1 && r.phase === 'calibration';
    if (boot && this.last) {
      if (existing && existing.ms !== r.ms) {
        Object.assign(this, new Session(), {generation: this.generation + 1});
      } else if (behind) {
        this.pendingBoot = r;
        return;
      }
    } else if (this.pendingBoot && !boot) {
      const candidate = this.pendingBoot;
      if (!behind) this.pendingBoot = null;
      if (behind && slot !== 'gnss' && existing && this.startupTimes.get(r.seq) !== r.ms &&
          r.ms < existing.ms && r.seq < existing.seq && r.seq > 1 &&
          r.ms >= candidate.ms && r.phase === 'calibration') {
        Object.assign(this, new Session(), {generation: this.generation + 1});
        this.add(candidate);
      }
    }
    // A round-robin link can interleave sources out of acquisition order.
    const previousSlot = slot === 'gnss' ? this.lastGnssPacket : this.latest[slot];
    if (previousSlot && (previousSlot.seq === r.seq || previousSlot.ms > r.ms || (previousSlot.ms === r.ms &&
        !laterSequence(r.seq, previousSlot.seq))))
      return;
    if (r.kind==='lsm6') {
      const previous=this.latest.lsm6;
      const publishedMs = previous ? r.ms - previous.ms : 0;
      const captured = previous?.v.sample_us32 !== undefined && r.v.sample_us32 !== undefined;
      const interval = captured && publishedMs >= 0 && publishedMs <= 1000 ?
          ((r.v.sample_us32 - previous.v.sample_us32) >>> 0) / 1e6 : publishedMs / 1000;
      const values={};
      for(const axis of ['x','y','z']) {
        const field='g'+axis+'_raw';
        if (!Number.isFinite(r.v[field])) continue;
        const bias=this.latest.gyro_bias?.v[field] || 0;
        values[axis+'_deg_s']=Math.round((r.v[field]-bias)*0.07*1000)/1000;
        if (interval>0 && interval<=1 && Number.isFinite(previous.v[field]))
          values[axis+'_deg_s2']=Math.round((r.v[field]-previous.v[field])*0.07/interval*1000)/1000;
      }
      this.latest.angular={...r,kind:'angular',coarseTiming:!captured,v:values};
    }
    let observation = r;
    if (slot === 'estimate') {
      if (Number.isSafeInteger(r.v.gnss_segment) && r.v.gnss_segment >= 0) this.gnssSegment = r.v.gnss_segment;
      if (r.v.gnss_summary_mismatch === 1) this.summaryMismatches++;
    }
    if (slot === 'gnss') {
      this.lastGnssPacket = r;
      if (r.summaryMismatch) this.summaryMismatches++;
      if (r.receiver && position(r)) {
        // Equal time-of-week can also recur on a different GPS week.
        const day = r.receiver.epochDay;
        const newWeek = day !== null && this.lastReceiverDay !== null && day - this.lastReceiverDay >= 7;
        if (this.lastReceiverTow === r.receiver.towMs && !newWeek) {
          observation = this.latest.gnss;
          if (this.lastReceiverDay === null) this.lastReceiverDay = day;
        } else {
          this.lastReceiverTow = r.receiver.towMs;
          this.lastReceiverDay = day;
        }
      }
      if (position(this.latest.gnss) && !position(observation)) this.gnssSegment++;
    }
    this.latest[slot] = observation;
    if ((slot === 'gnss' || slot === 'estimate') && position(observation) &&
        (!this.lastFix || observation.ms >= this.lastFix.ms))
      this.lastFix = observation;
    if (slot === 'last_location' && position(r) && Number.isSafeInteger(r.v.fix_age_ms) &&
        r.v.fix_age_ms >= 0 && r.v.fix_age_ms <= r.ms) {
      const ms = r.ms - r.v.fix_age_ms;
      if (!this.lastFix || ms > this.lastFix.ms)
        this.lastFix = {...r, ms, utc: r.utc ? r.utc - r.v.fix_age_ms : null};
    }
    this.records++;
    // A previously seen startup row cannot corroborate another boot with the same timestamp.
    if (this.startupTimes.size < 512 && r.phase === 'calibration') this.startupTimes.set(r.seq, r.ms);
    if (!this.last || r.ms > this.last.ms || (r.ms === this.last.ms &&
        laterSequence(r.seq, this.last.seq)))
      this.last = r;
    const prior = this.samples.at(-1)?.last;
    const event = this.last === r && (r.kind === 'apogee_report' ||
        (r.kind === 'phase' && prior?.phase !== r.phase));
    if (this.last.ms >= this.next || event) {
      if (r.kind === 'apogee_report' && prior?.phase === 'apogee' && prior.ms === r.ms)
        this.samples.pop();
      this.samples.push(this.snapshot());
      this.next = this.last.ms + this.interval;
      if (this.samples.length >= 4096) {
        this.samples = this.samples.filter((point, i) => !(i % 2) ||
            point.last.kind === 'phase' || point.last.kind === 'apogee_report');
        this.interval *= 2;
      }
    }
  }
  close() {
    if (this.last)
      this.samples.push(this.snapshot());
  }
  snapshot() {
    return {last: this.last, latest: {...this.latest}, lastFix: this.lastFix, gnssSegment: this.gnssSegment};
  }
}
