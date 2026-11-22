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
  return {
    towMs: view.getUint32(0, true),
    date: valid & 1 ? [view.getUint16(4, true), pad(bytes[6]), pad(bytes[7])].join('-') : null,
    time: valid & 2 ? [bytes[8], bytes[9], bytes[10]].map(pad).join(':') : null,
    resolved: Boolean(valid & 4),
    timeAccuracyNs: view.getUint32(12, true),
    fractionNs: view.getInt32(16, true),
    valid3d: [3, 4].includes(bytes[20]) && Boolean(bytes[21] & 1) && !(bytes[78] & 1),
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
  if (kind === 'gnss' && v.pvt_hex)
    record.receiver = decodeReceiver(v.pvt_hex);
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

export class Session {
  constructor() {
    this.latest = {};
    this.samples = [];
    this.interval = 500;
    this.next = 0;
    this.last = null;
    this.lastFix = null;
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
    const existing = this.latest[slot];
    const restarted = existing && r.ms + 1000 < existing.ms && r.seq < existing.seq;
    const bootAgain = r.kind === 'boot' && r.seq === 1 && this.last &&
        this.last.ms > r.ms + 1000 && (existing || ['landed', 'recovered'].includes(this.last.phase));
    if (restarted || bootAgain)
      Object.assign(this, new Session(), {generation: this.generation + 1});
    if (this.latest[slot] && this.latest[slot].seq === r.seq)
      return;
    // A round-robin link can interleave sources out of acquisition order.
    if (this.latest[slot] && (this.latest[slot].ms > r.ms ||
        (this.latest[slot].ms === r.ms && this.latest[slot].seq > r.seq)))
      return;
    if (r.kind==='lsm6') {
      const previous=this.latest.lsm6;
      const interval=previous?(r.ms-previous.ms)/1000:0;
      const values={};
      for(const axis of ['x','y','z']) {
        const field='g'+axis+'_raw';
        if (!Number.isFinite(r.v[field])) continue;
        const bias=this.latest.gyro_bias?.v[field] || 0;
        values[axis+'_deg_s']=Math.round((r.v[field]-bias)*0.07*1000)/1000;
        if (interval>0 && interval<=1 && Number.isFinite(previous.v[field]))
          values[axis+'_deg_s2']=Math.round((r.v[field]-previous.v[field])*0.07/interval*1000)/1000;
      }
      this.latest.angular={...r,kind:'angular',v:values};
    }
    this.latest[slot] = r;
    if ((slot === 'gnss' || slot === 'estimate') && position(r) &&
        (!this.lastFix || r.ms >= this.lastFix.ms))
      this.lastFix = r;
    if (slot === 'last_location' && position(r) && Number.isSafeInteger(r.v.fix_age_ms) &&
        r.v.fix_age_ms >= 0 && r.v.fix_age_ms <= r.ms) {
      const ms = r.ms - r.v.fix_age_ms;
      if (!this.lastFix || ms > this.lastFix.ms)
        this.lastFix = {...r, ms, utc: r.utc ? r.utc - r.v.fix_age_ms : null};
    }
    this.records++;
    if (!this.last || r.ms > this.last.ms || (r.ms === this.last.ms && r.seq > this.last.seq))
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
    return {last: this.last, latest: {...this.latest}, lastFix: this.lastFix};
  }
}
