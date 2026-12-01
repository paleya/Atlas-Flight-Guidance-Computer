export const header = 'sequence,uptime_ms,utc_ms,phase,record,measurements';
export const motionFreshMs = 1500;
const gpsWeekMs = 604800000, dayMs = 86400000;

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
  return m && !/[^\x20-\x7e]/.test(m[1]) && crc(m[1]) === parseInt(m[2], 16) ? m[1] : null;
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
  return required.every(key => cols.includes(key)) && cols.length <= 64 &&
      new Set(cols).size === cols.length ? cols : null;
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
    if (!/^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:e[+-]?\d+)?$/i.test(data[i]))
      return null;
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
      towMs < gpsWeekMs && Math.abs(lat) <= 900000000 && Math.abs(lon) <= 1800000000;
  return {
    towMs,
    date: validDate ? date : null,
    epochDay: validDate ? midnight / dayMs : null,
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
  if (!/^[a-z-]+$/.test(phase) || !/^[a-z][a-z0-9_]*$/.test(kind) || kind === 'estimate')
    return null;
  const v = Object.create(null);
  for (const pair of data.split(' ')) {
    const field = /^([a-z][a-z0-9_]*)=(-?\d+|[0-9a-f]+)$/i.exec(pair);
    if (!field || Object.hasOwn(v, field[1]))
      return null;
    if (field[1] === 'pvt_hex') {
      if (kind !== 'gnss' || field[2].length !== 184 || !/^[0-9a-f]+$/i.test(field[2]))
        return null;
      v.pvt_hex = field[2];
    } else {
      if (!/^-?\d+$/.test(field[2]))
        return null;
      const word = Number(field[2]);
      if (word < -0x80000000 || word > 0xffffffff)
        return null;
      // Historical CSVs printed these unsigned words through signed int32.
      const unsigned = field[1] === 'sample_us32' || kind === 'estimator_status' ||
          kind === 'estimator_timing' || (kind === 'roll_control' && field[1] === 'pwm_timeouts');
      v[field[1]] = unsigned ? word >>> 0 : word;
    }
  }
  const record = {seq: Number(seq), ms: Number(tick), utc: utc ? Number(utc) : null, phase, kind, v};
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

function duplicateOrOlder(seq, ms, previous) {
  return previous && (previous.seq === seq || previous.ms > ms ||
      (previous.ms === ms && !laterSequence(seq, previous.seq)));
}

function receiverAdvance(tow, previousTow) {
  return (tow + gpsWeekMs - previousTow) % gpsWeekMs;
}

// Use recorder time to unwrap multi-day intervals. Allow publication jitter and clock drift.
function coherentLongReceiverGap(advance, elapsed) {
  const weeks = Math.round((elapsed - advance) / gpsWeekMs);
  const receiverElapsed = advance + weeks * gpsWeekMs;
  return receiverElapsed >= gpsWeekMs / 2 && Math.abs(receiverElapsed - elapsed) <= 3500 + elapsed / 1000 ?
      receiverElapsed : null;
}

export function atOrAfter(record, earlier) {
  if (!record) return false;
  if (!earlier || record.ms !== earlier.ms) return !earlier || record.ms > earlier.ms;
  return record.seq === earlier.seq || laterSequence(record.seq, earlier.seq);
}

// Gaps from the recorder's own status can precede the next full GNSS row.
export function recorderFixIssue(status, observation, time) {
  if (!atOrAfter(status, observation) || time < status.ms) return '';
  const {gnss_fix_ok: ok, gnss_fix_age_ms: fixAge} = status.v;
  if (ok === 0) return 'Recorder reports no valid 3D fix';
  if (ok === -1) return 'Waiting for a receiver observation';
  if (ok === 1 && fixAge >= 0 && fixAge + time - status.ms >= 6000)
    return 'Recorder fix stale';
  return '';
}

const chartSeries = {
  ms5611: ['relative'], estimated_motion: ['estimated'],
  gnss: ['track', 'msl', 'speed'], estimate: ['track', 'msl', 'speed', 'filtered']
};

// Scaled telemetry fields use INT32_MIN for a value that cannot be represented.
export const scaledScalar = (v, scale) => Number.isFinite(v) && v !== -2147483648 ? v / scale : null;

export function chartValue(row, series) {
  if (series === 'estimated')
    return row.v.valid === 1 ? scaledScalar(row.v.pd_mm, -1000) : null;
  if (series === 'relative')
    return row.v.relative_valid === 1 ? scaledScalar(row.v.relative_mm, 1000) : null;
  if (series === 'filtered') return row.v.filtered_msl_m;
  return position(row)?.[series === 'track' ? 'lat' : series];
}

export class Session {
  constructor() {
    this.latest = Object.create(null);
    this.samples = [];
    this.interval = 500;
    this.next = 0;
    this.last = null;
    this.lastFix = null;
    this.lastGnssLoss = null;
    this.lastMotionLoss = null;
    this.hilStateSince = null;
    this.lastPressureLoss = null;
    this.lastGnssPacket = null;
    this.lastMotionPacket = null;
    this.lastReceiverTow = null;
    this.lastReceiverMs = null;
    this.datedReceiver = null;
    this.gnssSegment = 0;
    this.chartSegments = {relative: 0, estimated: 0, track: 0, msl: 0, speed: 0, filtered: 0};
    this.summaryMismatches = 0;
    this.pendingBoot = null;
    this.startupTimes = new Map();
    this.records = 0;
    this.bad = 0;
    this.generation = 0;
  }
  rejectRow(line) {
    this.bad++;
    if (!line) return;
    const [seq, ms, utc, , kind] = line.trimEnd().split(',', 5);
    const motion = kind === 'estimated_motion';
    if (!motion && kind !== 'gnss' && kind !== 'location' && kind !== 'nav_track') return;
    if (eventClock(seq, ms, utc)) {
      const slot = motion ? 'lastMotionPacket' : 'lastGnssPacket';
      if (duplicateOrOlder(Number(seq), Number(ms), this[slot])) return;
      this[slot] = {seq: Number(seq), ms: Number(ms)};
    }
    if (motion) {
      if (this.latest.estimated_motion) this.chartSegments.estimated++;
      delete this.latest.estimated_motion;
      return;
    }
    if (position(this.latest.gnss)) this.gnssSegment++;
    delete this.latest.gnss;
  }
  restart(onRestart) {
    if (onRestart) onRestart(Object.assign(new Session(), this));
    Object.assign(this, new Session(), {generation: this.generation + 1});
  }
  add(r, onRestart) {
    let slot = r.kind;
    if (r.kind === 'nav_track' || r.kind === 'location')
      slot = 'gnss';
    if (r.kind === 'height')
      slot = 'ms5611';
    const priorPacket = () => slot === 'gnss' ? this.lastGnssPacket :
        slot === 'estimated_motion' ? this.lastMotionPacket : this.latest[slot];
    const existing = priorPacket();
    const behind = this.last && r.ms < this.last.ms;
    const boot = r.kind === 'boot' && r.seq === 1 && r.phase === 'calibration';
    if (boot && this.last) {
      if (existing && existing.ms !== r.ms) {
        this.restart(onRestart);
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
        this.restart(onRestart);
        this.add(candidate);
      }
    }
    // A round-robin link can interleave sources out of acquisition order.
    const previousSlot = priorPacket();
    if (duplicateOrOlder(r.seq, r.ms, previousSlot))
      return;
    // Preserve room for extensions while bounding corrupt/unknown record kinds.
    if (!Object.hasOwn(this.latest, slot) && Object.keys(this.latest).length >= 128) {
      this.bad++;
      return;
    }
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
    // Roll and servo records carry no HIL session ID. Keep the first status
    // in this state so a replay or live view can exclude earlier samples.
    if (slot === 'hil_status' && (!previousSlot || r.v.session !== previousSlot.v.session ||
        r.v.enabled !== previousSlot.v.enabled || r.v.ready !== previousSlot.v.ready)) {
      this.hilStateSince = r;
    }
    if (slot === 'flight_status' && recorderFixIssue(r, null, r.ms)) this.lastGnssLoss = r;
    if (slot === 'flight_status' && r.v.pressure_trusted === 0) this.lastPressureLoss = r;
    if (slot === 'estimator_status' && r.v.valid === 0) this.lastMotionLoss = r;
    if (slot === 'flight_status' && this.latest.gnss && position(this.latest.gnss) &&
        recorderFixIssue(r, this.latest.gnss, r.ms) &&
        !recorderFixIssue(previousSlot, this.latest.gnss, previousSlot?.ms))
      this.gnssSegment++;
    if (slot === 'estimator_status' && r.v.valid === 0 && this.latest.estimated_motion?.v.valid === 1 &&
        atOrAfter(r, this.latest.estimated_motion) &&
        !(previousSlot?.v.valid === 0 && atOrAfter(previousSlot, this.latest.estimated_motion)))
      this.chartSegments.estimated++;
    if (slot === 'estimated_motion') {
      this.lastMotionPacket = r;
      const prior = this.latest.estimated_motion;
      if (r.v.valid === 1 && prior && Number.isInteger(r.v.sample_us32) &&
          r.v.sample_us32 === prior.v.sample_us32 && r.ms - prior.ms < 0x100000000 / 1000)
        observation = prior; // Re-publishing a captured sample cannot renew its age or validity.
    }
    if (slot === 'estimate') {
      if (Number.isSafeInteger(r.v.gnss_segment) && r.v.gnss_segment >= 0) this.gnssSegment = r.v.gnss_segment;
      if (r.v.gnss_summary_mismatch === 1) this.summaryMismatches++;
    }
    if (slot === 'gnss') {
      this.lastGnssPacket = r;
      if (r.summaryMismatch) this.summaryMismatches++;
      if (r.receiver && position(r)) {
        const {epochDay: day, towMs: tow} = r.receiver;
        const dated = this.datedReceiver;
        const delta = receiverAdvance(tow, this.lastReceiverTow);
        const dayDelta = day !== null && dated ? day - dated.day : null;
        const elapsed = this.lastReceiverMs === null ? 0 : r.ms - this.lastReceiverMs;
        const datedGap = dayDelta !== null && dayDelta >= 3 ?
            coherentLongReceiverGap(receiverAdvance(tow, dated.tow), r.ms - dated.ms) : null;
        const longGap = datedGap !== null && Math.abs(dayDelta * dayMs - datedGap) < dayMs &&
            coherentLongReceiverGap(delta, elapsed) !== null;
        const forward = this.lastReceiverTow === null ||
            (delta > 0 && delta < gpsWeekMs / 2 && (dayDelta === null || dayDelta >= 0));
        if (!forward && !longGap) {
          observation = this.latest.gnss;
          if (!dated && day !== null && delta === 0 && elapsed <= 3500)
            this.datedReceiver = {day, tow, ms: this.lastReceiverMs};
        } else {
          this.lastReceiverTow = tow;
          this.lastReceiverMs = r.ms;
          if (day !== null) this.datedReceiver = {day, tow, ms: r.ms};
        }
      }
      if (position(this.latest.gnss) && !position(observation)) this.gnssSegment++;
    }
    const previousObservation = this.latest[slot];
    if (previousObservation && observation !== previousObservation && Object.hasOwn(chartSeries, slot)) {
      // Record gaps while the individual measurements still exist. Display
      // snapshots can be minutes apart in a long recording.
      const missingInterval = observation.ms - previousObservation.ms > (slot === 'estimated_motion' ? motionFreshMs : 4000);
      for (const series of chartSeries[slot]) {
        if (missingInterval || (!Number.isFinite(chartValue(observation, series)) &&
            Number.isFinite(chartValue(previousObservation, series))))
          this.chartSegments[series]++;
      }
    }
    if (observation) this.latest[slot] = observation;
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
        // A malformed stream can label every row as a phase event. Event
        // preservation must not defeat the history's hard memory bound.
        if (this.samples.length > 3072)
          this.samples = this.samples.filter((_, i) => !(i % 2));
        this.interval *= 2;
      }
    }
  }
  close() {
    if (this.last)
      this.samples.push(this.snapshot());
  }
  snapshot() {
    return {last: this.last, latest: {...this.latest}, lastFix: this.lastFix, gnssSegment: this.gnssSegment,
      lastGnssLoss: this.lastGnssLoss, lastMotionLoss: this.lastMotionLoss,
      lastPressureLoss: this.lastPressureLoss, hilStateSince: this.hilStateSince,
      chartSegments: {...this.chartSegments}};
  }
}
