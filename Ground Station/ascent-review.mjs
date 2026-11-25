import {position} from './protocol.mjs';

// Whole-file review. Both sides of the recorded climb and a later stage are required.
export class AscentReview {
  constructor() {
    this.fixes = [];
    this.end = null;
    this.damaged = false;
  }
  reject(line) {
    const [, , , phase, kind] = line.trimEnd().split(',', 5);
    if (phase === 'ascent' && ['gnss', 'nav_track'].includes(kind)) this.damaged = true;
  }
  add(row) {
    if (['apogee', 'descent', 'landed', 'recovered'].includes(row.phase))
      this.end = Math.min(this.end ?? Infinity, row.ms);
    if (row.phase !== 'ascent' || !['gnss', 'nav_track', 'estimate'].includes(row.kind)) return;
    const up = row.kind === 'estimate' ? row.v.filtered_up_m_s : -row.v.vd_mm_s / 1000;
    const error = row.receiver?.speedAccuracy ?? row.v.speed_accuracy_m_s;
    this.fixes.push({ms: row.ms, seq: row.seq, tow: row.receiver?.towMs ?? row.v.gnss_tow_ms,
      up: position(row) && Number.isFinite(up) ? up : null, error});
  }
  finish() {
    if (this.damaged || this.end === null || this.fixes.length < 7) return null;
    const rows = this.fixes.sort((a, b) => a.ms - b.ms || a.seq - b.seq);
    const points = [];
    for (const row of rows) {
      const prev = points.at(-1);
      if (row.up === null || row.ms >= this.end) return null;
      if (prev) {
        if (row.seq === prev.seq || (row.tow !== undefined && row.tow === prev.tow)) continue;
        const dt = row.ms - prev.ms;
        if (dt <= 0 || dt > 2000) return null;
        if (row.tow !== undefined && prev.tow !== undefined &&
            (row.tow - prev.tow + 604800000) % 604800000 > 2000) return null;
      }
      points.push(row);
    }
    if (points.length < 7) return null;
    const smooth = [];
    let margin = 1; // m/s minimum separation for compact radio rows without receiver uncertainty
    for (let i = 1; i < points.length - 1; i++) {
      const a = points[i-1].up, b = points[i].up, c = points[i+1].up;
      smooth.push({ms: points[i].ms, up: a + b + c - Math.min(a, b, c) - Math.max(a, b, c)});
    }
    for (const row of points)
      if (Number.isFinite(row.error)) margin = Math.max(margin, 3 * row.error);
    const peak = smooth.reduce((highest, p) => Math.max(highest, p.up), -Infinity);
    const first = smooth.findIndex(p => p.up >= peak - margin);
    const last = smooth.findLastIndex(p => p.up >= peak - margin);
    if (peak <= margin || first < 1 || last >= smooth.length - 1) return null;
    // A second distinct peak makes this record ambiguous.
    for (let i = first; i <= last; i++) if (smooth[i].up < peak - margin) return null;
    const falling = smooth.findIndex((point, i) => i > last && point.up <= 0);
    const through = falling < 0 ? points.at(-1).ms : smooth[falling - 1].ms;
    return {from: points[0].ms, through,
      boostThrough: smooth[first].ms, coastFrom: smooth[last].ms};
  }
}

export function reviewedPhase(row, review) {
  if (row?.phase !== 'ascent' || !review || row.ms < review.from || row.ms > review.through)
    return row?.phase;
  if (row.ms < review.boostThrough) return 'boost';
  if (row.ms > review.coastFrom) return 'coast';
  return 'ascent';
}
