import {position} from './protocol.mjs';

function plot(canvas, points, label, equalAxes = false) {
  const w = canvas.clientWidth, h = canvas.clientHeight, dpr = window.devicePixelRatio || 1;
  if (!w || !h)
    return;
  const ctx = canvas.getContext('2d');
  canvas.width = Math.round(w * dpr);
  canvas.height = Math.round(h * dpr);
  ctx.scale(dpr, dpr);
  const left = 57, right = w - 22, top = 22, bottom = h - 38;
  ctx.font = '11px \'Segoe UI\', sans-serif';
  ctx.lineWidth = 1;
  if (!points.length) {
    ctx.fillStyle = '#f7f9f7';
    ctx.fillRect(left, top, right - left, bottom - top);
    ctx.fillStyle = '#617776';
    ctx.textAlign = 'center';
    ctx.fillText(label, (w + left - 22) / 2, h / 2);
    return;
  }
  const xs = points.map(p => p[0]), ys = points.map(p => p[1]);
  let x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  const dx = Math.max(x1 - x0, 1) * 0.08, dy = Math.max(y1 - y0, 1) * 0.12;
  x0 -= dx;
  x1 += dx;
  y0 -= dy;
  y1 += dy;
  if (equalAxes) {
    const scale = Math.max((x1 - x0) / (right - left), (y1 - y0) / (bottom - top));
    const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
    x0 = cx - scale * (right - left) / 2;
    x1 = 2 * cx - x0;
    y0 = cy - scale * (bottom - top) / 2;
    y1 = 2 * cy - y0;
  }
  const px = x => left + (x - x0) / (x1 - x0) * (right - left);
  const py = y => bottom - (y - y0) / (y1 - y0) * (bottom - top);
  const fmt = n => Math.abs(n) >= 10000 ? (n / 1000).toFixed(1) + 'k' :
      Math.abs(n) >= 100                ? Math.round(n) :
                                          n.toFixed(1);
  for (let i = 0; i <= 4; i++) {
    const x = left + i * (right - left) / 4, y = top + i * (bottom - top) / 4;
    ctx.strokeStyle = '#e2e9e5';
    ctx.beginPath();
    ctx.moveTo(left, y);
    ctx.lineTo(right, y);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(x, top);
    ctx.lineTo(x, bottom);
    ctx.stroke();
    ctx.fillStyle = '#526c6b';
    ctx.textAlign = 'right';
    ctx.fillText(String(fmt(y1 - i * (y1 - y0) / 4)), left - 7, y + 4);
    ctx.textAlign = 'center';
    ctx.fillText(String(fmt(x0 + i * (x1 - x0) / 4)), x, bottom + 16);
  }
  ctx.fillStyle = '#526c6b';
  ctx.fillText(equalAxes ? 'East (m)' : 'Uptime (s)', (left + right) / 2, h - 5);
  ctx.beginPath();
  ctx.strokeStyle = '#137564';
  ctx.lineWidth = 2;
  for (let i = 0; i < points.length; i++) {
    const [x, y, breakLine] = points[i];
    if (!i || breakLine)
      ctx.moveTo(px(x), py(y));
    else
      ctx.lineTo(px(x), py(y));
  }
  ctx.stroke();
  const p = points[points.length - 1];
  ctx.beginPath();
  ctx.arc(px(p[0]), py(p[1]), 4, 0, Math.PI * 2);
  ctx.fillStyle = '#137564';
  ctx.fill();
}
export function drawCharts(samples, end, series, historyCanvas, trackCanvas) {
  const records = samples.slice(0, end + 1), history = [], track = [];
  let lastMeasurement = -1, lastFix = -1, origin = null, lastGpsMs = null, lastMeasurementMs = null;
  let gap = false, historyGap = false;
  let previousSegment;
  for (const entry of records) {
    if (previousSegment !== undefined && previousSegment !== entry.gnssSegment) {
      gap = true;
      if (series !== 'relative' && series !== 'estimated') historyGap = true;
    }
    previousSegment = entry.gnssSegment;
    const s = entry.latest, obs = series === 'estimated' ? s.estimated_motion : series === 'relative' ? s.ms5611 : (s.estimate || s.gnss);
    if (obs && obs.seq !== lastMeasurement) {
      lastMeasurement = obs.seq;
      const fix = series === 'relative' ? null : position(obs);
      const y = series === 'estimated' ? (obs.v.valid === 1 ? -obs.v.pd_mm / 1000 : null) : series === 'relative' ?
          (obs.v.relative_valid === 1 ? obs.v.relative_mm / 1000 : null) :
          (series === 'filtered' ? obs.v.filtered_msl_m : fix?.[series]);
      if (Number.isFinite(y)) {
        history.push([
          obs.ms / 1000, y,
          historyGap || (lastMeasurementMs !== null && obs.ms - lastMeasurementMs > 4000)
        ]);
        lastMeasurementMs = obs.ms;
        historyGap = false;
      } else
        historyGap = true;
    }
    const gps = s.estimate || s.gnss;
    if (!gps || gps.seq === lastFix)
      continue;
    lastFix = gps.seq;
    const p = position(gps);
    if (!p) {
      gap = true;
      continue;
    }
    if (!origin)
      origin = p;
    const deltaLon = ((p.lon - origin.lon + 540) % 360) - 180;
    track.push([
      deltaLon * 111320 * Math.cos(origin.lat * Math.PI / 180), (p.lat - origin.lat) * 111320,
      gap || (lastGpsMs !== null && gps.ms - lastGpsMs > 4000)
    ]);
    lastGpsMs = gps.ms;
    gap = false;
  }
  plot(historyCanvas, history, 'Waiting for measurements');
  plot(trackCanvas, track, 'Waiting for a valid GNSS fix', true);
}
