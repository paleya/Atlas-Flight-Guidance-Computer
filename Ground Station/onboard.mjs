import {atOrAfter, motionFreshMs, scaledScalar} from './protocol.mjs';

export function motionSampleStatus(latest, now, lastLoss) {
  const r = latest?.estimated_motion;
  if (!r) {
    const status = latest?.estimator_status;
    return status?.v.valid === 0 && now >= status.ms && now - status.ms <= motionFreshMs ? 'invalid' : 'missing';
  }
  if (now < r.ms || now - r.ms > motionFreshMs) return 'stale';
  if (r.v.valid !== 1) return 'invalid';
  const status = latest.estimator_status;
  if (status?.v.valid === 0 && atOrAfter(status, r) && status.ms <= now) return 'invalid';
  if (atOrAfter(lastLoss, r) && lastLoss.ms <= now) return 'waiting';
  if (['pn_mm','pe_mm','pd_mm','vn_mm_s','ve_mm_s','vd_mm_s','an_mm_s2','ae_mm_s2','ad_mm_s2']
      .some(k => scaledScalar(r.v[k], 1000) === null)) return 'incomplete';
  return 'valid';
}

export function onboardMotion(latest, now, status = motionSampleStatus(latest, now)) {
  if (status !== 'valid') return null;
  const r = latest.estimated_motion;
  const p = latest.estimated_polar, angular = latest.estimated_angular;
  // Use the transmitted polar vector when paired; otherwise derive it from this
  // Cartesian sample. Independent radio decimation must not mix sample epochs.
  const polar = p?.v.valid === 1 && now >= p.ms && now - p.ms <= motionFreshMs &&
      Number.isInteger(r.v.sample_us32) && p.v.sample_us32 === r.v.sample_us32 ? p.v : {};
  const a = angular?.v.valid === 1 && now >= angular.ms && now-angular.ms <= motionFreshMs ? angular.v : {};
  const vectors = [['Position (m)', 'p', 'mm'], ['Velocity (m/s)', 'v', 'mm_s'], ['Acceleration (m/s²)', 'a', 'mm_s2']]
    .map(([label, prefix, unit]) => ({label,
      cartesian: ['n','e','d'].map(axis => scaledScalar(r.v[prefix + axis + '_' + unit], 1000)),
      polar: [scaledScalar(polar[prefix + '_' + unit], 1000), scaledScalar(polar[prefix + '_az_urad'], 1e6), scaledScalar(polar[prefix + '_el_urad'], 1e6)]}));
  for (const v of vectors) {
    const [n,e,d] = v.cartesian, horizontal = Math.hypot(n,e);
    if (v.polar[0] === null) {
      const radius = Math.hypot(horizontal,d);
      v.polar = [radius, Math.atan2(e,n), radius > 1e-6 ? Math.atan2(-d,horizontal) : null];
    }
    if (horizontal === 0) v.polar[1] = null;
  }
  return {altitude: -vectors[0].cartesian[2], speed: Math.hypot(...vectors[1].cartesian), vectors,
    angularRate: ['x','y','z'].map(axis => scaledScalar(a['w' + axis + '_urad_s'], 1e6)),
    angularAcceleration: ['x','y','z'].map(axis => a.derivative_valid === 1 ? scaledScalar(a['a' + axis + '_urad_s2'], 1e6) : null)};
}
export const pyroModes = ['Unused', 'Apogee', 'Descending altitude', 'Manual only'];
export const pyroStages = ['Idle', 'Pending', 'Firing', 'Waiting for retry', 'Finished', 'Stopped: continuity lost', 'Canceled'];
export const continuityNames = ['Unknown', 'Open', 'Closed'];
