import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';

import {bodySensorReadings} from '../Ground Station/body-axes.mjs';
import {AscentReview, reviewedPhase} from '../Ground Station/ascent-review.mjs';
import {crc, frame, header, parseRow, position, Session, unframe} from '../Ground Station/protocol.mjs';

assert.equal(crc('123456789'), 0x29b1);
const line = frame('C1,42,ZERO').trimEnd();
assert.equal(unframe(line), 'C1,42,ZERO');
assert.equal(unframe(line.replace('42', '43')), null);
const csv =
    readFileSync(new URL('synthetic-bench.csv', import.meta.url), 'ascii').trimEnd().split(/\r?\n/);
assert.equal(csv.shift(), header);
const s = new Session();
for (const line of csv) {
  const datum = parseRow(line);
  assert.ok(datum, line);
  s.add(datum);
}
s.close();
assert.ok(position(s.latest.gnss));
assert.equal(s.latest.gnss.v.pvt_hex.length, 184);
assert.equal(position({...s.latest.gnss, v: {ok: 0}}), null);
assert.equal(parseRow('1,2,,calibration,ms5611,pressure_pa=u'), null);
assert.equal(s.last.phase, 'on-pad');
assert.equal(s.records, csv.length);
assert.equal(s.latest.sd.v.last_seq, 52);
const interleaved = new Session();
interleaved.add(parseRow('60,6000,,on-pad,phase,previous=0 current=1'));
interleaved.add(parseRow('2,50,,calibration,ms5611_prom,c0=0'));
assert.equal(interleaved.records, 2);
assert.equal(interleaved.last.phase, 'on-pad');
console.log('CSV replay, pressure/GNSS records, CRC and link ordering passed.');

const {estimateHeader, parseEstimate} = await import('../Ground Station/protocol.mjs');
const columns = estimateHeader(
    'sequence,uptime_ms,utc_ms,phase,lat_deg,lon_deg,msl_m,velocity_magnitude_m_s,filtered_msl_m,height_sigma_m');
assert.ok(columns);
const point = parseEstimate('90,3300,,on-pad,45,-120,100.1,2.4,99.9,0.9', columns);
assert.equal(position(point).speed, 2.4);
assert.equal(point.utc, null);
assert.equal(parseEstimate('90,3300,,on-pad,999,-120,100,2,99,0.9', columns), null);
assert.equal(parseRow('9,99999999999999999999,,on-pad,boot,schema=1'), null);

assert.equal(s.latest.angular.v.x_deg_s,-0.07);
assert.equal(s.latest.angular.v.x_deg_s2,0);

function assertComponents(actual, expected) {
  assert.equal(actual.length, 3);
  expected.forEach((value, i) => assert.ok(Math.abs(actual[i] - value) < 1e-9,
      'component ' + i + ': ' + actual[i] + ' versus ' + value));
}

// Each expected column is the direction a single positive sensor axis points
// in the physical drawing. Distinct basis inputs catch an inverse rotation.
for (const [kind, fields, zero, scale, columns] of [
  ['lsm6', ['ax_raw', 'ay_raw', 'az_raw'], 0, 0.000488 * 9.80665, [[0,1,0], [-1,0,0], [0,0,1]]],
  ['adxl375', ['ax_raw', 'ay_raw', 'az_raw'], 0, 0.049 * 9.80665, [[0,-1,0], [1,0,0], [0,0,1]]],
  ['mmc5983', ['mx_raw', 'my_raw', 'mz_raw'], 131072, 100 / 16384, [[-1,0,0], [0,-1,0], [0,0,1]]],
]) {
  const measured = [];
  for (let axis = 0; axis < 3; axis++) {
    const v = Object.freeze(Object.fromEntries(fields.map((field, i) => [field, zero + Number(i === axis)])));
    const [reading] = bodySensorReadings({[kind]: {ms: 600, v}});
    assert.equal(reading.ms, 600);
    const unit = reading.components.map(value => value / scale);
    assertComponents(unit, columns[axis]);
    measured.push(unit);
  }
  const [x, y, z] = measured;
  assertComponents([x[1]*y[2] - x[2]*y[1], x[2]*y[0] - x[0]*y[2], x[0]*y[1] - x[1]*y[0]], z);
}

const rates = new Session();
rates.add(parseRow('1,20,,calibration,gyro_bias,gx_raw=2 gy_raw=-3 gz_raw=5 samples=96'));
rates.add(parseRow('2,100,,calibration,lsm6,gx_raw=2 gy_raw=-3 gz_raw=5'));
rates.add(parseRow('3,600,,calibration,lsm6,gx_raw=12 gy_raw=17 gz_raw=-25'));
const angular = bodySensorReadings(rates.latest);
assertComponents(angular.find(r => r.label === 'LSM6 angular velocity').components, [-1.4,0.7,-2.1]);
assertComponents(angular.find(r => r.label === 'LSM6 angular acceleration').components, [-2.8,1.4,-4.2]);
assertComponents(angular.find(r => r.label === 'LSM6 gyro bias').components, [0.21,0.14,0.35]);
assert.deepEqual(bodySensorReadings({
  lsm6: {ms: 5, v: {ax_raw: 100, az_raw: 15}}, bno_rotation: s.latest.bno_rotation,
  bno_accel: s.latest.bno_accel, gnss: s.latest.gnss, ms5611: s.latest.ms5611
}), []);

const lastGood = s.lastFix;
assert.equal(lastGood.receiver.horizontalAccuracyM, 1);
assert.equal(lastGood.receiver.verticalAccuracyM, 1.5);
assert.equal(lastGood.receiver.courseDeg, 37.12);
assert.equal(lastGood.receiver.date, '2026-11-20');
assert.equal(lastGood.receiver.time, '00:00:08');
assert.equal(lastGood.receiver.resolved, true);
assert.equal(lastGood.receiver.pdop, 1.11);
assert.equal(s.samples[0].lastFix, null);
const withoutFix = parseRow('54,9700,,landed,location,fix=0 ok=0 sv=3 lat_e7=0 lon_e7=0 msl_mm=0');
s.add(withoutFix);
assert.equal(s.latest.gnss, withoutFix);
assert.equal(s.snapshot().lastFix, lastGood);
s.add(parseRow('1,5,,calibration,boot,schema=1 role=0'));
assert.equal(s.lastFix, null);
assert.equal(s.generation, 1);
console.log('Receiver accuracy, receiver time and last known position across fix loss and reboot passed.');

const late = new Session();
late.add(parseRow('41,5000,,descent,phase,previous=3 current=4'));
late.add(parseRow('40,5000,,apogee,apogee_report,peak_relative_mm=30000 velocity_valid=0'));
assert.equal(late.last.phase, 'descent');
assert.equal(late.latest.apogee_report.phase, 'apogee');
late.add(parseRow('51,50000,,landed,last_location,fix=3 ok=1 sv=8 lat_e7=10000000 lon_e7=90000000 msl_mm=9000 fix_age_ms=6000'));
assert.equal(late.lastFix.ms, 44000);
assert.deepEqual(position(late.lastFix), {lat: 1, lon: 9, msl: 9, speed: null});
assert.equal(late.latest.gnss, undefined);

const speeds = [1, 3, 7, 12, 15, 16, 14, 10, 7, 3, 1];
function reviewTrack(values, {complete = true, gap = false, bad = -1} = {}) {
  const review = new AscentReview();
  for (const [i, up] of values.entries()) {
    const ms = (i + 1) * 500 + (gap && i > 3 ? 5000 : 0);
    review.add(parseRow([i + 1, ms, '', 'ascent', 'nav_track',
      'fix=3 ok=' + Number(i !== bad) + ' lat_e7=0 lon_e7=0 vd_mm_s=' + Math.round(-1000*up)].join(',')));
  }
  if (complete) review.add(parseRow('99,20000,,descent,phase,current=4'));
  return review.finish();
}
const split = reviewTrack(speeds);
assert.equal(reviewedPhase({phase: 'ascent', ms: 500}, split), 'boost');
assert.equal(reviewedPhase({phase: 'ascent', ms: 5500}, split), 'coast');
assert.equal(reviewedPhase({phase: 'ascent', ms: 5500}, null), 'ascent');
assert.equal(reviewedPhase({phase: 'descent', ms: 5500}, split), 'descent');
assert.equal(reviewTrack(speeds, {complete: false}), null);
assert.equal(reviewTrack(speeds, {gap: true}), null);
assert.equal(reviewTrack(speeds, {bad: 4}), null);
assert.equal(reviewTrack([1,1,1,1,90,1,1,1,1]), null);
assert.equal(reviewTrack([1,3,9,12,12,5,2,1,12,12,5,3,1]), null);
console.log('Completed-flight labels, ambiguous ascent, apogee event ordering and landing fix age passed.');
