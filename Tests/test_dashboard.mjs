import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';

import {bodySensorReadings} from '../Ground Station/body-axes.mjs';
import {onboardMotion} from '../Ground Station/onboard.mjs';
import {drawCharts} from '../Ground Station/plots.mjs';
import {AscentReview, reviewedPhase} from '../Ground Station/ascent-review.mjs';
import {crc, frame, header, parseRow, position, recorderFixIssue, Session, unframe} from '../Ground Station/protocol.mjs';

assert.equal(crc('123456789'), 0x29b1);
const line = frame('C1,42,ZERO').trimEnd();
assert.equal(unframe(line), 'C1,42,ZERO');
assert.equal(unframe(line.replace('42', '43')), null);
for (const invalid of ['D1,tab\there', 'D1,nonascii\u00e9', 'D1,delete\x7f', 'D1,star*', 'D1,at@'])
  assert.equal(unframe(frame(invalid).trimEnd()), null);
assert.equal(unframe(frame('D1,field=1 field2=-2').trimEnd() + '\r'), 'D1,field=1 field2=-2');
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
for (const latitude of [' ', '0x10', '0b1'])
  assert.equal(parseEstimate('90,3300,,on-pad,' + latitude + ',-120,100,2,99,0.9', columns), null);
assert.equal(parseEstimate('90,3300,,on-pad,4.5e1,-120,100,2,99,0.9', columns).v.lat_deg, 45);
assert.equal(estimateHeader([...columns, 'lat_deg'].join(',')), null);
for (const fields of ['pressure_pa=9007199254740993', 'pressure_pa=4294967296',
    'pressure_pa=-2147483649', 'pressure_pa=2 pressure_pa=3'])
  assert.equal(parseRow('2,30,,on-pad,ms5611,' + fields), null);
assert.equal(parseRow('2,30,,on-pad,estimate,msl_mm=2000'), null);
assert.equal(parseRow('2,30,,on-pad,estimator_status,samples=-2147483648').v.samples, 2147483648);
assert.equal(parseRow('2,30,,on-pad,estimator_timing,worst_motion_us=-1').v.worst_motion_us, 4294967295);
const diagnostics = parseRow('2,30,,on-pad,roll_control,error_urad=-3 pwm_timeouts=-1');
assert.equal(diagnostics.v.error_urad, -3);
assert.equal(diagnostics.v.pwm_timeouts, 4294967295);
assert.equal(parseRow('9,99999999999999999999,,on-pad,boot,schema=1'), null);

// Valid CRC/CSV syntax is not a reason to allocate unlimited source names or
// retain every falsely labelled transition in a damaged stream.
const bounded = new Session();
for (let i=0;i<5000;i++) bounded.add(parseRow(`${i+1},${i},,calibration,unknown${i},value=0`));
assert.equal(Object.keys(bounded.latest).length,128);
assert.equal(bounded.bad,5000-128);
const eventFlood = new Session();
for (let i=0;i<15000;i++) {
  eventFlood.add(parseRow(`${i+1},${i},,${i%2 ? 'coast' : 'boost'},phase,current=8`));
  assert.ok(eventFlood.samples.length<4096);
}
eventFlood.close();
assert.ok(eventFlood.samples.length<=4096);
assert.equal(eventFlood.last.ms,14999);
console.log('Damaged telemetry source and transition floods retain bounded history.');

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

function receiverRow(seq, ms, tow, {valid = true, day = 20, summary = ''} = {}) {
  const p = Buffer.from(lastGood.v.pvt_hex, 'hex');
  p.writeUInt32LE(tow, 0);
  p[7] = day; // November 2026 in the fixture
  if (day === null) p[11] &= ~1;
  p[21] = valid ? 1 : 0;
  return parseRow(seq + ',' + ms + ',,calibration,gnss,' + summary + 'pvt_hex=' + p.toString('hex'));
}
const reordered = new Session();
const original = receiverRow(10, 1000, 1000);
const interrupted = new Session();
interrupted.add(original);
interrupted.rejectRow('9,500,,calibration,gnss,pvt_hex=ab');
assert.equal(interrupted.latest.gnss, original);
interrupted.rejectRow('11,1100,,calibration,gnss\r');
interrupted.add(receiverRow(12, 1200, 1000)); // Same receiver epoch cannot restore freshness.
assert.equal(interrupted.latest.gnss, undefined);
assert.equal(interrupted.lastFix, original);
const resumed = parseRow('13,1500,,calibration,gnss,fix=3 ok=1 lat_e7=1 lon_e7=2');
interrupted.add(resumed);
assert.equal(interrupted.lastFix, resumed);
assert.equal(interrupted.gnssSegment, 1);
assert.equal(interrupted.bad, 2);
const sd = parseRow('11,1250,,calibration,sd,file_rows=3');
const invalid = receiverRow(20, 3000, 3000, {valid: false});
for (const row of [original, sd, invalid, original]) reordered.add(row);
assert.equal(reordered.generation, 0);
assert.equal(reordered.records, 3);
assert.equal(reordered.latest.gnss, invalid);
assert.equal(reordered.lastFix, original);
assert.equal(reordered.latest.sd, sd);
const boot = parseRow('1,5,,calibration,boot,schema=1 role=0');
reordered.add(boot); // First sighting of a retained boot is ambiguous.
reordered.add(original);
assert.equal(reordered.generation, 0);
reordered.add(parseRow('2,9,,calibration,sd,file_rows=0'));
assert.equal(reordered.generation, 1);
assert.equal(reordered.records, 2);
assert.equal(reordered.latest.boot, boot);
assert.equal(reordered.lastFix, null);
const equalBoot = new Session();
equalBoot.add(boot);
const earlySD = parseRow('2,9,,calibration,sd,file_rows=0');
equalBoot.add(earlySD);
equalBoot.add(sd);
equalBoot.add(invalid);
equalBoot.add(boot);
equalBoot.add(original);
equalBoot.add(earlySD);
assert.equal(equalBoot.generation, 0);
equalBoot.add(parseRow('2,15,,calibration,sd,file_rows=0'));
assert.equal(equalBoot.generation, 1);
assert.equal(equalBoot.latest.sd.ms, 15);

const frozen = new Session();
for (let i = 0; i <= 6; i++) frozen.add(receiverRow(i + 1, 1000*i, 432019000));
assert.equal(frozen.records, 7);
assert.equal(frozen.last.ms - frozen.latest.gnss.ms, 6000);
assert.equal(frozen.lastFix.ms, 0);
frozen.add(receiverRow(8, 7000, 432020000, {valid: false}));
frozen.add(receiverRow(9, 8000, 432019000));
assert.equal(position(frozen.latest.gnss), null);
assert.equal(frozen.lastFix.ms, 0);
const repaired = receiverRow(10, 9000, 604799000, {summary: 'lat_e7=1 ok=0 sv=3 '});
frozen.add(repaired);
assert.deepEqual(position(repaired), position(original));
assert.equal(repaired.v.sv, original.v.sv);
assert.equal(frozen.summaryMismatches, 1);
frozen.add(receiverRow(11, 10000, 0));
assert.equal(frozen.lastFix.ms, 10000);
frozen.add(receiverRow(12, 604810000, 0, {day: 27}));
assert.equal(frozen.lastFix.ms, 604810000);
const wire = parseRow('13,604810001,,landed,location,fix=3 ok=1 sv=8 lat_e7=10000000 lon_e7=0');
frozen.add(wire);
assert.equal(position(frozen.latest.gnss).lat, 1);

const replayedEpochs = new Session();
replayedEpochs.add(receiverRow(1,0,10000));
for (let i=1;i<=20;i++) replayedEpochs.add(receiverRow(i+1,i*1000,i%2 ? 9000 : 10000));
assert.equal(replayedEpochs.latest.gnss.ms,0);
assert.equal(replayedEpochs.lastFix.ms,0);
replayedEpochs.add(receiverRow(22,21000,10000,{day:27})); // A bad date alone is not a new week.
assert.equal(replayedEpochs.lastFix.ms,0);
replayedEpochs.add(receiverRow(23,22000,11000));
assert.equal(replayedEpochs.lastFix.ms,22000);
replayedEpochs.add(receiverRow(24,23000,12000,{day:19})); // Previous receiver date is replay.
assert.equal(replayedEpochs.lastFix.ms,22000);

const receiverAfterOutage = new Session();
const monday = receiverRow(1, 0, 86418000, {day: 16});
const saturday = receiverRow(3, 432000000, 518418000, {day: 21});
receiverAfterOutage.add(monday);
receiverAfterOutage.add(receiverRow(2, 1000, 518418000, {day: 21}));
assert.equal(receiverAfterOutage.latest.gnss, monday);
receiverAfterOutage.add(saturday);
assert.equal(receiverAfterOutage.latest.gnss, saturday);
assert.equal(receiverAfterOutage.lastFix, saturday);

const intermittentDate = new Session();
const datedFix = receiverRow(1, 0, 100000, {day: 23});
const timeOnlyFix = receiverRow(2, 100, 100100, {day: null});
intermittentDate.add(datedFix);
intermittentDate.add(timeOnlyFix);
assert.equal(intermittentDate.latest.gnss, timeOnlyFix);
intermittentDate.add(receiverRow(3, 200, 100200, {day: 16}));
assert.equal(intermittentDate.latest.gnss, timeOnlyFix);
assert.equal(intermittentDate.lastFix, timeOnlyFix);
const resumedDate = receiverRow(4, 300, 100300, {day: 23});
intermittentDate.add(resumedDate);
assert.equal(intermittentDate.latest.gnss, resumedDate);

const capturedGyro = new Session();
function gyro(seq, ms, sample, count) {
  return parseRow([seq, ms, '', 'calibration', 'lsm6',
    'gx_raw=' + count + ' gy_raw=0 gz_raw=0 sample_us32=' + sample].join(','));
}
assert.equal(gyro(1, 0, -2147483648, 0).v.sample_us32, 0x80000000);
assert.equal(gyro(1, 0, -2147483649, 0), null);
assert.equal(gyro(1, 0, 4294967296, 0), null);
capturedGyro.add(gyro(0xffffffff, 100, -1, 0));
capturedGyro.add(gyro(0, 102, 1041, 1));
assert.equal(capturedGyro.last.seq, 0);
assert.ok(Math.abs(capturedGyro.latest.angular.v.x_deg_s2 - 67.2) < 0.05);
capturedGyro.add(gyro(1, 103, 2082, 2));
assert.ok(Math.abs(capturedGyro.latest.angular.v.x_deg_s2 - 67.2) < 0.05);
capturedGyro.add(gyro(2, 104, 2082, 3));
assert.equal(capturedGyro.latest.angular.v.x_deg_s2, undefined);
assert.equal(capturedGyro.latest.angular.coarseTiming, false);
assert.equal(rates.latest.angular.coarseTiming, true);

const vertical = {estimated_motion: {ms: 0, v: {valid: 1, sample_us32: 10,
  pn_mm: 0, pe_mm: 0, pd_mm: -1000, vn_mm_s: 0, ve_mm_s: 0, vd_mm_s: 0,
  an_mm_s2: 0, ae_mm_s2: 0, ad_mm_s2: 1000}}};
assert.deepEqual(onboardMotion(vertical, 0).vectors[0].polar, [1, null, Math.PI/2]);
assert.deepEqual(onboardMotion(vertical, 0).vectors[1].polar, [0, null, null]);
vertical.estimated_polar = {ms: 0, v: {valid: 1, sample_us32: 10, p_mm: 1000, p_az_urad: 0, p_el_urad: 1570796}};
assert.deepEqual(onboardMotion(vertical, 0).vectors[0].polar, [1, null, 1.570796]);
const wrappedPolar = {...vertical, estimated_motion: {...vertical.estimated_motion, ms: 4294967}};
assert.deepEqual(onboardMotion(wrappedPolar, 4294967).vectors[0].polar, [1, null, Math.PI/2]);
const sameTickMotion = {...vertical, estimated_motion: {...vertical.estimated_motion, seq: 0}};
sameTickMotion.estimator_status = {seq: 0xffffffff, ms: 0, v: {valid: 0}};
assert.ok(onboardMotion(sameTickMotion, 0));
sameTickMotion.estimator_status.seq = 1;
assert.equal(onboardMotion(sameTickMotion, 0), null);
const olderStatus = parseRow('4294967295,0,,on-pad,flight_status,gnss_fix_ok=0');
const sameTickFix = parseRow('0,0,,on-pad,location,fix=3 ok=1 lat_e7=1 lon_e7=2');
assert.equal(recorderFixIssue(olderStatus, sameTickFix, 0), '');
assert.match(recorderFixIssue({...olderStatus, seq: 1}, sameTickFix, 0), /no valid 3D fix/);

function traceCanvas() {
  const path = [];
  const ctx = {scale() {}, fillRect() {}, fillText() {}, beginPath() {}, stroke() {}, arc() {}, fill() {},
    moveTo() { if (this.strokeStyle === '#137564') path.push('move'); },
    lineTo() { if (this.strokeStyle === '#137564') path.push('line'); }};
  return {path, clientWidth: 400, clientHeight: 240, getContext: () => ctx};
}
globalThis.window = {devicePixelRatio: 1};
const validMotion = seq => parseRow(seq + ',' + (seq*500) + ',,calibration,estimated_motion,valid=1 pd_mm=-1000');
const altitudeGap = new Session();
altitudeGap.add(validMotion(1));
altitudeGap.add(parseRow('2,1000,,calibration,estimated_motion,valid=1 pd_mm=-2147483648'));
altitudeGap.add(validMotion(3));
const altitudePlot = traceCanvas();
drawCharts(altitudeGap.samples, 2, 'estimated', altitudePlot, traceCanvas());
assert.deepEqual(altitudePlot.path, ['move', 'move']);
const diagnosticsGap = new Session();
for (const [i, fields] of [
  'location,fix=3 ok=1 lat_e7=1 lon_e7=2 msl_mm=20',
  'estimated_motion,valid=1 pd_mm=-1000 sample_us32=10',
  'estimator_status,valid=0',
  'flight_status,gnss_fix_ok=0 gnss_fix_age_ms=900',
  'location,fix=3 ok=1 lat_e7=2 lon_e7=3 msl_mm=30',
  'estimated_motion,valid=1 pd_mm=-2000 sample_us32=20',
].entries()) diagnosticsGap.add(parseRow([i, i*500, '', 'on-pad', fields].join(',')));
const statusHistory = traceCanvas(), statusTrack = traceCanvas();
drawCharts(diagnosticsGap.samples, 5, 'estimated', statusHistory, statusTrack);
assert.deepEqual(statusHistory.path, ['move', 'move']);
assert.deepEqual(statusTrack.path, ['move', 'move']);
diagnosticsGap.rejectRow('7,3000,,on-pad,estimated_motion,valid=broken');
diagnosticsGap.add(parseRow('6,2900,,on-pad,estimated_motion,valid=1 pd_mm=-500 sample_us32=21'));
assert.equal(diagnosticsGap.latest.estimated_motion, undefined);
diagnosticsGap.add(parseRow('8,3500,,on-pad,estimated_motion,valid=1 pd_mm=-500 sample_us32=22'));
assert.equal(diagnosticsGap.latest.estimated_motion.seq, 8);
const compacted = new Session();
compacted.add(receiverRow(1, 0, 0));
compacted.add(receiverRow(2, 100, 100, {valid: false}));
compacted.add(receiverRow(3, 200, 200)); // Both transitions occur between plotted snapshots.
for (let i = 1; i < 8500; i++)
  compacted.add(parseRow((i + 3) + ',' + (500*i) + ',,calibration,sd,file_rows=' + i));
compacted.close();
assert.ok(compacted.interval >= 2000);
assert.equal(compacted.samples.at(-1).gnssSegment, 1);
const historyCanvas = traceCanvas(), trackCanvas = traceCanvas();
drawCharts(compacted.samples, compacted.samples.length - 1, 'msl', historyCanvas, trackCanvas);
assert.deepEqual(historyCanvas.path, ['move', 'move']);
assert.deepEqual(trackCanvas.path, ['move', 'move']);
const estimated = new Session();
const estimatesHeader = [...columns, 'gnss_segment', 'gnss_summary_mismatch'];
estimated.add(parseEstimate('1,0,,on-pad,45,-120,100,2,100,1,0,0', estimatesHeader));
estimated.add(parseEstimate('3,500,,on-pad,45,-120,101,2,100,1,1,1', estimatesHeader));
const replayHistory = traceCanvas(), replayTrack = traceCanvas();
drawCharts(estimated.samples, 1, 'filtered', replayHistory, replayTrack);
assert.deepEqual(replayTrack.path, ['move', 'move']);
assert.deepEqual(replayHistory.path, ['move', 'move']);
assert.equal(estimated.summaryMismatches, 1);
// Long recordings compact the display snapshots. Continuous input must keep
// a continuous line even when the saved display points are >4 seconds apart.
const longLog = new Session();
for (let i = 0; i < 44000; i++) {
  const ms = (i + (i >= 22000 ? 12 : 0)) * 500;
  longLog.add(parseRow([2*i, ms, '', 'calibration', 'location',
    'fix=3 ok=1 lat_e7=0 lon_e7=0 msl_mm=200'].join(',')));
  longLog.add(parseRow([2*i+1, ms, '', 'calibration', 'ms5611',
    'relative_mm=100 relative_valid=' + Number(i !== 40001)].join(',')));
}
longLog.close();
assert.ok(longLog.interval > 4000);
const longHistory = traceCanvas(), longTrack = traceCanvas();
drawCharts(longLog.samples, longLog.samples.length - 1, 'relative', longHistory, longTrack);
assert.equal(longTrack.path.filter(op => op === 'move').length, 2);
assert.equal(longHistory.path.filter(op => op === 'move').length, 3);
console.log('Delayed rows, reboot evidence, frozen GPS epochs, authoritative payloads, timer wrap, vertical angles and chart gaps passed.');
