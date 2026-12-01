/* Exercise the offline simulator's reference traces and sample faults without a browser. */
import assert from 'node:assert/strict';
import {SAMPLE_INTERVAL_MS, sampleScenario} from '../Ground Station/sensor-scenarios.mjs';

const profiles = ['steady', 'step', 'ramp', 'sine'];
const conditions = ['clean', 'noise', 'spikes', 'dropout', 'mixed'];

function capture(options, count = 32) {
  return Array.from({length: count}, (_, index) => sampleScenario(index, options));
}

// Time advances on every tick, including those on which the sensor produces no reading.
assert.equal(SAMPLE_INTERVAL_MS, 500);
const cleanRun = capture({});
for (const [index, sample] of cleanRun.entries()) {
  assert.equal(sample.timeMs, index * SAMPLE_INTERVAL_MS);
  assert.ok(Number.isFinite(sample.cleanDeg));
  assert.equal(sample.observedDeg, sample.cleanDeg);
  assert.equal(sample.fault, null);
}
assert.ok(new Set(cleanRun.map(sample => sample.cleanDeg)).size > 1);

// A reference is a separate, repeatable display trace. Changing its shape leaves the
// clean sensor trace alone, whether the reading is synthetic or supplied by the caller.
for (const profile of profiles) {
  const settings = Object.freeze({profile, periodS: 8, amplitudeDeg: 20});
  const run = capture(settings);
  for (const [index, sample] of run.entries()) {
    assert.equal(sample.cleanDeg, cleanRun[index].cleanDeg);
    assert.equal(sample.observedDeg, cleanRun[index].observedDeg);
    assert.ok(Number.isFinite(sample.referenceDeg));
    assert.ok(Math.abs(sample.referenceDeg) <= 20);
  }
  const supplied = sampleScenario(5, {...settings, inputDeg: 0});
  assert.equal(supplied.referenceDeg, run[5].referenceDeg);
  assert.equal(supplied.cleanDeg, 0);
  assert.equal(supplied.observedDeg, 0);
}

for (const periodS of [4, 8]) {
  const samplesPerPeriod = periodS * 1000 / SAMPLE_INTERVAL_MS;
  const quarter = samplesPerPeriod / 4;
  const expected = {
    steady: [20, 20, 20, 20, 20],
    step: [0, 0, 20, 20, 0],
    ramp: [0, 10, 20, 10, 0],
    sine: [0, 20, 0, -20, 0]
  };
  for (const profile of profiles) {
    for (const [i, value] of expected[profile].entries()) {
      const sample = sampleScenario(i * quarter, {profile, periodS, amplitudeDeg: 20});
      assert.ok(Math.abs(sample.referenceDeg - value) < 1e-10,
          profile + ' quarter ' + i + ' at period ' + periodS);
    }
  }
}

// Identical settings and timestamps reproduce the same disturbances, even when a
// reader seeks backward or another run has already requested a different profile.
for (const condition of conditions) {
  const options = Object.freeze({profile: 'sine', condition, inputDeg: -3.25});
  const run = capture(options);
  for (const [index, sample] of run.entries()) {
    assert.equal(sample.cleanDeg, -3.25);
    assert.equal(sample.timeMs, cleanRun[index].timeMs);
    assert.equal(sample.referenceDeg, sampleScenario(index, {profile: 'sine'}).referenceDeg);
  }
  for (let index = run.length - 1; index >= 0; index--) {
    assert.deepEqual(sampleScenario(index, options), run[index]);
  }
}

const noisy = capture({inputDeg: 0, condition: 'noise'});
assert.ok(noisy.some(sample => sample.observedDeg > 0));
assert.ok(noisy.some(sample => sample.observedDeg < 0));
assert.ok(noisy.every(sample => Number.isFinite(sample.observedDeg)));

const spikes = capture({inputDeg: 0, condition: 'spikes'});
assert.ok(spikes.some(sample => sample.fault === 'spike' && sample.observedDeg > 0));
assert.ok(spikes.some(sample => sample.fault === 'spike' && sample.observedDeg < 0));
assert.ok(spikes.some(sample => sample.observedDeg === 0 && sample.fault === null));

const gaps = capture({inputDeg: 0, condition: 'dropout'});
// Both cycles contain a consecutive outage bracketed by valid zeroes.
for (const start of [5, 21]) {
  assert.deepEqual(gaps.slice(start, start + 5).map(sample => sample.observedDeg),
      [0, null, null, null, 0]);
}
for (const sample of gaps) {
  assert.equal(sample.observedDeg, sample.fault === 'dropout' ? null : 0);
}

const mixed = capture({inputDeg: 6, condition: 'mixed'});
for (const fault of ['dropout', 'noise', 'spike']) {
  assert.ok(mixed.some(sample => sample.fault === fault), 'Missing mixed fault: ' + fault);
}
for (const condition of conditions) {
  for (const sample of capture({profile: 'ramp', inputDeg: null, condition})) {
    assert.equal(sample.cleanDeg, null);
    assert.equal(sample.observedDeg, null);
    assert.ok(Number.isFinite(sample.referenceDeg));
    assert.equal(sample.fault, 'missing');
  }
}

for (const index of [-1, 0.5, NaN, Infinity, Number.MAX_SAFE_INTEGER]) {
  assert.throws(() => sampleScenario(index), RangeError);
}
for (const options of [
  {periodS: 0}, {periodS: -1}, {periodS: Infinity}, {periodS: NaN},
  {amplitudeDeg: NaN}, {amplitudeDeg: Infinity},
  {profile: 'unknown'}, {condition: 'unknown'}
]) {
  assert.throws(() => sampleScenario(0, options), RangeError);
}
for (const inputDeg of [NaN, Infinity, -Infinity]) {
  const sample = sampleScenario(0, {inputDeg});
  assert.equal(sample.observedDeg, null);
  assert.equal(sample.fault, 'missing');
}
console.log('Offline reference profiles, sample timing, disturbances and missing input passed.');
