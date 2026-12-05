// Browser-side angle fixtures sampled on the simulator's virtual clock.
export const SAMPLE_INTERVAL_MS = 500;

const rollFixture = [0, 2, 5, 8, 10, 11, 10, 8, 5, 2, 0, -3, -6, -9, -10, -9, -7, -4, -2];
const jitterDeg = [0.4, -0.9, 1.7, -0.2, -1.4, 0.8, 0.3, 1.2, -0.6, -0.3, 1.1];
const conditions = new Set(['clean', 'noise', 'spikes', 'dropout', 'mixed']);

function referenceAngle(profile, amplitudeDeg, phase) {
  switch (profile) {
    case 'steady': return amplitudeDeg;
    case 'step': return phase < 0.5 ? 0 : amplitudeDeg;
    case 'ramp': return amplitudeDeg * (1 - Math.abs(2 * phase - 1));
    case 'sine': return amplitudeDeg * Math.sin(2 * Math.PI * phase);
    default: throw new RangeError('Unknown angle reference profile.');
  }
}

/**
 * Generate one sample for the display at index * SAMPLE_INTERVAL_MS.
 * The reference repeats every periodS seconds. It is independent of the sensor.
 * Omit inputDeg for the repeating roll fixture, or pass a reading in degrees.
 * A missing input or dropped sample has observedDeg=null; zero is a valid reading.
 * Replaying the same index and options always gives the same result.
 */
export function sampleScenario(index, {
  profile = 'steady', condition = 'clean', amplitudeDeg = 15, periodS = 8, inputDeg
} = {}) {
  if (!Number.isSafeInteger(index) || index < 0 || !Number.isSafeInteger(index * SAMPLE_INTERVAL_MS))
    throw new RangeError('Sample index must give a nonnegative, whole-millisecond timestamp.');
  if (!Number.isFinite(amplitudeDeg) || !Number.isFinite(periodS) || periodS <= 0)
    throw new RangeError('The reference needs a finite angle and a positive, finite period.');
  if (!conditions.has(condition)) throw new RangeError('Unknown sensor condition.');

  const timeMs = index * SAMPLE_INTERVAL_MS;
  const phase = (timeMs / 1000 % periodS) / periodS;
  const referenceDeg = referenceAngle(profile, amplitudeDeg, phase);
  const source = inputDeg === undefined ? rollFixture[index % rollFixture.length] : inputDeg;
  const cleanDeg = Number.isFinite(source) ? source : null;
  const sample = {timeMs, referenceDeg, cleanDeg, observedDeg: cleanDeg, fault: null};
  if (cleanDeg === null) {
    sample.fault = 'missing';
    return sample;
  }

  // The fixed fault schedule is independent of the adjustable reference period.
  const slot = index % 16;
  if ((condition === 'dropout' || condition === 'mixed') && slot >= 6 && slot <= 8) {
    sample.observedDeg = null;
    sample.fault = 'dropout';
    return sample;
  }
  if (condition === 'noise' || condition === 'mixed') {
    sample.observedDeg += jitterDeg[index % jitterDeg.length];
    sample.fault = 'noise';
  }
  if ((condition === 'spikes' || condition === 'mixed') && (slot === 4 || slot === 12)) {
    sample.observedDeg += slot === 4 ? 24 : -20;
    sample.fault = 'spike';
  }
  return sample;
}
