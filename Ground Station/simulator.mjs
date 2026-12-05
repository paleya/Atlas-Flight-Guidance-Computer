import {sampleScenario, SAMPLE_INTERVAL_MS} from './sensor-scenarios.mjs';
import {createDeviceTilt} from './device-tilt.mjs';

const byId = id => document.getElementById(id);

// These short repeating fixtures exercise the readouts in this page only.
const fixtures = {
  imu: {name: 'LSM6DSV16B', quantity: 'angular rate', unit: '°/s', values: [1.2, 0.8, 1.4, 0.6]},
  accel: {name: 'ADXL375', quantity: 'acceleration', unit: 'g', values: [1.01, 1.03, 0.99, 1.02]},
  mag: {name: 'MMC5983MA', quantity: 'field strength', unit: 'µT', values: [42.2, 42.8, 43.1, 42.5]},
  baro: {name: 'MS5611', quantity: 'pressure', unit: 'hPa', values: [1013.2, 1013.4, 1013.3, 1013.1]},
  orientation: {name: 'BNO085', quantity: 'inclination', unit: '°', values: [2, 4, 3, 1]},
  gnss: {name: 'NEO-M9N', quantity: 'altitude', unit: 'm', values: [102, 102.3, 101.9, 102.1]},
  adc: {name: 'ADC', quantity: 'input level', unit: '%', values: [42.3, 42.4, 42.5, 42.1]}
};
const traceLength = 36;
const trace = [];
const sensors = new Map();
const servoPositions = new Map();
const tilt = createDeviceTilt();
const settings = ['sim-input-source', 'sim-condition', 'sim-profile', 'sim-amplitude', 'sim-period', 'sim-speed', 'sim-altitude'];
const tiltMessage = {
  denied: 'Tilt permission was denied. Choose another angle input or allow motion access and retry.',
  unsupported: 'Device tilt is unsupported here. Choose Synthetic rotation or Virtual BNO085 sensor.',
  unavailable: 'Device tilt unavailable',
  waiting: 'Waiting for a device tilt reading',
  stale: 'Device tilt reading is stale'
};
let run = null;
let timer = null;
let traceProfile = 'steady';

function drawTrace() {
  const canvas = byId('sim-trace');
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (!width || !height) return;
  const scale = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * scale);
  canvas.height = Math.round(height * scale);
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  ctx.scale(scale, scale);
  const left = 38, right = width - 8, top = 10, bottom = height - 22;
  const largest = trace.reduce((previous, s) => Math.max(previous, Math.abs(s.referenceDeg),
    Math.abs(s.cleanDeg ?? 0), Math.abs(s.observedDeg ?? 0)), 10);
  const bound = Math.ceil(largest / 10) * 10;
  const y = value => top + (bottom - top) * (1 - value / bound) / 2;
  const x = index => left + index * (right - left) / (traceLength - 1);
  ctx.font = '12px "Segoe UI", sans-serif';
  ctx.fillStyle = '#e8d4b9';
  ctx.textAlign = 'right';
  ctx.strokeStyle = '#75634d';
  for (const mark of [-bound, 0, bound]) {
    ctx.fillText(mark + '°', left - 5, y(mark) + 4);
    ctx.beginPath();
    ctx.moveTo(left, y(mark));
    ctx.lineTo(right, y(mark));
    ctx.stroke();
  }
  const startMs = trace[0]?.timeMs ?? 0;
  for (let index = 0; index < traceLength; index += 7) {
    ctx.textAlign = index === 0 ? 'left' : index === traceLength - 1 ? 'right' : 'center';
    ctx.fillText((startMs / 1000 + index * SAMPLE_INTERVAL_MS / 1000).toFixed(1) + ' s', x(index), height - 4);
  }
  function line(field, color, dash, weight) {
    ctx.strokeStyle = ctx.fillStyle = color;
    ctx.lineWidth = weight;
    ctx.setLineDash(dash);
    ctx.beginPath();
    let connected = false;
    trace.forEach((sample, index) => {
      const value = sample[field];
      if (value === null) { connected = false; return; }
      if (connected) {
        if (field === 'referenceDeg' && traceProfile === 'step') ctx.lineTo(x(index), y(trace[index - 1][field]));
        ctx.lineTo(x(index), y(value));
      }
      else {
        ctx.moveTo(x(index), y(value));
        ctx.fillRect(x(index) - 1, y(value) - 1, 3, 3);
      }
      connected = true;
    });
    ctx.stroke();
  }
  line('referenceDeg', '#b4d7ef', [7, 4], 2);
  line('observedDeg', '#ffc369', [], 3);
  line('cleanDeg', '#f8f3de', [2, 4], 1.5);
  line('medianDeg', '#9ce1bf', [9, 3, 2, 3], 1.5);
}

function receiveSample(current) {
  if (run !== current) return;
  let inputDeg, missingReason;
  if (current.source === 'orientation') {
    const sensor = sensorFor('orientation');
    readSensor(sensor, false);
    if (byId('sim-sensor').value === 'orientation') renderSensor();
    inputDeg = Math.abs(sensor.state.value) <= 180 ? sensor.state.value : null;
    missingReason = 'Virtual inclination is outside ±180°';
  } else if (current.source === 'device') {
    const device = tilt.read();
    inputDeg = device.valueDeg;
    missingReason = tiltMessage[device.status];
  }
  const sample = sampleScenario(current.ticks++, {...current.settings, inputDeg});
  const {observedDeg, fault} = sample;
  // Leave the display statistic blank across gaps and during its two-sample warm-up.
  const recent = [trace.at(-2)?.observedDeg, trace.at(-1)?.observedDeg, observedDeg];
  sample.medianDeg = recent.every(Number.isFinite) ? recent.sort((a, b) => a - b)[1] : null;
  if (observedDeg !== null) current.received++;
  if (fault === 'noise' || fault === 'spike') current.disturbed++;
  trace.push(sample);
  if (trace.length > traceLength) trace.shift();
  const degrees = value => value === null ? '—' : Number(value.toFixed(1)) + '°';
  byId('sim-reference').textContent = degrees(sample.referenceDeg);
  byId('sim-input-angle').textContent = degrees(sample.cleanDeg);
  byId('sim-attitude').textContent = degrees(observedDeg);
  byId('sim-median').textContent = degrees(sample.medianDeg);
  byId('sim-samples').textContent = String(current.received);
  byId('sim-disturbed').textContent = String(current.disturbed);
  byId('sim-missing').textContent = String(current.ticks - current.received);
  byId('sim-elapsed').textContent = (sample.timeMs / 1000).toFixed(1) + ' s';
  const quality = {noise: 'Noise added', spike: 'Spike received', dropout: 'Sample dropped', missing: missingReason};
  byId('sim-signal').textContent = quality[fault] || 'Clean reading';
  byId('sim-ground-state').textContent = observedDeg === null ? 'Waiting for a reading' : 'Receiving';
  drawTrace();
}

function clearTrace() {
  trace.length = 0;
  for (const id of ['sim-samples', 'sim-disturbed', 'sim-missing']) byId(id).textContent = '0';
  for (const id of ['sim-attitude', 'sim-reference', 'sim-input-angle', 'sim-median']) byId(id).textContent = '—';
  byId('sim-elapsed').textContent = '0.0 s';
  byId('sim-signal').textContent = 'Waiting for a reading';
  byId('sim-run-context').textContent = '';
  byId('sim-run-context').hidden = true;
  drawTrace();
}

function updateControls() {
  for (const id of settings) byId(id).disabled = !!run;
  byId('sim-period').disabled = !!run || byId('sim-profile').value === 'steady';
  byId('sim-hil-start').disabled = !!run;
  byId('sim-hil-stop').disabled = !run;
  byId('sim-input-help').hidden = byId('sim-input-source').value !== 'orientation';
  byId('sim-tilt-help').hidden = byId('sim-input-source').value !== 'device';
  updateSensorAnnouncements();
}

function stopStream() {
  run = null;
  if (timer !== null) window.clearInterval(timer);
  timer = null;
  tilt.stop();
  updateControls();
  byId('sim-ground-state').textContent = 'Idle';
  byId('sim-flight-state').textContent = 'Idle';
  byId('sim-hil-state').textContent = trace.length ? 'Stopped · trace retained' : 'Idle';
}

byId('sim-input-source').onchange = () => {
  if (byId('sim-input-source').value === 'orientation') {
    byId('sim-sensor').value = 'orientation';
    selectSensor();
  }
  updateControls();
};
byId('sim-profile').onchange = updateControls;

byId('sim-hil-start').onclick = async () => {
  if (run) return;
  const profile = byId('sim-profile').value;
  for (const id of ['sim-amplitude', 'sim-period', 'sim-speed', 'sim-altitude']) {
    const input = byId(id);
    if (input.disabled) continue;
    if ((id === 'sim-speed' || id === 'sim-altitude') && input.validity?.valid === false)
      byId('sim-context').open = true;
    if (!input.reportValidity()) return;
  }
  const current = {source: byId('sim-input-source').value, ticks: 0, received: 0, disturbed: 0,
    settings: {condition: byId('sim-condition').value, profile, amplitudeDeg: byId('sim-amplitude').valueAsNumber,
      periodS: profile === 'steady' ? 8 : byId('sim-period').valueAsNumber}};
  run = current;
  updateControls();
  if (current.source === 'device') {
    byId('sim-hil-state').textContent = 'Opening device tilt…';
    const listening = await tilt.start();
    if (run !== current) return;
    if (!listening) {
      const reason = tiltMessage[tilt.read().status] || 'Device tilt unavailable';
      stopStream();
      byId('sim-hil-state').textContent = reason;
      return;
    }
  }
  traceProfile = profile;
  clearTrace();
  const context = [];
  if (byId('sim-speed').value) context.push(byId('sim-speed').valueAsNumber + ' m/s');
  if (byId('sim-altitude').value) context.push(byId('sim-altitude').valueAsNumber + ' m MSL');
  byId('sim-run-context').textContent = context.length ? 'Assumed ' + context.join(' · ') : '';
  byId('sim-run-context').hidden = !context.length;
  byId('sim-flight-state').textContent = 'Streaming';
  byId('sim-hil-state').textContent = 'Running';
  receiveSample(current);
  timer = window.setInterval(() => receiveSample(current), SAMPLE_INTERVAL_MS);
};
byId('sim-hil-stop').onclick = stopStream;

function signed(value) {
  return value > 0 ? '+' + value : String(value);
}

function renderServo() {
  const channel = byId('sim-servo').value;
  const position = servoPositions.get(channel) ?? 0;
  byId('sim-servo-position').value = String(position);
  byId('sim-servo-request').textContent = signed(position) + '%';
  byId('sim-servo-result').textContent = 'Servo ' + channel + ' · ' +
      (position ? 'position ' + signed(position) + '%' : 'centered (0%)');
}
byId('sim-servo').onchange = renderServo;
byId('sim-servo-position').oninput = () => {
  byId('sim-servo-request').textContent = signed(byId('sim-servo-position').valueAsNumber) + '%';
};
byId('sim-servo-apply').onclick = () => {
  servoPositions.set(byId('sim-servo').value, byId('sim-servo-position').valueAsNumber);
  renderServo();
};

function sensorFor(key = byId('sim-sensor').value) {
  if (!sensors.has(key)) {
    sensors.set(key, {count: 0, cursor: 0, value: null, reference: null, input: null});
  }
  return {fixture: fixtures[key], state: sensors.get(key)};
}

function updateSensorAnnouncements() {
  const autoReading = run?.source === 'orientation' && byId('sim-sensor').value === 'orientation';
  byId('sim-sensor-result').ariaLive = autoReading ? 'off' : 'polite';
}

function renderSensor() {
  const {fixture, state} = sensorFor();
  let result = fixture.name + ' · no sample yet';
  if (state.count) {
    result = fixture.name + ' · sample ' + state.count + ' · ' + fixture.quantity + ' ' + state.value + ' ' + fixture.unit;
    if (state.reference !== null) {
      const difference = state.value - state.reference;
      const change = Number.isFinite(difference) ? signed(Number(difference.toPrecision(12))) + ' ' + fixture.unit : 'outside numeric range';
      result += ' · reference ' + state.reference + ' ' + fixture.unit + ' · change ' + change;
    }
  }
  const source = state.input === null ? 'Input source · sample sequence' :
      'Input source · fixed value ' + state.input + ' ' + fixture.unit;
  if (byId('sim-sensor-source').textContent !== source) byId('sim-sensor-source').textContent = source;
  byId('sim-sensor-restore').disabled = state.input === null;
  byId('sim-sensor-result').textContent = result;
}

function readSensor({fixture, state}, calibrate) {
  if (state.input === null) {
    state.value = fixture.values[state.cursor % fixture.values.length];
    state.cursor++;
  } else {
    state.value = state.input;
  }
  state.count++;
  if (calibrate) state.reference = state.value;
}

function takeSample(calibrate) {
  readSensor(sensorFor(), calibrate);
  renderSensor();
}

function selectSensor() {
  const {fixture, state} = sensorFor();
  updateSensorAnnouncements();
  byId('sim-sensor-input-label').textContent = 'Virtual ' + fixture.quantity + ' (' + fixture.unit + ')';
  byId('sim-sensor-input').value = state.input ?? '';
  renderSensor();
}
byId('sim-sensor').onchange = selectSensor;
byId('sim-sensor-apply').onclick = () => {
  const input = byId('sim-sensor-input');
  if (!input.reportValidity() || !Number.isFinite(input.valueAsNumber)) return;
  sensorFor().state.input = input.valueAsNumber;
  takeSample(false);
};
byId('sim-sensor-restore').onclick = () => {
  sensorFor().state.input = null;
  takeSample(false);
  selectSensor();
};
byId('sim-sensor-read').onclick = () => takeSample(false);
byId('sim-calibrate').onclick = () => takeSample(true);

function resetSession() {
  sensors.clear();
  servoPositions.clear();
  byId('sim-input-source').value = 'synthetic';
  byId('sim-profile').value = 'steady';
  byId('sim-condition').value = 'clean';
  byId('sim-amplitude').value = '15';
  byId('sim-period').value = '8';
  byId('sim-speed').value = '';
  byId('sim-altitude').value = '';
  byId('sim-context').open = false;
  clearTrace();
  stopStream();
  byId('sim-servo').value = 'A';
  byId('sim-sensor').value = 'imu';
  renderServo();
  selectSensor();
}
window.addEventListener('resize', drawTrace);
window.addEventListener('pagehide', stopStream);
window.addEventListener('pageshow', event => { if (event.persisted) resetSession(); });
resetSession();
