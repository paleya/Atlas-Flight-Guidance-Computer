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
const rollFixture = [0, 2, 5, 8, 10, 11, 10, 8, 5, 2, 0, -3, -6, -9, -10, -9, -7, -4, -2];
const traceLength = 36;
const trace = [];
const sensors = new Map();
const servoPositions = new Map();
let samples = 0;
let timer = null;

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
  ctx.strokeStyle = '#89775f';
  ctx.setLineDash([3, 5]);
  ctx.beginPath();
  ctx.moveTo(0, height / 2);
  ctx.lineTo(width, height / 2);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.strokeStyle = '#ffd384';
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  trace.forEach((value, index) => {
    const x = 2 + index * (width - 4) / (traceLength - 1);
    const y = height / 2 - value * height / 28;
    if (index === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  });
  ctx.stroke();
}

function receiveSample() {
  const value = rollFixture[samples % rollFixture.length];
  samples++;
  trace.push(value);
  if (trace.length > traceLength) trace.shift();
  byId('sim-attitude').textContent = value + '°';
  byId('sim-samples').textContent = String(samples);
  drawTrace();
}

function stopStream() {
  if (timer !== null) window.clearInterval(timer);
  timer = null;
  byId('sim-hil-start').disabled = false;
  byId('sim-hil-stop').disabled = true;
  byId('sim-ground-state').textContent = 'Idle';
  byId('sim-flight-state').textContent = 'Idle';
  byId('sim-hil-state').textContent = samples ? 'Stopped · last sample retained' : 'Idle';
}

byId('sim-hil-start').onclick = () => {
  if (timer !== null) return;
  samples = 0;
  trace.length = 0;
  byId('sim-hil-start').disabled = true;
  byId('sim-hil-stop').disabled = false;
  byId('sim-ground-state').textContent = 'Streaming';
  byId('sim-flight-state').textContent = 'Streaming';
  byId('sim-hil-state').textContent = 'Running';
  receiveSample();
  timer = window.setInterval(receiveSample, 500);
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

function selectedSensor() {
  const key = byId('sim-sensor').value;
  if (!sensors.has(key)) {
    sensors.set(key, {count: 0, cursor: 0, value: null, reference: null, input: null});
  }
  return {fixture: fixtures[key], state: sensors.get(key)};
}

function renderSensor() {
  const {fixture, state} = selectedSensor();
  let result = fixture.name + ' · no sample yet';
  if (state.count) {
    result = fixture.name + ' · sample ' + state.count + ' · ' + fixture.quantity + ' ' + state.value + ' ' + fixture.unit;
    if (state.reference !== null) {
      const difference = state.value - state.reference;
      const change = Number.isFinite(difference) ? signed(Number(difference.toPrecision(12))) + ' ' + fixture.unit : 'outside numeric range';
      result += ' · reference ' + state.reference + ' ' + fixture.unit + ' · change ' + change;
    }
  }
  byId('sim-sensor-source').textContent = state.input === null ? 'Input source · sample sequence' :
      'Input source · fixed value ' + state.input + ' ' + fixture.unit;
  byId('sim-sensor-restore').disabled = state.input === null;
  byId('sim-sensor-result').textContent = result;
}

function takeSample(calibrate) {
  const {fixture, state} = selectedSensor();
  if (state.input === null) {
    state.value = fixture.values[state.cursor % fixture.values.length];
    state.cursor++;
  } else {
    state.value = state.input;
  }
  state.count++;
  if (calibrate) state.reference = state.value;
  renderSensor();
}

function selectSensor() {
  const {fixture, state} = selectedSensor();
  byId('sim-sensor-input-label').textContent = 'Virtual ' + fixture.quantity + ' (' + fixture.unit + ')';
  byId('sim-sensor-input').value = state.input ?? '';
  renderSensor();
}
byId('sim-sensor').onchange = selectSensor;
byId('sim-sensor-apply').onclick = () => {
  const input = byId('sim-sensor-input');
  if (!input.reportValidity() || !Number.isFinite(input.valueAsNumber)) return;
  selectedSensor().state.input = input.valueAsNumber;
  takeSample(false);
};
byId('sim-sensor-restore').onclick = () => {
  selectedSensor().state.input = null;
  takeSample(false);
  selectSensor();
};
byId('sim-sensor-read').onclick = () => takeSample(false);
byId('sim-calibrate').onclick = () => takeSample(true);

function resetSession() {
  sensors.clear();
  servoPositions.clear();
  trace.length = 0;
  samples = 0;
  stopStream();
  byId('sim-samples').textContent = '0';
  byId('sim-attitude').textContent = '—';
  byId('sim-servo').value = 'A';
  byId('sim-sensor').value = 'imu';
  renderServo();
  selectSensor();
  drawTrace();
}
window.addEventListener('resize', drawTrace);
window.addEventListener('pagehide', stopStream);
window.addEventListener('pageshow', event => { if (event.persisted) resetSession(); });
resetSession();
