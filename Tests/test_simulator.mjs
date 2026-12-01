/* Exercise the shipped software-only simulator with a deterministic clock. */
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import './test_sensor_scenarios.mjs';
import './test_device_tilt.mjs';

const html = readFileSync(new URL('../Ground Station/simulator.html', import.meta.url), 'utf8');
const elements = new Map();
for (const [, id] of html.matchAll(/\bid="([^"]+)"/g)) {
  assert.ok(!elements.has(id), 'Duplicate simulator element: ' + id);
  elements.set(id, {
    value: '', textContent: '', disabled: false, clientWidth: 0,
    get valueAsNumber() { return this.value === '' ? NaN : Number(this.value); },
    reportValidity() {
      if (this.validity?.badInput) return false;
      if (this.value === '') return !this.required;
      return Number.isFinite(this.valueAsNumber) &&
          this.valueAsNumber >= this.min && this.valueAsNumber <= this.max;
    }
  });
}
const element = id => {
  assert.ok(elements.has(id), 'Missing simulator element: ' + id);
  return elements.get(id);
};
function choices(id) {
  return element(id).options.map(option => option.value);
}
for (const [, id, body] of html.matchAll(/<select id="([^"]+)">([\s\S]*?)<\/select>/g)) {
  const select = element(id);
  select.options = Array.from(body.matchAll(/<option value="([^"]+)"[^>]*>([^<]+)/g),
      ([, value, textContent]) => ({value, textContent}));
  select.value = select.options[0].value;
}
for (const [tag, id] of html.matchAll(/<input\b[^>]*\bid="([^"]+)"[^>]*>/g)) {
  const input = element(id);
  input.value = tag.match(/ value="([^"]*)"/)?.[1] ?? '';
  input.required = / required\b/.test(tag);
  input.min = Number(tag.match(/ min="([^"]+)"/)?.[1] ?? -Infinity);
  input.max = Number(tag.match(/ max="([^"]+)"/)?.[1] ?? Infinity);
}
const timers = new Map(), handlers = new Map();
let nextTimer = 1;
globalThis.document = {getElementById: element};
globalThis.window = {
  setInterval(fn) { const id = nextTimer++; timers.set(id, fn); return id; },
  clearInterval(id) { timers.delete(id); },
  addEventListener(name, fn) { handlers.set(name, fn); },
  removeEventListener(name, fn) { if (handlers.get(name) === fn) handlers.delete(name); }
};
globalThis.fetch = () => assert.fail('The simulator requested a network connection.');
Object.defineProperty(globalThis, 'navigator', {configurable: true, value: {
  get serial() { return assert.fail('The simulator accessed Web Serial.'); }
}});
await import('../Ground Station/simulator.mjs');

function select(id, value) {
  assert.ok(choices(id).includes(value));
  element(id).value = value;
  element(id).onchange?.();
}
function tick(times = 1) {
  assert.equal(timers.size, 1);
  const callback = [...timers.values()][0];
  for (let i = 0; i < times; i++) callback();
}
const text = id => String(element(id).textContent);
const angle = id => Number.parseFloat(text(id));

assert.match(html, /id="sim-exit"[^>]+href="\.\/"/);
assert.equal(element('sim-hil-start').disabled, false);
element('sim-hil-start').onclick();
assert.equal(element('sim-hil-state').textContent, 'Running');
assert.equal(element('sim-samples').textContent, '1');
element('sim-hil-start').onclick();
assert.equal(timers.size, 1, 'A repeated start must not duplicate the sample stream.');
for (const tick of timers.values()) tick();
assert.equal(element('sim-samples').textContent, '2');
element('sim-hil-stop').onclick();
assert.equal(timers.size, 0);
assert.equal(element('sim-samples').textContent, '2');

const servos = choices('sim-servo');
assert.equal(servos.length, 4);
for (const [i, channel] of servos.entries()) {
  element('sim-servo').value = channel;
  element('sim-servo').onchange();
  assert.equal(element('sim-servo-position').value, '0');
  element('sim-servo-position').value = String((i + 1) * 10);
  element('sim-servo-position').oninput();
  element('sim-servo-apply').onclick();
}
for (const [i, channel] of servos.entries()) {
  element('sim-servo').value = channel;
  element('sim-servo').onchange();
  assert.equal(element('sim-servo-position').valueAsNumber, (i + 1) * 10);
}
const sensors = choices('sim-sensor');
assert.equal(sensors.length, 7);
for (const sensor of sensors) {
  element('sim-sensor').value = sensor;
  element('sim-sensor').onchange();
  assert.match(element('sim-sensor-result').textContent, /no sample yet/);
  element('sim-sensor-read').onclick();
  assert.match(element('sim-sensor-result').textContent, /sample 1/);
  element('sim-calibrate').onclick();
  assert.match(element('sim-sensor-result').textContent, /sample 2.*reference.*change 0/);
  element('sim-sensor-read').onclick();
  assert.match(element('sim-sensor-result').textContent, /sample 3.*reference/);
  element('sim-sensor-input').value = '0';
  element('sim-sensor-apply').onclick();
  assert.match(element('sim-sensor-source').textContent, /fixed value 0/);
  element('sim-sensor-restore').onclick();
  assert.match(element('sim-sensor-source').textContent, /sample sequence/);
}

// Compare a known sensor value with a step reference. A group of dropped samples
// should open a gap in the observation while the reference clock keeps running.
select('sim-input-source', 'orientation');
assert.equal(element('sim-sensor').value, 'orientation');
element('sim-sensor-input').value = '7.5';
element('sim-sensor-apply').onclick();
select('sim-condition', 'mixed');
select('sim-profile', 'step');
element('sim-amplitude').value = '24';
element('sim-period').value = '4';
element('sim-speed').value = '42.5';
element('sim-altitude').value = '900';
await element('sim-hil-start').onclick();
assert.equal(angle('sim-input-angle'), 7.5);
assert.equal(angle('sim-reference'), 0);
assert.notEqual(angle('sim-attitude'), 7.5);
assert.equal(text('sim-median'), '—');
assert.match(text('sim-run-context'), /42\.5/);
assert.match(text('sim-run-context'), /900/);
for (const id of ['sim-input-source', 'sim-condition', 'sim-profile', 'sim-amplitude',
                  'sim-period', 'sim-speed', 'sim-altitude']) {
  assert.equal(element(id).disabled, true, id + ' should be locked during a run');
}
tick();
assert.equal(text('sim-median'), '—');
tick();
const twoBeforeSpike = angle('sim-attitude');
assert.ok(Number.isFinite(angle('sim-median')));
tick();
const beforeSpike = angle('sim-attitude');
tick();
assert.equal(angle('sim-reference'), 24);
assert.equal(angle('sim-input-angle'), 7.5);
assert.ok(angle('sim-attitude') > 7.5 + 20);
assert.equal(angle('sim-median'), Math.max(twoBeforeSpike, beforeSpike));
tick(4);
assert.equal(text('sim-attitude'), '—');
assert.equal(text('sim-median'), '—');
assert.equal(angle('sim-input-angle'), 7.5);
assert.equal(angle('sim-reference'), 0);
assert.equal(text('sim-missing'), '3');
assert.equal(text('sim-samples'), '6');
assert.equal(text('sim-disturbed'), '6');
tick();
assert.equal(text('sim-samples'), '7');
assert.equal(text('sim-median'), '—');
const recovered = [angle('sim-attitude')];
tick();
recovered.push(angle('sim-attitude'));
assert.equal(text('sim-median'), '—');
tick();
recovered.push(angle('sim-attitude'));
assert.equal(angle('sim-median'), recovered.sort((a, b) => a - b)[1]);

// Capture polylines in a single redraw. Match their sample patterns independently
// of colors and draw order, including the fresh median after the three lost readings.
const canvas = element('sim-trace');
const paths = [];
let path;
canvas.getContext = () => ({
  scale() {}, setLineDash() {}, fillText() {}, fillRect() {},
  beginPath() { path = []; },
  moveTo(x, y) { path.push([[x, y]]); },
  lineTo(x, y) { path.at(-1).push([x, y]); },
  stroke() { paths.push(path); }
});
canvas.clientWidth = 500;
canvas.clientHeight = 180;
handlers.get('resize')();
const hasSegments = (...lengths) => paths.some(segments =>
    segments.length === lengths.length && segments.every((segment, i) => segment.length === lengths[i]));
assert.ok(hasSegments(6, 3), 'The received trace breaks for three missing samples.');
assert.ok(hasSegments(4, 1), 'The median trace restarts two ticks after the received trace.');
assert.ok(hasSegments(12), 'The original input spans all twelve ticks.');
const step = paths.find(segments => segments.length === 1 &&
    segments[0].some(([x, y], i, points) => i && x === points[i - 1][0] && y !== points[i - 1][1]));
assert.ok(step, 'A step change must appear as a vertical edge.');
assert.ok(step[0].every(([x, y], i, points) => !i || x === points[i - 1][0] || y === points[i - 1][1]),
    'The angle reference holds between step changes.');
canvas.clientWidth = 0;

element('sim-hil-stop').onclick();
assert.equal(text('sim-missing'), '3');
assert.equal(timers.size, 0);

// A denied replacement run must preserve the completed mixed-signal run, even
// when the user has already chosen another profile and entered different labels.
const savedReadouts = () => ['sim-samples', 'sim-missing', 'sim-disturbed', 'sim-reference',
  'sim-attitude', 'sim-input-angle', 'sim-median', 'sim-elapsed', 'sim-run-context'].map(text);
const previousReadouts = savedReadouts();
const previousDrawing = [...paths];
select('sim-input-source', 'device');
select('sim-profile', 'sine');
element('sim-speed').value = '15';
window.DeviceOrientationEvent = {requestPermission: async () => 'denied'};
const deniedRun = element('sim-hil-start').onclick();
assert.deepEqual(savedReadouts(), previousReadouts, 'A pending permission request must retain the last run.');
await deniedRun;
assert.match(text('sim-hil-state'), /denied/i);
assert.deepEqual(savedReadouts(), previousReadouts);
assert.equal(element('sim-run-context').hidden, false);
assert.equal(element('sim-hil-start').disabled, false);
assert.equal(element('sim-hil-stop').disabled, true);
assert.equal(element('sim-input-source').disabled, false);
assert.equal(element('sim-speed').disabled, false);
assert.equal(timers.size, 0);
assert.equal(handlers.has('deviceorientation'), false);
canvas.clientWidth = 500;
paths.length = 0;
handlers.get('resize')();
assert.deepEqual(paths, previousDrawing, 'Redrawing must still show the original step profile and all samples.');
canvas.clientWidth = 0;
select('sim-input-source', 'orientation');
select('sim-profile', 'step');

// Invalid settings leave the stopped graph intact. A successful fresh start
// clears the counters and samples edited in the sensor panel arrive on the next tick.
element('sim-period').value = '0';
await element('sim-hil-start').onclick();
assert.equal(timers.size, 0);
assert.equal(text('sim-samples'), '9');
element('sim-period').value = '4';
element('sim-speed').value = '';
element('sim-speed').validity = {badInput: true, valid: false};
await element('sim-hil-start').onclick();
assert.equal(timers.size, 0);
assert.equal(element('sim-context').open, true);
delete element('sim-speed').validity;
select('sim-condition', 'clean');
await element('sim-hil-start').onclick();
assert.equal(text('sim-missing'), '0');
assert.equal(text('sim-disturbed'), '0');
assert.equal(text('sim-samples'), '1');
assert.equal(text('sim-median'), '—');
element('sim-sensor-input').value = '0';
element('sim-sensor-apply').onclick();
tick();
assert.equal(angle('sim-attitude'), 0);
assert.equal(angle('sim-input-angle'), 0);
element('sim-hil-stop').onclick();

// Stop can cancel a pending motion permission prompt. A late grant must not
// attach a listener or start a second timer after the user moves to another run.
select('sim-input-source', 'device');
let resolvePermission;
window.DeviceOrientationEvent = {
  requestPermission() { return new Promise(resolve => { resolvePermission = resolve; }); }
};
const pendingDeviceRun = element('sim-hil-start').onclick();
assert.equal(typeof resolvePermission, 'function');
assert.equal(timers.size, 0);
element('sim-hil-stop').onclick();
select('sim-input-source', 'synthetic');
await element('sim-hil-start').onclick();
resolvePermission('granted');
await pendingDeviceRun;
assert.equal(timers.size, 1);
assert.equal(handlers.has('deviceorientation'), false);
tick();
assert.equal(text('sim-samples'), '2');
element('sim-hil-stop').onclick();

select('sim-input-source', 'device');
window.DeviceOrientationEvent.requestPermission = async () => 'granted';
await element('sim-hil-start').onclick();
assert.equal(text('sim-attitude'), '—');
assert.equal(text('sim-samples'), '0');
assert.equal(text('sim-missing'), '1');
handlers.get('deviceorientation')({gamma: -12.5});
tick();
assert.equal(angle('sim-input-angle'), -12.5);
assert.equal(angle('sim-attitude'), -12.5);
assert.equal(text('sim-samples'), '1');
handlers.get('pagehide')();
assert.equal(timers.size, 0);
assert.equal(handlers.has('deviceorientation'), false);
handlers.get('pageshow')({persisted: true});
assert.equal(element('sim-samples').textContent, '0');
assert.equal(element('sim-servo-position').value, '0');
assert.match(element('sim-sensor-result').textContent, /no sample yet/);
console.log('Scenario readouts, input selection, permission cancellation, individual controls and reset passed.');
