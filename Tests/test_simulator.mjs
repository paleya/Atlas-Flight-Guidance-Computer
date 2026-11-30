/* Exercise the shipped software-only simulator with a deterministic clock. */
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';

const html = readFileSync(new URL('../Ground Station/simulator.html', import.meta.url), 'utf8');
const elements = new Map();
for (const [, id] of html.matchAll(/\bid="([^"]+)"/g)) {
  assert.ok(!elements.has(id), 'Duplicate simulator element: ' + id);
  elements.set(id, {
    value: '', textContent: '', disabled: false, clientWidth: 0,
    get valueAsNumber() { return this.value === '' ? NaN : Number(this.value); },
    reportValidity() { return Number.isFinite(this.valueAsNumber); }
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
}
const timers = new Map(), handlers = new Map();
let nextTimer = 1;
globalThis.document = {getElementById: element};
globalThis.window = {
  setInterval(fn) { const id = nextTimer++; timers.set(id, fn); return id; },
  clearInterval(id) { timers.delete(id); },
  addEventListener(name, fn) { handlers.set(name, fn); }
};
globalThis.fetch = () => assert.fail('The simulator requested a network connection.');
Object.defineProperty(globalThis, 'navigator', {configurable: true, value: {
  get serial() { return assert.fail('The simulator accessed Web Serial.'); }
}});
await import('../Ground Station/simulator.mjs');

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
element('sim-hil-start').onclick();
handlers.get('pagehide')();
assert.equal(timers.size, 0);
handlers.get('pageshow')({persisted: true});
assert.equal(element('sim-samples').textContent, '0');
assert.equal(element('sim-servo-position').value, '0');
assert.match(element('sim-sensor-result').textContent, /no sample yet/);
console.log('Direct simulated HITL, individual servos, sensor checks and session reset passed.');
