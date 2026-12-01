import assert from 'node:assert/strict';
import {createDeviceTilt} from '../Ground Station/device-tilt.mjs';

function harness(orientation, isSecureContext = true) {
  let time = 10000;
  const listeners = new Set();
  const host = {
    DeviceOrientationEvent: orientation,
    isSecureContext,
    addEventListener(name, fn) {
      assert.equal(name, 'deviceorientation');
      listeners.add(fn);
    },
    removeEventListener(name, fn) {
      assert.equal(name, 'deviceorientation');
      listeners.delete(fn);
    }
  };
  const tilt = createDeviceTilt(host, () => time);
  return {
    tilt,
    listeners,
    advance(ms) { time += ms; },
    emit(gamma) { for (const fn of listeners) fn({gamma, timeStamp: 0}); },
    expect(status, valueDeg = null) { assert.deepEqual(tilt.read(), {status, valueDeg}); }
  };
}

// Some browsers expose the interface even when the device has no sensor.
for (const h of [harness(undefined), harness({}, false)]) {
  assert.equal(await h.tilt.start(), false);
  h.expect('unsupported');
  assert.equal(h.listeners.size, 0);
}

{
  const h = harness({});
  h.expect('idle');
  assert.equal(await h.tilt.start(), true);
  assert.equal(await h.tilt.start(), true);
  assert.equal(h.listeners.size, 1);
  h.expect('waiting');
  h.advance(1501);
  h.expect('unavailable');
  h.emit(0);
  h.expect('fresh', 0);
  h.advance(1500);
  h.expect('fresh', 0);
  h.advance(1);
  h.expect('stale');
  for (const gamma of [null, undefined, NaN, Infinity, -91, 90, '1']) {
    h.emit(gamma);
    h.expect('unavailable');
  }
  h.emit(-90);
  h.expect('fresh', -90);

  const oldListener = [...h.listeners][0];
  h.tilt.stop();
  h.expect('idle');
  assert.equal(h.listeners.size, 0);
  const canceled = h.tilt.start();
  h.tilt.stop();
  assert.equal(await canceled, false);
  assert.equal(await h.tilt.start(), true);
  oldListener({gamma: 27});
  h.expect('waiting');
  h.emit(89.9);
  h.expect('fresh', 89.9);
  h.tilt.stop();
}

// A canceled permission prompt can finish after another session starts.
{
  const completions = [];
  const h = harness({
    requestPermission() { return new Promise(resolve => completions.push(resolve)); }
  });
  const first = h.tilt.start();
  assert.equal(h.tilt.start(), first);
  assert.equal(completions.length, 1, 'Permission is requested during the initiating gesture.');
  h.expect('requesting');
  h.tilt.stop();
  const second = h.tilt.start();
  completions[0]('granted');
  assert.equal(await first, false);
  h.expect('requesting');
  assert.equal(h.listeners.size, 0);
  assert.equal(h.tilt.start(), second);
  completions[1]('granted');
  assert.equal(await second, true);
  h.expect('waiting');
  h.emit(12.5);
  h.expect('fresh', 12.5);
  h.tilt.stop();
}

for (const [requestPermission, status] of [
  [async () => 'denied', 'denied'],
  [async () => { throw new DOMException('blocked', 'NotAllowedError'); }, 'denied'],
  [() => { throw Error('No device'); }, 'unavailable']
]) {
  const h = harness({requestPermission});
  assert.equal(await h.tilt.start(), false);
  h.expect(status);
  assert.equal(h.listeners.size, 0);
  h.tilt.stop();
  h.expect('idle');
}
console.log('Browser-local tilt readings, freshness, permissions and cancellation passed.');
