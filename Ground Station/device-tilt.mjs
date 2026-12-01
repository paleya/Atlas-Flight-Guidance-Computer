const freshMs = 1500;

// Observe the browser device's side-to-side tilt (DeviceOrientationEvent.gamma).
// start() must be called from a user gesture on browsers that request permission.
export function createDeviceTilt(host = window, now = () => performance.now()) {
  let generation = 0;
  let pending = null;
  let listener = null;
  let status = 'idle';
  let valueDeg = null;
  let receivedAt = 0;

  async function listen(orientation, current) {
    try {
      if (typeof orientation.requestPermission === 'function') {
        status = 'requesting';
        const permission = await orientation.requestPermission();
        if (current !== generation) return false;
        if (permission !== 'granted') {
          status = permission === 'denied' ? 'denied' : 'unavailable';
          return false;
        }
      }

      function receive(event) {
        if (current !== generation) return;
        // The browser reports gamma in degrees in the half-open interval [-90, 90).
        const gamma = event.gamma;
        if (!Number.isFinite(gamma) || gamma < -90 || gamma >= 90) {
          valueDeg = null;
          status = 'unavailable';
          return;
        }
        valueDeg = gamma;
        receivedAt = now();
        status = 'fresh';
      }

      host.addEventListener('deviceorientation', receive);
      listener = receive;
      receivedAt = now();
      status = 'waiting';
      return true;
    } catch (error) {
      if (current === generation) {
        const denied = error?.name === 'NotAllowedError' || error?.name === 'SecurityError';
        status = denied ? 'denied' : 'unavailable';
      }
      return false;
    }
  }

  function start() {
    if (pending) return pending;
    if (listener) return Promise.resolve(true);
    if (!host.DeviceOrientationEvent || host.isSecureContext === false) {
      status = 'unsupported';
      return Promise.resolve(false);
    }
    const current = ++generation;
    pending = listen(host.DeviceOrientationEvent, current).then(started => {
      if (current !== generation) return false;
      pending = null;
      return started;
    });
    return pending;
  }

  function read() {
    if (now() - receivedAt > freshMs) {
      if (status === 'waiting') return {status: 'unavailable', valueDeg: null};
      if (status === 'fresh') return {status: 'stale', valueDeg: null};
    }
    return {status, valueDeg};
  }

  function stop() {
    generation++;
    if (listener) host.removeEventListener('deviceorientation', listener);
    listener = null;
    pending = null;
    valueDeg = null;
    status = 'idle';
  }

  return {start, read, stop};
}
