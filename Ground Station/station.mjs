import {drawCharts} from './plots.mjs';
import {bodySensorReadings} from './body-axes.mjs';
import {motionSampleStatus, onboardMotion, pyroModes, pyroStages, continuityNames} from './onboard.mjs';
import {AscentReview, reviewedPhase} from './ascent-review.mjs';
import {atOrAfter, chartValue, estimateHeader, frame, header, parseEstimate, parseRow, position, recorderFixIssue, scaledScalar, Session, unframe} from './protocol.mjs';

const $ = id => document.getElementById(id);
const pwmChannels = [3, 4, 5, 6];
const finAngles = [0, 90, 180, 270];
let session = new Session(), mode = 'idle', port = null, reader = null, writer = null;
let replayBoots = [];
let lastRx = null, lastAdvance = null, ack = null, disconnecting = false, loadToken = 0;
let closingPort = null, openingPort = null, leavingStation = false;
let recovered = false, lastDraw = '', bridge = null;
let writing = null;
let hilOwned = 0, hilStartedAt = 0, hilSeen = false, hilLastPing = 0, hilReportAt = null;
const hilTrace = [];
let hilTraceSession = 0, hilTraceLastMs = -1;
const titles = {
  estimated_motion: 'ESKF position, velocity and acceleration · NED',
  estimated_polar: 'ESKF polar vectors · SI / radians',
  estimated_angular: 'ESKF angular motion · MARC body axes',
  pyro_status: 'Deployment controller',
  hil_status: 'HIL bench session · simulated scenario',
  hil_scenario: 'HIL bench scenario',
  roll_control: 'Roll controller',
  servo_output: 'PWM3–6 actuator output',
  apogee_report: 'Apogee report',
  flight_status: 'Flight status',
  last_location: 'Last valid GNSS position',
  rail_check: 'Calibration voltage checks',
  sensor_check: 'Calibration sensor checks',
  camera: 'RunCam Split 4 V2',
  angular: 'Angular motion · LSM6 chip axes',
  sd: 'SD recording',
  estimate: 'Post-flight estimate',
  lsm6: 'LSM6DSV16B · chip axes',
  adxl375: 'ADXL375 · chip axes',
  mmc5983: 'MMC5983MA · chip axes',
  mmc_temp: 'MMC temperature',
  ms5611: 'MS5611',
  ms5611_prom: 'Pressure PROM',
  bno_accel: 'BNO accelerometer · raw SH-2 report',
  bno_gyro: 'BNO gyroscope · raw SH-2 report',
  bno_mag: 'BNO magnetometer · raw SH-2 report',
  bno_rotation: 'BNO rotation · SH-2 report',
  gnss: 'NEO-M9N',
  pps: 'GNSS PPS',
  adc: 'ADC counts',
  rails: 'Power rails',
  continuity: 'Continuity',
  radio: 'RFD900x',
  health: 'Recorder health',
  device: 'Device status',
  gyro_bias: 'Stationary gyro bias · LSM6 chip axes',
  devices: 'Sensor health',
  nav_track: 'GNSS motion',
  location: 'GNSS location',
  height: 'Relative height',
  time: 'Time sync',
  boot: 'Startup',
  phase: 'Phase change'
};
const deviceNames =
    ['', 'LSM6DSV16B', 'ADXL375', 'MMC5983MA', 'MS5611', 'BNO085', 'NEO-M9N', 'ADC'];
const testReceipts = [];
let receiptSession = 0;
const sensorResults = new Map([
  ['SENSOR_OK', 'sample check passed'], ['SENSOR_CHECK_READING', 'check the reading'],
  ['SENSOR_NO_SAMPLE', 'no sample available'], ['SENSOR_STALE', 'sample stale'],
  ['SENSOR_SAMPLE', 'sample available']
]);

function requestId() {
  const max = 2147483646;
  let id = crypto.getRandomValues(new Uint32Array(1))[0] % max + 1;
  // A delayed reply only contains its ID. Keep displayed receipts unambiguous.
  while (ack?.id === id || testReceipts.some(row => row.id === id)) id = id % max + 1;
  return id;
}
function renderReceipts() {
  const rows = testReceipts.map(receipt => {
    const row = document.createElement('tr');
    for (const text of [receipt.target, String(receipt.id), receipt.route, receipt.result]) {
      const cell = document.createElement('td');
      cell.textContent = text;
      row.append(cell);
    }
    return row;
  });
  $('test-receipts').replaceChildren(...rows);
}
function trackTest(id, command, args) {
  let target;
  if (command === 'SENSOR_CHECK') target = deviceNames[args[1]] + ' sample check';
  else if (command === 'SERVO') target = 'Servo · PWM ' + args[1];
  else if (command === 'SETUP') target = 'All sensors · calibration';
  else return;
  const receipt = {id, command, target, session: receiptSession, settled: false,
    route: bridge ? 'Ground bridge · LoRa' : 'USB · radio route unverified', result: 'Awaiting reply'};
  testReceipts.unshift(receipt);
  if (testReceipts.length > 32) testReceipts.pop();
  renderReceipts();
  return receipt;
}
function recordTestReply(id, code) {
  const row = testReceipts.find(item => item.id === id && item.session === receiptSession);
  if (!row || mode !== 'live' || disconnecting || leavingStation) return;
  if (row.settled && code !== 'ID_CONFLICT') return;
  if (bridge) row.route = 'Ground bridge · LoRa';
  const reply = row.result === 'Awaiting reply' ? 'Flight computer replied' : 'Later flight-computer reply';
  if (code === 'ID_CONFLICT') {
    row.result = 'Request ID conflict · flight-computer receipt unconfirmed';
  } else if (row.command === 'SENSOR_CHECK' && sensorResults.has(code)) {
    row.result = reply + ' · ' + sensorResults.get(code);
  } else if (row.command !== 'SENSOR_CHECK' && code === 'QUEUED') {
    row.result = reply + ' · queued';
  } else if (['STATE', 'HIL_ACTIVE', 'RADIO_ONLY', 'RANGE'].includes(code)) {
    row.result = reply + ' · rejected (' + code + ')';
  } else {
    // EXPIRED can originate at either end. A later, specific response may
    // still establish receipt. Conflicting IDs above are terminal.
    row.result = 'Flight-computer receipt unconfirmed · ' + code;
    renderReceipts();
    return;
  }
  row.settled = true;
  renderReceipts();
}
const age = t =>
    t < 1000 ? Math.max(0, Math.round(t)) + ' ms' : (Math.max(t, 0) / 1000).toFixed(1) + ' s';
const uptime = t => new Date(t).toISOString().slice(11, 19) +
    (t >= 86400000 ? ' +' + Math.floor(t / 86400000) + 'd' : '');
const deviceState = (gnss, value) => gnss && [0, 1, 2, 3].includes(value) ?
    ['Receiving NAV-PVT', 'NAV-PVT missing or stale', 'awaiting configuration ACK', 'configuration rejected'][value] :
    value === 0 ? 'ready' : value === -999 ? 'starting' : 'error ' + value;
function notice(s) {
  $('notice').textContent = s;
}
function message(s, hilFailure = false) {
  $('command-status').textContent = s;
  const error = $('hil-command-error');
  error.hidden = !hilFailure;
  error.textContent = hilFailure ? s : '';
}
function stopAck(reason) {
  if (ack) {
    if (reason && ack.receipt && !ack.receipt.settled) {
      ack.receipt.result = reason + ' · receipt unconfirmed';
      renderReceipts();
    }
    clearTimeout(ack.timer);
    clearTimeout(ack.retry);
  }
  ack = null;
}
async function writeLive(value) {
  const output = writer;
  if (!output || disconnecting || leavingStation) throw Error('USB is disconnected.');
  if (writing) throw Error('USB output is busy; command was not queued.');
  const token = {};
  writing = token;
  let timeout;
  try {
    await Promise.race([output.write(value), new Promise((_, reject) => {
      timeout = setTimeout(() => {
        reject(Error('USB write timed out. Reconnect before sending another command.'));
        if (writer === output) {
          hilOwned = 0;
          notice('USB output stalled; disconnecting. Command delivery is unconfirmed.');
          void closePort();
        }
      }, 1000);
    })]);
  } finally {
    clearTimeout(timeout);
    if (writing === token) writing = null;
  }
}
function clearHilDirections() {
  for (const channel of pwmChannels) $('hil-dir' + channel).value = '0';
}
function resetSession() {
  receiptSession++;
  hilOwned = 0; hilSeen = false; hilReportAt = null;
  clearHilDirections();
  session = new Session();
  replayBoots = [];
  $('replay-boot').replaceChildren();
  $('replay-boot-control').hidden = true;
  bridge = null;
  recovered = false;
  lastDraw = '';
  lastRx = lastAdvance = null;
  stopAck('Session changed');
}
function selectReplayBoot(index) {
  const selected = replayBoots[index];
  if (!selected) return;
  session = selected;
  $('replay-boot').value = String(index);
  $('scrub').max = String(session.samples.length - 1);
  $('scrub').value = $('scrub').max;
}
function view() {
  if (mode === 'replay')
    return session.samples[Number($('scrub').value)] || null;
  return session.last ? session.snapshot() : null;
}
function pulseReading(label, microseconds) {
  return label + ' ' + (microseconds === undefined ? '—' : microseconds + ' µs');
}
function reading(row, time, pwmLabels) {
  if (row.kind === 'sensor_check') {
    if (time - row.ms > 3000) return 'Stale sensor checks';
    return Object.entries(row.v).map(([key, value]) => key + ' ' +
        (['waiting for sample', 'plausible', 'check reading'][value] || 'unknown')).join(' · ');
  }
  if (row.kind === 'rail_check') {
    if (time - row.ms > 1000) return 'Stale voltage checks';
    const labels = ['unverified', 'low', 'in range', 'high'];
    return [['3.3 V', 'rail3v3'], ['8.4 V', 'rail8v4'], ['5 V', 'rail5v'], ['Input', 'vin']]
        .map(([rail, key]) => rail + ' ' + (labels[row.v[key]] || 'unknown')).join(' · ');
  }
  if (row.kind === 'camera') {
    if (time - row.ms > 5000) return 'Last camera report is stale';
    if (!row.v.connected) return 'No UART response';
    const mode = row.v.assumed === 2 ? 'recording' : 'standby';
    const needsMode = (row.v.features & 0xc0) !== 0xc0 && (row.v.features & 1) && !row.v.assumed;
    const status = ['Offline', needsMode ? 'Confirm video standby or recording before On-Pad' :
        'UART connected', 'Waiting for UART',
      (row.v.desired === 2 ? 'Start' : 'Stop') + ' sent · recording state unconfirmed',
      'Confirm the observed camera mode in calibration', 'Recording control unsupported',
      'Operator confirmed ' + mode];
    const controls = (row.v.features & 0xc0) === 0xc0 ? 'direct start/stop' :
        (row.v.features & 1) ? 'shutter toggle available' : 'limited control';
    return (status[row.v.status] || 'Unknown status') + ' · ' + controls;
  }
  if (row.kind === 'apogee_report') {
    const peak = (row.v.peak_relative_mm / 1000).toFixed(1) + ' m above pressure reference' +
      (row.v.peak_complete === 0 ? ' (partial pressure record; maximum unverified)' : '');
    if (row.v.velocity_valid !== 1) return peak + ' · velocity unavailable at confirmation';
    const ned = ['vn_mm_s', 've_mm_s', 'vd_mm_s'].map(k => (row.v[k] / 1000).toFixed(1));
    return peak + ' · N/E/D ' + ned.join(' / ') + ' m/s · fix ' + age(row.v.fix_age_ms) +
        ' old at confirmation';
  }
  if (row.kind === 'flight_status') return row.phase +
    (row.v.pressure_trusted === 0 ? ' · pressure excluded from flight decisions' : '') +
    (row.v.tilt_over === 1 ? ' · nose tilt-over observed (not apogee by itself)' : '');
  if (row.kind === 'sd') {
    const s = row.v;
    if (!s.file_bytes)
      return 'Waiting for a writable card';
    const name = 'A' + String(s.file_no).padStart(7, '0') + '.CSV';
    const fileState = s.finalized ? name + ' (closed after landing)' : s.online ? name : name + ' (offline)';
    return [fileState, s.file_rows + ' synced rows',
            s.file_bytes + ' bytes', 'last sequence ' + s.last_seq, s.pending_rows + ' rows in batch',
            'last write ' + s.batch_bytes + ' B in ' + s.sync_ms + ' ms',
            'longest write ' + s.peak_sync_ms + ' ms'].join(' · ');
  }
  if (row.kind === 'estimate')
    return Object.entries(row.v)
        .filter(([key]) => !/^(position|velocity|acceleration)_/.test(key))
        .map(([k, v]) => k + '=' + Number(v.toFixed(4))).join('  ');
  if (row.kind === 'gyro_bias') {
    const axes = ['x', 'y', 'z'].map(axis => {
      const value = row.v['g' + axis + '_raw'];
      return axis.toUpperCase() + ' ' + (Number.isFinite(value) ? (value * 0.07).toFixed(2) : '–');
    });
    return axes.join(', ') + ' °/s · ' + row.v.samples + ' quiet samples';
  }
  if (row.kind === 'devices')
    return Object.entries(row.v)
        .map(([k, v]) => k + ' ' + deviceState(k === 'gnss', v))
        .join('  ');
  if (row.kind === 'device')
    return (deviceNames[row.v.device_id] || row.v.device_id) + ' · ' +
        deviceState(row.v.device_id === 6, row.v.result);
  if (row.kind === 'continuity')
    return Object.entries(row.v)
        .map(([k, v]) =>
                 k + ' ' + (['unknown', 'open indication', 'closed indication'][v] || 'unknown'))
        .join('  ');
  return Object.entries(row.v)
      .filter(([k]) => k !== 'pvt_hex')
      .map(([k, v]) => {
        if (row.kind === 'servo_output' && pwmLabels.has(k))
          return pulseReading(pwmLabels.get(k), v);
        if (k.endsWith('_mv'))
          return k.slice(0, -3) + ' ' + (v < 0 ? 'unavailable' : (v / 1000).toFixed(2) + ' V');
        return k + '=' + v;
      })
      .join('  ') + (row.kind === 'angular' && row.coarseTiming ? ' · derivative uses publication ms' : '');
}
const vectorTypes = [
  ['position', 'm', 'Position (m)'],
  ['velocity', 'm_s', 'Velocity (m/s)'],
  ['acceleration', 'm_s2', 'Acceleration (m/s²)']
];
function renderVectors(estimate) {
  $('vectors').hidden = !estimate;
  if (!estimate)
    return;
  const body = document.createDocumentFragment();
  for (const [name, unit, label] of vectorTypes) {
    const row = document.createElement('tr');
    const quantity = document.createElement('th');
    quantity.scope = 'row';
    quantity.textContent = label;
    row.append(quantity);
    const fields = ['east', 'north', 'up', 'magnitude'].map(axis => name + '_' + axis + '_' + unit);
    fields.push(name + '_azimuth_deg', name + '_elevation_deg');
    for (const field of fields) {
      const cell = document.createElement('td');
      const value = estimate.v[field];
      cell.textContent = Number.isFinite(value) ? Number(value.toFixed(3)).toString() : '—';
      row.append(cell);
    }
    body.append(row);
  }
  $('vector-readings').replaceChildren(body);
}
function renderReceiver(record, time, fix, reason) {
  const rx = record?.receiver;
  $('receiver').hidden = !rx;
  if (!rx)
    return;
  $('gnss-age').textContent = [reason, 'Observation age ' + age(time - record.ms)].filter(Boolean).join(' · ');
  const valid = Boolean(fix);
  $('gnss-accuracy').textContent = valid ?
      rx.horizontalAccuracyM.toFixed(2) + ' m / ' + rx.verticalAccuracyM.toFixed(2) + ' m' : '—';
  $('gnss-ellipsoid').textContent = valid ? rx.ellipsoidM.toFixed(2) + ' m' : '—';
  $('gnss-ground-speed').textContent = valid ?
      rx.groundSpeed.toFixed(2) + ' m/s (accuracy ' + rx.speedAccuracy.toFixed(2) + ' m/s)' : '—';
  $('gnss-course').textContent = valid ?
      rx.courseDeg.toFixed(2) + '° (accuracy ' + rx.courseAccuracyDeg.toFixed(2) + '°)' : '—';
  $('gnss-pdop').textContent = valid ? rx.pdop.toFixed(2) : '—';
  $('gnss-tow').textContent = rx.towMs + ' ms';
  const receiverTime = [rx.date, rx.time].filter(Boolean).join(' ');
  const offset = rx.time && rx.fractionNs ?
      (rx.fractionNs > 0 ? ' +' : ' ') + rx.fractionNs + ' ns' : '';
  $('gnss-time').textContent = receiverTime ?
      receiverTime + offset + (rx.resolved ? ' (resolved)' : ' (partial)') : 'Unavailable';
  $('gnss-time-accuracy').textContent = rx.time ? rx.timeAccuracyNs + ' ns' : '—';
}
function renderBodyReadings(latest) {
  const rows = bodySensorReadings(latest || {});
  $('body-vectors').hidden = rows.length === 0;
  const fragment = document.createDocumentFragment();
  for (const {label, unit, components, ms} of rows) {
    const tr = document.createElement('tr');
    const heading = document.createElement('th');
    heading.scope = 'row';
    heading.textContent = label + ' (' + unit + ')';
    tr.append(heading);
    for (const value of [...components, ms]) {
      const cell = document.createElement('td');
      cell.textContent = Number(value.toFixed(3)).toString();
      tr.append(cell);
    }
    fragment.append(tr);
  }
  $('body-readings').replaceChildren(fragment);
}
function renderOnboard(motion, sampleStatus, sampleAge, visible) {
  $('onboard-vectors').hidden = !visible;
  $('onboard-table').hidden = $('onboard-angular').hidden = !motion;
  const messages = {missing: 'Waiting for a motion sample', waiting: 'Waiting for an updated motion sample', invalid: 'Estimator reports invalid',
    incomplete: 'Motion sample incomplete', stale: 'Motion sample stale'};
  $('onboard-status').textContent = motion ? 'North-East-Down · launch pad origin' :
      [messages[sampleStatus], sampleAge].filter(Boolean).join(' · ');
  if (!motion) return;
  const fmt = v => Number.isFinite(v) ? String(Number(v.toFixed(4))) : '—';
  const rows = motion.vectors.map(v => [v.label, ...v.cartesian, ...v.polar]);
  const fragment = document.createDocumentFragment();
  for (const row of rows) {
    const tr = document.createElement('tr');
    row.forEach((v, i) => { const td = document.createElement(i ? 'td' : 'th'); td.textContent = i ? fmt(v) : v; tr.append(td); });
    fragment.append(tr);
  }
  $('onboard-readings').replaceChildren(fragment);
  $('onboard-angular').textContent = 'MARC body X / Y / Z · angular rate ' + motion.angularRate.map(fmt).join(' / ') +
    ' rad/s · angular acceleration ' + motion.angularAcceleration.map(fmt).join(' / ') + ' rad/s²';
}

function gnssIssue(record, snapshot, time) {
  const recorderIssue = recorderFixIssue(snapshot.latest.flight_status, record, time);
  if (recorderIssue) return recorderIssue;
  if (atOrAfter(snapshot.lastGnssLoss, record)) return 'Waiting for an updated GNSS position';
  if (!record) return 'GNSS observation unavailable';
  if (time - record.ms >= 6000) return 'GNSS observation stale';
  if (!position(record)) return 'No valid 3D fix';
  return '';
}
function renderPyro(latest, now) {
  const s = latest?.pyro_status;
  const disconnected = mode === 'idle';
  const source = disconnected ? 'Last USB report · ' : mode === 'replay' ? 'Recorded · ' : '';
  const show = row => row && (disconnected || (now >= row.ms && now - row.ms < 2000));
  let status = disconnected ? 'Disconnected · current deployment state unknown.' :
                              source + 'Deployment status unavailable or stale';
  if (show(s)) {
    const v = s.v;
    const armed = ['Disarmed', 'Armed'][v.armed] ?? 'Arming state unknown';
    const feed = ['absent', 'present'][v.supply_present] ?? 'unknown';
    const age = Number.isInteger(v.sample_age_ms) && v.sample_age_ms >= 0 ? v.sample_age_ms + ' ms' : 'unknown';
    const fault = ['', ' · hardware fault'][v.hardware_fault] ?? ' · hardware fault status unknown';
    status = (disconnected ? status + ' ' : '') + source + armed + ' · feed ' + feed + ' · ADC age ' + age + fault;
  }
  $('pyro-status').textContent = status;
  for (let n = 1; n <= 5; n++) {
    const r = latest?.['pyro' + n];
    const readback = $('pyro-readback-' + n);
    if (!show(r)) {
      readback.textContent = mode === 'live' ? 'Waiting for channel status' : 'Channel status unavailable';
      continue;
    }
    const altitude = scaledScalar(r.v.altitude_mm, 1000);
    const attempts = Number.isInteger(r.v.attempts) && r.v.attempts >= 0 && r.v.attempts <= 3 ? r.v.attempts : '—';
    readback.textContent = source + (pyroModes[r.v.mode] || 'Unknown mode') +
      (r.v.mode === 2 ? ' at ' + (altitude ?? '—') + ' m AGL' : '') +
      ' · ' + (continuityNames[r.v.continuity] || 'Unknown') + ' · ' + (pyroStages[r.v.stage] || 'Unknown') +
      ' · ' + attempts + '/3 pulses';
  }
}
function renderServoMount(boot, allowReference) {
  const fields = boot?.v;
  const reported = finAngles.map(angle => fields?.['fin' + angle + '_pwm']);
  const reference = allowReference && fields?.role !== 1 && reported.every(channel => channel === undefined);
  const channels = reference ? pwmChannels : reported;
  const known = (reference || fields?.role === 0) && pwmChannels.every(channel => channels.includes(channel));
  const direction = reference ? 1 : fields?.crown_cw_horn_dir;
  const turn = direction === 1 ? 'clockwise' : direction === -1 ? 'counterclockwise' : null;
  $('servo-mount').textContent = known ?
      (reference ? 'Reference mounting angles' : 'Recorded mounting angles') +
      ' increase clockwise from the Atlas board normal, looking from nose to tail. ' +
      (turn ? 'A clockwise crown turn moves each horn ' + turn + ' in this view.' :
          'The crown-to-horn direction is unreported.') :
      'Fin mounting positions are unavailable for this session.';
  const pulseLabels = new Map();
  for (const channel of pwmChannels) {
    const output = 'PWM ' + channel;
    const label = known ? output + ' (' + finAngles[channels.indexOf(channel)] + '°)' : output;
    const option = $('servo-option-' + channel);
    if (option.textContent !== label) {
      option.textContent = label;
      $('hil-mount-' + channel).textContent = label;
    }
    // Only a recorded assignment can identify the position of a recorded pulse.
    const reportedLabel = reference ? output : label;
    pulseLabels.set('pwm' + channel + '_us', reportedLabel);
    $('hil-fin-label-' + channel).textContent = reportedLabel;
  }
  return pulseLabels;
}
const hilSources = ['Real IMU', 'Synthetic sensor'];
const hilConditions = ['Clean baseline', 'Added noise', 'Isolated spikes', 'Temporary dropout', 'Noise, spikes & dropouts'];
const hilProfiles = ['Hold constant', 'Step', 'Ramp up & down', 'Sine wave'];
const hilFaultNames = ['', 'noise', 'spike', 'dropout'];
function hilScenarioArgs() {
  const srcVal = $('hil-source').value;
  const source = srcVal === 'synthetic' ? 1 : 0;
  const condVal = $('hil-condition').value;
  const condition = {noise: 1, spikes: 2, dropout: 3, mixed: 4}[condVal] ?? 0;
  const profVal = $('hil-profile').value;
  const profile = {step: 1, ramp: 2, sine: 3}[profVal] ?? 0;
  const num = (id, min, max, scale = 1, fallback = 0) => {
    const f = $(id);
    if (!f || !String(f.value).trim()) return Math.round(fallback * scale);
    const v = Number(f.value);
    if ((f.reportValidity && !f.reportValidity()) || !Number.isFinite(v) || v < min || v > max)
      throw Error('Check ' + id.replaceAll('-', ' '));
    return Math.round(v * scale);
  };
  const param1_mdeg = num('hil-angle', -90, 90, 1000, 0);
  const param2_ms = (profile === 1 || profile === 3) ? num('hil-period', 1, 120, 1000, 8) : 0;
  const param3_mdeg_s = profile === 2 ? num('hil-ramp-rate', 0.5, 180, 1000, 5) : 0;
  const base_mdeg = profile === 1 ? num('hil-base-angle', -90, 90, 1000, 0) : 0;
  return {source, condition, profile, param1_mdeg, param2_ms, param3_mdeg_s, base_mdeg};
}
function hilScenarioNonDefault(a) {
  return a.source !== 0 || a.condition !== 0 || a.profile !== 0 || a.param1_mdeg !== 0;
}
function syncHilScenarioFields(replay) {
  const sourceSynthetic = $('hil-source').value === 'synthetic';
  const prof = $('hil-profile').value;
  const angleLabels = {steady: 'Demanded angle', step: 'Step size', ramp: 'Peak angle', sine: 'Oscillation amplitude'};
  $('hil-angle-label').textContent = angleLabels[prof] || 'Demanded angle';
  $('hil-base-wrap').hidden = prof !== 'step';
  $('hil-period-wrap').hidden = prof !== 'step' && prof !== 'sine';
  $('hil-rate-wrap').hidden = prof !== 'ramp';
  $('hil-source').disabled = replay;
  $('hil-condition').disabled = replay || !sourceSynthetic;
  $('hil-profile').disabled = replay;
  $('hil-angle').disabled = replay;
  $('hil-base-angle').disabled = replay;
  $('hil-period').disabled = replay;
  $('hil-ramp-rate').disabled = replay;
}
function drawHilTrace() {
  const canvas = $('hil-trace');
  const w = canvas?.clientWidth, h = canvas?.clientHeight;
  if (!w || !h) return;
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(w * dpr);
  canvas.height = Math.round(h * dpr);
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  ctx.scale(dpr, dpr);
  const left = 38, right = w - 10, top = 10, bottom = h - 18;
  let bound = 15;
  for (const pt of hilTrace) {
    bound = Math.max(bound, Math.abs(pt.demandDeg ?? 0), Math.abs(pt.sensorDeg ?? 0), Math.abs(pt.finDeg ?? 0));
  }
  bound = Math.ceil(bound / 5) * 5;
  const y = v => top + (bottom - top) * (1 - v / bound) / 2;
  const x = i => hilTrace.length < 2 ? right : left + i * (right - left) / (hilTrace.length - 1);
  ctx.font = '11px "Segoe UI", sans-serif';
  ctx.fillStyle = '#c9dad7';
  ctx.strokeStyle = '#3a575c';
  ctx.lineWidth = 1;
  ctx.textAlign = 'right';
  for (const mark of [-bound, 0, bound]) {
    ctx.fillText(mark + '°', left - 5, y(mark) + 4);
    ctx.beginPath();
    ctx.moveTo(left, y(mark));
    ctx.lineTo(right, y(mark));
    ctx.stroke();
  }
  const drawSeries = (key, color, dash, width) => {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.beginPath();
    let active = false;
    hilTrace.forEach((pt, idx) => {
      const val = pt[key];
      if (!Number.isFinite(val)) { active = false; return; }
      if (active) ctx.lineTo(x(idx), y(val));
      else ctx.moveTo(x(idx), y(val));
      active = true;
    });
    ctx.stroke();
  };
  drawSeries('demandDeg', '#9cd3f5', [6, 4], 2);
  drawSeries('sensorDeg', '#ffc369', [], 2.5);
  drawSeries('finDeg', '#8ce5ad', [], 2);
  ctx.setLineDash([]);
}
function renderHilStatus(s, enabled, fresh, own, pending, syntheticSource = false) {
  const reasons = ['not started', 'operator Stop', 'keepalive timeout', 'sensor fault', 'phase changed', 'reset'];
  let state = 'State unavailable · incomplete or invalid HIL report';
  if (enabled === true) state = s.ready ? 'Ready' : 'Aligning';
  if (enabled === false) state = 'Inactive · ' + (reasons[s.stop_reason] || 'unknown stop reason');
  let banner = '', status;
  if (mode === 'replay') {
    if (enabled) banner = 'Recorded HIL session';
    status = 'Read-only replay · ' + (!s ? 'no HIL report at this position' :
        (fresh ? 'recorded state · ' : 'report was stale at this replay position · last recorded state · ') + state);
  } else if (mode !== 'live') {
    if (enabled) banner = 'Last USB report showed an active HIL session';
    status = mode === 'loading' ? 'Loading recording…' : 'Disconnected · current HIL state unknown.';
    if (s) status += ' Last USB report · ' + state;
  } else if (pending) {
    banner = 'HIL start requested';
    status = 'Awaiting device confirmation.';
  } else if (!fresh) {
    if (enabled) banner = 'Last report showed an active HIL session';
    status = s ? 'HIL report stale · current state unknown.' : 'Waiting for a HIL report from the device.';
  } else {
    status = 'Device report · ' + state;
    if (enabled) {
      banner = syntheticSource ? 'HIL BENCH MODE · synthetic sensor · real fin actuation' : 'HIL BENCH MODE · simulated ascending coast · real attitude / rate';
      if (s.session > 0) banner += ' · deployment commands inhibited';
      status += own ? ' · this station owns the session' : ' · no keepalive from this page';
      status += Number.isInteger(s.lease_ms) && s.lease_ms >= 0 ? ' · lease ' + s.lease_ms + ' ms' : ' · lease unavailable';
    }
  }
  $('hil-banner').hidden = !banner;
  $('hil-banner').textContent = banner;
  $('hil-status').textContent = status;
}
function renderHil(snap, time, now, live, phase, pwmLabels) {
  const latest = snap?.latest;
  const r = latest?.hil_status, s = r?.v;
  const fresh = r && time >= r.ms && time - r.ms < 1500;
  // Require both reported state bits before using a sample as active or inactive.
  let enabled = null;
  if (s?.enabled === 0 && s.ready === 0) enabled = false;
  if (s?.enabled === 1 && (s.ready === 0 || s.ready === 1)) enabled = true;
  if (hilOwned && (phase !== 'calibration' || !live ||
      now - (hilSeen ? hilReportAt : hilStartedAt) >= 1500)) {
    hilOwned = 0; // A lost session requires an explicit new Start, never automatic resumption.
  }
  const own = !!hilOwned && fresh && enabled && s.session === hilOwned;
  const busy = !!hilOwned || !!s?.enabled;
  const scenRec = latest?.hil_scenario;
  const synthActive = scenRec && time >= scenRec.ms && time - scenRec.ms < 1000 && scenRec.v.session === s?.session ? scenRec.v.source === 1 : $('hil-source').value === 'synthetic';
  renderHilStatus(s, enabled, fresh, own, !!hilOwned && !hilSeen, synthActive);
  const showReadback = live || mode === 'replay';
  const milli = value => scaledScalar(value, 1000) ?? '—';
  $('hil-readback').textContent = !r || !showReadback ? '' : (live ? 'Last device report · ' : 'Recorded · ') +
      milli(s.speed_mm_s) + ' m/s · ' + milli(s.altitude_msl_mm) + ' m MSL · travel ±' + milli(s.limit_mdeg) +
      '° · PWM3–6 signs ' + [s.dir3, s.dir4, s.dir5, s.dir6].map(d => [-1, 0, 1].includes(d) ? d : '—').join(', ');
  const roll = latest?.roll_control, servo = latest?.servo_output;
  const models = ['OK', 'moment limited', 'model not ready', 'outside CFD domain', 'non-monotonic CFD branch', 'invalid model input'];
  const inhibitions = ['waiting for valid IMU', 'sample timing fault', 'invalid actuator configuration',
    'waiting for orientation reference', 'outside control speed/ascent envelope', 'CFD unavailable', 'invalid attitude'];
  const recent = row => row && time >= row.ms && time - row.ms < 1000;
  const pulses = showReadback && recent(servo) ?
      Array.from(pwmLabels, ([field, label]) => pulseReading(label, servo.v[field])).join(' · ') : '';
  const deg = (value, sign = 1, unit = '°') => {
    const radians = scaledScalar(value, 1e6);
    return radians === null ? '—' : (sign * radians * 180 / Math.PI).toFixed(2) + unit;
  };
  const bench = showReadback && phase === 'calibration' && r?.phase === 'calibration' &&
      fresh && enabled && Number.isInteger(s.session) && s.session > 0;
  const benchSample = row => bench && recent(row) && row.phase === 'calibration' && atOrAfter(row, snap.hilStateSince);
  const scenario = latest?.hil_scenario;
  const hasScenario = benchSample(scenario) && scenario.v.session === s.session;
  const ready = bench && s.ready === 1;
  let demandDeg = ready ? 0 : null;
  let sensorDeg = null;
  if (ready && hasScenario) {
    demandDeg = scenario.v.demand_mdeg / 1000;
    $('hil-demand').textContent = demandDeg.toFixed(2) + '°';
    if (scenario.v.sensor_valid === 1) {
      sensorDeg = scenario.v.sensor_mdeg / 1000;
      const faultTag = hilFaultNames[scenario.v.fault_active] ? ' · ' + hilFaultNames[scenario.v.fault_active] : '';
      $('hil-measured').textContent = sensorDeg.toFixed(2) + '°' + faultTag;
    } else {
      $('hil-measured').textContent = 'Missing (dropout)';
    }
    const srcLabel = hilSources[scenario.v.source] || 'Real IMU';
    const condLabel = scenario.v.source === 1 ? ' · ' + (hilConditions[scenario.v.condition] || 'Clean baseline') : '';
    const profLabel = hilProfiles[scenario.v.profile] || 'Hold constant';
    $('hil-scenario-state').textContent = srcLabel + condLabel + ' · ' + profLabel;
  } else {
    $('hil-demand').textContent = ready ? '0.00°' : '—';
    // Manual HIL holds the captured orientation. Its reported twist error is
    // reference minus observation. An inhibited controller can publish zero.
    const measuredValid = ready && benchSample(roll) && roll.v.active === 1 && roll.v.inhibit === 0;
    if (measuredValid) {
      const radians = scaledScalar(roll.v.error_urad, 1e6);
      sensorDeg = radians === null ? null : -radians * 180 / Math.PI;
    }
    $('hil-measured').textContent = measuredValid ? deg(roll.v.error_urad, -1) : '—';
    $('hil-scenario-state').textContent = '';
  }
  const commands = benchSample(servo) ? servo.v : null;
  for (const channel of pwmChannels)
    $('hil-fin-' + channel).textContent = deg(commands?.['servo' + channel + '_urad']);
  if (ready && (hasScenario || benchSample(roll) || commands)) {
    const sampleMs = Math.max(scenario?.ms ?? 0, roll?.ms ?? 0, servo?.ms ?? 0);
    if (s.session !== hilTraceSession) {
      hilTrace.length = 0;
      hilTraceSession = s.session;
      hilTraceLastMs = -1;
    }
    if (sampleMs > hilTraceLastMs) {
      hilTraceLastMs = sampleMs;
      const finRad = scaledScalar(commands?.servo3_urad, 1e6);
      const finDeg = finRad === null ? null : finRad * 180 / Math.PI;
      hilTrace.push({ms: sampleMs, demandDeg, sensorDeg, finDeg});
      if (hilTrace.length > 60) hilTrace.shift();
    }
    drawHilTrace();
  } else if (!enabled) {
    hilTrace.length = 0;
    hilTraceSession = 0;
    hilTraceLastMs = -1;
    drawHilTrace();
  }
  const rollState = ['Neutral', 'Controlling'][roll?.v.active] || 'Control state unavailable';
  $('hil-control').textContent = showReadback && fresh && enabled && recent(roll) ?
      (live ? '' : 'Recorded · ') + rollState + ' · error ' + deg(roll.v.error_urad) +
      ' · roll rate ' + deg(roll.v.rate_urad_s, 1, '°/s') + ' · raw fin demand ' + deg(roll.v.fin_urad) +
      ' · ' + (models[roll.v.model_result] || 'unknown model status') + (roll.v.saturated === 1 ? ' · travel / moment limited' : '') +
      (roll.v.inhibit ? ' · ' + inhibitions.filter((_,bit) => roll.v.inhibit & (1 << bit)).join(', ') : '') +
      (pulses ? ' · ' + pulses : '') : pulses;
  if (own && writer && !writing && !disconnecting && now - hilLastPing >= 500) {
    hilLastPing = now;
    const id = requestId();
    writeLive(new TextEncoder().encode(frame(`C1,${id},HIL_PING,${hilOwned}`))).catch(() => { hilOwned = 0; });
  }
  const replay = mode === 'replay' || mode === 'loading';
  $('hil-speed').disabled = $('hil-altitude').disabled = replay;
  syncHilScenarioFields(replay);
  $('hil-limit').disabled = busy || replay;
  for (const channel of pwmChannels) $('hil-dir' + channel).disabled = !live || busy;
  return {busy, own, fresh, enabled, inactive: fresh && enabled === false};
}
function render(force = false) {
  const snap = view(), live = mode === 'live', now = performance.now();
  const elapsed = mode !== 'replay' && lastAdvance !== null ? now - lastAdvance : 0;
  const linkQuiet = live && lastRx !== null && now - lastRx > 6000;
  const t = (snap?.last.ms || 0) + elapsed, gnss = snap?.latest.estimate || snap?.latest.gnss;
  const phase = recovered ? 'recovered' : reviewedPhase(snap?.last, session.ascentReview);
  const observing = (live || mode === 'replay') && phase !== 'recovered' && !!snap;
  const reason = observing ? gnssIssue(gnss, snap, t) : '';
  const fix = observing && !reason ? position(gnss) : null;
  const displayedPosition = fix || position(snap?.lastFix);
  const sampleStatus = motionSampleStatus(snap?.latest, t, snap?.lastMotionLoss);
  const motion = observing ? onboardMotion(snap.latest, t, sampleStatus) : null;
  const pressure = snap?.latest.ms5611;
  const pressureQualified = pressure && pressure.v.pressure_trusted !== 0 &&
      pressure.v.filtered_valid !== 0 && !atOrAfter(snap.lastPressureLoss, pressure);
  const pressureHeight = observing && pressureQualified && t >= pressure.ms && t - pressure.ms <= 1500 ?
      (pressure.v.filtered_valid === 1 ? scaledScalar(pressure.v.filtered_mm, 1000) :
        chartValue(pressure, 'relative')) : null;
  const usePressure = !motion && !Number.isFinite(fix?.msl) && Number.isFinite(pressureHeight);
  const altitude = motion?.altitude ?? fix?.msl ?? pressureHeight;
  const speed = motion?.speed ?? fix?.speed;
  $('phase').textContent = phase === 'on-pad' ? 'On-Pad' :
      phase ? phase[0].toUpperCase() + phase.slice(1) : '-';
  $('alt').textContent = Number.isFinite(altitude) ? altitude.toFixed(1) : '—';
  $('speed').textContent = Number.isFinite(speed) ? speed.toFixed(1) : '—';
  $('alt-label').textContent = motion ? 'Estimated altitude' : usePressure ? 'Barometric height' :
      Number.isFinite(altitude) ? 'GNSS altitude' : 'Altitude';
  $('alt-source').textContent = motion ? 'ESKF · above launch pad' :
      usePressure ? 'Relative to recorder pressure reference' :
      Number.isFinite(altitude) ? 'Mean sea level' : 'No fresh altitude source';
  $('speed-source').textContent = motion ? 'ESKF velocity magnitude' :
      Number.isFinite(speed) ? 'GNSS velocity magnitude' : 'No fresh speed source';
  $('coords').textContent = displayedPosition ?
      displayedPosition.lat.toFixed(5) + ', ' + displayedPosition.lon.toFixed(5) : '—';
  if (fix)
    $('fix').textContent = gnss.kind === 'estimate' ? 'Recorded 3D fix' :
        Number.isInteger(gnss.v.sv) ? gnss.v.sv + ' satellites · 3D fix' : '3D fix';
  else if (snap?.lastFix) {
    const last = snap.lastFix;
    const stamp = last.utc ? new Date(last.utc).toISOString() : 'uptime ' + uptime(last.ms);
    $('fix').textContent = (reason ? reason + ' · ' : '') + 'Last valid fix · ' + stamp + ' · ' + age(t - last.ms) + ' ago';
  } else
    $('fix').textContent = reason || 'Waiting for a fix';
  renderReceiver(gnss, t, fix, observing ? reason : 'Historical observation');
  renderVectors(snap?.latest.estimate);
  renderBodyReadings(snap?.latest);
  const sample = snap?.latest.estimated_motion;
  renderOnboard(motion, sampleStatus, sample ? 'Sample age ' + age(t - sample.ms) : '',
      observing && !snap.latest.estimate && (sample || snap.latest.estimator_status || phase !== 'landed'));
  renderPyro(snap?.latest, t);
  const pwmLabels = renderServoMount(snap?.latest.boot, live || (!snap && mode === 'idle'));
  const hil = renderHil(snap, t, now, live, phase, pwmLabels);
  $('clock').textContent = snap ? 'Uptime ' + uptime(snap.last.ms) : 'Uptime unavailable';
  if (snap?.last.phase === 'ascent')
    $('clock').textContent += phase !== 'ascent' ? ' · post-flight estimate' : ' · boost/coast unresolved';
  $('utc').textContent = snap?.last.utc ? 'Objective UTC ' + new Date(snap.last.utc).toISOString() :
                                          'Objective UTC unavailable';
  $('mode').className = 'mode ' + mode;
  if (live)
    $('mode').textContent = recovered ? 'Recovered' : linkQuiet ? 'Link quiet' :
        elapsed > 6000 ? 'Telemetry stale' : 'USB connected';
  else
    $('mode').textContent = mode === 'replay' ? 'CSV replay' : mode === 'loading' ? 'Loading CSV' : 'Disconnected';
  $('quality').textContent = bridge ?
      'Bridge · ' + bridge[0] + ' frames · ' + bridge[1] + ' CRC/framing errors · ' + bridge[2] +
          ' USB drops · ' + bridge[3] + ' mirror drops · SD ' + (bridge[4] ? 'open' : 'offline') +
          (bridge[5] >= 0 ? ' · RSSI ' + bridge[5] : '') :
      session.bad + ' rejected ' + (session.bad === 1 ? 'record' : 'records');
  if (session.summaryMismatches)
    $('quality').textContent += ' · ' + session.summaryMismatches +
        (session.summaryMismatches === 1 ? ' GNSS summary discrepancy' : ' GNSS summary discrepancies');
  $('records').textContent = session.records.toLocaleString() + ' records';
  $('connect').textContent = port ? 'Disconnect' : 'Connect USB';
  $('timeline').hidden = mode !== 'replay';
  if (snap && mode === 'replay')
    $('replay-time').textContent = uptime(snap.last.ms);
  for (const btn of document.querySelectorAll('[data-cmd]')) {
    const cmd = btn.dataset.cmd;
    const needsRadio = ['PAD', 'RECOVER', 'PING'].includes(cmd);
    btn.title = needsRadio && live && !bridge ? 'Connect the laptop to the paired ground bridge.' : '';
    if (cmd === 'PYRO_DISARM' || cmd === 'HIL_STOP') { btn.disabled = !live || !writer; continue; }
    btn.disabled = !live || !writer || !!ack || !snap || (elapsed > 6000 && cmd !== 'RECOVER') ||
        (needsRadio && !bridge) ||
        !(cmd === 'RECOVER' ? phase === 'landed' :
            cmd === 'SERVO' ? ['calibration', 'landed'].includes(phase) :
                              phase === 'calibration' || (cmd === 'TIME' && phase === 'on-pad'));
    if (hil.busy && !['HIL_SET', 'HIL_REF', 'HIL_SCENARIO', 'TIME', 'PING', 'BEEP', 'CAM'].includes(cmd)) btn.disabled = true;
    if (cmd === 'HIL_START') {
      const pyro = snap?.latest.pyro_status;
      const disarmedAndIdle = pyro && t >= pyro.ms && t - pyro.ms < 2000 &&
          pyro.v.armed === 0 && pyro.v.active_mask === 0;
      btn.disabled ||= hil.busy || !hil.inactive || !disarmedAndIdle;
      let reason = '';
      if (btn.disabled) {
        if (!live) reason = mode === 'replay' || mode === 'loading'
            ? 'Live HITL is unavailable during CSV review.'
            : 'Live HITL is unavailable while disconnected.';
        else if (!writer) reason = 'Start unavailable. USB output is disconnected.';
        else if (!snap) reason = bridge
            ? 'Start unavailable. Ground bridge status received. Waiting for flight-computer telemetry.'
            : 'Start unavailable. Waiting for flight-computer telemetry.';
        else if (elapsed > 6000) reason = 'Start unavailable. Flight-computer telemetry is stale.';
        else if (phase !== 'calibration') reason = 'Start unavailable in the reported flight phase (' + phase + ').';
        else if (ack) reason = 'Start unavailable while request #' + ack.id + ' is pending.';
        else if (!snap.latest.hil_status) reason = 'Start unavailable. No HITL status report has arrived.';
        else if (!hil.fresh) reason = 'Start unavailable. The last HITL status report is stale.';
        else if (hil.enabled === null) reason = 'Start unavailable. The reported HITL state is incomplete or inconsistent.';
        else if (hil.busy) reason = hil.enabled ? 'Start unavailable. The flight computer reports an active HITL session.' :
            'Start unavailable. A previous start request is awaiting device confirmation.';
        else if (!pyro) reason = 'Start unavailable. Deployment status has not arrived.';
        else if (t < pyro.ms || t - pyro.ms >= 2000) reason = 'Start unavailable. Deployment status is stale or has an inconsistent timestamp.';
        else if (!disarmedAndIdle) reason = 'Start unavailable. Deployment status does not confirm a disarmed, idle system.';
        else reason = 'Start unavailable on the current connection.';
      }
      btn.title = reason;
      if ($('hil-availability').textContent !== reason) $('hil-availability').textContent = reason;
      $('hil-availability').hidden = !reason;
    }
    if (cmd === 'SENSOR_CHECK') $('check-sensor').disabled = btn.disabled;
    if (cmd === 'HIL_SET' || cmd === 'HIL_REF' || cmd === 'HIL_SCENARIO') btn.disabled ||= !hil.own;
    if (cmd.startsWith('PYRO_')) {
      const s = snap?.latest.pyro_status, ch = snap?.latest['pyro' + btn.dataset.channel];
      const ready = s && t - s.ms < 2000;
      if (cmd === 'PYRO_CFG') btn.disabled ||= !ready || !!s.v.armed;
      if (cmd === 'PYRO_ARM') btn.disabled ||= !ready || !!s.v.armed || !s.v.populated_mask || !s.v.supply_present || !!s.v.hardware_fault;
      if (cmd === 'PYRO_FIRE') btn.disabled ||= !ready || !s.v.armed || !ch || t - ch.ms >= 2000 ||
        !ch.v.mode || ch.v.continuity !== 2 || ch.v.stage !== 0;
    }
  }
  $('reference').disabled = $('hz').disabled = $('duration').disabled = $('camera-action').disabled =
      !live || phase !== 'calibration';
  const rows = Object.values(snap?.latest || {});
  const body = $('readings');
  if (rows.length) {
    const fragment = document.createDocumentFragment();
    for (const r of rows.sort((a, b) => a.kind.localeCompare(b.kind))) {
      const tr = document.createElement('tr');
      for (const text of [titles[r.kind] || r.kind, reading(r, t, pwmLabels), age(t - r.ms)]) {
        const td = document.createElement('td');
        td.textContent = text;
        tr.append(td);
      }
      fragment.append(tr);
    }
    body.replaceChildren(fragment);
  } else
    body.innerHTML = '<tr><td colspan="3" class="empty">Waiting for measurements</td></tr>';
  const series = $('series').value;
  // A late observation can update either chart without advancing recorder uptime.
  const liveChart = live ? snap : null;
  const liveReading = series === 'estimated' ? liveChart?.latest.estimated_motion :
      series === 'relative' ? liveChart?.latest.ms5611 : liveChart?.latest.gnss;
  const key = [
    mode, session.generation, session.samples.length, session.last?.seq, $('scrub').value,
    series, liveReading?.seq, liveChart?.latest.gnss?.seq, liveChart?.gnssSegment,
    liveChart?.chartSegments[series], liveChart?.chartSegments.track
  ].join('/');
  if (force || key !== lastDraw) {
    let points = session.samples, end = Number($('scrub').value);
    if (mode !== 'replay') {
      points = snap ? [...points, snap] : points;
      end = points.length - 1;
    }
    drawCharts(points, end, series, $('history'), $('track'));
    lastDraw = key;
  }
}
function handleLine(line) {
  const payload = unframe(line);
  if (!payload) {
    if (line.trim())
      session.bad++;
    return;
  }
  if (/^G1,(\d+,){5}-?\d+$/.test(payload))
    bridge = payload.split(',').slice(1).map(Number);
  if (payload.startsWith('D1,')) {
    const r = parseRow(payload.slice(3));
    if (r) {
      const generation = session.generation;
      const previous = session.last;
      session.add(r);
      lastRx = performance.now();
      // Retransmissions and older interleaved samples do not advance the recorder clock.
      if (generation !== session.generation || !previous || session.last.ms > previous.ms)
        lastAdvance = lastRx;
      if (generation !== session.generation) {
        hilOwned = 0; hilSeen = false; hilReportAt = null;
        clearHilDirections();
        recovered = false;
        receiptSession++;
        stopAck('Recorder restarted');
        message('Recorder restarted.');
      }
      if (r.kind === 'hil_status' && session.latest.hil_status === r) {
        if (hilOwned && r.v.session === hilOwned) {
          hilReportAt = lastRx;
          hilSeen = true;
          if (!r.v.enabled) hilOwned = 0;
        } else if (hilSeen) hilOwned = 0;
      }
    } else
      session.rejectRow(payload.slice(3));
  }
  if (payload.startsWith('A1,')) {
    const parts = payload.split(',');
    if (parts.length !== 3 || !/^[1-9]\d{0,9}$/.test(parts[1]) || !/^[A-Z][A-Z0-9_]{0,39}$/.test(parts[2])) return;
    recordTestReply(Number(parts[1]), parts[2]);
    if (ack && Number(parts[1]) === ack.id) {
      const hilFailure = ack.command.startsWith('HIL_') && !['OK', 'QUEUED'].includes(parts[2]);
      message(ack.command === 'PING' && parts[2] === 'OK' ?
          'Radio round trip confirmed' : ack.command + ' · ' + parts[2], hilFailure);
      if (ack.command === 'RECOVER' && parts[2] === 'OK')
        recovered = true;
      const startQueued = ack.command === 'HIL_START' && parts[2] === 'QUEUED';
      if (ack.command === 'HIL_START' && !startQueued) hilOwned = 0;
      stopAck();
      if (startQueued) {
        try {
          const sc = hilScenarioArgs();
          if (hilScenarioNonDefault(sc)) {
            const scBtn = document.querySelector('[data-cmd="HIL_SCENARIO"]');
            if (scBtn) { scBtn.disabled = false; void send(scBtn); }
          }
        } catch {}
      }
      render();
    }
  }
}
function closePort() {
  if (!closingPort)
    closingPort = tearDownPort().finally(() => { closingPort = null; });
  return closingPort;
}
async function leaveStation() {
  leavingStation = true;
  loadToken++;
  stopAck('Leaving dashboard');
  hilOwned = 0;
  $('connect').disabled = $('file').disabled = true;
  if (openingPort) await openingPort.catch(() => {});
  if (port || closingPort) await closePort();
}
$('enter-simulator').onclick = async () => {
  if (leavingStation) return;
  $('enter-simulator').disabled = true;
  $('enter-simulator').textContent = 'Opening simulator…';
  await leaveStation();
  window.location.assign('simulator.html');
};
async function tearDownPort() {
  disconnecting = true;
  receiptSession++;
  hilOwned = 0;
  clearHilDirections();
  const closing = port;
  const output = writer;
  writer = null;
  mode = 'idle';
  stopAck('Disconnected');
  render();
  // Abort the output stream to discard buffered commands before releasing it.
  // Start this before read cancellation so no queued keepalive survives teardown.
  const aborted = output ? output.abort().catch(() => {}) : null;
  try {
    if (reader)
      await reader.cancel();
  } catch {
  }
  // The read loop releases its lock on cancellation before the port can close.
  if (readLoop)
    await readLoop;
  readLoop = null;
  if (output) {
    await aborted;
    output.releaseLock();
  }
  if (closing)
    try {
      await closing.close();
    } catch {
    }
  port = null;
  disconnecting = false;
  mode = 'idle';
  stopAck();
  $('source').textContent = 'USB disconnected.';
  message('Connect a live recorder to send commands.');
  render(true);
}
let readLoop = null;
async function listen(active) {
  while (!disconnecting) {
    const stream = active.readable;
    if (!stream) {
      notice('USB input is unavailable. Reconnect the device.');
      return;
    }
    let input, failure;
    let partial = '', discard = false;
    try {
      input = stream.getReader();
      reader = input;
      while (true) {
        const {done, value} = await input.read();
        if (done)
          return;
        for (const byte of value) {
          if (byte === 64) {
            partial = '@';
            discard = false;
            continue;
          }
          if (byte === 10) {
            if (!discard)
              handleLine(partial);
            partial = '';
            discard = false;
            continue;
          }
          if (!discard && partial.length < 640)
            partial += String.fromCharCode(byte);
          else if (!discard) {
            discard = true;
            session.bad++;
          }
        }
      }
    } catch (e) {
      failure = e;
    } finally {
      input?.releaseLock();
      reader = null;
    }
    if (disconnecting) return;
    const replacement = active.readable;
    if (!replacement || replacement === stream) {
      notice('USB connection ended. ' + failure.message);
      return;
    }
    if (partial && !discard) session.bad++;
    notice('USB read interrupted; resuming. ' + failure.message);
  }
}
$('connect').onclick = async () => {
  if (leavingStation) return;
  if (port) {
    await closePort();
    return;
  }
  if (!navigator.serial) {
    notice('Live USB requires a browser with Web Serial support, such as desktop Chrome or Edge.');
    return;
  }
  $('connect').disabled = true;
  try {
    const chosen = await navigator.serial.requestPort();
    if (leavingStation) return;
    openingPort = chosen.open({baudRate: 115200});
    await openingPort;
    port = chosen;
    if (leavingStation) {
      await closePort();
      return;
    }
    loadToken++;
    resetSession();
    mode = 'live';
    writer = port.writable.getWriter();
    notice('');
    $('source').textContent = 'Live USB · Atlas recorder or paired ground bridge';
    message('Waiting for recorder telemetry.');
    const activeRead = listen(port);
    readLoop = activeRead;
    void activeRead.then(() => {
      if (readLoop === activeRead && !disconnecting) void closePort();
    });
    render(true);
  } catch (e) {
    if (e.name !== 'NotFoundError')
      notice(e.message);
    if (port)
      await closePort();
  } finally {
    openingPort = null;
    $('connect').disabled = leavingStation;
  }
};
$('file').onchange = async e => {
  const file = e.target.files[0];
  e.target.value = '';
  if (!file || leavingStation)
    return;
  const token = ++loadToken;
  if (port)
    await closePort();
  if (token !== loadToken)
    return;
  resetSession();
  mode = 'loading';
  const loaded = new Session();
  const boots = [];
  let review = new AscentReview();
  function finishBoot(boot) {
    boot.close();
    boot.ascentReview = review.finish();
    boots.push(boot);
  }
  function restart(previous) {
    finishBoot(previous);
    review = new AscentReview();
  }
  $('source').textContent = file.name;
  notice('');
  render(true);
  try {
    const input = file.stream().pipeThrough(new TextDecoderStream()).getReader();
    let partial = '', skippingOversizedRow = false, first = true, estimateColumns = null;
    function reject(line) {
      loaded.rejectRow(estimateColumns ? null : line);
      if (!estimateColumns) review.reject(line);
    }
    function row(line) {
      if (first) {
        first = false;
        if (line.length > 3072)
          throw Error('CSV header is too long.');
        if (line.trim() !== header) {
          estimateColumns = estimateHeader(line);
          if (!estimateColumns)
            throw Error('Choose an Atlas recorder or reconstruction CSV.');
        }
        return;
      }
      const r = estimateColumns ? parseEstimate(line, estimateColumns) : parseRow(line);
      if (r) {
        loaded.add(r, restart);
        review.add(r);
      } else if (line.trim())
        reject(line);
    }
    try {
      while (true) {
        const {value, done} = await input.read();
        if (token !== loadToken) {
          await input.cancel();
          return;
        }
        if (done)
          break;
        const lines = value.split('\n');
        if (skippingOversizedRow) {
          if (lines.length === 1) continue;
          lines.shift(); // Resume at the first complete row after the damaged one.
          skippingOversizedRow = false;
        } else {
          lines[0] = partial + lines[0];
        }
        partial = lines.pop();
        for (const line of lines) row(line);
        if (partial.length > 3072) {
          if (first) throw Error('CSV header is too long.');
          reject(partial);
          skippingOversizedRow = true;
          partial = '';
        }
      }
      if (partial.trim())
        loaded.bad++;
    } finally {
      input.releaseLock();
    }
    if (!loaded.records)
      throw Error('This CSV contains no complete measurement records.');
    finishBoot(loaded);
    if (estimateColumns)
      $('series').value = 'filtered';
    else if ($('series').value === 'filtered')
      $('series').value = 'relative';
    replayBoots = boots;
    for (let index = 0; index < boots.length; index++) {
      const option = document.createElement('option');
      option.value = String(index);
      option.textContent = 'Boot ' + (index + 1);
      $('replay-boot').append(option);
    }
    $('replay-boot-control').hidden = boots.length < 2;
    selectReplayBoot(boots.length - 1);
    mode = 'replay';
    message('Commands are available during a live connection.');
  } catch (err) {
    if (token !== loadToken)
      return;
    mode = 'idle';
    notice(err.message);
  }
  render(true);
};
async function send(btn) {
  const emergency = ['PYRO_DISARM', 'HIL_STOP'].includes(btn.dataset.cmd);
  if (!writer || btn.disabled || (ack && !emergency))
    return;
  if (emergency) stopAck('Another request took priority');
  let command = btn.dataset.cmd, parts = [command];
  const number = (id, min, max, scale = 1) => {
    const f = $(id), v = Number(f.value);
    if (!f.reportValidity() || !f.value.trim() || !Number.isFinite(v) || v < min || v > max) throw Error('Check ' + id.replaceAll('-', ' '));
    return Math.round(v * scale);
  };
  try {
    if (command === 'SENSOR_CHECK') {
      const sensor = Number($('check-sensor').value);
      if (!Number.isInteger(sensor) || sensor < 1 || sensor >= deviceNames.length) throw Error('Select a listed sensor.');
      parts.push(sensor);
    }
    if (command === 'HIL_START') {
      hilScenarioArgs();
      parts.push(number('hil-speed',0,320,1000), number('hil-altitude',0,2200,1000), number('hil-limit',0.1,30,1000));
      for (const n of [3,4,5,6]) {
        const direction = number('hil-dir'+n,-1,1);
        if (Math.abs(direction) !== 1) throw Error('Start was not sent. The direction for PWM' + n + ' is unset.');
        parts.push(direction);
      }
    }
    if (command === 'HIL_SET') parts.push(hilOwned, number('hil-speed',0,320,1000), number('hil-altitude',0,2200,1000));
    if (command === 'HIL_SCENARIO') {
      const sc = hilScenarioArgs();
      parts.push(hilOwned, sc.source, sc.condition, sc.profile, sc.param1_mdeg, sc.param2_ms, sc.param3_mdeg_s, sc.base_mdeg);
    }
    if (command === 'HIL_REF') parts.push(hilOwned);
    if (command === 'SERVO') parts.push(number('servo-channel',3,6), number('servo-angle',-30,30,1000), number('servo-duration',1,2000));
    if (command === 'INITIAL') for (const prefix of ['p','v']) for (const axis of ['n','e','d'])
      parts.push(number('initial-' + prefix + axis, prefix === 'p' ? -100000 : -500, prefix === 'p' ? 100000 : 500, 1000));
    if (command === 'PYRO_CFG') {
      const n = btn.dataset.channel;
      parts.push(Number(n), number('pyro-mode-' + n,0,3), number('pyro-alt-' + n,0,2200,1000));
    }
    if (command === 'PYRO_FIRE') parts.push(Number(btn.dataset.channel));
  } catch (e) { message(e.message, command.startsWith('HIL_')); return; }
  if (command === 'CAM') parts.push($('camera-action').value);
  if (command === 'TIME')
    parts.push(Date.now());
  for (const id of command === 'REF' ? ['reference'] :
          command === 'BEEP'         ? ['hz', 'duration'] :
                                       []) {
    const field = $(id);
    if (!field.reportValidity() || !Number.isSafeInteger(field.valueAsNumber))
      return;
    parts.push(field.valueAsNumber);
  }
  const id = requestId();
  if (command === 'HIL_START') { hilOwned = id; hilStartedAt = performance.now(); hilSeen = false; hilLastPing = 0; }
  if (command === 'HIL_STOP') hilOwned = 0;
  const value = new TextEncoder().encode(frame(['C1', id, ...parts].join(',')));
  ack = {
    id,
    command,
    receipt: trackTest(id, command, parts),
    timer: setTimeout(
        () => {
          if (command === 'HIL_START') hilOwned = 0;
          message(command + ' · acknowledgement timed out', command.startsWith('HIL_'));
          stopAck('Reply timed out');
          render();
        },
        3500)
  };
  if (command === 'PAD' || command === 'RECOVER') {
    ack.retry = setTimeout(() => {
      if (ack?.id === id && writer && !writing) writeLive(value).catch(() => {});
    }, 1500);
  }
  message(command + ' · awaiting acknowledgement');
  try {
    // Reserve the writer before rendering can schedule a HIL keepalive.
    const submitted = writeLive(value);
    render();
    await submitted;
  } catch (err) {
    if (ack?.id === id) {
      if (command === 'HIL_START') hilOwned = 0;
      message(err.message, command.startsWith('HIL_'));
      stopAck('USB write failed');
      render();
    }
  }
}
for (const btn of document.querySelectorAll('[data-cmd]')) btn.onclick = () => send(btn);
for (const name of ['flight','questions']) $('tab-' + name).onclick = () => {
  for (const page of ['flight','questions']) {
    $('page-' + page).hidden = page !== name;
    $('tab-' + page).setAttribute('aria-pressed', String(page === name));
  }
  render(true);
};
$('scrub').oninput = () => render(true);
$('replay-boot').onchange = () => {
  if (mode !== 'replay') return;
  selectReplayBoot(Number($('replay-boot').value));
  render(true);
};
$('series').onchange = () => render(true);
$('hil-source').onchange = () => render(true);
$('hil-profile').onchange = () => {
  if ($('hil-profile').value !== 'steady' && $('hil-angle').value === '0') $('hil-angle').value = '15';
  render(true);
};
window.addEventListener('resize', () => render(true));
window.addEventListener('pagehide', () => { void leaveStation(); });
window.addEventListener('pageshow', event => {
  if (event.persisted) window.location.reload();
});
setInterval(() => render(), 500);
render(true);
