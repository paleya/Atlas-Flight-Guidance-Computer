/* Exercise the dashboard's connection and command lifecycle with memory-backed serial streams. */
import assert from "node:assert/strict";
import {readFileSync} from "node:fs";
import {frame,unframe} from "../Ground Station/protocol.mjs";

function element(){
  return {value:"0",disabled:false,textContent:"",className:"",style:{},dataset:{},children:[],
          clientWidth:0,clientHeight:0,append(...nodes){this.children.push(...nodes)},
          replaceChildren(...nodes){this.children=nodes}, reportValidity(){return true},
          setAttribute(k,v){this[k]=v}};
}
const ids=new Map();
const byId=id=>{
  if(!ids.has(id)) ids.set(id,element());
  return ids.get(id);
};
const controls=["TIME","ZERO","SETUP","SENSOR_CHECK","PAD","REF","BEEP","CAM","PING","RECOVER","SERVO","INITIAL","PYRO_CFG","PYRO_ARM","PYRO_DISARM","PYRO_FIRE","HIL_START","HIL_SET","HIL_REF","HIL_SCENARIO","HIL_STOP"].map(cmd=>({...element(),dataset:{cmd,channel:'1'}}));
globalThis.document={getElementById:byId,querySelectorAll:()=>controls,
  createElement:element,createDocumentFragment:element,querySelector:sel=>{const m=sel.match(/\[data-cmd="([^"]+)"\]/);return m?controls.find(b=>b.dataset.cmd===m[1])??null:null;}};
globalThis.window={addEventListener(){}};
let refresh;
let browserMs = 100;
Object.defineProperty(performance, 'now', {value: () => browserMs});
const realInterval=globalThis.setInterval;
globalThis.setInterval=fn=>{refresh=fn;return 0};
let incoming,transmitted,closed=false;
let holdWrites=false, releaseWrite=null, writeCalls=0, abortedWrites=0;
let waitForClose = null;
let serialInputUnavailable = false;
function serialInput() {
  return new ReadableStream({start(control) { incoming = control; }});
}
const serialPort={
  async open(){
    this.readable = serialInputUnavailable ? null : serialInput();
    this.writable=new WritableStream({
      write(bytes){
        writeCalls++;
        transmitted=new TextDecoder().decode(bytes);
        if (holdWrites) return new Promise(resolve=>{releaseWrite=resolve});
      },
      abort(){abortedWrites++}
    });
  },
  async close(){
    if (waitForClose) await waitForClose();
    closed = true;
  }
};
Object.defineProperty(globalThis,"navigator",{configurable:true,value:{serial:{requestPort:async()=>serialPort}}});
byId("series").value="relative";
await import("../Ground Station/station.mjs");
globalThis.setInterval=realInterval;
const mountFields = 'fin0_pwm=3 fin90_pwm=4 fin180_pwm=5 fin270_pwm=6 crown_cw_horn_dir=1';
const pwmChannels = [3, 4, 5, 6];
const directionInputs = pwmChannels.map(ch => byId('hil-dir' + ch));
const directionValues = () => directionInputs.map(input => input.value);
const unsetDirections = ['0', '0', '0', '0'];
const mountLabels = prefix => pwmChannels.map(ch => byId(prefix + ch).textContent);
const expectedMount = ['PWM 3 (0°)', 'PWM 4 (90°)', 'PWM 5 (180°)', 'PWM 6 (270°)'];
assert.deepEqual(mountLabels('servo-option-'), expectedMount);
assert.match(byId('servo-mount').textContent, /Reference mounting angles/);
assert.ok(directionInputs.every(input => input.disabled), 'Disconnected direction fields are read-only.');
for (const input of directionInputs) input.value = '1';
await byId("connect").onclick();
assert.deepEqual(directionValues(), unsetDirections, 'A new connection discards previous direction selections.');
assert.ok(controls.find(b=>b.dataset.cmd==="TIME").disabled);
async function receive(payload) {
  incoming.enqueue(new TextEncoder().encode(frame(payload)));
  await new Promise(resolve=>setImmediate(resolve));
  refresh();
}
const rawReceiver = readFileSync(new URL('synthetic-bench.csv', import.meta.url), 'ascii')
    .split(/\r?\n/).find(row => row.includes(',gnss,fix=3 ok=1')).split(',')[5];
const motionValues = 'pn_mm=0 pe_mm=0 pd_mm=-20000 vn_mm_s=4000 ve_mm_s=0 vd_mm_s=0 ' +
    'an_mm_s2=0 ae_mm_s2=0 ad_mm_s2=0 valid=1 sample_us32=';
const observations = [
  '10,0,,on-pad,gnss,' + rawReceiver,
  '11,500,,on-pad,estimated_motion,' + motionValues + '7',
  '12,1000,,on-pad,estimator_status,aligned=1 valid=0',
  '13,1500,,on-pad,estimated_motion,' + motionValues + '8',
  '14,3500,,on-pad,estimated_motion,' + motionValues + '8', // new report, frozen capture
  '15,6500,,on-pad,ms5611,pressure_pa=99800',
  '16,7000,,on-pad,location,fix=3 ok=1 sv=8 lat_e7=10000000 lon_e7=20000000 msl_mm=24000',
  '17,7500,,on-pad,flight_status,current=1 gnss_fix_age_ms=500 gnss_fix_ok=0',
  '18,8000,,on-pad,flight_status,current=1 gnss_fix_age_ms=7000 gnss_fix_ok=1',
  '19,8500,,on-pad,location,fix=3 ok=1 sv=8 lat_e7=30000000 lon_e7=40000000 msl_mm=25000',
  '20,9000,,on-pad,estimated_motion,' + motionValues + '9',
  '21,9500,,on-pad,estimated_motion,valid=1 sample_us32=10',
  '22,10000,,on-pad,estimated_motion,' + motionValues + '11',
  '23,10500,,on-pad,location,fix=0 ok=0 sv=3',
  '24,11000,,on-pad,estimated_motion,valid=0 sample_us32=12',
  '25,11500,,on-pad,ms5611,pressure_pa=99800 reference_pa=101325 relative_mm=12600 relative_valid=1 filtered_valid=0',
  '26,13500,,on-pad,health,log_drops=0',
  '27,14000,,on-pad,height,relative_mm=-380 relative_valid=1',
  '28,14500,,on-pad,height,relative_mm=99000 relative_valid=0',
  '29,15000,,on-pad,location,fix=3 ok=1 sv=9 lat_e7=30000000 lon_e7=40000000 msl_mm=26000',
  '30,15500,,on-pad,flight_status,gnss_fix_ok=0 gnss_fix_age_ms=500',
  '31,16000,,on-pad,flight_status,gnss_fix_ok=1 gnss_fix_age_ms=0',
  '32,16500,,on-pad,location,fix=3 ok=1 sv=9 lat_e7=30000000 lon_e7=40000000 msl_mm=0 vn_mm_s=0 ve_mm_s=0 vd_mm_s=0',
  '33,17000,,on-pad,estimated_motion,' + motionValues + '15',
  '34,17500,,on-pad,estimator_status,valid=0',
  '35,18000,,on-pad,estimator_status,valid=1',
  '36,18500,,on-pad,estimated_motion,' + motionValues + '16',
];
function checkObservations(i) {
  switch (i) {
    case 0: assert.notEqual(byId('gnss-accuracy').textContent, '—'); break;
    case 1:
    case 3:
    case 10:
    case 12:
      assert.equal(byId('alt').textContent, '20.0');
      assert.equal(byId('onboard-table').hidden, false);
      break;
    case 2:
      assert.equal(byId('onboard-vectors').hidden, false);
      assert.equal(byId('onboard-table').hidden, true);
      assert.match(byId('onboard-status').textContent, /invalid/);
      assert.equal(byId('alt-label').textContent, 'GNSS altitude');
      break;
    case 4:
      assert.match(byId('onboard-status').textContent, /stale.*2\.0 s/);
      assert.equal(byId('onboard-table').hidden, true);
      break;
    case 5:
      assert.match(byId('fix').textContent, /observation stale.*Last valid fix/);
      assert.match(byId('gnss-age').textContent, /stale/);
      assert.equal(byId('gnss-accuracy').textContent, '—');
      assert.equal(byId('alt').textContent, '—');
      break;
    case 6:
    case 9:
      assert.doesNotMatch(byId('fix').textContent, /Last valid fix/);
      assert.equal(byId('alt').textContent, i === 6 ? '24.0' : '25.0');
      break;
    case 7:
    case 8:
      assert.match(byId('fix').textContent, i === 7 ? /no valid 3D fix.*Last valid fix/ : /fix stale.*Last valid fix/);
      assert.equal(byId('coords').textContent, '1.00000, 2.00000');
      assert.equal(byId('alt').textContent, '—');
      break;
    case 11: assert.match(byId('onboard-status').textContent, /incomplete/); break;
    case 17:
      assert.equal(byId('alt').textContent, '-0.4');
      assert.equal(byId('alt-label').textContent, 'Barometric height');
      assert.match(byId('alt-source').textContent, /recorder pressure reference/);
      assert.equal(byId('speed').textContent, '—');
      break;
    case 15: // Raw pressure has not yet qualified as filtered flight evidence.
    case 16:
    case 18:
      assert.equal(byId('alt').textContent, '—');
      assert.equal(byId('speed').textContent, '—');
      assert.equal(byId('alt-label').textContent, 'Altitude');
      assert.equal(byId('alt-source').textContent, 'No fresh altitude source');
      assert.equal(byId('speed-source').textContent, 'No fresh speed source');
      break;
    case 19:
      assert.equal(byId('alt').textContent, '26.0');
      assert.equal(byId('alt-label').textContent, 'GNSS altitude');
      break;
    case 21:
      assert.match(byId('fix').textContent, /Waiting for an updated GNSS position.*Last valid fix/);
      assert.equal(byId('alt').textContent, '—');
      break;
    case 22:
      assert.equal(byId('alt').textContent, '0.0');
      assert.equal(byId('speed').textContent, '0.0');
      assert.equal(byId('speed-source').textContent, 'GNSS velocity magnitude');
      break;
    case 25:
      assert.match(byId('onboard-status').textContent, /Waiting for an updated motion sample/);
      assert.equal(byId('onboard-table').hidden, true);
      break;
    case 26:
      assert.equal(byId('alt').textContent, '20.0');
      assert.equal(byId('onboard-table').hidden, false);
      break;
  }
}
await receive("D1,1,5,,calibration,boot,schema=1 role=0 " + mountFields);
assert.deepEqual(mountLabels('servo-option-'), expectedMount);
assert.deepEqual(mountLabels('hil-mount-'), expectedMount);
assert.match(byId('servo-mount').textContent, /Recorded mounting angles.*clockwise crown turn moves each horn clockwise/);
assert.deepEqual(directionValues(), unsetDirections);
const pad = controls.find(b => b.dataset.cmd === "PAD");
assert.equal(pad.disabled, true);
await receive("G1,1,0,0,0,1,100");
assert.equal(pad.disabled, false);
const ping = controls.find(b => b.dataset.cmd === "PING");
await ping.onclick();
await receive("A1," + unframe(transmitted.trimEnd()).split(",")[1] + ",OK");
assert.equal(byId("command-status").textContent, "Radio round trip confirmed");
byId("camera-action").value = "CONFIRM_STANDBY";
await controls.find(b => b.dataset.cmd === "CAM").onclick();
const cam = unframe(transmitted.trimEnd()).split(",");
assert.deepEqual(cam.slice(2), ["CAM", "CONFIRM_STANDBY"]);
await receive("A1," + cam[1] + ",OK");
byId('servo-channel').value='4'; byId('servo-angle').value='-12.5'; byId('servo-duration').value='500';
await controls.find(b=>b.dataset.cmd==='SERVO').onclick();
let packet=unframe(transmitted.trimEnd()).split(',');
assert.deepEqual(packet.slice(2),['SERVO','4','-12500','500']);
const receiptRows = () => byId('test-receipts').children.map(row => row.children.map(td => td.textContent));
assert.deepEqual(receiptRows()[0], ['Servo · PWM 4',packet[1],'Ground bridge · LoRa','Awaiting reply']);
await receive('A1,'+packet[1]+',QUEUED');
assert.match(receiptRows()[0][3], /Flight computer replied · queued/);
byId('initial-pn').value='1.25'; byId('initial-vd').value='-2';
await controls.find(b=>b.dataset.cmd==='INITIAL').onclick();
packet=unframe(transmitted.trimEnd()).split(',');
assert.deepEqual(packet.slice(2),['INITIAL','1250','0','0','0','0','-2000']);
await receive('A1,'+packet[1]+',OK');
await receive('D1,2,10,,calibration,pyro_status,armed=0 populated_mask=1 active_mask=0 supply_present=1 hardware_fault=0 sample_age_ms=10');
await receive('D1,3,11,,calibration,pyro1,mode=2 altitude_mm=300000 stage=0 attempts=0 continuity=2');
byId('pyro-mode-1').value='2'; byId('pyro-alt-1').value='300.125';
await controls.find(b=>b.dataset.cmd==='PYRO_CFG').onclick();
packet=unframe(transmitted.trimEnd()).split(',');
assert.deepEqual(packet.slice(2),['PYRO_CFG','1','2','300125']);
// Disarm stays available while another request awaits acknowledgement, and when telemetry goes stale.
browserMs+=7000; refresh();
const disarm=controls.find(b=>b.dataset.cmd==='PYRO_DISARM');
assert.equal(disarm.disabled,false); await disarm.onclick();
packet=unframe(transmitted.trimEnd()).split(','); assert.equal(packet[2],'PYRO_DISARM');
await receive('A1,'+packet[1]+',OK');
await receive('D1,4,100,,calibration,pyro_status,armed=1 populated_mask=1 active_mask=0 supply_present=1 hardware_fault=0 sample_age_ms=10');
assert.equal(controls.find(b=>b.dataset.cmd==='PYRO_CFG').disabled,true);
assert.equal(controls.find(b=>b.dataset.cmd==='PYRO_FIRE').disabled,false);
await controls.find(b=>b.dataset.cmd==='PYRO_FIRE').onclick();
packet=unframe(transmitted.trimEnd()).split(','); assert.deepEqual(packet.slice(2),['PYRO_FIRE','1']);
await receive('A1,'+packet[1]+',QUEUED');
await receive('D1,5,110,,calibration,estimated_motion,pn_mm=1000 pe_mm=2000 pd_mm=-3000 vn_mm_s=3000 ve_mm_s=4000 vd_mm_s=0 an_mm_s2=0 ae_mm_s2=0 ad_mm_s2=0 valid=1 sample_us32=100000');
assert.equal(byId('alt').textContent,'3.0'); assert.equal(byId('speed').textContent,'5.0');
assert.equal(byId('alt-source').textContent,'ESKF · above launch pad');
// A HIL session holds only virtual controller inputs; normal telemetry stays real.
const command = name => controls.find(b=>b.dataset.cmd===name);
const hilRecord = (seq,ms,enabled,token) => `D1,${seq},${ms},,calibration,hil_status,enabled=${enabled} session=${token} speed_mm_s=200000 altitude_msl_mm=700000 limit_mdeg=10000 dir3=1 dir4=-1 dir5=1 dir6=-1 lease_ms=${enabled ? 1900 : 0} ready=${enabled} stop_reason=0`;
await receive('D1,6,120,,calibration,pyro_status,armed=0 populated_mask=1 active_mask=0 supply_present=0 hardware_fault=0 sample_age_ms=10');
await receive(hilRecord(7,121,0,0));
byId('hil-speed').value='200'; byId('hil-altitude').value='700'; byId('hil-limit').value='10';
await command('HIL_START').onclick();
assert.match(byId('command-status').textContent,/Start was not sent.*direction.*unset/);
assert.equal(byId('hil-command-error').textContent, byId('command-status').textContent);
assert.equal(byId('hil-command-error').hidden, false);
for (const n of [3,4,5,6]) byId('hil-dir'+n).value=n%2 ? '1' : '-1';
await command('HIL_START').onclick(); packet=unframe(transmitted.trimEnd()).split(',');
const hilToken=packet[1];
assert.equal(byId('hil-command-error').hidden, true);
assert.equal(byId('hil-banner').textContent, 'HIL start requested');
assert.equal(byId('hil-status').textContent, 'Awaiting device confirmation.');
assert.deepEqual(packet.slice(2),['HIL_START','200000','700000','10000','1','-1','1','-1']);
await receive('A1,'+hilToken+',QUEUED');
assert.equal(byId('hil-status').textContent, 'Awaiting device confirmation.');
await receive(hilRecord(8,122,1,hilToken));
assert.match(byId('hil-status').textContent,/Ready.*this station/);
assert.match(byId('hil-banner').textContent, /deployment commands inhibited/);
assert.equal(byId('hil-banner').hidden,false);
assert.equal(byId('alt').textContent,'3.0'); // Never replace real estimator cards with scenario values.
for (const name of ['PAD','SETUP','ZERO','REF','INITIAL','SERVO','PYRO_CFG','PYRO_ARM','PYRO_FIRE'])
  assert.ok(command(name).disabled,name);
browserMs+=500; refresh(); await new Promise(resolve=>setImmediate(resolve));
packet=unframe(transmitted.trimEnd()).split(','); assert.deepEqual(packet.slice(2),['HIL_PING',hilToken]);
byId('hil-speed').value='150.125'; byId('hil-altitude').value='800.5';
await command('HIL_SET').onclick(); packet=unframe(transmitted.trimEnd()).split(',');
assert.deepEqual(packet.slice(2),['HIL_SET',hilToken,'150125','800500']);
assert.equal(command('HIL_STOP').disabled,false); // Stop does not wait for SET acknowledgement.
await command('HIL_STOP').onclick(); packet=unframe(transmitted.trimEnd()).split(','); assert.equal(packet[2],'HIL_STOP');
await receive('A1,'+packet[1]+',OK');
browserMs+=500; await receive(hilRecord(9,1122,1,hilToken)); // Delayed active status cannot reacquire ownership.
assert.equal(command('HIL_SET').disabled,true);
assert.equal(unframe(transmitted.trimEnd()).split(',')[2],'HIL_STOP');
await receive(hilRecord(10,1123,0,hilToken));
assert.equal(byId('hil-banner').hidden,true);
await command('HIL_START').onclick(); packet=unframe(transmitted.trimEnd()).split(','); const nextHil=packet[1];
await receive('A1,'+nextHil+',QUEUED'); await receive(hilRecord(11,1124,1,nextHil));
browserMs+=1600; refresh(); await new Promise(resolve=>setImmediate(resolve));
assert.match(byId('hil-banner').textContent, /Last report showed an active HIL session/);
assert.match(byId('hil-status').textContent, /stale.*current state unknown/);
assert.equal(command('HIL_SET').disabled,true); assert.equal(command('HIL_STOP').disabled,false);
const beforeStale=transmitted;
await receive(hilRecord(12,2724,1,nextHil));
assert.equal(transmitted,beforeStale); // Returning data do not resume a lost keepalive session.
await command('HIL_STOP').onclick(); packet=unframe(transmitted.trimEnd()).split(',');
await receive('A1,'+packet[1]+',OK'); await receive(hilRecord(13,2725,0,nextHil));
console.log('HIL ownership, units, explicit signs, command exclusion, Stop and lost-link behavior passed.');
// Extended hardware HITL scenarios: synthetic faults, angle profiles, and distinct readouts.
byId('hil-source').value='synthetic';
byId('hil-condition').value='dropout';
byId('hil-profile').value='step';
byId('hil-angle').value='20';
byId('hil-base-angle').value='-5';
byId('hil-period').value='4';
browserMs+=30;
await receive('D1,13,2726,,calibration,pyro_status,armed=0 populated_mask=1 active_mask=0 supply_present=0 hardware_fault=0 sample_age_ms=10');
await receive(hilRecord(13,2727,0,nextHil));
await command('HIL_START').onclick();
packet=unframe(transmitted.trimEnd()).split(',');
const scHil=packet[1];
assert.deepEqual(packet.slice(2),['HIL_START','150125','800500','10000','1','-1','1','-1']);
await receive('A1,'+scHil+',QUEUED');
await new Promise(resolve=>setImmediate(resolve));
packet=unframe(transmitted.trimEnd()).split(',');
assert.deepEqual(packet.slice(2),['HIL_SCENARIO',scHil,'1','3','1','20000','4000','0','-5000']);
await receive('A1,'+packet[1]+',OK');
await receive(`D1,14,2730,,calibration,hil_status,enabled=1 session=${scHil} speed_mm_s=150125 altitude_msl_mm=800500 limit_mdeg=10000 dir3=1 dir4=-1 dir5=1 dir6=-1 lease_ms=1900 ready=1 stop_reason=0`);
await receive(`D1,15,2731,,calibration,hil_scenario,session=${scHil} source=1 condition=3 profile=1 demand_mdeg=15000 sensor_mdeg=10000 sensor_valid=1 fault_active=0 param1_mdeg=20000 param2_ms=4000 param3_mdeg_s=0 base_mdeg=-5000`);
await receive('D1,16,2732,,calibration,roll_control,roll_phase=2 active=1 inhibit=0 saturated=0 error_urad=87266 rate_urad_s=0 accel_mrad_s2=1000 moment_uNm=100000 fin_urad=17453 integral_urad_s=0 model_result=0 pwm_timeouts=0');
await receive('D1,17,2733,,calibration,servo_output,pwm3_us=1550 pwm4_us=1490 pwm5_us=1550 pwm6_us=1490 servo3_urad=52360 servo4_urad=-52360 servo5_urad=52360 servo6_urad=-52360 target3_urad=52360 target4_urad=-52360 target5_urad=52360 target6_urad=-52360');
assert.equal(byId('hil-demand').textContent,'15.00°');
assert.equal(byId('hil-measured').textContent,'10.00°');
assert.equal(byId('hil-fin-3').textContent,'3.00°');

// Dropout: demanded angle stays visible, sensor reading shows Missing, fins go neutral (0.00 deg).
await receive(`D1,18,2800,,calibration,hil_scenario,session=${scHil} source=1 condition=3 profile=1 demand_mdeg=15000 sensor_mdeg=0 sensor_valid=0 fault_active=3 param1_mdeg=20000 param2_ms=4000 param3_mdeg_s=0 base_mdeg=-5000`);
await receive('D1,19,2801,,calibration,roll_control,roll_phase=2 active=0 inhibit=1 saturated=0 error_urad=0 rate_urad_s=0 accel_mrad_s2=0 moment_uNm=0 fin_urad=0 integral_urad_s=0 model_result=2 pwm_timeouts=0');
await receive('D1,20,2802,,calibration,servo_output,pwm3_us=1520 pwm4_us=1520 pwm5_us=1520 pwm6_us=1520 servo3_urad=0 servo4_urad=0 servo5_urad=0 servo6_urad=0 target3_urad=0 target4_urad=0 target5_urad=0 target6_urad=0');
assert.equal(byId('hil-demand').textContent,'15.00°');
assert.equal(byId('hil-measured').textContent,'Missing (dropout)');
assert.equal(byId('hil-fin-3').textContent,'0.00°');

// Resume valid readings and apply a Ramp profile without changing controller settings.
byId('hil-condition').value='clean';
byId('hil-profile').value='ramp';
byId('hil-angle').value='15';
byId('hil-ramp-rate').value='10';
await command('HIL_SCENARIO').onclick();
packet=unframe(transmitted.trimEnd()).split(',');
assert.deepEqual(packet.slice(2),['HIL_SCENARIO',scHil,'1','0','2','15000','0','10000','0']);
await receive('A1,'+packet[1]+',OK');
await command('HIL_STOP').onclick(); packet=unframe(transmitted.trimEnd()).split(',');
await receive('A1,'+packet[1]+',OK'); await receive(hilRecord(21,2900,0,scHil));
byId('hil-source').value='imu'; byId('hil-profile').value='steady'; byId('hil-angle').value='0';
byId('hil-speed').value='200'; byId('hil-altitude').value='700';
console.log('Extended HIL scenarios, dropout readout, and HIL_SCENARIO command passed.');

byId('tab-questions').onclick(); assert.equal(byId('page-flight').hidden,true);
byId('tab-flight').onclick(); assert.equal(byId('page-questions').hidden,true);
const time=controls.find(b=>b.dataset.cmd==="TIME");
assert.ok(!time.disabled);
await time.onclick();
const request=unframe(transmitted.trimEnd()).split(",");
assert.equal(request[0],"C1");assert.equal(request[2],"TIME");assert.ok(Number(request[3])>1e12);
assert.ok(time.disabled);
await receive("A1,"+request[1]+",OK");
assert.equal(byId("command-status").textContent,"TIME · OK");
await receive("D1,21,3000,1795200003000,on-pad,phase,previous=0 current=1");
assert.ok(controls.find(b=>b.dataset.cmd==="BEEP").disabled);
assert.ok(controls.find(b=>b.dataset.cmd==="CAM").disabled);
assert.ok(controls.find(b=>b.dataset.cmd==='PYRO_FIRE').disabled);
assert.ok(controls.find(b=>b.dataset.cmd==='SERVO').disabled);
await receive("D1,50,9000,1795200009000,landed,location,fix=3 ok=1 sv=9 lat_e7=450000000 lon_e7=-1200000000 msl_mm=123500");
const coordinates = byId("coords").textContent;
assert.equal(coordinates, "45.00000, -120.00000");
assert.equal(byId("alt").textContent, "123.5");
browserMs += 7000;
refresh();
await receive("D1,50,9000,1795200009000,landed,location,fix=3 ok=1 sv=9 lat_e7=450000000 lon_e7=-1200000000 msl_mm=123500");
assert.equal(byId("coords").textContent, coordinates);
assert.match(byId("fix").textContent, /Last valid fix.*7\.0 s ago/);
assert.equal(byId("mode").textContent, "Telemetry stale");
assert.equal(byId("alt").textContent, "—");
const recover = controls.find(b => b.dataset.cmd === "RECOVER");
assert.equal(recover.disabled, false);
await recover.onclick();
const recoveryId = unframe(transmitted.trimEnd()).split(",")[1];
await receive("A1," + recoveryId + ",OK");
assert.equal(byId("phase").textContent, "Recovered");
assert.equal(byId("coords").textContent, coordinates);
await byId("connect").onclick();
assert.ok(closed && time.disabled);
assert.deepEqual(directionValues(), unsetDirections, 'Disconnect clears the direction selectors.');
assert.equal(byId("coords").textContent, coordinates);
assert.match(byId("fix").textContent, /Last valid fix/);
console.log("USB commands, phase gating, recovery, link silence and disconnect passed.");
await byId('connect').onclick();
for (const [i, observation] of observations.entries()) {
  await receive('D1,' + observation);
  assert.equal(byId('mode').textContent, 'USB connected');
  checkObservations(i);
}
await byId('connect').onclick();

async function openCsv(name, contents) {
  const blob = new Blob([contents]);
  await byId("file").onchange({target: {files: [{name, stream: () => blob.stream()}]}});
}
await openCsv('source-dropouts.csv', 'sequence,uptime_ms,utc_ms,phase,record,measurements\n' + observations.join('\n') + '\n');
for (const i of observations.keys()) {
  byId('scrub').value = String(i);
  byId('scrub').oninput();
  checkObservations(i);
}
await openCsv("synthetic-bench.csv", readFileSync(new URL("synthetic-bench.csv", import.meta.url)));
assert.equal(byId("records").textContent, "53 records");
assert.equal(byId("gnss-accuracy").textContent, "1.00 m / 1.50 m");
assert.equal(byId("vectors").hidden, true);
assert.equal(byId("body-vectors").hidden, false);
const bodyRows = byId("body-readings").children[0].children.map(row => row.children.map(cell => cell.textContent));
assert.deepEqual(bodyRows.find(row => row[0].startsWith("ADXL375")),
                 ["ADXL375 specific force (m/s²)", "-0.481", "0", "9.611", "120"]);
const estimateHeader = "sequence,uptime_ms,utc_ms,phase,lat_deg,lon_deg,msl_m,velocity_magnitude_m_s,filtered_msl_m,height_sigma_m,position_up_m,velocity_east_m_s,velocity_azimuth_deg";
await openCsv("estimates.csv", estimateHeader + "\n10,3300,,on-pad,45,-120,100,2.4,99.9,0.9,0,2.4,90\n");
assert.equal(byId("series").value, "filtered");
assert.equal(byId("vectors").hidden, false);
assert.equal(byId("body-vectors").hidden, true);
assert.equal(byId("receiver").hidden, true);
const vectorRows = byId("vector-readings").children[0].children.map(row => row.children.map(cell => cell.textContent));
assert.deepEqual(vectorRows[0], ["Position (m)", "—", "—", "0", "—", "—", "—"]);
assert.deepEqual(vectorRows[1], ["Velocity (m/s)", "2.4", "—", "—", "2.4", "90", "—"]);
assert.deepEqual(vectorRows[2], ["Acceleration (m/s²)", "—", "—", "—", "—", "—", "—"]);
await openCsv("interrupted.csv", "sequence,uptime_ms,utc_ms,phase,record,measurements\n1,2,,calibration,boot,schema=1");
assert.match(byId("notice").textContent, /no complete measurement records/);
assert.equal(byId("vectors").hidden, true);
assert.equal(byId("coords").textContent, "—");
const csvHeader = "sequence,uptime_ms,utc_ms,phase,record,measurements\n";
const servoSample = '2,50,,calibration,servo_output,pwm6_us=1606 pwm4_us=1504 pwm3_us=1503 pwm5_us=1505 target4_urad=17500\n';
const openMount = fields => openCsv('servo.csv', csvHeader + '1,5,,calibration,boot,schema=1 ' + fields + '\n' + servoSample);
await openMount('role=0 ' + mountFields);
assert.equal(byId('hil-control').textContent,
    'PWM 3 (0°) 1503 µs · PWM 4 (90°) 1504 µs · PWM 5 (180°) 1505 µs · PWM 6 (270°) 1606 µs');
const servoReading = byId('readings').children[0].children.find(row => row.children[0].textContent.includes('actuator output'));
assert.match(servoReading.children[1].textContent, /PWM 6 \(270°\) 1606 µs/);
assert.match(servoReading.children[1].textContent, /target4_urad=17500/);
// Use the installation in the selected recording even if it differs from the reference.
await openMount('role=0 fin0_pwm=4 fin90_pwm=3 fin180_pwm=5 fin270_pwm=6 crown_cw_horn_dir=-1');
assert.deepEqual(mountLabels('servo-option-'), ['PWM 3 (90°)', 'PWM 4 (0°)', 'PWM 5 (180°)', 'PWM 6 (270°)']);
assert.match(byId('servo-mount').textContent, /moves each horn counterclockwise/);
for (const fields of ['role=0', 'role=0 fin0_pwm=3', 'role=0 ' + mountFields.replace('fin90_pwm=4', 'fin90_pwm=3'),
                      'role=1 ' + mountFields]) {
  await openMount(fields);
  assert.deepEqual(mountLabels('servo-option-'), ['PWM 3', 'PWM 4', 'PWM 5', 'PWM 6']);
  assert.match(byId('servo-mount').textContent, /unavailable/);
  assert.equal(byId('hil-control').textContent, 'PWM 3 1503 µs · PWM 4 1504 µs · PWM 5 1505 µs · PWM 6 1606 µs');
}
const beforeDamage = "1,0,,calibration,boot,schema=1\n";
const afterDamage = "3,1000,,calibration,sd,file_rows=2\n";
const longRow = "2,500,,calibration,sd,file_rows=" + "9".repeat(4096);
for (const chunks of [
  [csvHeader + beforeDamage + longRow + "\n" + afterDamage],
  [csvHeader + beforeDamage + longRow.slice(0, 3500), longRow.slice(3500), "\n" + afterDamage],
]) {
  const file = {name: "damaged.csv", stream: () => new ReadableStream({start(controller) {
    for (const chunk of chunks) controller.enqueue(new TextEncoder().encode(chunk));
    controller.close();
  }})};
  await byId("file").onchange({target: {files: [file]}});
  assert.equal(byId("records").textContent, "2 records");
  assert.equal(byId("quality").textContent, "1 rejected record");
}
for (const broken of ['2,500,,calibration,gnss\r', '2,500,,calibration,gnss,pvt_hex=ab']) {
  const oldFix = '1,0,,calibration,gnss,fix=3 ok=1 sv=8 lat_e7=10000000 lon_e7=20000000';
  const latestFix = '4,2000,,calibration,location,fix=3 ok=1 sv=9 lat_e7=30000000 lon_e7=40000000';
  await openCsv('interrupted-gnss.csv', csvHeader + [oldFix, broken, afterDamage.trimEnd(), latestFix].join('\n') + '\n');
  assert.equal(byId("quality").textContent, "1 rejected record");
  assert.equal(byId("coords").textContent, "3.00000, 4.00000");
  byId("scrub").value = "1";
  byId("scrub").oninput();
  assert.match(byId("fix").textContent, /Last valid fix/);
  assert.equal(byId("coords").textContent, "1.00000, 2.00000");
}
console.log("File selection, GNSS quality, post-flight vector units and incomplete CSV handling passed.");
await openCsv('receiver-setup.csv', 'sequence,uptime_ms,utc_ms,phase,record,measurements\n' +
    '1,100,,calibration,devices,gnss=2 lsm6=0\n2,100,,calibration,device,device_id=6 result=3\n');
const receiverRows=byId('readings').children[0].children.map(row=>row.children[1].textContent);
assert.ok(receiverRows.some(text=>text.includes('gnss awaiting configuration ACK')));
assert.ok(receiverRows.some(text=>text.includes('NEO-M9N · configuration rejected')));
await openCsv('receiver-without-fix.csv', csvHeader + '1,0,,on-pad,devices,gnss=0\n' +
    '2,500,,on-pad,location,fix=0 ok=0 sv=3\n');
const noFixReadings = byId('readings').children[0].children.map(row => row.children[1].textContent);
assert.ok(noFixReadings.some(text => text.includes('gnss Receiving NAV-PVT')));
assert.equal(byId('fix').textContent, 'No valid 3D fix');

const flight = ["1,0,,calibration,boot,schema=1", "2,1000,,on-pad,phase,previous=0 current=1"];
await openCsv('pressure-quarantine.csv', csvHeader +
  '1,100,,apogee,apogee_report,peak_relative_mm=80000 velocity_valid=0 peak_complete=0\n' +
  '2,120,,descent,flight_status,current=4 pressure_trusted=0 tilt_over=1\n');
const pressureReadings = byId('readings').children[0].children.map(row => row.children[1].textContent);
assert.ok(pressureReadings.some(text => text.includes('maximum unverified')));
assert.ok(pressureReadings.some(text => text.includes('pressure excluded from flight decisions')));
assert.ok(pressureReadings.some(text => text.includes('not apogee by itself')));
await openCsv('untrusted-pressure-height.csv', csvHeader +
  '1,100,,coast,ms5611,relative_mm=99000 relative_valid=1 filtered_mm=88000 filtered_valid=0 pressure_trusted=0\n');
assert.equal(byId('alt').textContent, '—');
await openCsv('trusted-pressure-height.csv', csvHeader +
  '1,100,,coast,ms5611,relative_mm=99000 relative_valid=1 filtered_mm=88000 filtered_valid=1 pressure_trusted=1\n');
assert.equal(byId('alt').textContent, '88.0');
for (const [i, up] of [1,3,7,12,15,16,14,10,7,3,1].entries())
  flight.push([i+3, 2000+i*600, "", "ascent", "nav_track",
    "fix=3 ok=1 lat_e7=0 lon_e7=0 vd_mm_s=" + (-1000*up)].join(","));
flight.push("14,8400,,apogee,phase,previous=2 current=3",
            "15,8400,,apogee,apogee_report,peak_relative_mm=80000 velocity_valid=0 fix_age_ms=-1",
            "16,8400,,descent,phase,previous=3 current=4", "17,40000,,landed,phase,previous=4 current=5",
            "18,50000,,recovered,phase,previous=5 current=6");
await openCsv("flight.csv", "sequence,uptime_ms,utc_ms,phase,record,measurements\n" + flight.join("\n") + "\n");
const stages = new Set();
for (let i = 0; i <= Number(byId("scrub").max); i++) {
  byId("scrub").value = String(i);
  byId("scrub").oninput();
  stages.add(byId("phase").textContent);
  if (["Boost", "Coast"].includes(byId("phase").textContent))
    assert.match(byId("clock").textContent, /post-flight estimate/);
}
for (const stage of ["Calibration", "On-Pad", "Boost", "Coast", "Apogee", "Descent", "Landed", "Recovered"])
  assert.ok(stages.has(stage), stage);

// A stalled browser/USB writer must not accumulate control commands. Its
// deadline tears down ownership and controls before the OS write completes.
await byId('connect').onclick();
await receive('D1,1,0,,calibration,boot,schema=1');
holdWrites=true;
closed=false;
const beforeWrite=writeCalls;
const blockedSend=controls.find(b=>b.dataset.cmd==='TIME').onclick();
await new Promise(resolve=>setImmediate(resolve));
assert.equal(writeCalls,beforeWrite+1);
await controls.find(b=>b.dataset.cmd==='PYRO_DISARM').onclick();
assert.equal(writeCalls,beforeWrite+1);
assert.match(byId('command-status').textContent,/busy.*not queued/);
await blockedSend;
assert.match(byId('notice').textContent,/output stalled.*unconfirmed/);
assert.equal(controls.find(b=>b.dataset.cmd==='PYRO_DISARM').disabled,true);
assert.equal(byId('mode').textContent,'Disconnected');
releaseWrite(); holdWrites=false;
await new Promise(resolve=>setTimeout(resolve,10));
assert.ok(closed && abortedWrites);
console.log('Stalled USB output is bounded, times out and disables commands before teardown.');

await byId('connect').onclick();
let reportCloseStarted, finishClose;
const closeStarted = new Promise(resolve => { reportCloseStarted = resolve; });
const closeGate = new Promise(resolve => { finishClose = resolve; });
waitForClose = () => { reportCloseStarted(); return closeGate; };
const disconnect = byId('connect').onclick();
await closeStarted;
const superseded = openCsv('superseded.csv', csvHeader + beforeDamage);
const replay = openCsv('after-disconnect.csv', csvHeader + beforeDamage + afterDamage);
await new Promise(resolve => setImmediate(resolve));
finishClose();
await Promise.all([disconnect, superseded, replay]);
waitForClose = null;
assert.equal(byId('mode').textContent, 'CSV replay');
assert.equal(byId('source').textContent, 'after-disconnect.csv');
assert.equal(byId('records').textContent, '2 records');

const chartMarkers = {history: 0, track: 0};
for (const id of Object.keys(chartMarkers)) {
  const canvas = byId(id);
  canvas.clientWidth = 400;
  canvas.clientHeight = 300;
  canvas.getContext = () => ({
    scale() {}, fillRect() {}, fillText() {}, beginPath() {}, moveTo() {},
    lineTo() {}, stroke() {}, fill() {}, arc() { chartMarkers[id]++; }
  });
}
byId('series').value = 'msl';
await byId('connect').onclick();
await receive('D1,20,1500,,on-pad,health,log_drops=0');
assert.deepEqual(chartMarkers, {history: 0, track: 0});
await receive('D1,19,1400,,on-pad,location,fix=3 ok=1 sv=8 lat_e7=10000000 lon_e7=20000000 msl_mm=24000');
assert.equal(byId('coords').textContent, '1.00000, 2.00000');
assert.deepEqual(chartMarkers, {history: 1, track: 1});
await byId('connect').onclick();
console.log('CSV replay survives USB teardown and live charts include interleaved measurements.');

for (const measurements of ['pvt_hex=ab', 'pvt_hex=' + 'a'.repeat(3200)]) {
  const ascent = [1,3,7,12,15,16,14,10,7,3,1].map((up, i) =>
    [i * 2 + 1, 2000 + i * 600, '', 'ascent', 'nav_track',
      'fix=3 ok=1 lat_e7=0 lon_e7=0 vd_mm_s=' + (-1000 * up)].join(','));
  ascent.splice(5, 0, '10,4650,,ascent,gnss,' + measurements);
  ascent.push('23,9000,,descent,phase,previous=2 current=4');
  await openCsv('damaged-ascent.csv', csvHeader + ascent.join('\n') + '\n');
  assert.equal(byId('quality').textContent, '1 rejected record');
  byId('scrub').value = '2';
  byId('scrub').oninput();
  assert.equal(byId('phase').textContent, 'Ascent');
  assert.match(byId('clock').textContent, /boost\/coast unresolved/);
}

await openCsv('G0000000.CSV', csvHeader + [
  '1,5,,calibration,boot,schema=1 role=0',
  '2,600,,calibration,health,log_drops=0',
  '3,1300,,on-pad,phase,previous=0 current=1',
  '1,9,,calibration,boot,schema=1 role=0',
  '5,700,,calibration,health,log_drops=0',
  '1,9,,calibration,boot,schema=1 role=0',
  '3,100,,calibration,health,log_drops=1',
].join('\n') + '\n');
const bootControl = byId('replay-boot-control'), bootSelector = byId('replay-boot');
assert.equal(bootControl.hidden, false);
assert.deepEqual(bootSelector.children.map(option => option.textContent), ['Boot 1', 'Boot 2', 'Boot 3']);
assert.equal(bootSelector.value, '2');
assert.equal(byId('phase').textContent, 'Calibration');
assert.equal(byId('records').textContent, '2 records');
bootSelector.value = '0';
bootSelector.onchange();
assert.equal(byId('phase').textContent, 'On-Pad');
assert.equal(byId('records').textContent, '3 records');
assert.equal(byId('replay-time').textContent, '00:00:01');
bootSelector.value = '1';
bootSelector.onchange();
assert.equal(byId('phase').textContent, 'Calibration');
assert.equal(byId('records').textContent, '2 records');
assert.equal(byId('replay-time').textContent, '00:00:00');
await openCsv('A0000000.CSV', csvHeader + beforeDamage);
assert.equal(bootControl.hidden, true);
assert.equal(byId('records').textContent, '1 records');
console.log('A ground mirror CSV can replay each confirmed recorder boot.');

closed = false;
await byId('connect').onclick();
await receive('D1,1,0,,calibration,boot,schema=1');
const brokenInput = incoming;
const interruptedFrame = frame('D1,2,50,,calibration,health,log_drops=1');
brokenInput.enqueue(new TextEncoder().encode(interruptedFrame.slice(0, 15)));
await new Promise(resolve => setImmediate(resolve));
serialPort.readable = serialInput();
brokenInput.error(new Error('recoverable parity error'));
incoming.enqueue(new TextEncoder().encode(interruptedFrame.slice(15)));
await receive('D1,3,100,,calibration,health,log_drops=0');
assert.equal(closed, false);
assert.equal(byId('mode').textContent, 'USB connected');
assert.equal(byId('records').textContent, '2 records');

Object.assign(byId('hz'), {value: '4.8e3', valueAsNumber: 4800});
Object.assign(byId('duration'), {value: '100.0', valueAsNumber: 100});
Object.assign(byId('reference'), {value: '1.01325e5', valueAsNumber: 101325});
for (const [cmd, args] of [['BEEP', ['4800', '100']], ['REF', ['101325']]]) {
  await controls.find(b => b.dataset.cmd === cmd).onclick();
  const [, id, ...request] = unframe(transmitted.trimEnd()).split(',');
  assert.deepEqual(request, [cmd, ...args]);
  await receive('A1,' + id + ',OK');
}
for (const input of directionInputs) input.value = '1';
await receive('D1,1,0,,calibration,boot,schema=1');
assert.deepEqual(directionValues(), ['1', '1', '1', '1'], 'A retransmitted boot row preserves selections.');
await receive('D1,1,8,,calibration,boot,schema=1');
assert.deepEqual(directionValues(), unsetDirections, 'A confirmed recorder restart discards every selection.');
incoming.close();
await new Promise(resolve => setImmediate(resolve));
assert.equal(closed, true);
assert.equal(byId('connect').textContent, 'Connect USB');

serialInputUnavailable = true;
closed = false;
await byId('connect').onclick();
await new Promise(resolve => setImmediate(resolve));
assert.equal(closed, true);
assert.equal(serialPort.writable.locked, false);
assert.equal(byId('connect').textContent, 'Connect USB');
serialInputUnavailable = false;

await byId('connect').onclick();
assert.equal(byId('mode').textContent, 'USB connected');
await receive('D1,1,0,,coast,height,relative_mm=32000 relative_valid=1');
assert.equal(byId('alt').textContent, '32.0');
await receive('D1,2,500,,coast,flight_status,pressure_trusted=0');
assert.equal(byId('alt-source').textContent, 'No fresh altitude source');
await receive('D1,3,1000,,coast,flight_status,pressure_trusted=1');
assert.equal(byId('alt-source').textContent, 'No fresh altitude source');
await receive('D1,4,1000,,coast,flight_status,pressure_trusted=0');
await receive('D1,5,1100,,coast,height,relative_mm=35000 relative_valid=1');
assert.equal(byId('alt').textContent, '35.0');
await byId('connect').onclick();
console.log('USB input recovers or closes cleanly, integer commands use decimal wire values, and pressure fallback respects observation order.');

await byId('connect').onclick();
const startButton = command('HIL_START');
const writesBeforeSafetyReports = writeCalls;
await receive(hilRecord(1,0,0,0));
assert.equal(startButton.disabled, true, 'A missing deployment report keeps Start disabled.');
assert.equal(byId('hil-availability').hidden, false);
assert.match(byId('hil-availability').textContent, /Deployment status/);
const incompleteOrActive = ['armed=0', 'active_mask=0', 'armed=1 active_mask=0', 'armed=0 active_mask=1'];
for (const [i, fields] of incompleteOrActive.entries()) {
  await receive(`D1,${i+2},${i+1},,calibration,pyro_status,${fields}`);
  assert.equal(startButton.disabled, true, fields);
}
await receive('D1,6,5,,calibration,pyro_status,armed=0 active_mask=0');
assert.equal(startButton.disabled, false);
assert.equal(byId('hil-availability').hidden, true);
await receive('D1,7,6,,calibration,hil_status,session=0');
assert.equal(startButton.disabled, true, 'A newer HIL report without an enabled field is inconclusive.');
await receive('D1,8,7,,calibration,hil_status,enabled=0');
assert.equal(startButton.disabled, true, 'Start stays disabled when the HIL state cannot be displayed.');
await receive(hilRecord(9,8,1,42));
assert.equal(startButton.disabled, true, 'An active device report keeps Start disabled.');
await receive(hilRecord(10,2005,0,0));
assert.equal(startButton.disabled, true, 'An inactive HIL report cannot make an old deployment report current.');
await receive('D1,11,2010,,calibration,pyro_status,armed=0 active_mask=0');
await receive('D1,12,2011,,calibration,hil_status,enabled=0 ready=1');
assert.equal(startButton.disabled, true, 'Contradictory HIL state bits do not establish an inactive session.');
assert.equal(writeCalls, writesBeforeSafetyReports);
await byId('connect').onclick();

const writesBeforeObservation = writeCalls;
await byId('connect').onclick();
assert.match(byId('hil-status').textContent, /Waiting for a HIL report/);
const observedHil = hilRecord(1,100,1,42);
await receive(observedHil);
const demand = byId('hil-demand'), measured = byId('hil-measured');
const finReadings = () => pwmChannels.map(ch => byId('hil-fin-' + ch).textContent);
const missingFins = ['—', '—', '—', '—'];
assert.equal(demand.textContent, '0.00°');
assert.equal(measured.textContent, '—');
assert.deepEqual(finReadings(), missingFins);
await receive('D1,2,110,,calibration,roll_control,active=1 inhibit=0 error_urad=-174533 fin_urad=87266');
await receive('D1,3,115,,calibration,servo_output,servo3_urad=17453 servo4_urad=-34907 servo5_urad=0 target6_urad=87266');
assert.equal(measured.textContent, '10.00°');
assert.deepEqual(finReadings(), ['1.00°', '-2.00°', '0.00°', '—']);
await receive('D1,4,120,,calibration,roll_control,active=0 inhibit=1 error_urad=0');
assert.equal(measured.textContent, '—');
assert.equal(demand.textContent, '0.00°');
await receive('D1,5,125,,calibration,roll_control,active=1 inhibit=0');
assert.equal(measured.textContent, '—');
await receive('D1,6,130,,calibration,roll_control,active=1 inhibit=0 error_urad=174533');
assert.equal(measured.textContent, '-10.00°');
await receive('D1,7,1200,,calibration,health,log_drops=0');
assert.equal(demand.textContent, '0.00°');
assert.equal(measured.textContent, '—');
assert.deepEqual(finReadings(), missingFins);
await byId('connect').onclick();
assert.match(byId('hil-banner').textContent, /Last USB report/);
assert.match(byId('hil-status').textContent, /Disconnected.*current HIL state unknown.*Last USB report · Ready/);
assert.equal(byId('hil-readback').textContent, '');
assert.equal(byId('hil-control').textContent, '');
assert.equal(demand.textContent, '—');
assert.deepEqual(finReadings(), missingFins);
assert.equal(command('HIL_START').disabled, true);

await openCsv('hil-observation.csv', csvHeader + observedHil.slice(3) + '\n2,2500,,calibration,health,log_drops=0\n');
assert.match(byId('hil-status').textContent, /stale at this replay position.*last recorded state · Ready/);
assert.equal(demand.textContent, '—');
byId('scrub').value = '0';
byId('scrub').oninput();
assert.equal(byId('hil-banner').textContent, 'Recorded HIL session');
assert.equal(byId('hil-status').textContent, 'Read-only replay · recorded state · Ready');
assert.equal(demand.textContent, '0.00°');
assert.ok(directionInputs.every(input => input.disabled), 'Direction choices are unavailable during replay.');
assert.ok(['hil-speed', 'hil-altitude', 'hil-limit'].every(id => byId(id).disabled));
assert.match(byId('hil-readback').textContent, /^Recorded · /);
assert.equal(command('HIL_START').disabled, true);
assert.equal(writeCalls, writesBeforeObservation);
for (const fields of ['ready=1', 'enabled=2 ready=1', 'enabled=0', 'enabled=1 ready=-1']) {
  await openCsv('partial-status.csv', csvHeader + '1,100,,calibration,hil_status,' + fields + '\n');
  assert.match(byId('hil-status').textContent, /State unavailable/);
  assert.equal(byId('hil-banner').hidden, true);
  assert.doesNotMatch(byId('hil-readback').textContent, /NaN|undefined/);
}
await openCsv('partial-control.csv', csvHeader + '1,5,,calibration,hil_status,enabled=1 ready=0 session=42\n' +
    '2,6,,calibration,roll_control,inhibit=0\n' +
    '3,7,,calibration,servo_output,servo6_urad=52360\n');
assert.match(byId('hil-control').textContent, /Control state unavailable/);
assert.doesNotMatch(byId('hil-control').textContent, /NaN|undefined/);
assert.equal(demand.textContent, '—');
assert.equal(measured.textContent, '—');
assert.deepEqual(finReadings(), ['—', '—', '—', '3.00°']);
const freshBenchTelemetry = observedHil.slice(3) + '\n' +
    '2,110,,calibration,roll_control,active=1 inhibit=0 error_urad=-174533\n' +
    '3,115,,calibration,servo_output,servo6_urad=52360\n';
for (const lastReport of ['4,120,,calibration,hil_status,enabled=0 ready=0',
                          '4,120,,calibration,hil_status,enabled=1 ready=1',
                          '4,120,,calibration,hil_status,enabled=1 ready=1 session=0',
                          '4,120,,on-pad,health,log_drops=0']) {
  await openCsv('outside-hil.csv', csvHeader + freshBenchTelemetry + lastReport + '\n');
  assert.equal(demand.textContent, '—');
  assert.equal(measured.textContent, '—');
  assert.deepEqual(finReadings(), missingFins);
}
await openCsv('new-hil-session.csv', csvHeader + freshBenchTelemetry + hilRecord(4,120,1,43).slice(3) + '\n');
assert.equal(demand.textContent, '0.00°');
assert.equal(measured.textContent, '—');
assert.deepEqual(finReadings(), missingFins);
await openCsv('hil-status-refresh.csv', csvHeader + freshBenchTelemetry + hilRecord(4,120,1,42).slice(3) + '\n');
assert.equal(measured.textContent, '10.00°');
assert.deepEqual(finReadings(), ['—', '—', '—', '3.00°']);
assert.equal(writeCalls, writesBeforeObservation);
console.log('HIL display distinguishes pending, confirmed, stale, disconnected and recorded reports.');

await byId('connect').onclick();
const deployment = byId('pyro-status'), channelOne = byId('pyro-readback-1');
for (const [index, fields] of ['active_mask=0', 'armed=2 supply_present=-1 hardware_fault=2 sample_age_ms=-1'].entries()) {
  await receive(`D1,${index+1},${index},,calibration,pyro_status,${fields}`);
  assert.equal(deployment.textContent, 'Arming state unknown · feed unknown · ADC age unknown · hardware fault status unknown');
}
const knownStatus = '3,3,,calibration,pyro_status,armed=0 supply_present=0 hardware_fault=0 sample_age_ms=10';
const channelStatus = '4,4,,calibration,pyro1,mode=2';
await receive('D1,' + knownStatus);
await receive('D1,' + channelStatus);
assert.equal(deployment.textContent, 'Disarmed · feed absent · ADC age 10 ms');
assert.match(channelOne.textContent, /at — m AGL.*—\/3 pulses/);
await byId('connect').onclick();
assert.match(deployment.textContent, /^Disconnected.*current deployment state unknown.*Last USB report · Disarmed/);
assert.match(channelOne.textContent, /^Last USB report · /);
await openCsv('deployment-observation.csv', csvHeader + knownStatus + '\n' + channelStatus + '\n');
assert.equal(deployment.textContent, 'Recorded · Disarmed · feed absent · ADC age 10 ms');
assert.match(channelOne.textContent, /^Recorded · /);
console.log('Deployment readouts preserve unknown fields and identify historical reports.');

// Receipt matching is scoped to the serial session and confirmed recorder boot.
await byId('connect').onclick();
await receive('G1,0,0,0,0,0,0');
assert.match(byId('hil-availability').textContent, /Ground bridge status received/);
await receive('D1,1,0,,calibration,boot,schema=1 role=0');
assert.match(byId('hil-availability').textContent, /No HITL status report/);
for (const [device, result, expected] of [
  [1,'SENSOR_OK','sample check passed'], [2,'SENSOR_STALE','sample stale'],
  [3,'SENSOR_NO_SAMPLE','no sample available'], [4,'SENSOR_CHECK_READING','check the reading'],
  [5,'STATE','rejected (STATE)'], [6,'SENSOR_OK','sample check passed'],
  [7,'SENSOR_SAMPLE','sample available']
]) {
  byId('check-sensor').value = String(device);
  assert.equal(command('SENSOR_CHECK').disabled, false);
  await command('SENSOR_CHECK').onclick();
  const [,id,...args] = unframe(transmitted.trimEnd()).split(',');
  assert.deepEqual(args, ['SENSOR_CHECK', String(device)]);
  assert.equal(receiptRows()[0][1],id);
  await receive('A1,0'+id+','+result);
  assert.equal(receiptRows()[0][3],'Awaiting reply', 'Ignore a malformed request ID.');
  await receive('A1,'+id+','+result);
  assert.equal(receiptRows()[0][3], 'Flight computer replied · ' + expected);
}
await command('SETUP').onclick();
const groupId = receiptRows()[0][1];
assert.equal(receiptRows()[0][0], 'All sensors · calibration');
await receive('A1,'+groupId+',EXPIRED');
assert.match(receiptRows()[0][3], /unconfirmed.*EXPIRED/);
await command('SENSOR_CHECK').onclick();
const lateId = receiptRows()[0][1];
await receive('D1,2,100,,calibration,sensor_check,gnss=1');
assert.equal(receiptRows()[0][3], 'Awaiting reply', 'Passive telemetry cannot acknowledge a request.');
await receive('A1,'+groupId+',QUEUED');
assert.match(receiptRows()[1][3], /Later flight-computer reply · queued/);
assert.equal(receiptRows()[0][3], 'Awaiting reply', 'A late result cannot acknowledge the newer request.');
await new Promise(resolve => setTimeout(resolve,3600));
assert.match(receiptRows()[0][3], /timed out.*unconfirmed/);
await receive('A1,'+lateId+',SENSOR_NO_SAMPLE');
assert.match(receiptRows()[0][3], /Later flight-computer reply · no sample available/);
await receive('A1,'+lateId+',ID_CONFLICT');
await receive('A1,'+lateId+',SENSOR_OK');
assert.match(receiptRows()[0][3], /ID conflict.*unconfirmed/, 'Conflicting IDs cannot prove which test was acknowledged.');
await command('SENSOR_CHECK').onclick();
const interruptedCheckId = receiptRows()[0][1];
await command('HIL_STOP').onclick();
assert.match(receiptRows()[0][3], /priority.*unconfirmed/);
await receive('A1,'+interruptedCheckId+',SENSOR_OK');
assert.match(receiptRows()[0][3], /Later flight-computer reply · sample check passed/);
await receive('A1,'+unframe(transmitted.trimEnd()).split(',')[1]+',OK');
await command('SENSOR_CHECK').onclick();
const preBoot = receiptRows()[0][1];
await receive('D1,1,8,,calibration,boot,schema=1 role=0');
assert.match(receiptRows()[0][3], /restarted.*unconfirmed/);
await receive('A1,'+preBoot+',SENSOR_OK');
assert.match(receiptRows()[0][3], /restarted.*unconfirmed/);
await command('SENSOR_CHECK').onclick();
const previousConnection = receiptRows()[0][1];
await byId('connect').onclick();
assert.match(receiptRows()[0][3], /Disconnected.*unconfirmed/);
await byId('connect').onclick();
await receive('A1,'+previousConnection+',SENSOR_OK');
assert.match(receiptRows()[0][3], /Disconnected.*unconfirmed/);
await receive('D1,1,0,,calibration,boot,schema=1 role=0');
for (let i = 0; i < 33; i++) {
  await command('SENSOR_CHECK').onclick();
  await receive('A1,'+receiptRows()[0][1]+',SENSOR_SAMPLE');
}
assert.equal(receiptRows().length, 32);
assert.equal(receiptRows()[0][2], 'USB · radio route unverified');
await openCsv('read-only.csv', csvHeader + '1,50,,calibration,sensor_check,gnss=1\n');
assert.equal(command('SENSOR_CHECK').disabled,true);
assert.equal(receiptRows().length,32);
console.log('Live sensor and servo receipts distinguish matched recorder replies, uncertain delivery and session changes.');

// Each navigation leaves this document. Load a fresh station module for the
// next case, as a browser would after returning to the ground station.
async function newNavigationPage(name, requestPort) {
  ids.clear();
  const navigations = [], listeners = new Map();
  globalThis.window = {
    location: {assign(url) { navigations.push(url); }, reload() { navigations.push('reload'); }},
    addEventListener(type, callback) { listeners.set(type, callback); }
  };
  navigator.serial.requestPort = requestPort;
  byId('series').value = 'relative';
  globalThis.setInterval = fn => { refresh = fn; return 0; };
  try { await import('../Ground Station/station.mjs?navigation=' + name); }
  finally { globalThis.setInterval = realInterval; }
  return {navigations, listeners};
}
function gate() {
  let release;
  const promise = new Promise(resolve => { release = resolve; });
  return {promise, release};
}
const nextTurn = () => new Promise(resolve => setImmediate(resolve));
const simulatorUrl = 'simulator.html';
{
  const chooser = gate();
  let opens = 0;
  const {navigations, listeners} = await newNavigationPage('chooser', () => chooser.promise);
  const connecting = byId('connect').onclick();
  await byId('enter-simulator').onclick();
  assert.deepEqual(navigations, [simulatorUrl], 'An unresolved chooser does not delay simulator entry.');
  chooser.release({async open() { opens++; }});
  await connecting;
  assert.equal(opens, 0, 'A selection returned after leaving cannot open the device.');
  listeners.get('pageshow')({persisted:false});
  assert.deepEqual(navigations, [simulatorUrl]);
  listeners.get('pageshow')({persisted:true});
  assert.deepEqual(navigations, [simulatorUrl, 'reload'], 'History restoration begins a fresh station session.');
}
{
  const opening = gate(), closing = gate(), events = [];
  const pendingPort = {
    async open() { events.push('opening'); await opening.promise; },
    async close() { events.push('closing'); await closing.promise; }
  };
  const {navigations} = await newNavigationPage('opening', async () => pendingPort);
  const connecting = byId('connect').onclick();
  await nextTurn();
  assert.deepEqual(events, ['opening']);
  const entering = byId('enter-simulator').onclick();
  await nextTurn();
  assert.deepEqual(navigations, [], 'Navigation waits for a port already opening.');
  opening.release();
  await nextTurn();
  assert.deepEqual(events, ['opening', 'closing']);
  assert.deepEqual(navigations, [], 'Navigation waits for the abandoned port to close.');
  closing.release();
  await Promise.all([connecting, entering]);
  assert.deepEqual(navigations, [simulatorUrl]);
}
{
  const closing = gate();
  let requests = 0, fileReads = 0;
  const {navigations} = await newNavigationPage('active', async () => { requests++; return serialPort; });
  await byId('connect').onclick();
  const writes = writeCalls, aborts = abortedWrites;
  waitForClose = () => closing.promise;
  const file = {name:'late.csv', stream() { fileReads++; return new Blob([csvHeader + beforeDamage]).stream(); }};
  const selectFile = () => byId('file').onchange({target:{files:[file]}});
  const pendingFile = selectFile();
  const entering = byId('enter-simulator').onclick();
  const duplicate = byId('enter-simulator').onclick();
  const lateConnect = byId('connect').onclick(), lateFile = selectFile();
  await nextTurn();
  assert.deepEqual(navigations, [], 'Pending USB teardown completes before entering the simulator.');
  closing.release();
  await Promise.all([pendingFile, entering, duplicate, lateConnect, lateFile]);
  waitForClose = null;
  assert.deepEqual(navigations, [simulatorUrl]);
  assert.equal(fileReads, 0, 'Selecting the simulator supersedes all pending file selections.');
  assert.equal(requests, 1);
  assert.equal(writeCalls, writes);
  assert.equal(abortedWrites, aborts + 1);
}
{
  const {listeners} = await newNavigationPage('history', async () => serialPort);
  await byId('connect').onclick();
  closed = false;
  const writes = writeCalls, aborts = abortedWrites;
  listeners.get('pagehide')({persisted:true});
  await nextTurn();
  assert.equal(closed, true, 'Leaving through browser history releases the live connection.');
  assert.equal(abortedWrites, aborts + 1);
  assert.equal(writeCalls, writes);
}
{
  const {navigations} = await newNavigationPage('reading', () => assert.fail('CSV import requested USB'));
  let stream;
  const file = {name:'interrupted.csv', stream:() => new ReadableStream({start(controller) { stream = controller; }})};
  const loading = byId('file').onchange({target:{files:[file]}});
  await nextTurn();
  assert.equal(byId('mode').textContent, 'Loading CSV');
  await byId('enter-simulator').onclick();
  stream.enqueue(new TextEncoder().encode(csvHeader + beforeDamage + afterDamage));
  stream.close();
  await loading;
  assert.deepEqual(navigations, [simulatorUrl]);
  assert.notEqual(byId('mode').textContent, 'CSV replay', 'A late read cannot publish an obsolete replay.');
}
console.log('Simulator navigation releases USB, invalidates delayed operations and resets restored pages.');
