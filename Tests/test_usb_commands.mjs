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
const controls=["TIME","ZERO","SETUP","PAD","REF","BEEP","CAM","PING","RECOVER","SERVO","INITIAL","PYRO_CFG","PYRO_ARM","PYRO_DISARM","PYRO_FIRE","HIL_START","HIL_SET","HIL_REF","HIL_STOP"].map(cmd=>({...element(),dataset:{cmd,channel:'1'}}));
globalThis.document={getElementById:byId,querySelectorAll:()=>controls,
  createElement:element,createDocumentFragment:element};
globalThis.window={addEventListener(){}};
let refresh;
let browserMs = 100;
Object.defineProperty(performance, 'now', {value: () => browserMs});
const realInterval=globalThis.setInterval;
globalThis.setInterval=fn=>{refresh=fn;return 0};
let incoming,transmitted,closed=false;
const serialPort={
  async open(){
    this.readable=new ReadableStream({start(control){incoming=control}});
    this.writable=new WritableStream({write(bytes){transmitted=new TextDecoder().decode(bytes)}});
  },
  async close(){closed=true}
};
Object.defineProperty(globalThis,"navigator",{configurable:true,value:{serial:{requestPort:async()=>serialPort}}});
byId("series").value="relative";
await import("../Ground Station/station.mjs");
globalThis.setInterval=realInterval;
await byId("connect").onclick();
assert.ok(controls.find(b=>b.dataset.cmd==="TIME").disabled);
async function receive(payload) {
  incoming.enqueue(new TextEncoder().encode(frame(payload)));
  await new Promise(resolve=>setImmediate(resolve));
  refresh();
}
await receive("D1,1,5,,calibration,boot,schema=1 role=0");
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
await receive('A1,'+packet[1]+',QUEUED');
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
const hilRecord = (seq,ms,enabled,token) => `D1,${seq},${ms},,calibration,hil_status,enabled=${enabled} session=${token} speed_mm_s=200000 altitude_msl_mm=700000 limit_mdeg=10000 dir3=1 dir4=-1 dir5=1 dir6=-1 lease_ms=1900 ready=1 stop_reason=0`;
await receive('D1,6,120,,calibration,pyro_status,armed=0 populated_mask=1 active_mask=0 supply_present=0 hardware_fault=0 sample_age_ms=10');
await receive(hilRecord(7,121,0,0));
byId('hil-speed').value='200'; byId('hil-altitude').value='700'; byId('hil-limit').value='10';
await command('HIL_START').onclick();
assert.match(byId('command-status').textContent,/Choose the measured/);
for (const n of [3,4,5,6]) byId('hil-dir'+n).value=n%2 ? '1' : '-1';
await command('HIL_START').onclick(); packet=unframe(transmitted.trimEnd()).split(',');
const hilToken=packet[1];
assert.deepEqual(packet.slice(2),['HIL_START','200000','700000','10000','1','-1','1','-1']);
await receive('A1,'+hilToken+',QUEUED');
await receive(hilRecord(8,122,1,hilToken));
assert.match(byId('hil-status').textContent,/Ready.*this station/);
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
assert.equal(command('HIL_SET').disabled,true); assert.equal(command('HIL_STOP').disabled,false);
const beforeStale=transmitted;
await receive(hilRecord(12,2724,1,nextHil));
assert.equal(transmitted,beforeStale); // Returning data do not resume a lost keepalive session.
await command('HIL_STOP').onclick(); packet=unframe(transmitted.trimEnd()).split(',');
await receive('A1,'+packet[1]+',OK'); await receive(hilRecord(13,2725,0,nextHil));
console.log('HIL ownership, units, explicit signs, command exclusion, Stop and lost-link behavior passed.');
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
assert.equal(byId("coords").textContent, coordinates);
assert.match(byId("fix").textContent, /Last valid fix/);
console.log("USB commands, phase gating, recovery, link silence and disconnect passed.");

async function openCsv(name, contents) {
  const blob = new Blob([contents]);
  await byId("file").onchange({target: {files: [{name, stream: () => blob.stream()}]}});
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
console.log("File selection, GNSS quality, post-flight vector units and incomplete CSV handling passed.");
await openCsv('receiver-setup.csv', 'sequence,uptime_ms,utc_ms,phase,record,measurements\n' +
    '1,100,,calibration,devices,gnss=2 lsm6=0\n2,100,,calibration,device,device_id=6 result=3\n');
const receiverRows=byId('readings').children[0].children.map(row=>row.children[1].textContent);
assert.ok(receiverRows.some(text=>text.includes('gnss awaiting configuration ACK')));
assert.ok(receiverRows.some(text=>text.includes('NEO-M9N · configuration rejected')));

const flight = ["1,0,,calibration,boot,schema=1", "2,1000,,on-pad,phase,previous=0 current=1"];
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
