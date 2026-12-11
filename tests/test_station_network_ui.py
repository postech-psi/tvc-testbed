"""Network requests remain clickable with stale Pi status; actual mode is confirmed."""
from pathlib import Path
import shutil
import subprocess
import unittest


ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(shutil.which('node'), 'Node is needed for browser-state tests')
class NetworkBrowserState(unittest.TestCase):
    def run_node(self, script):
        result = subprocess.run(['node', '--input-type=module', '-'], input=script,
                                cwd=ROOT, capture_output=True, text=True, encoding='utf-8', timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_two_buttons_freshness_armed_veto_pending_and_confirmed_feedback(self):
        source = (ROOT / 'ground_station/web/main.js').read_text(encoding='utf-8')
        start = source.index('function networkTransitionPending()')
        end = source.index('function positionHoldStatus()', start)
        self.run_node(r'''
import assert from 'node:assert/strict';
const nodes = new Map();
const $ = id => {
  if (!nodes.has(id)) nodes.set(id, {setAttribute(k,v){this[k]=v;}, addEventListener(){}});
  return nodes.get(id);
};
const setText = (id,text) => $(id).textContent=text;
const setStatus = (id,text,kind) => Object.assign($(id),{textContent:text,kind});
const logEvent = () => {};
let clock=100, wall=1000000;
const now = () => clock;
Date.now = () => wall;
let livePi=true, liveRadio=true;
const piFresh=()=>livePi, radioFresh=()=>liveRadio;
let hello={can_network:true}, stationOnline=true, piLink={state:'live',t:7};
let network={available:true,mode:'campus',addresses:['192.0.2.20'],endpoint:'fe80::1%5',
  state:'idle',pending:false,requested_mode:null,updated_t:1000};
let networkRequestPending=false,networkSelectedMode=null,runBusy=false,piPoweroffUntil=0;
let pi={ap:{armed:false,received_age_ms:0,state_age_ms:0}},autopilotAt=100,radio=null;
const slowUpdate=()=>networkStatus();
''' + source[start:end] + r'''
const blocked=()=>{
  networkStatus();
  assert.equal($('network-campus').disabled,true);
  assert.equal($('network-hotspot').disabled,true);
};
networkStatus();
assert.equal($('network-control').hidden,false);
assert.equal($('network-campus')['aria-pressed'],'true');
assert.equal($('network-campus').disabled,true);
assert.equal($('network-hotspot').disabled,false);
assert.equal($('network-current').textContent,'현재: 학교 WiFi');
assert.ok($('network-ip').textContent.includes('192.0.2.20'));
assert.ok($('network-ip').title.includes('fe80::1%5'));
const requestable=()=>{networkStatus();assert.equal($('network-hotspot').disabled,false);};
pi.ap.armed=true;radio={armed:false,heartbeat_t:1000};requestable();
assert.equal($('network-state').textContent,'비행 중 · 전환 불가');
pi.ap.armed=false;radio.armed=true;requestable();
radio=null;pi.ap.armed=undefined;requestable();
assert.equal($('network-state').textContent,'전환 시 기체 상태 확인');
pi.ap.armed=false;
delete pi.ap.received_age_ms;requestable(); // Old deployed cached AP cannot prove disarm.
pi.ap.received_age_ms=501;requestable();
pi.ap.received_age_ms=0;pi.ap.state_age_ms=501;requestable();
pi.ap.state_age_ms=0;autopilotAt=99.4;requestable(); // New control frames cannot refresh AP.
livePi=false;piLink.state='missing';radio={armed:false,heartbeat_t:998.1};
networkStatus();assert.equal($('network-hotspot').disabled,false);
radio.heartbeat_t=997.9;requestable(); // Repeated radio snapshots cannot refresh heartbeat.
radio.heartbeat_t=1000.1;requestable();
radio.heartbeat_t=1000;
network.updated_t=984.9;requestable();
network.updated_t=1000.1;requestable();
network.updated_t=1000;
network.available=false;requestable();network.available=true;
piLink.state='unverified';requestable();
piLink.state='offline';requestable();
assert.equal($('network-campus').disabled,false); // Cached current mode can also be retried.
piLink.state='missing';
network.pending=true;blocked();network.pending=false;
networkRequestPending=true;blocked();networkRequestPending=false;
runBusy=true;blocked();runBusy=false;
piPoweroffUntil=101;blocked();piPoweroffUntil=0;
stationOnline=false;blocked();stationOnline=true;
hello.can_network=false;blocked();assert.equal($('network-control').hidden,true);
hello.can_network=true;
setNetwork({...network,updated_t:999,mode:'hotspot'});
assert.equal(network.mode,'campus'); // Replayed status cannot replace newer state.

let resolveRequest, sent=[];
globalThis.fetch=(url,options)=>{
  sent.push({url,options});
  return new Promise(resolve=>{resolveRequest=resolve;});
};
const pending=networkModeRequest('hotspot');
assert.equal(networkRequestPending,true);
assert.equal(network.mode,'campus');
assert.equal($('network-campus').disabled,true);
assert.equal($('network-hotspot').disabled,true);
assert.ok($('network-state').textContent.includes('전환 중'));
await networkModeRequest('campus');assert.equal(sent.length,1);
assert.equal(sent[0].url,'network/mode');
assert.deepEqual(JSON.parse(sent[0].options.body),{mode:'hotspot'});
assert.equal(sent[0].options.headers['X-TVC-Intent'],'network_mode');
assert.equal(sent[0].options.headers['X-TVC-Link'],'7');
resolveRequest({ok:true,json:async()=>({sent:true,reason:'accepted',network:{...network,
  pending:true,state:'pending',requested_mode:'hotspot'}})});
await pending;
assert.equal(networkRequestPending,false);
assert.equal(network.mode,'campus'); // Receipt is not a confirmed mode switch.
assert.equal($('network-campus')['aria-pressed'],'true');
assert.ok($('network-state').textContent.includes('전환 중'));
wall=1001000;
setNetwork({...network,mode:'hotspot',pending:false,state:'complete',addresses:['10.42.0.1'],updated_t:1001});
radio.heartbeat_t=1001;networkStatus();
assert.equal($('network-hotspot')['aria-pressed'],'true');
assert.equal($('network-campus').disabled,false);
assert.equal($('network-current').textContent,'현재: Pi 핫스팟');
assert.equal(nodes.has('network-instruction'),false);
globalThis.fetch=async()=>({ok:true,json:async()=>({sent:false,reason:'fresh disarmed state required',network})});
await networkModeRequest('campus');
assert.equal(network.mode,'hotspot');
assert.equal($('network-result').kind,'warn');
piLink.state='offline';
await networkModeRequest('campus');
assert.ok($('network-result').textContent.includes('Pi SSH 연결 없음'));
globalThis.fetch=async()=>{throw new Error('connection timeout');};
await networkModeRequest('campus');
assert.ok($('network-result').textContent.includes('connection timeout'));
''')

    def test_network_pending_blocks_arm_and_run_without_disabling_stop(self):
        source = (ROOT / 'ground_station/web/main.js').read_text(encoding='utf-8')
        start = source.index('function slowUpdate()')
        end = source.index('// ── Pi network:', start)
        self.run_node(r'''
import assert from 'node:assert/strict';
const nodes=new Map();
const $=id=>{if(!nodes.has(id))nodes.set(id,{});return nodes.get(id);};
const setText=()=>{},setStatus=()=>{},linkLabels=()=>{},gpsStatus=()=>{},positionHoldStatus=()=>{},
  altitudeHoldStatus=()=>{},positionTestStatus=()=>{},landingStatus=()=>{},networkStatus=()=>{},recLabel=()=>{};
const now=()=>100,piFresh=()=>true,radioFresh=()=>false,hasCommandLink=()=>true;
let pending=true;const networkTransitionPending=()=>pending;
let hello={can_arm:true,can_stop:true,runs:{can_start:true},sources:['pi']};
let piLink={state:'live'},pi={ap:{armed:false,offboard:false},arming:{ready:true}};
let stationOnline=true,runBusy=false,piPoweroffUntil=0,armRequestPending=false,radio=null,dirty=false;
const PI_LINK_LABEL={};
''' + source[start:end] + r'''
slowUpdate();
for(const id of ['arm','end-run','pi-poweroff','run-submit'])assert.equal($(id).disabled,true,id);
assert.equal($('stop').disabled,false);
assert.equal($('run-cancel').disabled,false);
piLink.state='missing';slowUpdate();assert.equal($('start-run').disabled,true);
pending=false;slowUpdate();assert.equal($('start-run').disabled,false);
''')


if __name__ == '__main__':
    unittest.main()
