"""Browser command intent survives stale telemetry without replaying old clicks."""
from pathlib import Path
import shutil
import subprocess
import unittest


ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(shutil.which('node'), 'Node is needed for browser-state tests')
class StationCommandBrowser(unittest.TestCase):
    def run_node(self, script):
        result = subprocess.run(['node', '-e', script], capture_output=True,
                                text=True, encoding='utf-8', timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_release_is_immediate_and_older_responses_cannot_replace_it(self):
        source = (ROOT / 'ground_station/web/main.js').read_text(encoding='utf-8')
        link_helpers = source[source.index('const streamsTelemetry ='):source.index('const piFresh =')]
        controls = source[source.index('const commandClient ='):source.index('function runPreset()')]
        self.run_node(r'''
const assert = require('node:assert/strict');
const nodes = new Map();
const $ = id => {
  if (!nodes.has(id)) nodes.set(id, {children:[],events:{},
    setAttribute(key,value){this[key]=value;},querySelectorAll(){return this.children;},
    addEventListener(name,fn){this.events[name]=fn;}});
  return nodes.get(id);
};
const setText=(id,text)=>$(id).textContent=text;
const setStatus=(id,text,kind)=>Object.assign($(id),{textContent:text,kind});
const num=(v,d,u='')=>Number.isFinite(v)?v.toFixed(d)+u:'--',sgn=num,logEvent=()=>{};
const now=()=>100,piFresh=()=>false;
let stationOnline=true,piLink={state:'unverified',t:7},controlAt=0;
let runBusy=true,piPoweroffUntil=200,altitudeSelectedTarget=.7;
let positionTestDirection='forward',positionTestDistance=2;
let hello={sources:['pi'],can_position_hold:true,can_altitude_hold:true,can_position_test:true,can_landing:true,
  altitude_hold:{height_presets_m:[.7,1]},position_test_patterns:['forward_2m']};
let pi={ctl:{position_hold_state:'on',altitude_hold_state:'on',position_test_state:'running'}};
const slowUpdate=()=>{positionHoldStatus();altitudeHoldStatus();positionTestStatus();landingStatus();};
const requests=[];
const fetch=(url,options)=>new Promise((resolve,reject)=>requests.push({url,options,resolve,reject}));
''' + link_helpers + controls + r'''
(async()=>{
  for (const [feature,send,start,stop] of [
    ['position-hold',positionHoldRequest,'on','off'],
    ['altitude-hold',altitudeHoldRequest,'on','off'],
    ['position-test',positionTestRequest,'start','stop'],
    ['landing',landingRequest,'on','off']]) {
    slowUpdate();
    const offset=requests.length;
    const activate=send(start);
    assert.equal(requests.length,offset+1);
    assert.equal($(feature+'-'+start).disabled,true);
    assert.equal($(feature+'-'+stop).disabled,false);
    const release=send(stop);
    assert.equal(requests.length,offset+2,'release must not queue behind unresolved activation');
    await send(start);
    assert.equal(requests.length,offset+2,'suppress a local activation double-click');
    const first=requests[offset],last=requests[offset+1];
    assert.equal(last.options.headers['X-TVC-Link'],'7');
    assert.equal(first.options.headers['X-TVC-Client'],last.options.headers['X-TVC-Client']);
    assert.ok(Number(last.options.headers['X-TVC-Sequence'])>Number(first.options.headers['X-TVC-Sequence']));
    last.resolve({ok:true,json:async()=>({sent:true,reason:'release sent'})});
    await release;
    const latest=$(feature+'-request-result').textContent;
    assert.ok(latest.startsWith(stop.toUpperCase()));
    first.resolve({ok:true,json:async()=>({sent:false,reason:'superseded activation'})});
    await activate;
    assert.equal($(feature+'-request-result').textContent,latest);
    assert.equal(controlRequests[feature].pending,false);
  }
  assert.deepEqual(pi.ctl,{position_hold_state:'on',altitude_hold_state:'on',position_test_state:'running'});
  recordVehicleReply('GPS HOLD on: refused (navigation is stale)');
  assert.ok($('position-hold-vehicle-result').textContent.includes('refused'));
  assert.equal($('position-hold-vehicle-result').className,'operator-reply warn');
  recordVehicleReply('ALT HOLD: unavailable outside the flight task');
  assert.ok($('altitude-hold-vehicle-result').textContent.includes('unavailable'));
  assert.equal(pi.ctl.position_hold_state,'on','vehicle events do not fabricate controller mode');

  const old=altitudeHoldRequest('on'),previous=requests.at(-1);
  piLink={state:'live',t:8};
  resetControlRequests();slowUpdate();
  assert.equal(controlRequests['altitude-hold'].pending,false);
  assert.ok($('altitude-hold-request-result').textContent.includes('자동 재전송하지 않음'));
  const count=requests.length;
  previous.resolve({ok:true,json:async()=>({sent:true,reason:'old transport receipt'})});
  await old;
  assert.equal(requests.length,count,'reconnection does not replay a request');
  assert.ok($('altitude-hold-request-result').textContent.includes('연결 변경'));
  const current=altitudeHoldRequest('off'),latest=requests.at(-1);
  assert.equal(latest.options.headers['X-TVC-Link'],'8');
  latest.resolve({ok:true,json:async()=>({sent:false,reason:'Vehicle launch changed'})});
  await current;
  assert.ok($('altitude-hold-request-result').textContent.includes('Vehicle launch changed'));
})().catch(error=>{console.error(error);process.exitCode=1;});
''')

    def test_stale_readback_allows_disarm_check_and_stop_does_not_steal_form_keys(self):
        source = (ROOT / 'ground_station/web/main.js').read_text(encoding='utf-8')
        link_helpers = source[source.index('const streamsTelemetry ='):source.index('const piFresh =')]
        refresh = source[source.index('function slowUpdate()'):source.index('// ── Pi network:')]
        stop = source[source.index('async function stopVehicle()'):source.index('// ── theme, reset')]
        self.run_node(r'''
const assert=require('node:assert/strict');
const nodes=new Map(),listeners={};
const $=id=>{if(!nodes.has(id))nodes.set(id,{addEventListener(){}});return nodes.get(id);};
const window={addEventListener(name,fn){listeners[name]=fn;}};
const setText=(id,text)=>$(id).textContent=text,setStatus=()=>{},logEvent=()=>{};
const linkLabels=()=>{},gpsStatus=()=>{},positionHoldStatus=()=>{},altitudeHoldStatus=()=>{},
  positionTestStatus=()=>{},landingStatus=()=>{},networkStatus=()=>{},recLabel=()=>{};
const now=()=>100;let fresh=false;const piFresh=()=>fresh,radioFresh=()=>false;
let networkPending=false;const networkTransitionPending=()=>networkPending;
let hello={can_arm:true,can_stop:true,runs:{can_start:true},sources:['pi']};
let piLink={state:'live',t:7},pi=null,radio=null;
let stationOnline=true,runBusy=false,piPoweroffUntil=0,armRequestPending=false,dirty=false;
const PI_LINK_LABEL={};
const sent=[];
const fetch=async(url,options)=>{sent.push({url,options});return{json:async()=>({sent:true})};};
''' + link_helpers + refresh + stop + r'''
(async()=>{
  slowUpdate();
  assert.equal($('end-run').disabled,false);
  assert.equal($('stop').disabled,false);
  assert.equal($('arm').disabled,false,'Pi checks readiness when cached telemetry is stale');
  fresh=true;pi={ap:{armed:false},arming:{ready:false,reason:'LOWER THROTTLE'}};
  slowUpdate();
  assert.equal($('arm').disabled,false,'readiness is an explanation, not a second gate');
  pi.arming.pending=true;slowUpdate();
  assert.equal($('arm').disabled,true,'one correlated ARM request at a time');
  fresh=true;pi={ap:{armed:true,offboard:true},arming:{ready:false}};
  slowUpdate();
  assert.equal($('arm').disabled,true);
  assert.equal($('end-run').disabled,true);
  assert.equal($('pi-poweroff').disabled,true);
  runBusy=true;networkPending=true;piPoweroffUntil=200;stationOnline=false;fresh=false;
  slowUpdate();
  assert.equal($('run-cancel').disabled,false);
  assert.equal($('run-cancel').textContent,'CLOSE');
  assert.equal($('stop').disabled,false);
  await stopVehicle();assert.equal(sent.length,1);
  for(const tag of ['input','select','textarea','button','contenteditable']) {
    let prevented=false;
    listeners.keydown({code:'Space',repeat:false,defaultPrevented:false,
      target:{closest(selector){assert.ok(selector.includes(tag==='contenteditable'?'[contenteditable]':tag));return{};}},
      preventDefault(){prevented=true;}});
    assert.equal(sent.length,1,tag+' must retain its normal Space action');
    assert.equal(prevented,false);
  }
  let prevented=false;
  const event={code:'Space',repeat:false,defaultPrevented:false,target:{closest(){return null;}},
    preventDefault(){prevented=true;}};
  listeners.keydown(event);assert.equal(sent.length,2);assert.equal(prevented,true);
  listeners.keydown({...event,repeat:true});
  listeners.keydown({...event,defaultPrevented:true});
  assert.equal(sent.length,2);
  hello.can_stop=false;slowUpdate();
  assert.equal($('stop').disabled,true);
  await stopVehicle();assert.equal(sent.length,2);
})().catch(error=>{console.error(error);process.exitCode=1;});
''')


if __name__ == '__main__':
    unittest.main()
