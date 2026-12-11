"""A radio snapshot cannot make an old PX4 heartbeat look live or disarmed."""
from pathlib import Path
import json
import queue
import shutil
import subprocess

import pytest

from ground_station.sources import ReplaySource


ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('speed', [0.5, 1.0, 50.0])
@pytest.mark.parametrize('age', [0.2, 420.0])
def test_replay_preserves_fresh_and_stale_heartbeat_age(tmp_path, speed, age):
    path = tmp_path / 'telemetry.jsonl'
    raw = json.dumps(dict(src='radio', t=1000.0,
                          radio=dict(armed=False, heartbeat_t=1000.0 - age))) + '\n'
    path.write_text(raw, encoding='utf-8', newline='\n')
    frames = queue.Queue()
    ReplaySource(frames, path, speed=speed).produce()
    frame = frames.get_nowait()
    assert frame['t'] - frame['radio']['heartbeat_t'] == pytest.approx(age, abs=1e-6)
    assert path.read_text(encoding='utf-8') == raw


@pytest.mark.skipif(not shutil.which('node'), reason='Node is needed for browser-state tests')
def test_cached_radio_disarm_is_not_presented_as_current_vehicle_state():
    source = (ROOT / 'ground_station/web/main.js').read_text(encoding='utf-8')
    freshness = source[source.index('const radioHeartbeatAge ='):source.index('// ── panels')]
    status = source[source.index('function drawStatus('):source.index('const clock =')]
    links = source[source.index('function linkLabels()'):source.index('// ── recording')]
    script = r'''
import assert from 'node:assert/strict';
let wall=1000000, tick=100, radioAt=100, stationOnline=true;
const DEAD_S=3, now=()=>tick;
Date.now=()=>wall;
let radio={armed:false,mode:'Position',heartbeat_t:1000,tilt:0,frames_per_s:20};
const nodes=new Map(),$=id=>{if(!nodes.has(id))nodes.set(id,{});return nodes.get(id);};
const setText=(id,text)=>$(id).textContent=text;
const cell=(id,text,kind)=>Object.assign($(id),{textContent:text,kind});
const setStatus=cell,chip=cell;
const num=()=>'',sgn=()=>'',clock=()=>'';
const piFresh=()=>false;
const PI_LINK_LABEL={};
let hello={sources:['radio'],can_arm:false,max_tilt_deg:45,battery_low_v:10};
let pi=null,piLink=null,piTimes=[],piAt=0,lastReason='',dirty=false,armedAt=null,latestT=1000;
let stats={air:0,maxHeight:null,maxTilt:null,maxSpin:null,lowV:null,maxA:null};
''' + freshness + status + links + r'''
const draw=()=>{drawStatus(null,null,null,null,radioFresh());linkLabels();};
assert.equal(radioFresh(),true);draw();
assert.equal($('px4-state').textContent,'DISARMED · POSITION');
assert.ok($('radio-label').textContent.startsWith('LIVE'));
// A new envelope still carries the exact heartbeat from seven minutes ago.
wall+=420000;tick+=420;radioAt=tick;
assert.equal(radioFresh(),false);draw();
assert.equal($('px4-state').textContent,'PX4 --');
assert.equal($('phase-chip').textContent,'NO DATA');
assert.equal($('radio-label').textContent,'LOST 420 s');
radio.heartbeat_t=wall/1000;radio.armed=true;
assert.equal(radioFresh(),true);draw();
assert.equal($('px4-state').textContent,'ARMED · POSITION');
radio.heartbeat_t=wall/1000+1;assert.equal(radioFresh(),false);
delete radio.heartbeat_t;assert.equal(radioFresh(),false);draw();
assert.equal($('radio-label').textContent,'HEARTBEAT UNKNOWN');
radio.heartbeat_t=wall/1000;stationOnline=false;assert.equal(radioFresh(),false);
stationOnline=true;tick+=4;assert.equal(radioFresh(),false);
radioAt=tick+1;assert.equal(radioFresh(),false);
'''
    result = subprocess.run(['node', '--input-type=module', '-'], input=script, cwd=ROOT,
                            capture_output=True, text=True, encoding='utf-8', timeout=10)
    assert result.returncode == 0, result.stdout + result.stderr
