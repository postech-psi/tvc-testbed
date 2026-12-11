"""Altitude commands use the qualified Pi stream and controller-reported readiness."""
import json
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import threading
import time
import unittest
from unittest.mock import MagicMock, patch
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'src/tvc_control')]
from ground_station import sources, station


class AltitudeHttpPath(unittest.TestCase):
    def setUp(self):
        self.frames = queue.Queue()
        self.source = sources.PiSource(self.frames, 'test-pi')
        self.process = MagicMock()
        self.process.poll.return_value = None
        self.source.process = self.process
        self.source.target = ('a' * 64, 'current-run', '73')
        self.token = time.time()
        self.source.link = dict(state='live', t=self.token, target='current-run', message='Connected')
        self.runs = station.RunControl(self.source)
        with patch.object(station, 'RunControl', return_value=self.runs):
            self.server, _ = station.serve(self.frames, [self.source], 'test', port=0)
        self.worker = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.worker.start()
        self.url = 'http://127.0.0.1:%d' % self.server.server_address[1]
        self.hub = station.Handler.hub
        with self.hub.lock:
            self.hub.pi_link = dict(self.source.link)
            self.hub.control = dict(altitude_hold_state='ready', altitude_reference_ready=True,
                                    altitude_hold_enabled=False, altitude_hold_active=False,
                                    altitude_hold_target_m=0.8, altitude_hold_reason='',
                                    position_hold_state='unavailable', position_hold_ready=False)
            self.hub.control_at = time.monotonic()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.worker.join()

    def request(self, action, target=0.8, token=None, origin=True, intent=None, options=None):
        headers = {'X-TVC-Intent': intent or 'altitude_hold_' + action,
                   'X-TVC-Link': str(self.token if token is None else token),
                   'Content-Type': 'application/json'}
        if origin:
            headers['Origin'] = self.url
        body = json.dumps({'target_m': target} if options is None else options).encode() if action != 'off' else None
        request = urllib.request.Request(self.url + '/altitude-hold/' + action,
                                         method='POST', headers=headers, data=body)
        with urllib.request.urlopen(request, timeout=2) as response:
            return json.load(response)

    def test_settings_presets_send_on_update_off_without_launch_or_optimistic_state(self):
        self.assertEqual(station.Handler.hello['altitude_hold'], self.source.altitude_hold_choices)
        with patch.object(sources.subprocess, 'run') as remote, \
                patch.object(sources.subprocess, 'Popen') as launch:
            for target in self.source.altitude_hold_settings.height_presets_m:
                self.hub.control_at = time.monotonic()
                answer = self.request('on', target=target)
                self.assertTrue(answer['sent'])
                self.assertIn('waiting for controller', answer['reason'])
                self.assertEqual(self.hub.control['altitude_hold_state'], 'ready')
            self.hub.control.update(altitude_hold_state='on', altitude_hold_enabled=True,
                                    altitude_hold_active=True, altitude_hold_target_m=0.8)
            self.assertTrue(self.request('target', target=1.0)['sent'])
            self.assertEqual(self.hub.control['altitude_hold_target_m'], 0.8)
            self.assertTrue(self.request('off')['sent'])
            self.assertTrue(self.hub.control['altitude_hold_enabled'])
            self.assertEqual(self.hub.control['position_hold_state'], 'unavailable')
            remote.assert_not_called()
            launch.assert_not_called()
        self.assertEqual([call.args[0] for call in self.process.stdin.write.call_args_list],
                         ['altitude_hold_on %.1f\n' % t for t in self.source.altitude_hold_settings.height_presets_m]
                         + ['altitude_hold_target 1.0\n', 'altitude_hold_off\n'])

    def test_landing_uses_existing_bound_stream_and_release_supersedes_late_on(self):
        self.assertTrue(station.Handler.hello['can_landing'])
        for action in ('on', 'off'):
            request = urllib.request.Request(self.url+'/landing/'+action,method='POST',
                headers={'Origin':self.url,'X-TVC-Intent':'landing_'+action,
                         'X-TVC-Link':str(self.token)})
            with urllib.request.urlopen(request,timeout=2) as response:
                self.assertTrue(json.load(response)['sent'])
        self.assertEqual([c.args[0] for c in self.process.stdin.write.call_args_list],
                         ['landing_on\n','landing_off\n'])
        self.assertTrue(self.source.send_landing('off',self.token,'page',2))
        self.assertFalse(self.source.send_landing('on',self.token,'page',1))
        self.assertFalse(self.source.send_landing('on',self.token-1.))
        self.assertFalse(self.source.send('landing_on'))
        bad = urllib.request.Request(self.url+'/landing/on',method='POST',
            headers={'Origin':'http://external.invalid','X-TVC-Intent':'landing_on',
                     'X-TVC-Link':str(self.token)})
        with self.assertRaises(urllib.error.HTTPError) as result:
            urllib.request.urlopen(bad,timeout=2)
        self.assertEqual(result.exception.code,403)

    def test_invalid_targets_and_malformed_options_never_reach_stdin(self):
        for target in (None, True, False, '0.8', 0.65, 0.5, 1.55, 2.2, float('nan'), float('inf'), [], {}):
            with self.subTest(target=target):
                self.assertFalse(self.request('on', target=target)['sent'])
        for options in ({}, [], {'target_m': 0.8, 'unexpected': True}):
            with self.subTest(options=options), self.assertRaises(urllib.error.HTTPError) as exc:
                self.request('on', options=options)
            self.assertEqual(exc.exception.code, 400)
        self.process.stdin.write.assert_not_called()

    def test_controller_owns_readiness_and_freshness_for_both_commands(self):
        for status in ({}, dict(altitude_hold_state='off', altitude_reference_ready=True),
                       dict(altitude_hold_state='ready', altitude_reference_ready=False),
                       dict(altitude_hold_state='unavailable', altitude_reference_ready=True,
                            altitude_hold_reason='Take off manually first')):
            with self.subTest(status=status):
                self.hub.control = status
                self.hub.control_at = time.monotonic()
                self.assertTrue(self.request('on')['sent'])
        self.hub.control = dict(altitude_hold_state='ready', altitude_reference_ready=True)
        self.hub.control_at = time.monotonic() - 1
        self.assertTrue(self.request('on')['sent'])
        self.assertTrue(self.request('off')['sent'])
        self.assertEqual(self.process.stdin.write.call_args.args, ('altitude_hold_off\n',))

    def test_old_and_reconnected_tokens_cannot_address_a_new_stream(self):
        for token in (self.token - 1, 'nan', 'not-a-token'):
            for action in ('on', 'off', 'target'):
                self.assertFalse(self.request(action, token=token)['sent'])
        self.source.link = dict(self.source.link, t=self.token + 1)
        self.assertFalse(self.request('on')['sent'])
        self.assertFalse(self.request('off')['sent'])
        self.process.stdin.write.assert_not_called()

    def test_origin_intent_required_but_inbound_age_does_not_block_commands(self):
        for action in ('on', 'off', 'target'):
            for options in (dict(origin=False), dict(intent='position_hold_on')):
                with self.subTest(action=action, options=options), self.assertRaises(urllib.error.HTTPError) as exc:
                    self.request(action, **options)
                self.assertEqual(exc.exception.code, 403)
        self.assertTrue(self.request('on')['sent'])
        self.assertTrue(self.request('off')['sent'])

    def test_independent_commands_ignore_run_lock_and_shutdown_banner_but_not_closing_stream(self):
        with self.runs.lock:
            self.assertTrue(self.request('on')['sent'])
            self.assertTrue(self.request('off')['sent'])
        self.runs.poweroff_until = time.monotonic() + 60
        self.assertTrue(self.request('on')['sent'])
        self.assertTrue(self.request('off')['sent'])
        self.source.ending = self.source.target
        self.assertFalse(self.request('on')['sent'])
        self.assertFalse(self.request('off')['sent'])
        self.assertEqual(self.process.stdin.write.call_count, 4)

    def test_generic_path_cannot_bypass_target_or_token_checks(self):
        for command in ('altitude_hold_on 0.8', 'altitude_hold_on\t0.8', 'altitude_hold_off', 'altitude_hold_target 1.0',
                        'stop\naltitude_hold_on 0.8', 'stop\raltitude_hold_off'):
            self.assertFalse(self.source.send(command))
        self.assertFalse(self.source.send_altitude_hold('toggle', self.token))
        self.assertFalse(self.source.send_altitude_hold('on', self.token, 0.65))
        self.source.ending = self.source.target
        self.assertFalse(self.source.send_altitude_hold('on', self.token, 0.8))
        self.assertFalse(self.source.send_altitude_hold('off', self.token))
        self.process.stdin.write.assert_not_called()


class AltitudeBrowserState(unittest.TestCase):
    @unittest.skipUnless(shutil.which('node'), 'Node is needed for the browser-state test')
    def test_staged_target_feedback_and_stale_state(self):
        script = (ROOT / 'ground_station/web/main.js').read_text(encoding='utf-8')
        start = script.index('function altitudeHoldTelemetry(')
        end = script.index('function selectedPositionPattern()', start)
        helpers = script[script.index('const streamsTelemetry ='):script.index('const piFresh =')]
        helpers += script[script.index('const commandClient ='):script.index('function positionHoldStatus()')]
        test = r'''
const assert = require('node:assert/strict');
const nodes = new Map();
const makeNode = () => ({children:[],dataset:{},events:{},
  setAttribute(k,v){this[k]=v;}, addEventListener(name,fn){this.events[name]=fn;},
  replaceChildren(){this.children=[];this.textContent='';},append(child){this.children.push(child);},
  querySelectorAll(){return this.children;}});
const $ = id => {
  if (!nodes.has(id)) nodes.set(id, makeNode());
  return nodes.get(id);
};
const document = {createElement:makeNode};
let stationOnline = true, telemetryFresh = true;
const now = () => 100, piFresh = () => telemetryFresh;
const num = (v,d,u='') => v == null ? '--' : v.toFixed(d) + u;
const setText = (id,text) => $(id).textContent=text;
const setStatus = (id,text,kind) => Object.assign($(id),{textContent:text,kind});
const logEvent = () => {}, slowUpdate = () => altitudeHoldStatus();
let hello = {sources:['pi'], can_altitude_hold:true,
  altitude_hold:{height_presets_m:[.6,.8,1,1.2,1.4,1.6,1.8,2],default_height_m:.8}};
let piLink = {state:'live',t:7}, controlAt=100, runBusy=false, piPoweroffUntil=0;
let altitudeSelectedTarget=null;
let pi = {ctl:{altitude_hold_state:'ready',altitude_reference_ready:true,
              altitude_hold_enabled:false,altitude_hold_active:false,altitude_hold_target_m:.8,
              position_hold_state:'unavailable'}};
const sent = [];
const fetch = async (path,options) => {sent.push({path,options}); return {ok:true,json:async()=>({sent:true,reason:'requested'})};};
''' + helpers + script[start:end] + r'''
(async()=>{
  populateAltitudeTargets(hello.altitude_hold);
  altitudeHoldStatus();
  const pills=$('altitude-hold-targets').children;
  assert.deepEqual(pills.map(button=>button.textContent),['0.6 m','0.8 m','1.0 m','1.2 m','1.4 m','1.6 m','1.8 m','2.0 m']);
  assert.equal(pills[1]['aria-pressed'],'true');
  assert.equal(altitudeSelectedTarget,.8);
  assert.equal($('altitude-hold-on').disabled,false);
  pills[7].events.click();
  assert.equal(pills[1]['aria-pressed'],'false');
  assert.equal(pills[7]['aria-pressed'],'true');
  assert.equal(pills[7]['aria-label'],'Select target height 2.0 metres');
  assert.equal(sent.length,0);
  populateAltitudeTargets(hello.altitude_hold);
  assert.equal(altitudeSelectedTarget,2);
  assert.equal(sent.length,0);
  await altitudeHoldRequest('on');
  assert.equal(sent[0].path,'altitude-hold/on');
  assert.deepEqual(JSON.parse(sent[0].options.body),{target_m:2});
  assert.equal(sent[0].options.headers['X-TVC-Link'],'7');
  assert.equal(pi.ctl.altitude_hold_state,'ready');
  assert.equal($('altitude-hold-on')['aria-pressed'],'false');
  Object.assign(pi.ctl,{altitude_hold_state:'on',altitude_hold_enabled:true,altitude_hold_active:true});
  altitudeHoldStatus();
  assert.equal($('altitude-hold-on').disabled,true);
  assert.equal($('altitude-hold-applied').textContent,'APPLIED TARGET 0.8 m');
  assert.equal(altitudeSelectedTarget,2);
  await $('altitude-hold-targets').children[2].events.click();
  assert.equal(sent.at(-1).path,'altitude-hold/target');
  assert.deepEqual(JSON.parse(sent.at(-1).options.body),{target_m:1.0});
  assert.equal(pi.ctl.altitude_hold_target_m,.8);
  pi.ctl.altitude_hold_target_m=1.0;
  altitudeHoldStatus();
  assert.equal($('altitude-hold-applied').textContent,'APPLIED TARGET 1.0 m');
  assert.equal(pi.ctl.position_hold_state,'unavailable');
  pi.ctl.altitude_hold_active=false;
  altitudeHoldStatus();
  assert.equal($('altitude-hold-state').textContent,'ON · WAITING');
  controlAt=98;
  altitudeHoldStatus();
  assert.equal($('altitude-hold-state').textContent,'STATUS STALE');
  assert.equal($('altitude-hold-on').disabled,false);
  assert.equal($('altitude-hold-off').disabled,false);
  const requestsBeforeStaleClick = sent.length;
  await $('altitude-hold-targets').children[2].events.click();
  assert.equal(sent.length,requestsBeforeStaleClick);
  await altitudeHoldRequest('off');
  assert.equal(sent.at(-1).path,'altitude-hold/off');
  assert.equal(sent.at(-1).options.body,undefined);
  controlAt=100; pi.ctl={};
  altitudeHoldStatus();
  assert.equal($('altitude-hold-state').textContent,'UNAVAILABLE');
  assert.equal($('altitude-hold-on').disabled,false);
  telemetryFresh=false;runBusy=true;piPoweroffUntil=200;piLink.state='unverified';
  altitudeHoldStatus();
  assert.equal($('altitude-hold-on').disabled,false);
  assert.equal($('altitude-hold-off').disabled,false);
  pi.ctl={altitude_hold_state:'ready',altitude_reference_ready:true};
  altitudeSelectedTarget=.65;
  altitudeHoldStatus();
  assert.equal($('altitude-hold-on').disabled,true);
  piLink.state='connecting';
  altitudeHoldStatus();
  assert.equal($('altitude-hold-off').disabled,true);
  populateAltitudeTargets(null);
  assert.equal($('altitude-hold-targets').textContent,'Waiting for height presets');
  assert.equal(altitudeSelectedTarget,null);
})().catch(error=>{console.error(error);process.exitCode=1;});
'''
        result = subprocess.run(['node', '-e', test], capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == '__main__':
    unittest.main()
