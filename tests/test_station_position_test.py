"""Position-test requests never bypass the selected run or become a flight stop."""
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


class PositionTestHttpPath(unittest.TestCase):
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
            self.hub.control = dict(position_test_state='idle', position_test_ready=True,
                                    position_test_active=False, position_test_reason='',
                                    position_hold_state='on', position_hold_enabled=True)
            self.hub.control_at = time.monotonic()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.worker.join()

    def request(self, action, pattern='forward_2m', token=None, origin=True, intent=None, options=None):
        headers = {'X-TVC-Intent': intent or 'position_test_' + action,
                   'X-TVC-Link': str(self.token if token is None else token),
                   'Content-Type': 'application/json'}
        if origin:
            headers['Origin'] = self.url
        body = json.dumps({'pattern': pattern} if options is None else options).encode() if action == 'start' else None
        request = urllib.request.Request(self.url + '/position-test/' + action,
                                         method='POST', headers=headers, data=body)
        with urllib.request.urlopen(request, timeout=2) as response:
            return json.load(response)

    def test_patterns_and_stop_use_existing_stream_without_optimistic_state_or_flight_stop(self):
        self.assertEqual(station.Handler.hello['position_test_patterns'], list(self.source.position_test_patterns))
        with patch.object(sources.subprocess, 'run') as remote, \
                patch.object(sources.subprocess, 'Popen') as launch:
            for pattern in self.source.position_test_patterns:
                self.hub.control_at = time.monotonic()
                answer = self.request('start', pattern=pattern)
                self.assertTrue(answer['sent'])
                self.assertIn('waiting for controller', answer['reason'])
                self.assertEqual(self.hub.control['position_test_state'], 'idle')
                self.assertFalse(self.hub.control['position_test_active'])
            self.assertTrue(self.request('stop')['sent'])
            self.assertTrue(self.hub.control['position_hold_enabled'])
            remote.assert_not_called()
            launch.assert_not_called()
        self.assertEqual([call.args[0] for call in self.process.stdin.write.call_args_list],
                         ['position_test_start %s\n' % p for p in self.source.position_test_patterns]
                         + ['position_test_stop\n'])

    def test_invalid_patterns_and_malformed_options_never_reach_stdin(self):
        # Old browser selections must not execute after the supported distances change.
        for pattern in (None, True, 1, '', 'forward_3m', 'forward_2m\narm', [], {},
                        'forward_1m', 'right_1m', 'forward_5m', 'square_1m'):
            with self.subTest(pattern=pattern):
                self.assertFalse(self.request('start', pattern=pattern)['sent'])
        for options in ({}, [], {'pattern': 'forward_2m', 'unexpected': True}):
            with self.subTest(options=options), self.assertRaises(urllib.error.HTTPError) as exc:
                self.request('start', options=options)
            self.assertEqual(exc.exception.code, 400)
        self.process.stdin.write.assert_not_called()

    def test_controller_owns_readiness_even_when_station_status_is_stale(self):
        for status in ({}, dict(position_test_ready=False),
                       dict(position_test_ready=False, position_hold_state='on',
                            position_test_reason='Wait until settled')):
            self.hub.control = status
            self.hub.control_at = time.monotonic()
            self.assertTrue(self.request('start')['sent'])
        self.hub.control = dict(position_test_ready=True)
        self.hub.control_at = time.monotonic() - 1
        self.assertTrue(self.request('start')['sent'])
        self.assertTrue(self.request('stop')['sent'])
        self.assertEqual(self.process.stdin.write.call_args.args, ('position_test_stop\n',))

    def test_old_and_reconnected_tokens_cannot_address_a_new_stream(self):
        for token in (self.token - 1, 'nan', 'not-a-token'):
            for action in ('start', 'stop'):
                self.assertFalse(self.request(action, token=token)['sent'])
        self.source.link = dict(self.source.link, t=self.token + 1)
        self.assertFalse(self.request('start')['sent'])
        self.assertFalse(self.request('stop')['sent'])
        self.process.stdin.write.assert_not_called()

    def test_origin_intent_required_but_stale_inbound_does_not_block_commands(self):
        for action in ('start', 'stop'):
            for options in (dict(origin=False), dict(intent='stop')):
                with self.subTest(action=action, options=options), self.assertRaises(urllib.error.HTTPError) as exc:
                    self.request(action, **options)
                self.assertEqual(exc.exception.code, 403)
        self.assertTrue(self.request('start')['sent'])
        self.assertTrue(self.request('stop')['sent'])

    def test_run_operation_shutdown_and_generic_send_cannot_bypass_guards(self):
        with self.runs.lock:
            self.assertTrue(self.request('start')['sent'])
            self.assertTrue(self.request('stop')['sent'])
        self.runs.poweroff_until = time.monotonic() + 60
        self.assertTrue(self.request('start')['sent'])
        self.assertTrue(self.request('stop')['sent'])
        self.process.stdin.write.reset_mock()
        for command in ('position_test_start forward_2m', 'position_test_start\tforward_2m',
                        'position_test_stop', 'stop\nposition_test_start forward_2m'):
            self.assertFalse(self.source.send(command))
        self.assertFalse(self.source.send_position_test('toggle', self.token))
        self.assertFalse(self.source.send_position_test('start', self.token, 'forward_3m'))
        self.source.ending = self.source.target
        self.assertFalse(self.source.send_position_test('stop', self.token))
        self.process.stdin.write.assert_not_called()


    def test_cross_site_stop_cannot_reach_pi_and_local_stop_still_can(self):
        def send(headers):
            return urllib.request.urlopen(
                urllib.request.Request(self.url + '/stop', method='POST', headers=headers), timeout=2)

        for headers in ({"Origin": "https://example.test"}, {"Sec-Fetch-Site": "cross-site"}):
            with self.assertRaises(urllib.error.HTTPError) as error:
                send(headers)
            self.assertEqual(error.exception.code, 403)
        self.process.stdin.write.assert_not_called()
        for headers in ({"Origin": self.url}, {}):
            with send(headers) as response:
                self.assertTrue(json.load(response)['sent'])
        self.assertEqual(self.process.stdin.write.call_count, 2)


class PositionTestBrowserState(unittest.TestCase):
    @unittest.skipUnless(shutil.which('node'), 'Node is needed for the browser-state test')
    def test_selecting_does_not_start_and_controller_owns_progress(self):
        script = (ROOT / 'ground_station/web/main.js').read_text(encoding='utf-8')
        start = script.index('function selectedPositionPattern()')
        end = script.index('function runPreset()', start)
        helpers = script[script.index('const streamsTelemetry ='):script.index('const piFresh =')]
        helpers += script[script.index('const commandClient ='):script.index('function positionHoldStatus()')]
        test = r'''
const assert = require('node:assert/strict');
const nodes = new Map();
const $ = id => {
  if (!nodes.has(id)) nodes.set(id, {events:{},setAttribute(k,v){this[k]=v;},
    addEventListener(name,fn){this.events[name]=fn;}});
  return nodes.get(id);
};
let stationOnline = true, telemetryFresh = true;
const now = () => 100, piFresh = () => telemetryFresh;
const num = (v,d,u='') => v == null ? '--' : v.toFixed(d)+u;
const sgn = num;
const setText = (id,text) => $(id).textContent=text;
const setStatus = (id,text,kind) => Object.assign($(id),{textContent:text,kind});
const logEvent = () => {}, slowUpdate = () => positionTestStatus();
let hello={sources:['pi'],can_position_test:true,
  position_test_patterns:['forward_2m','right_2m','forward_4m','right_4m','square_2m','square_4m',
    'circle_2m','circle_4m','figure_eight_2m','figure_eight_4m']};
let piLink={state:'live',t:7},controlAt=100,runBusy=false,piPoweroffUntil=0;
let positionTestDirection='forward',positionTestDistance=2;
let pi={ctl:{position_test_state:'idle',position_test_ready:true,position_test_active:false,
             position_hold_enabled:true,position_target_x_m:0,position_target_y_m:0}};
const sent=[];
const fetch=async(path,options)=>{sent.push({path,options});return{ok:true,json:async()=>({sent:true,reason:'requested'})};};
''' + helpers + script[start:end] + r'''
(async()=>{
  positionTestStatus();
  assert.equal($('position-test-start').disabled,false);
  assert.equal($('position-test-forward')['aria-pressed'],'true');
  assert.equal($('position-test-distance-2')['aria-pressed'],'true');
  assert.equal(selectedPositionPattern(),'forward_2m');
  for (const direction of ['forward','right','square','circle','figure_eight']) {
    for (const distance of [2,4]) {
      $('position-test-'+direction).events.click();
      $('position-test-distance-'+distance).events.click();
      assert.equal(selectedPositionPattern(),direction+'_'+distance+'m');
      assert.equal($('position-test-'+direction)['aria-pressed'],'true');
      assert.equal($('position-test-distance-'+distance)['aria-pressed'],'true');
      const labels={square:'한 변',circle:'지름',figure_eight:'전체 폭'};
      assert.equal($('position-test-distance-label').textContent,labels[direction]||'편도');
    }
  }
  assert.equal($('position-test-forward')['aria-pressed'],'false');
  assert.equal($('position-test-distance-2')['aria-pressed'],'false');
  assert.equal(sent.length,0);
  await positionTestRequest('start');
  assert.equal(sent[0].path,'position-test/start');
  assert.deepEqual(JSON.parse(sent[0].options.body),{pattern:'figure_eight_4m'});
  assert.equal(sent[0].options.headers['X-TVC-Link'],'7');
  assert.equal(pi.ctl.position_test_state,'idle');
  Object.assign(pi.ctl,{position_test_state:'running',position_test_active:true,
    position_test_ready:false,position_test_pattern:'figure_eight_4m',position_test_leg:1,position_test_legs:1,
    position_target_x_m:.4,position_target_y_m:0});
  positionTestStatus();
  assert.equal($('position-test-start').disabled,true);
  assert.equal($('position-test-state').textContent,'RUNNING');
  assert.equal($('position-test-progress').textContent,'∞ 8자 · 전체 폭 4 m · LEG 1/1');
  assert.equal(positionPatternLabel('circle_2m'),'○ 원 · 지름 2 m');
  await positionTestRequest('start');
  assert.equal(sent.length,1);
  await positionTestRequest('stop');
  assert.equal(sent.at(-1).path,'position-test/stop');
  assert.equal(sent.at(-1).options.body,undefined);
  assert.equal(pi.ctl.position_test_state,'running');
  assert.equal(pi.ctl.position_hold_enabled,true);
  controlAt=98;
  positionTestStatus();
  assert.equal($('position-test-state').textContent,'STATUS STALE');
  assert.equal($('position-test-start').disabled,false);
  assert.equal($('position-test-stop').disabled,false);
  controlAt=100;pi.ctl={};
  positionTestStatus();
  assert.equal($('position-test-state').textContent,'UNAVAILABLE');
  assert.equal($('position-test-start').disabled,false);
  telemetryFresh=false;runBusy=true;piPoweroffUntil=200;piLink.state='unverified';
  positionTestStatus();
  assert.equal($('position-test-start').disabled,false);
  assert.equal($('position-test-stop').disabled,false);
  pi.ctl={position_test_ready:true};positionTestDistance=3;
  positionTestStatus();
  assert.equal($('position-test-start').disabled,true);
  positionTestDistance=2;
  hello.position_test_patterns=['forward_2m','right_2m','square_2m'];
  positionTestStatus();
  assert.equal($('position-test-start').disabled,true);
  assert.equal($('position-test-circle').disabled,true);
  assert.equal($('position-test-figure_eight').disabled,true);
  piLink.state='connecting';
  positionTestStatus();
  assert.equal($('position-test-stop').disabled,true);
})().catch(error=>{console.error(error);process.exitCode=1;});
'''
        result = subprocess.run(['node', '-e', test], capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == '__main__':
    unittest.main()
