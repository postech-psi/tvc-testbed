"""GPS hold requests stay on the selected Pi stream and require controller readiness."""
import importlib.util
import io
import json
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'src/tvc_control')]
from ground_station import sources, station


class HoldHttpPath(unittest.TestCase):
    def setUp(self):
        self.frames = queue.Queue()
        self.source = sources.PiSource(self.frames, 'test-pi')
        self.process = MagicMock()
        self.process.poll.return_value = None
        self.source.process = self.process
        self.source.target = ('a' * 64, 'current-run', '73')
        self.token = time.time()
        self.source.link = dict(state='live', t=self.token, target='current-run', message='Connected')
        self.server, _ = station.serve(self.frames, [self.source], 'test', port=0)
        self.worker = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.worker.start()
        self.url = 'http://127.0.0.1:%d' % self.server.server_address[1]
        self.hub = station.Handler.hub
        with self.hub.lock:
            self.hub.pi_link = dict(self.source.link)
            self.hub.control = dict(position_hold_state='ready', position_hold_ready=True,
                                    position_hold_enabled=False, position_hold_reason='')
            self.hub.control_at = time.monotonic()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.worker.join()

    def request(self, action, token=None, origin=True, intent=None, ordering=None):
        headers = {'X-TVC-Intent': intent or 'position_hold_' + action,
                   'X-TVC-Link': str(self.token if token is None else token)}
        if origin:
            headers['Origin'] = self.url
        if ordering:
            headers.update(ordering)
        request = urllib.request.Request(self.url + '/position-hold/' + action,
                                         method='POST', headers=headers)
        with urllib.request.urlopen(request, timeout=2) as response:
            return json.load(response)

    def test_on_and_off_use_existing_stream_without_launch_or_optimistic_activation(self):
        with patch.object(sources.subprocess, 'run') as remote, \
                patch.object(sources.subprocess, 'Popen') as launch:
            answer = self.request('on')
            self.assertTrue(answer['sent'])
            self.assertIn('waiting for controller', answer['reason'])
            self.assertEqual(self.hub.control['position_hold_state'], 'ready')
            self.assertFalse(self.hub.control['position_hold_enabled'])
            self.assertTrue(self.request('off')['sent'])
            remote.assert_not_called()
            launch.assert_not_called()
        self.assertEqual([call.args[0] for call in self.process.stdin.write.call_args_list],
                         ['position_hold_on\n', 'position_hold_off\n'])

    def test_pi_decides_on_readiness_even_when_station_status_is_missing_or_stale(self):
        for status in ({}, dict(position_hold_state='unavailable', position_hold_ready=False),
                       dict(position_hold_state='ready', position_hold_ready=False),
                       dict(position_hold_state='unavailable', position_hold_ready=True,
                            position_hold_reason='GPS position unavailable')):
            with self.subTest(status=status):
                self.hub.control = status
                self.hub.control_at = time.monotonic()
                self.assertTrue(self.request('on')['sent'])
        self.hub.control = dict(position_hold_state='ready', position_hold_ready=True)
        self.hub.control_at = time.monotonic() - 1
        self.assertTrue(self.request('on')['sent'])
        self.assertTrue(self.request('off')['sent'])
        self.assertEqual(self.process.stdin.write.call_args.args, ('position_hold_off\n',))

    def test_stale_browser_and_reconnected_stream_tokens_cannot_target_new_run(self):
        for token in (self.token - 1, 'nan', 'not-a-token'):
            self.assertFalse(self.request('on', token=token)['sent'])
            self.assertFalse(self.request('off', token=token)['sent'])
        # The source can change between hub validation and its locked stdin write.
        self.source.link = dict(self.source.link, t=self.token + 1)
        self.assertFalse(self.request('on')['sent'])
        self.assertFalse(self.request('off')['sent'])
        self.process.stdin.write.assert_not_called()

    def test_origin_and_intent_required_but_stale_inbound_does_not_block_same_stream(self):
        for action in ('on', 'off'):
            for options in (dict(origin=False), dict(intent='arm')):
                with self.subTest(action=action, options=options), self.assertRaises(urllib.error.HTTPError) as exc:
                    self.request(action, **options)
                self.assertEqual(exc.exception.code, 403)
        self.assertTrue(self.request('on')['sent'])
        self.assertTrue(self.request('off')['sent'])

    def test_late_on_cannot_reverse_newer_off_and_ordering_is_page_and_feature_scoped(self):
        def order(n, client='page-a'):
            return {'X-TVC-Client': client, 'X-TVC-Sequence': str(n)}
        self.assertTrue(self.request('off', ordering=order(2))['sent'])
        self.assertFalse(self.request('on', ordering=order(1))['sent'])
        self.assertFalse(self.request('off', ordering=order(2))['sent'])
        self.assertTrue(self.request('on', ordering=order(1, 'page-b'))['sent'])
        self.assertTrue(self.source.send_altitude_hold('off', self.token, client='page-a', sequence=1))
        self.assertEqual([call.args[0] for call in self.process.stdin.write.call_args_list],
                         ['position_hold_off\n', 'position_hold_on\n', 'altitude_hold_off\n'])
        self.source.link = dict(self.source.link, t=self.token + 1)
        self.assertFalse(self.request('on', ordering=order(3))['sent'])

    def test_invalid_ordering_and_closed_stream_are_not_replayed(self):
        for ordering in ({'X-TVC-Client': 'page-a'}, {'X-TVC-Sequence': '1'},
                         {'X-TVC-Client': 'x' * 65, 'X-TVC-Sequence': '1'},
                         {'X-TVC-Client': 'page-a', 'X-TVC-Sequence': '0'}):
            with self.subTest(ordering=ordering), self.assertRaises(urllib.error.HTTPError) as error:
                self.request('on', ordering=ordering)
            self.assertEqual(error.exception.code, 400)
        self.process.poll.return_value = 1
        self.assertFalse(self.request('off')['sent'])
        self.process.stdin.write.assert_not_called()

    def test_page_reload_count_cannot_block_off_or_forget_newer_cancellations(self):
        for n in range(192):
            self.assertTrue(self.source.send_position_hold('position_hold_off', self.token,
                                                           'page-%d' % n, 2))
        self.assertTrue(self.source.send_position_hold('position_hold_off', self.token, 'new-page', 1))
        self.assertFalse(self.source.send_position_hold('position_hold_on', self.token, 'page-0', 1))
        self.assertTrue(self.source.send_position_hold('position_hold_off', self.token, 'page-0', 3))
        self.source._status('unverified', 'A new link generation', self.source.target[1])
        self.assertEqual(self.source._command_sequences, {})

    def test_unverified_same_stream_can_cancel_but_closing_and_replacement_cannot(self):
        self.source._status('unverified', 'Inventory unavailable', self.source.target[1])
        token = self.source.link['t']
        self.assertTrue(self.source.send_position_hold('position_hold_off', token))
        self.assertTrue(self.source.send_altitude_hold('off', token))
        self.assertTrue(self.source.send_position_test('stop', token))
        self.source.ending = self.source.target
        self.assertFalse(self.source.send_position_hold('position_hold_off', token))
        self.assertFalse(self.source.send_altitude_hold('off', token))
        self.assertFalse(self.source.send_position_test('stop', token))

    def test_generic_send_cannot_bypass_token_guard(self):
        for command in ('position_hold_on', 'position_hold_off', 'position_hold_on extra'):
            self.assertFalse(self.source.send(command))
        self.assertFalse(self.source.send_position_hold('stop', self.token))
        self.process.stdin.write.assert_not_called()


class FakeNode:
    def __init__(self, *_):
        self.publishers = {}

    def declare_parameter(self, _, value):
        return SimpleNamespace(value=value)

    def create_publisher(self, _, topic, qos):
        self.publishers[topic] = MagicMock()
        return self.publishers[topic]

    def create_subscription(self, *_):
        return None

    def create_timer(self, *_):
        return None

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000))


def telemetry_module():
    modules = {'rclpy': MagicMock(), 'rclpy.node': SimpleNamespace(Node=FakeNode),
               'rclpy.qos': MagicMock(), 'px4_msgs': MagicMock(),
               'px4_msgs.msg': MagicMock(), 'std_msgs': MagicMock(),
               'std_msgs.msg': SimpleNamespace(String=SimpleNamespace), 'tvc_msgs': MagicMock(),
               'tvc_msgs.msg': SimpleNamespace(ActuatorCommand=SimpleNamespace,
                                               AutopilotState=SimpleNamespace, ControlDebug=SimpleNamespace),
               'tvc_control.ros.lifecycle': SimpleNamespace(spin=MagicMock()),
               'tvc_control.ros.px4_command': SimpleNamespace(RESULTS={}, vehicle_command=MagicMock()),
               'tvc_control.ros.px4_status': SimpleNamespace(px4_qos=MagicMock())}
    spec = importlib.util.spec_from_file_location('station_telemetry_test',
        ROOT / 'src/tvc_control/tvc_control/ros/telemetry_stream.py')
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


class HoldRosRouting(unittest.TestCase):
    def test_stdin_routes_exact_commands_to_hold_topic_without_arm_or_stop(self):
        module = telemetry_module()
        node = module.TelemetryStream()
        for text in ('position_hold_on', 'position_hold_off', 'position_hold_on extra', 'position_hold_toggle'):
            node.on_line(text)
        publisher = node.publishers['/tvc/position_hold']
        self.assertEqual([call.args[0].data for call in publisher.publish.call_args_list], ['on', 'off'])
        node.stop_pub.publish.assert_not_called()
        node.arm_pub.publish.assert_not_called()

    def test_debug_fields_reach_json_and_missing_old_fields_remain_unavailable(self):
        module = telemetry_module()
        message = SimpleNamespace(phase='fly', note='', attitude_deg=[0, 0, 0], error_deg=[0, 0, 0],
            rate_dps=[0, 0, 0], rate_target_dps=[0, 0, 0], tilt_deg=0, height_m=.7,
            height_target_m=0, climb_mps=0, thrust_n=15, hold_integrators=False, dt_s=.01,
            state_age_s=.001, compute_s=.0001)
        old = module.debug_dict(message)
        self.assertEqual(old['position_hold_state'], 'unavailable')
        self.assertIsNone(old['position_error_x_m'])
        fields = dict(position_hold_state='on', position_hold_reason='', position_hold_enabled=True,
                      position_hold_ready=True, position_error_x_m=.125,
                      position_error_y_m=-.25, position_reference_x_m=2., position_reference_y_m=3.)
        vars(message).update(fields)
        node = module.TelemetryStream()
        node.latest['ctl'] = module.debug_dict(message)
        with patch.object(module.sys, 'stdout', new=io.StringIO()) as output:
            node.emit()
            frame = json.loads(output.getvalue())
        self.assertEqual({key: frame['ctl'][key] for key in fields}, fields)
        # A missing controller callback must not re-emit cached READY/ON as new status.
        self.assertNotIn('ctl', node.latest)


class HoldBrowserState(unittest.TestCase):
    @unittest.skipUnless(shutil.which('node'), 'Node is needed for the browser-state test')
    def test_readiness_missing_fields_stale_status_and_transport_ack(self):
        script = (ROOT / 'ground_station/web/main.js').read_text(encoding='utf-8')
        start = script.index('function positionHoldStatus()')
        end = script.index("$('position-hold-on').addEventListener", start)
        helpers = script[script.index('const streamsTelemetry ='):script.index('const piFresh =')]
        helpers += script[script.index('const commandClient ='):start]
        # Run the actual two UI functions with minimal DOM/network stand-ins.
        test = r'''
const assert = require('node:assert/strict');
const nodes = new Map();
const $ = id => { if (!nodes.has(id)) nodes.set(id, {setAttribute(k,v){this[k]=v;}}); return nodes.get(id); };
let stationOnline = true, telemetryFresh = true;
const now = () => 100, piFresh = () => telemetryFresh;
const num = (x,d) => Number.isFinite(x) ? x.toFixed(d) : '--';
const sgn = num;
const setText = (id,text) => $(id).textContent = text;
const setStatus = (id,text,kind) => Object.assign($(id),{textContent:text,kind});
const logEvent = () => {}, slowUpdate = () => positionHoldStatus();
let hello = {sources:['pi'], can_position_hold:true}, piLink = {state:'live',t:7};
let controlAt = 100, runBusy = false, piPoweroffUntil = 0;
let pi = {ctl:{position_hold_state:'ready',position_hold_ready:true,position_hold_enabled:false}};
let sent = null;
const fetch = async (path,options) => { sent={path,options}; return {ok:true,json:async()=>({sent:true,reason:'requested'})}; };
'''
        test += helpers + script[start:end]
        test += r'''
(async () => {
  positionHoldStatus();
  assert.equal($('position-hold-on').disabled,false);
  await positionHoldRequest('on');
  assert.equal(sent.path,'position-hold/on');
  assert.equal(sent.options.headers['X-TVC-Link'],'7');
  assert.equal(pi.ctl.position_hold_state,'ready');
  assert.equal($('position-hold-state').textContent,'READY');
  assert.equal($('position-hold-on')['aria-pressed'],'false');
  pi.ctl={position_hold_state:'unavailable',position_hold_reason:'navigation is stale'};
  positionHoldStatus();
  assert.equal($('position-hold-state').textContent,'UNAVAILABLE');
  assert.equal($('position-hold-on').disabled,false);
  pi.ctl={position_hold_state:'on',position_hold_enabled:true};
  positionHoldStatus();
  assert.equal($('position-hold-on')['aria-pressed'],'true');
  assert.equal($('position-hold-state').textContent,'ON');
  pi.ctl={position_hold_state:'suspended',position_hold_enabled:true,
    position_hold_reason:'navigation is stale; waiting to resume'};
  positionHoldStatus();
  assert.equal($('position-hold-state').textContent,'ON · WAIT');
  assert.equal($('position-hold-state').kind,'warn');
  assert.equal($('position-hold-on')['aria-pressed'],'true');
  assert.equal($('position-hold-on').disabled,false);
  assert.equal($('position-hold-off').disabled,false);
  assert.equal($('position-hold-reason').textContent,pi.ctl.position_hold_reason);
  pi.ctl={position_hold_state:'on',position_hold_enabled:true};
  positionHoldStatus();
  assert.equal($('position-hold-state').textContent,'ON');
  controlAt=98;
  positionHoldStatus();
  assert.equal($('position-hold-state').textContent,'STATUS STALE');
  assert.equal($('position-hold-on').disabled,false);
  assert.equal($('position-hold-off').disabled,false);
  controlAt=100; pi.ctl={};
  positionHoldStatus();
  assert.equal($('position-hold-state').textContent,'UNAVAILABLE');
  assert.equal($('position-hold-on').disabled,false);
  assert.equal($('position-hold-off')['aria-pressed'],'false');
  telemetryFresh=false; runBusy=true; piPoweroffUntil=200; piLink.state='unverified';
  positionHoldStatus();
  assert.equal($('position-hold-on').disabled,false);
  assert.equal($('position-hold-off').disabled,false);
  stationOnline=false;
  positionHoldStatus();
  assert.equal($('position-hold-on').disabled,true);
  stationOnline=true;
  piLink={state:'connecting',t:8};
  positionHoldStatus();
  assert.equal($('position-hold-off').disabled,true);
})().catch(error=>{console.error(error); process.exitCode=1;});
'''
        result = subprocess.run(['node', '-e', test], capture_output=True, text=True, encoding='utf-8', timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == '__main__':
    unittest.main()
