"""Run preparation from the station, with every hardware operation mocked."""
import json
from pathlib import Path
import queue
import shlex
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
sys.path.insert(0, str(ROOT))
from ground_station import sources, station
from ground_station.runs import DISARMED_CHECK, RunControl

TARGET = ('a' * 64, 'tvc-station-run', '73')


class RunOperations(unittest.TestCase):
    def setUp(self):
        self.source = sources.PiSource(queue.Queue(), 'test-pi')
        self.runs = RunControl(self.source)
        self.hub = station.Hub(queue.Queue())
        self.options = dict(preset='bench', gains='sim_tuned', clear=True,
                            transmitter=True, props_off=True)

    def request(self, action, options=None):
        return self.runs.request(action, self.options if options is None else options, self.hub)

    def test_invalid_choices_never_reach_the_pi(self):
        # 2026-11-29: no checklist confirmations; malformed choices are still refused locally.
        variants = [dict(self.options, gains='fast; arm'), dict(self.options, preset='unknown'),
                    dict(self.options, attitude_controller='indi; arm'),
                    dict(self.options, attitude_controller=['indi'])]
        with patch.object(self.source, 'discover') as discover, patch.object(self.runs, 'remote') as remote:
            for options in variants:
                with self.subTest(options=options):
                    self.assertFalse(self.request('start', options)['sent'])
            discover.assert_not_called()
            remote.assert_not_called()

    def test_start_needs_no_checklist_confirmations(self):
        options = dict(preset='pilot', gains='sim_tuned')
        with patch.object(self.source, 'discover', return_value=[TARGET]) as discover,                 patch.object(self.runs, 'remote') as remote:
            answer = self.request('start', options)
            discover.assert_called()          # it got past the removed checklist to the run check
            self.assertIn('already exists', answer['reason'])
            remote.assert_not_called()

    def test_never_starts_a_second_controller_and_respects_a_pin(self):
        with patch.object(self.source, 'discover', return_value=[TARGET]), \
                patch.object(self.runs, 'remote') as remote:
            self.assertFalse(self.request('start')['sent'])
            remote.assert_not_called()
        self.source.container = 'old-run'
        with patch.object(self.source, 'discover') as discover:
            self.assertFalse(self.request('start')['sent'])
            discover.assert_not_called()

    def test_new_run_is_disarmed_checked_and_persistent_without_arm_or_mode_commands(self):
        for preset, enabled, limit in [('bench', 'false', '0.2'), ('pilot', 'true', '1.0')]:
            with self.subTest(preset=preset), \
                    patch.object(self.source, 'discover', side_effect=[[], [TARGET]]), \
                    patch.object(self.runs, 'remote') as remote:
                answer = self.request('start', dict(self.options, preset=preset,
                                                   stage0=True, authorized=True,
                                                   attitude_controller='lqr_eso'))
                self.assertTrue(answer['sent'], answer)
                command, timeout = remote.call_args.args
                self.assertIn('vcgencmd get_throttled', command)
                self.assertIn('docker compose run --detach --rm --name tvc-station-run', command)
                inner = shlex.split(command)[-1]
                self.assertIn('ARMING_STATE_DISARMED', inner)
                self.assertIn('motors_enabled:=' + enabled, inner)
                self.assertIn('motor_limit:=' + limit, inner)
                self.assertIn('vertical:=stick', inner)
                self.assertIn('attitude_controller:=lqr_eso', inner)
                self.assertIn('gains:=sim_tuned', inner)
                self.assertNotIn('action:=arm', inner)
                self.assertNotIn('action:=offboard', inner)

    def test_advertised_controllers_match_the_vehicle(self):
        sys.path.insert(0, str(ROOT / 'src/tvc_control'))
        from tvc_control.control.attitude_candidates import CONTROLLER_NAMES

        offered = tuple(self.runs.choices()['attitude_controllers'])
        self.assertTrue(offered and set(offered) <= set(CONTROLLER_NAMES))

    def test_launch_precheck_requires_a_received_disarmed_status(self):
        for state in (None, 0, 1, 2):
            with self.subTest(state=state):
                collector = MagicMock()
                collector.collect.return_value = ({} if state is None else
                                                   dict(status=SimpleNamespace(arming_state=state)))
                collector.report.return_value = []
                modules = {'rclpy': MagicMock(), 'rclpy.node': MagicMock(),
                           'px4_msgs': MagicMock(),
                           'px4_msgs.msg': SimpleNamespace(VehicleStatus=SimpleNamespace(
                               ARMING_STATE_DISARMED=1)),
                           'tvc_control.ros.px4_status': collector}
                with patch.dict(sys.modules, modules):
                    if state == 1:
                        exec(DISARMED_CHECK, {})
                    else:
                        with self.assertRaises(SystemExit):
                            exec(DISARMED_CHECK, {})

    def prepare_live(self):
        self.source.target = TARGET
        self.source._status('live', 'Connected', TARGET[1])
        self.hub.autopilot = dict(armed=False)
        self.hub.autopilot_at = time.monotonic()
        return dict(link=self.source.link['t'])

    def test_offboard_uses_current_container_and_reports_px4_denial(self):
        options = self.prepare_live()
        with patch.object(self.source, 'discover', return_value=[TARGET]), \
                patch.object(self.runs, 'remote', return_value=subprocess.CompletedProcess(
                    '', 0, stdout="offboard: answer ['denied'], now DISARMED")) as remote:
            self.assertFalse(self.request('offboard', options)['sent'])
            command = remote.call_args.args[0]
            self.assertIn('docker exec ' + TARGET[0], command)
            self.assertIn('action:=offboard', command)
            self.assertNotIn('compose run', command)
        with patch.object(self.source, 'discover', return_value=[TARGET]), \
                patch.object(self.runs, 'remote', return_value=subprocess.CompletedProcess(
                    '', 0, stdout="offboard: answer ['accepted'], now DISARMED")):
            self.assertTrue(self.request('offboard', options)['sent'])

    def test_mode_and_end_refuse_known_armed_and_replaced_runs(self):
        options = self.prepare_live()
        with patch.object(self.source, 'discover', return_value=[TARGET]), \
                patch.object(self.runs, 'remote') as remote:
            self.hub.autopilot_at = time.monotonic()
            self.hub.autopilot['armed'] = True
            for action in ('offboard', 'end'):
                self.assertFalse(self.request(action, options)['sent'])
            self.hub.autopilot['armed'] = False
            for action in ('offboard', 'end'):
                self.assertFalse(self.request(action, dict(link=options['link'] - 1))['sent'])
            remote.assert_not_called()

    def test_end_sends_sigint_to_the_identified_disarmed_run(self):
        options = self.prepare_live()
        with patch.object(self.source, 'discover', return_value=[TARGET]), \
                patch.object(self.runs, 'remote') as remote:
            self.assertFalse(self.request('end', options)['sent'])
            remote.assert_not_called()
            self.assertTrue(self.request('end', dict(options, confirmed=True))['sent'])
            self.assertEqual(remote.call_count, 1)
            self.assertIn('ARMING_STATE_DISARMED', remote.call_args.args[0])
            self.assertTrue(remote.call_args.args[0].endswith(' && docker kill --signal=SIGINT ' + TARGET[0]))
            self.assertEqual(self.source.select([TARGET])[1], 'closing')

    def test_stale_display_uses_live_disarm_check_and_failed_check_restores_bound_run(self):
        for action in ('offboard', 'end'):
            options = self.prepare_live()
            self.hub.autopilot_at -= 5
            with patch.object(self.source, 'discover', return_value=[TARGET]), patch.object(
                    self.runs, 'remote', side_effect=subprocess.CalledProcessError(
                        1, 'check', stderr='Run withheld: require a live, disarmed Pixhawk')) as remote:
                result = self.request(action, dict(options, confirmed=True))
            self.assertFalse(result['sent'])
            self.assertIn('ARMING_STATE_DISARMED', remote.call_args.args[0])
            self.assertIsNone(self.source.ending)
        for action in ('offboard', 'end'):
            options = self.prepare_live()
            self.hub.autopilot_at -= 5
            with patch.object(self.source, 'discover', return_value=[TARGET]), patch.object(
                    self.runs, 'remote', return_value=subprocess.CompletedProcess(
                        '', 0, stdout="offboard: answer ['accepted']")):
                self.assertTrue(self.request(action, dict(options, confirmed=True))['sent'])
            self.source.ending = None

    def test_failed_close_clears_ending_even_if_stream_exits_during_check(self):
        options = self.prepare_live()

        def lost_stream(*_):
            self.source.target = None
            raise subprocess.CalledProcessError(1, 'check', stderr='DDS check unavailable')

        with patch.object(self.source, 'discover', return_value=[TARGET]), patch.object(
                self.runs, 'remote', side_effect=lost_stream):
            self.assertFalse(self.request('end', dict(options, confirmed=True))['sent'])
        self.assertIsNone(self.source.ending)
        self.assertEqual(self.source.select([TARGET])[0], TARGET)

    def test_busy_request_and_failed_launch_are_visible(self):
        with self.runs.lock:
            self.assertFalse(self.request('start')['sent'])
        with patch.object(self.source, 'discover', return_value=[]), \
                patch.object(self.runs, 'remote', side_effect=subprocess.CalledProcessError(
                    1, 'ssh', stderr='Docker name is already in use')):
            self.assertIn('already in use', self.request('start')['reason'])

    def test_poweroff_requires_confirmation_and_rechecks_disarmed_without_a_run(self):
        with patch.object(self.source, 'discover', return_value=[]), \
                patch.object(self.runs, 'remote') as remote, \
                patch.object(self.hub, 'stop_recording') as close_recording:
            self.assertFalse(self.request('poweroff', {})['sent'])
            remote.assert_not_called()
            answer = self.request('poweroff', dict(confirmed=True))
            self.assertTrue(answer['sent'], answer)
            commands = [call.args[0] for call in remote.call_args_list]
            self.assertEqual(len(commands), 2)
            self.assertIn('ARMING_STATE_DISARMED', commands[0])
            self.assertIn('systemd-run', commands[1])
            self.assertIn('--on-active=2s', commands[1])
            close_recording.assert_called_once()
            self.assertGreater(self.runs.choices()['poweroff_wait_s'], 0)
            self.assertFalse(self.request('start')['sent'])
            self.assertEqual(remote.call_count, 2)

    def test_poweroff_closes_and_waits_for_the_identified_run_before_shutdown(self):
        options = self.prepare_live()
        with patch.object(self.source, 'discover', side_effect=[[TARGET], [TARGET], [], []]), \
                patch.object(self.runs, 'remote', return_value=subprocess.CompletedProcess(
                    '', 0, stdout='0\n')) as remote:
            answer = self.request('poweroff', dict(options, confirmed=True))
            self.assertTrue(answer['sent'], answer)
            commands = [call.args[0] for call in remote.call_args_list]
            self.assertIn('ARMING_STATE_DISARMED', commands[0])
            self.assertTrue(commands[0].endswith(' && docker kill --signal=SIGINT ' + TARGET[0]))
            self.assertEqual(commands[1], 'docker wait ' + TARGET[0])
            self.assertIn('ARMING_STATE_DISARMED', commands[2])
            self.assertIn('systemd-run', commands[3])

    def test_poweroff_withholds_shutdown_on_armed_stale_or_changed_runs(self):
        options = self.prepare_live()
        with patch.object(self.runs, 'remote') as remote:
            with patch.object(self.source, 'discover', return_value=[TARGET]):
                self.hub.autopilot['armed'] = True
                self.assertFalse(self.request('poweroff', dict(options, confirmed=True))['sent'])
                self.hub.autopilot['armed'] = False
                self.hub.autopilot_at -= 1
                self.assertFalse(self.request('poweroff', dict(options, confirmed=True))['sent'])
            with patch.object(self.source, 'discover', side_effect=[[], [TARGET]]):
                self.assertFalse(self.request('poweroff', dict(confirmed=True))['sent'])
            self.assertTrue(all('systemd-run' not in c.args[0] for c in remote.call_args_list))

    def test_poweroff_never_follows_a_failed_or_timed_out_run_closure(self):
        for failure in (subprocess.TimeoutExpired('docker wait', 30),
                        subprocess.CalledProcessError(1, 'docker wait', stderr='Permission denied')):
            with self.subTest(failure=failure):
                self.prepare_live()
                with patch.object(self.source, 'discover', return_value=[TARGET]), \
                        patch.object(self.runs, 'remote', side_effect=[
                            subprocess.CompletedProcess('', 0), failure]) as remote:
                    self.assertFalse(self.request('poweroff', dict(
                        link=self.source.link['t'], confirmed=True))['sent'])
                    self.assertEqual(remote.call_count, 2)
                self.source.ending = None

    def test_nonzero_exit_warns_but_confirmed_exit_disarm_and_no_runs_allow_shutdown(self):
        options = self.prepare_live()
        replies = [subprocess.CompletedProcess('', 0), subprocess.CompletedProcess('', 0, stdout='137\n'),
                   subprocess.CompletedProcess('', 0), subprocess.CompletedProcess('', 0)]
        with patch.object(self.source, 'discover', side_effect=[[TARGET], [TARGET], [], []]), patch.object(
                self.runs, 'remote', side_effect=replies) as remote:
            result = self.request('poweroff', dict(options, confirmed=True))
        self.assertTrue(result['sent'], result)
        self.assertIn('status 137', result['reason'])
        commands = [call.args[0] for call in remote.call_args_list]
        self.assertIn('ARMING_STATE_DISARMED', commands[-2])
        self.assertIn('systemd-run', commands[-1])

    def test_poweroff_handles_an_auto_removed_container_but_not_an_unexpected_error(self):
        for message, expected in [('Error: No such container: ' + TARGET[0], True),
                                  ('Docker permission denied', False)]:
            with self.subTest(message=message):
                options = self.prepare_live()
                removed = subprocess.CalledProcessError(1, 'docker wait', stderr=message)
                with patch.object(self.source, 'discover', side_effect=[[TARGET], [TARGET], [], []]), \
                        patch.object(self.runs, 'remote', side_effect=[
                            subprocess.CompletedProcess('', 0), removed,
                            subprocess.CompletedProcess('', 0), subprocess.CompletedProcess('', 0)]) as remote:
                    self.assertEqual(self.request('poweroff', dict(options, confirmed=True))['sent'], expected)
                    self.assertEqual(remote.call_count, 4 if expected else 2)
                self.source.ending = None
                self.runs.poweroff_until = 0


class RunHttp(unittest.TestCase):
    def test_requires_local_origin_and_explicit_intent_before_start(self):
        source = sources.PiSource(queue.Queue(), 'test-pi')
        server, _ = station.serve(source.frames, [source], 'test', port=0)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        url = 'http://127.0.0.1:%d' % server.server_address[1]
        try:
            with patch.object(RunControl, 'request', return_value=dict(sent=True, reason='Started')) as request:
                body = json.dumps(dict(preset='bench')).encode()
                with self.assertRaises(urllib.error.HTTPError) as refused:
                    urllib.request.urlopen(urllib.request.Request(url + '/run/start', body), timeout=2)
                self.assertEqual(refused.exception.code, 403)
                request.assert_not_called()
                headers = {'Origin': url, 'X-TVC-Intent': 'start'}
                with urllib.request.urlopen(urllib.request.Request(
                        url + '/run/start', body, headers), timeout=2) as reply:
                    self.assertTrue(json.load(reply)['sent'])
                request.assert_called_once()
        finally:
            server.shutdown()
            server.server_close()
            worker.join()
