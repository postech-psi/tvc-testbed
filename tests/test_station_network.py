"""Network-mode RPC, disarmed guards and address recovery without any hardware calls."""
import json
import queue
import subprocess
import threading
import time
import urllib.error
import urllib.request
from unittest.mock import patch

import pytest

from ground_station import sources, station
from ground_station.runs import RunControl


def status(**changes):
    return dict(dict(available=True, mode='hotspot', addresses=['10.42.0.1'], state='idle',
                     reason='', requested_mode=None, transition_id=''), **changes)


@pytest.fixture
def setup(tmp_path):
    source = sources.PiSource(queue.Queue(), 'test-pi', discovery_hostname='test.local',
                              candidate_aliases=(), cache_path=tmp_path / 'addresses.json')
    source._status('missing', 'No controller run')
    source._set_network(status(), time.monotonic())
    hub = station.Hub(queue.Queue())
    hub.radio = dict(armed=False, heartbeat_t=time.time())
    hub.radio_at = time.monotonic()
    runs = RunControl(source)
    return source, hub, runs


def request(setup, **changes):
    source, hub, runs = setup
    return runs.request('network', dict(dict(mode='campus', link=source.link['t']), **changes), hub)


def pending():
    return status(accepted=True, state='pending', requested_mode='campus', transition_id='request-1')


def test_no_run_radio_disarm_sends_only_network_helper_and_waits_for_actual_mode(setup):
    source, _, runs = setup
    with patch.object(runs, 'remote', return_value=subprocess.CompletedProcess('', 0, stdout=json.dumps(pending()))) as remote:
        answer = request(setup)
    assert answer['sent']
    remote.assert_called_once_with('sudo -n /usr/local/sbin/tvc-network-mode request campus', 8)
    assert source.network_snapshot()['mode'] == 'hotspot'
    assert source.network_pending()
    assert source.process is None


@pytest.mark.parametrize('failure', ['armed', 'unknown', 'stale_radio', 'cached_ap', 'old_token',
                                     'stale_network', 'unavailable', 'shutdown', 'locked', 'pending'])
def test_server_refuses_unqualified_network_request(setup, failure):
    source, hub, runs = setup
    options = {}
    if failure == 'armed':
        hub.radio['armed'] = True
    elif failure == 'unknown':
        hub.radio = None
    elif failure == 'stale_radio':
        hub.radio['heartbeat_t'] -= 3
    elif failure == 'cached_ap':
        hub.radio = None
        hub.autopilot = dict(armed=False, state_age_ms=0)
        hub.autopilot_at = time.monotonic()
    elif failure == 'old_token':
        options['link'] = source.link['t'] - 1
    elif failure == 'stale_network':
        source.network['updated_t'] -= 16
    elif failure == 'unavailable':
        source._set_network(status(available=False), time.monotonic())
    elif failure == 'shutdown':
        runs.poweroff_until = time.monotonic() + 10
    elif failure == 'locked':
        runs.lock.acquire()
    else:
        source.begin_network_request('campus', time.monotonic())
    try:
        if failure in ('unknown', 'stale_radio', 'cached_ap'):
            with patch.object(source, 'discover', return_value=[]), patch.object(
                    runs, 'remote', side_effect=subprocess.CalledProcessError(
                        1, 'check', stderr='Require a live, disarmed Pixhawk')) as remote:
                assert not request(setup, **options)['sent']
            assert remote.call_count == 1
            assert 'tvc-network-status-check' in remote.call_args.args[0]
            assert 'tvc-network-mode request' not in remote.call_args.args[0]
        else:
            with patch.object(runs, 'remote') as remote:
                assert not request(setup, **options)['sent']
            remote.assert_not_called()
    finally:
        if failure == 'locked':
            runs.lock.release()


def test_bridge_receive_age_does_not_certify_cached_px4_status_and_armed_radio_vetoes(setup):
    _, hub, _ = setup
    hub.radio = None
    hub.autopilot = dict(armed=False, received_age_ms=10, state_age_ms=10)
    hub.autopilot_at = time.monotonic()
    assert not hub.network_disarmed()[0]
    hub.autopilot['received_age_ms'] = 501
    assert not hub.network_disarmed()[0]
    hub.autopilot['received_age_ms'] = 10
    hub.radio = dict(armed=True, heartbeat_t=time.time())
    hub.radio_at = time.monotonic()
    assert not hub.network_disarmed()[0]


def test_lost_ack_keeps_pending_and_blocks_arm_and_run_until_fresh_status(setup):
    source, hub, runs = setup
    with patch.object(runs, 'remote', side_effect=subprocess.TimeoutExpired('ssh', 8)):
        assert not request(setup)['sent']
    assert source.network_pending()
    assert not runs.request('start', {}, hub)['sent']
    assert source.network_snapshot()['mode'] == 'hotspot'
    source._set_network(status(mode='campus', addresses=['192.0.2.44'], state='complete'), time.monotonic())
    assert not source.network_pending()


def test_poll_started_during_request_cannot_clear_pending_after_ack(setup):
    source, _, _ = setup
    with patch.object(sources.time, 'monotonic', return_value=100.0) as clock:
        source.begin_network_request('campus', 100.0)
        assert not source._set_network(status(), 101.0)
        clock.return_value = 103.0
        source.network_requested(pending(), 100.0)
        source.network_request_finished()
        assert not source._set_network(status(), 101.0)
        assert source.network_pending()
        clock.return_value = 104.0
        assert source._set_network(status(mode='campus', state='complete'), 104.0)
        assert not source.network_pending()


def test_pending_timeout_reports_failure_instead_of_leaving_stale_pending_ui(setup):
    source, _, _ = setup
    with patch.object(sources.time, 'monotonic', return_value=100.0) as clock:
        source.begin_network_request('campus', 100.0)
        clock.return_value = 194.9
        assert source.network_pending()
        clock.return_value = 195.0
        snapshot = source.network_snapshot()
    assert not snapshot['pending']
    assert not snapshot['available']
    assert snapshot['state'] == 'failed'
    assert 'timed out' in snapshot['reason']


def test_current_wlan_addresses_are_cached_without_secrets_and_reverified(setup):
    source, _, _ = setup
    source._set_network(status(mode='campus', addresses=['192.0.2.44']), time.monotonic())
    cached = json.loads(source.cache_path.read_text())
    assert cached == dict(schema_version=1, addresses=['192.0.2.44', '10.42.0.1'])
    source._host_key_alias = 'trusted-original-pi'
    with patch.object(sources, 'discover_addresses', side_effect=OSError('multicast blocked')), \
            patch.object(source, '_inventory', return_value=[]) as inventory:
        assert source._recover_endpoint()
    assert 'HostName=192.0.2.44' in inventory.call_args.args[0]
    assert 'HostKeyAlias=trusted-original-pi' in inventory.call_args.args[0]
    assert 'StrictHostKeyChecking=yes' in inventory.call_args.args[0]


def test_configured_alias_candidates_are_retried_without_mdns_and_with_same_identity(setup):
    source, _, _ = setup
    source._known_addresses = []
    source.candidate_aliases = ('hotspot-alias', 'campus-alias')
    source._host_key_alias = 'trusted-original-pi'
    with patch.object(source, '_ssh_config', side_effect=[dict(hostname='10.42.0.1'), dict(hostname='192.0.2.44')]), \
            patch.object(sources, 'discover_addresses', return_value=[]), \
            patch.object(source, '_inventory', side_effect=[subprocess.TimeoutExpired('ssh', 8), []]) as inventory:
        assert source._recover_endpoint()
    assert len(inventory.call_args_list) == 2
    assert all('HostKeyAlias=trusted-original-pi' in call.args[0] for call in inventory.call_args_list)
    assert source.endpoint == '192.0.2.44'


def test_http_origin_intent_and_body_guards(setup):
    source, _, _ = setup
    server, _ = station.serve(source.frames, [source], 'test', port=0)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    url = 'http://127.0.0.1:%d' % server.server_address[1]
    try:
        with patch.object(RunControl, 'request', return_value=dict(sent=False, reason='Guarded')) as operation:
            with pytest.raises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(urllib.request.Request(url + '/network/mode', b'{"mode":"campus"}'), timeout=2)
            assert error.value.code == 403
            operation.assert_not_called()
            headers = {'Origin': url, 'X-TVC-Intent': 'network_mode', 'X-TVC-Link': str(source.link['t'])}
            with pytest.raises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(urllib.request.Request(url + '/network/mode', b'{"mode":"shell"}', headers), timeout=2)
            assert error.value.code == 400
            with urllib.request.urlopen(urllib.request.Request(url + '/network/mode', b'{"mode":"campus"}', headers), timeout=2) as reply:
                assert not json.load(reply)['sent']
            assert operation.call_args.args[0] == 'network'
            assert operation.call_args.args[1] == dict(mode='campus', link=str(source.link['t']))
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


@pytest.mark.parametrize('active', [[], [('abc123', 'existing-run', 'vehicle.launch.py')]])
def test_missing_radio_checks_dds_before_network_switch(setup, active):
    source, hub, runs = setup
    hub.radio = None
    replies = [subprocess.CompletedProcess('', 0, stdout='armed: False'),
               subprocess.CompletedProcess('', 0, stdout=json.dumps(pending()))]
    with patch.object(source, 'discover', return_value=active), patch.object(
            runs, 'remote', side_effect=replies) as remote:
        assert request(setup)['sent']
    check = remote.call_args_list[0].args[0]
    assert 'ARMING_STATE_DISARMED' in check
    assert 'vehicle.launch.py' not in check
    assert ('docker exec abc123' in check) == bool(active)
    assert remote.call_args_list[1].args == (
        'sudo -n /usr/local/sbin/tvc-network-mode request campus', 8)


def test_new_armed_report_during_dds_check_vetoes_switch(setup):
    source, hub, runs = setup
    hub.radio = None
    def checked(*_):
        hub.radio = dict(armed=True, heartbeat_t=time.time())
        hub.radio_at = time.monotonic()
        return subprocess.CompletedProcess('', 0, stdout='armed: False')
    with patch.object(source, 'discover', return_value=[]), patch.object(
            runs, 'remote', side_effect=checked) as remote:
        assert not request(setup)['sent']
    assert remote.call_count == 1
