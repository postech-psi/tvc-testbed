"""Pi network switching is delayed, single-owner and rolls back without SSH."""
import json
import subprocess
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from tools.pi import network_mode as n


HOTSPOT = dict(mode='hotspot', addresses=['10.42.0.1'], available=True)
CAMPUS = dict(mode='campus', addresses=['172.27.79.151'], available=True)
DOWN = dict(mode='disconnected', addresses=[], available=True)


@pytest.fixture
def isolated(tmp_path, monkeypatch):
    monkeypatch.setattr(n, 'STATE_PATH', tmp_path / 'state.json')
    monkeypatch.setattr(n, 'LOCK_PATH', tmp_path / 'transition.lock')
    monkeypatch.setattr(n, '_root', lambda: True)
    monkeypatch.setattr(n, 'device_status', Mock(return_value=HOTSPOT))
    run = Mock(return_value=SimpleNamespace(stdout=''))
    monkeypatch.setattr(n.subprocess, 'run', run)
    return run


def test_request_acknowledges_before_detached_worker_and_rejects_duplicate(isolated):
    result = n.request('campus')
    assert result['accepted'] and result['state'] == 'pending'
    assert result['mode'] == 'hotspot' and result['requested_mode'] == 'campus'
    args = isolated.call_args.args[0]
    assert args[0] == '/usr/bin/systemd-run'
    assert '--on-active=2s' in args and '--property=TimeoutStartSec=75s' in args
    assert args[-4:] == [n.HELPER, 'apply', 'campus', result['transition_id']]
    assert all('nmcli' not in arg for arg in args)
    assert not n.request('hotspot')['accepted']
    assert isolated.call_count == 1
    assert n.read_record()['transition_id'] == result['transition_id']


@pytest.mark.parametrize('mode', ['wifi', 'campus; reboot', '', 'postech', '../hotspot'])
def test_unknown_mode_cannot_schedule_or_change_network(isolated, mode):
    assert not n.request(mode)['accepted']
    assert not n.apply(mode, 'a' * 32)['accepted']
    isolated.assert_not_called()
    assert not n.STATE_PATH.exists()


def test_actual_lock_rejects_overlapping_request_without_overwriting_state(isolated):
    with n.transition_lock():
        result = n.request('campus')
    assert not result['accepted'] and 'running' in result['reason']
    isolated.assert_not_called()
    assert not n.STATE_PATH.exists()


def test_worker_requires_live_matching_request_then_records_actual_mode(isolated, monkeypatch):
    request = n.request('campus')
    activate = Mock(return_value=True)
    monkeypatch.setattr(n, 'activate', activate)
    assert not n.apply('campus', 'b' * 32)['accepted']
    activate.assert_not_called()
    monkeypatch.setattr(n, 'device_status', lambda: CAMPUS)
    result = n.apply('campus', request['transition_id'])
    assert result['accepted'] and result['state'] == 'complete'
    assert result['mode'] == 'campus' and result['addresses'] == CAMPUS['addresses']
    record = json.loads(n.STATE_PATH.read_text())
    assert record['mode'] == 'campus' and record['addresses'] == CAMPUS['addresses']
    assert record['updated_s'] > 0
    assert not n.apply('campus', request['transition_id'])['accepted']
    activate.assert_called_once_with('campus')


@pytest.mark.parametrize('restored', [True, False])
def test_campus_failure_attempts_hotspot_rollback(isolated, monkeypatch, restored):
    request = n.request('campus')
    activate = Mock(side_effect=[False, restored])
    monkeypatch.setattr(n, 'activate', activate)
    monkeypatch.setattr(n, 'device_status', lambda: HOTSPOT if restored else DOWN)
    result = n.apply('campus', request['transition_id'])
    assert [call.args[0] for call in activate.call_args_list] == ['campus', 'hotspot']
    assert not result['accepted'] and result['state'] == 'failed'
    assert result['mode'] == ('hotspot' if restored else 'disconnected')
    assert ('restored' if restored else 'restore failed') in result['reason']


def test_activation_timeout_is_bounded_and_raw_error_never_reaches_output(isolated, capsys):
    isolated.side_effect = subprocess.TimeoutExpired('nmcli', 30, output='private-data')
    assert not n.activate('campus')
    args, kwargs = isolated.call_args
    assert args[0] == ['/usr/bin/nmcli', '--wait', '30', 'connection', 'up', 'id', 'postech', 'ifname', 'wlan0']
    assert kwargs['timeout'] == 30 and kwargs['stdin'] == subprocess.DEVNULL
    assert 'private-data' not in ''.join(capsys.readouterr())


def test_schedule_failure_and_expired_request_never_activate(isolated, monkeypatch):
    isolated.side_effect = subprocess.CalledProcessError(1, 'systemd-run', stderr='private-data')
    request = n.request('campus')
    assert not request['accepted'] and request['state'] == 'failed'
    assert 'private-data' not in json.dumps(request)
    record = n.read_record()
    record.update(state='pending', expires_monotonic=0)
    n.write_record(record)
    activate = Mock()
    monkeypatch.setattr(n, 'activate', activate)
    assert not n.apply('campus', request['transition_id'])['accepted']
    assert n.status()['state'] == 'failed'
    activate.assert_not_called()


def test_status_reads_current_wlan_without_prior_state_or_root(tmp_path, monkeypatch):
    monkeypatch.setattr(n, 'STATE_PATH', tmp_path / 'missing.json')
    monkeypatch.setattr(n, '_root', lambda: False)
    output = ('GENERAL.STATE:100 (connected)\nGENERAL.CONNECTION:postech\n'
              'IP4.ADDRESS[1]:172.27.79.151/21\nIP4.ADDRESS[2]:172.27.79.151/21\n'
              'IP4.ADDRESS[3]:garbage\nIP4.ADDRESS[4]:127.0.0.1/8\n')
    run = Mock(return_value=SimpleNamespace(stdout=output))
    monkeypatch.setattr(n.subprocess, 'run', run)
    result = n.status()
    assert result['mode'] == 'campus' and result['addresses'] == ['172.27.79.151']
    assert result['state'] == 'idle' and result['requested_mode'] is None
    assert run.call_args.args[0][-3:] == ['device', 'show', 'wlan0']
    run.return_value.stdout = 'GENERAL.STATE:30 (disconnected)\nIP4.ADDRESS[1]:10.42.0.1/24\n'
    assert n.status()['addresses'] == []
    assert n.status()['mode'] == 'disconnected'


def test_already_connected_and_non_root_requests_never_schedule(isolated, monkeypatch):
    assert n.request('hotspot')['state'] == 'complete'
    isolated.assert_not_called()
    monkeypatch.setattr(n, '_root', lambda: False)
    assert not n.request('campus')['accepted']
    isolated.assert_not_called()
