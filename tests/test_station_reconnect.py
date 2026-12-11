"""DHCP/link recovery verifies the existing Pi identity and never starts a vehicle run."""
import queue
import subprocess
import threading
import time
from unittest.mock import MagicMock, patch

import pytest

from ground_station import sources
from ground_station.runs import RunControl


TARGET = ('b' * 64, 'existing-run', '48')
INVENTORY = (f'TVC-CONTAINER {TARGET[0]} {TARGET[1]}\nPID CMD\n'
             '48 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch tvc_control vehicle.launch.py\n')


@pytest.fixture
def source(tmp_path):
    return sources.PiSource(queue.Queue(), 'test-pi', discovery_hostname='test-pi.local',
                            candidate_aliases=(), cache_path=tmp_path / 'addresses.json')


def result(stdout=''):
    return subprocess.CompletedProcess('ssh', 0, stdout=stdout, stderr='')


def offline():
    return subprocess.CalledProcessError(255, 'ssh', stderr='Connection timed out')


def test_healthy_configured_alias_needs_no_discovery(source):
    with patch.object(sources.subprocess, 'run', return_value=result()) as run, \
            patch.object(sources, 'discover_addresses') as search, \
            patch.object(source.changed, 'wait', side_effect=lambda *_: source.stopping.set()):
        source.produce()
    assert run.call_count == 2
    assert run.call_args_list[0].args[0] == [*source._original_ssh, sources.PI_INVENTORY]
    assert run.call_args_list[1].args[0] == [*source._original_ssh, sources.NETWORK_STATUS]
    assert 'StrictHostKeyChecking=yes' in source.ssh
    assert 'UpdateHostKeys=no' in source.ssh
    assert source.link['state'] == 'missing'
    search.assert_not_called()


def test_worker_finds_scoped_ipv6_and_only_attaches_existing_run(source):
    calls = []

    def remote(command, **kwargs):
        calls.append(command)
        if '-G' in command:
            return result('hostname 192.0.2.10\n')
        if 'HostName=fe80::1234%%51' in command:
            return result(INVENTORY)
        raise offline()

    real_attach = source._attach

    def attached(target):
        real_attach(target)
        source.stopping.set()

    process = MagicMock()
    process.poll.return_value = None
    with patch.object(sources.subprocess, 'run', side_effect=remote), \
            patch.object(sources, 'discover_addresses', return_value=['fe80::1234%51']) as search, \
            patch.object(sources.subprocess, 'Popen', return_value=process) as stream, \
            patch.object(threading.Thread, 'start'), patch.object(source, '_attach', side_effect=attached), \
            patch.object(source.changed, 'wait', return_value=False):
        source.produce()
    assert calls[0] == [*source._original_ssh, sources.PI_INVENTORY]
    search.assert_called_once_with('test-pi.local', timeout_s=5.0)
    assert 'HostKeyAlias=192.0.2.10' in source.ssh
    assert 'HostName=fe80::1234%%51' in source.ssh
    assert stream.call_args.args[0][:-1] == source.ssh
    assert 'docker exec -i ' + TARGET[0] in stream.call_args.args[0][-1]
    assert all('-G' in call or call[-1] in (sources.PI_INVENTORY, sources.NETWORK_STATUS) for call in calls)
    process.stdin.write.assert_not_called()  # no implicit ARM, mode or hold command


@pytest.mark.parametrize('failure', [
    subprocess.CalledProcessError(255, 'ssh', stderr='Host key verification failed'),
    subprocess.TimeoutExpired('ssh', 8),
    ValueError('invalid container ID in Pi process inventory'),
])
def test_unverified_candidate_cannot_replace_endpoint(source, failure):
    original = list(source.ssh)
    with patch.object(sources.subprocess, 'run', return_value=result('hostname 192.0.2.10\n')), \
            patch.object(sources, 'discover_addresses', return_value=['192.0.2.20']), \
            patch.object(source, '_inventory', side_effect=failure) as inventory:
        assert not source._recover_endpoint()
    assert source.ssh == original
    candidate = inventory.call_args.args[0]
    for option in ('StrictHostKeyChecking=yes', 'HostKeyAlias=192.0.2.10',
                   'CheckHostIP=no', 'UpdateHostKeys=no', 'VerifyHostKeyDNS=no'):
        assert option in candidate
    assert candidate[-2:] == ['--', 'test-pi']  # retain configured user, key and port
    assert source.process is None


def test_recovered_endpoint_is_shared_by_arm_stop_and_run_operations(source):
    source._status('disconnected', 'Old stream ended')
    old_token = source.link['t']
    with patch.object(sources.subprocess, 'run', side_effect=[
            result('hostname 192.0.2.10\nhostkeyalias trusted-pi\n'), result(INVENTORY)]), \
            patch.object(sources, 'discover_addresses', return_value=['192.0.2.20']):
        assert source._recover_endpoint()
    assert 'HostKeyAlias=trusted-pi' in source.ssh
    process = MagicMock()
    process.poll.return_value = None
    with patch.object(sources.subprocess, 'Popen', return_value=process) as stream, \
            patch.object(threading.Thread, 'start'):
        source._attach(TARGET)
    source._status('live', 'New stream', TARGET[1])
    assert source.link['t'] != old_token
    with patch.object(sources.subprocess, 'run', return_value=result(INVENTORY)) as remote:
        assert not source.send_arm(old_token)
        assert source.send_arm(source.link['t'])
        assert source.send('stop operator stop')
        RunControl(source).remote('test -d ~/tvc-testbed', 5)
    assert stream.call_args.args[0][:-1] == source.ssh
    assert all(call.args[0][:-1] == source.ssh for call in remote.call_args_list)
    assert [call.args[0] for call in process.stdin.write.call_args_list] == ['arm\n', 'stop operator stop\n']


def test_search_has_cooldown_and_reuses_original_trust_identity(source):
    with patch.object(sources.subprocess, 'run', return_value=result('hostname 192.0.2.10\n')) as config, \
            patch.object(sources, 'discover_addresses', return_value=[]) as search, \
            patch.object(sources.time, 'monotonic', return_value=100.0) as clock:
        assert not source._recover_endpoint()
        clock.return_value = 129.9
        assert not source._recover_endpoint()
        assert search.call_count == 1
        clock.return_value = 130.0
        assert not source._recover_endpoint()
    assert search.call_count == 2
    assert config.call_count == 1
    assert config.call_args.kwargs['timeout'] == 3


def test_live_stream_and_stop_are_preserved_without_any_search(source):
    process = MagicMock()
    process.poll.return_value = None
    source.process, source.target = process, TARGET
    source._status('live', 'Connected', TARGET[1])
    with patch.object(sources.subprocess, 'run') as remote, \
            patch.object(sources, 'discover_addresses') as search:
        assert not source._recover_endpoint()
        assert source.send('stop operator stop')
    remote.assert_not_called()
    search.assert_not_called()
    process.stdin.write.assert_called_once_with('stop operator stop\n')
    assert source.process is process


def test_operator_inventory_failure_does_not_initiate_discovery(source):
    with patch.object(sources.subprocess, 'run', side_effect=offline()), \
            patch.object(sources, 'discover_addresses') as search:
        with pytest.raises(subprocess.CalledProcessError):
            source.discover()
    search.assert_not_called()


def test_missing_original_trust_identity_prevents_candidate_connections(source):
    with patch.object(sources.subprocess, 'run', return_value=result('user test\n')), \
            patch.object(sources, 'discover_addresses') as search, \
            patch.object(source, '_inventory') as inventory:
        assert not source._recover_endpoint()
    search.assert_not_called()
    inventory.assert_not_called()


@pytest.mark.parametrize(('config', 'identity'), [
    ('hostname 192.0.2.10\nport 22\n', '192.0.2.10'),
    ('hostname 192.0.2.10\nport 2222\n', '[192.0.2.10]:2222'),
    ('hostname 2001:db8::10\nport 2222\n', '[2001:db8::10]:2222'),
    ('hostname 192.0.2.10\nport 2222\nhostkeyalias trusted-pi\n', 'trusted-pi'),
])
def test_original_known_host_identity_preserves_ports_and_explicit_aliases(source, config, identity):
    with patch.object(sources.subprocess, 'run', return_value=result(config)):
        assert source._trusted_host_key_alias() == identity
    candidate = source._candidate_ssh('192.0.2.20', identity)
    assert 'HostKeyAlias=' + identity in candidate


def test_docker_inventory_error_does_not_trigger_address_discovery(source):
    with patch.object(sources.subprocess, 'run', side_effect=subprocess.CalledProcessError(
            1, 'ssh', stderr='docker top failed')), patch.object(source, '_recover_endpoint') as recover, \
            patch.object(source.changed, 'wait', side_effect=lambda *_: source.stopping.set()):
        source.produce()
    recover.assert_not_called()


def test_original_alias_is_retried_before_mdns_after_a_fallback_fails(source):
    source._host_key_alias = '192.0.2.10'
    source.ssh = source._candidate_ssh('192.0.2.20', source._host_key_alias)
    with patch.object(source, '_inventory', return_value=[]) as inventory, \
            patch.object(sources, 'discover_addresses') as search:
        assert source._recover_endpoint()
    inventory.assert_called_once_with(source._original_ssh)
    search.assert_not_called()
    assert source.ssh == source._original_ssh


def test_failed_search_limits_authenticated_candidate_attempts(source):
    source._host_key_alias = '192.0.2.10'
    with patch.object(sources, 'discover_addresses', return_value=[f'192.0.2.{i}' for i in range(20, 30)]), \
            patch.object(source, '_inventory', side_effect=offline()) as inventory:
        assert not source._recover_endpoint()
    assert inventory.call_count == 4


def test_stream_appearing_during_discovery_prevents_endpoint_replacement(source):
    original = list(source.ssh)
    source._host_key_alias = '192.0.2.10'
    process = MagicMock()

    def connected(_):
        source.process = process
        return []

    with patch.object(sources, 'discover_addresses', return_value=['192.0.2.20']), \
            patch.object(source, '_inventory', side_effect=connected):
        assert not source._recover_endpoint()
    assert source.process is process
    assert source.ssh == original
