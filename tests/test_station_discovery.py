"""mDNS recovery is bounded, interface scoped and only yields untrusted Pi candidates."""
import ipaddress
import json
import socket
import struct
import subprocess
from types import SimpleNamespace as NS
from unittest.mock import patch

import pytest

from ground_station import discovery as d


def name(host='2026ugrp3.local'):
    return b''.join(bytes([len(label)]) + label.encode() for label in host.split('.')) + b'\0'


def record(address, owner=b'\xc0\x0c', ttl=120, record_class=0x8001):
    value = ipaddress.ip_address(address)
    return owner + struct.pack('!HHIH', 1 if value.version == 4 else 28,
                               record_class, ttl, len(value.packed)) + value.packed


def response(*records, host='2026ugrp3.local', flags=0x8400, ident=d.QUERY_ID):
    return (struct.pack('!6H', ident, flags, 1, len(records), 0, 0)
            + name(host) + struct.pack('!HH', 255, 1) + b''.join(records))


def test_compressed_a_aaaa_casefold_and_unrelated_owners():
    packet = response(record('192.168.2.2'), record('fe80::1234'),
                      record('172.27.1.3', owner=name('another.local')),
                      record('192.168.2.2'), host='2026UGRP3.LOCAL')
    assert d.parse_mdns_addresses(packet, '2026ugrp3.local.') == ['192.168.2.2', 'fe80::1234']
    assert d.parse_mdns_addresses(packet, 'another-pi.local') == []


def test_answer_in_additional_section_and_multicast_id_zero():
    packet = (struct.pack('!6H', 0, 0x8400, 0, 0, 0, 1)
              + record('169.254.168.182', owner=name()))
    assert d.parse_mdns_addresses(packet) == ['169.254.168.182']


@pytest.mark.parametrize('value', ['0.0.0.0', '127.0.0.1', '224.0.0.251', '255.255.255.255',
                                  '::', '::1', 'ff02::fb', '::ffff:127.0.0.1'])
def test_non_host_addresses_never_become_candidates(value):
    assert d.parse_mdns_addresses(response(record(value))) == []


@pytest.mark.parametrize('packet', [
    b'', b'\0' * 11, b'\0' * (d.MAX_PACKET + 1),
    response(record('192.168.2.2'), flags=0),
    response(record('192.168.2.2'), flags=0x8600),
    response(record('192.168.2.2'), flags=0x8403),
    response(record('192.168.2.2'), ident=17),
    response(record('192.168.2.2', ttl=0)),
    response(record('192.168.2.2', record_class=3)),
    # Truncated record, self-referencing pointer, pointer beyond the packet, invalid label.
    response(record('192.168.2.2'))[:-1],
    struct.pack('!6H', 0, 0x8400, 1, 0, 0, 0) + b'\xc0\x0c\0\0\0\0',
    struct.pack('!6H', 0, 0x8400, 1, 0, 0, 0) + b'\xff\xff\0\0\0\0',
    struct.pack('!6H', 0, 0x8400, 1, 0, 0, 0) + b'\x40\0\0\0\0',
    struct.pack('!6H', 0, 0x8400, 0, 65535, 0, 0),
    response(b'\xc0\x0c' + struct.pack('!HHIH', 1, 1, 120, 3) + b'abc'),
], ids=lambda packet: f'{len(packet)}bytes-{packet[:4].hex()}')
def test_malformed_unrelated_or_goodbye_packets_are_ignored(packet):
    assert d.parse_mdns_addresses(packet) == []


def test_a_good_record_is_not_returned_from_a_later_truncated_packet():
    assert d.parse_mdns_addresses(response(record('192.168.2.2'), record('fe80::1'))[:-3]) == []


@pytest.mark.parametrize('host', ['', 'example.com', '2026ugrp3.local;echo bad',
                                  'a..local', '-pi.local', 'p' * 64 + '.local', None])
def test_invalid_target_cannot_be_injected_into_query_or_shell(host):
    with patch.object(d.subprocess, 'run') as run, patch.object(d.socket, 'socket') as sock:
        with pytest.raises(ValueError):
            d.discover_addresses(host)
    run.assert_not_called()
    sock.assert_not_called()


def test_windows_inventory_includes_current_link_local_and_wifi_without_mutation():
    rows = [dict(address='172.27.80.147', prefix=21, index=4),
            dict(address='169.254.84.40', prefix=16, index=51),
            dict(address='127.0.0.1', prefix=8, index=1),
            dict(address='169.254.84.40', prefix=16, index=51),
            dict(address='bad', prefix=16, index=7)]
    with patch.object(d.sys, 'platform', 'win32'), \
            patch.object(d.subprocess, 'run', return_value=NS(stdout=json.dumps(rows))) as run:
        assert d.list_ipv4_interfaces(.8) == [d.InterfaceAddress('169.254.84.40', 16, 51),
                                              d.InterfaceAddress('172.27.80.147', 21, 4)]
    argv = run.call_args.args[0]
    assert argv[:3] == ['powershell.exe', '-NoProfile', '-NonInteractive']
    assert 'Get-NetIPAddress -AddressFamily IPv4 -AddressState Preferred' in argv[-1]
    assert all(command not in argv[-1] for command in ('Set-Net', 'New-Net', 'Enable-Net', 'Disable-Net'))
    assert run.call_args.kwargs['timeout'] == .8


def test_windows_single_interface_json_and_linux_inventory():
    with patch.object(d.sys, 'platform', 'win32'), \
            patch.object(d.subprocess, 'run', return_value=NS(stdout='{"address":"169.254.1.2","prefix":16,"index":9}')):
        assert d.list_ipv4_interfaces() == [d.InterfaceAddress('169.254.1.2', 16, 9)]
    rows = [dict(ifindex=2, addr_info=[dict(family='inet', local='10.0.0.2', prefixlen=24),
                                      dict(family='inet6', local='fe80::1', prefixlen=64)])]
    with patch.object(d.sys, 'platform', 'linux'), \
            patch.object(d.subprocess, 'run', return_value=NS(stdout=json.dumps(rows))) as run:
        assert d.list_ipv4_interfaces() == [d.InterfaceAddress('10.0.0.2', 24, 2)]
    assert run.call_args.args[0] == ['ip', '-j', '-4', 'address', 'show', 'up']


def test_macos_inventory_reads_hex_netmask_and_interface_scope():
    output = 'en0: flags=8863<UP,BROADCAST,RUNNING,MULTICAST> mtu 1500\n\tinet 10.2.3.4 netmask 0xffffff00 broadcast 10.2.3.255\n'
    with patch.object(d.sys, 'platform', 'darwin'), \
            patch.object(d.subprocess, 'run', return_value=NS(stdout=output)), \
            patch.object(d.socket, 'if_nametoindex', return_value=6):
        assert d.list_ipv4_interfaces() == [d.InterfaceAddress('10.2.3.4', 24, 6)]


@pytest.mark.parametrize('failure', [OSError('no command'), subprocess.TimeoutExpired('inventory', 1),
                                    subprocess.CalledProcessError(1, 'inventory')])
def test_inventory_failures_yield_no_candidates(failure):
    with patch.object(d.subprocess, 'run', side_effect=failure):
        assert d.list_ipv4_interfaces() == []


class FakeSocket:
    def __init__(self, packets=(), fail=False):
        self.packets = list(packets)
        self.fail = fail
        self.options, self.sent = [], []
        self.closed = False

    def setsockopt(self, *args):
        self.options.append(args)

    def bind(self, address):
        self.bound = address
        if self.fail:
            raise OSError('interface disappeared')

    def setblocking(self, value):
        self.blocking = value

    def sendto(self, packet, destination):
        self.sent.append((packet, destination))

    def recvfrom(self, size):
        return self.packets.pop(0)

    def close(self):
        self.closed = True


def run_discovery(interfaces, sockets, timeout=2., inventory_elapsed=0.):
    clock = NS(value=0.)

    def inventory(**kwargs):
        clock.value += inventory_elapsed
        return interfaces

    def selected(readable, write, errors, remaining):
        ready = [item for item in readable if item.packets]
        if not ready:
            clock.value += remaining
        return ready, [], []

    with patch.object(d, 'list_ipv4_interfaces', side_effect=inventory), \
            patch.object(d.time, 'monotonic', side_effect=lambda: clock.value), \
            patch.object(d.socket, 'socket', side_effect=sockets) as opened, \
            patch.object(d.select, 'select', side_effect=selected):
        result = d.discover_addresses(timeout_s=timeout)
    return result, clock.value, opened.call_count


def test_real_case_static_a_and_scoped_aaaa_on_apipa_with_silent_wifi():
    wired = FakeSocket([(response(record('192.168.2.2'), record('fe80::caa8:ddd0:eef6:49b3')),
                         ('192.168.2.2', 5353))])
    wifi = FakeSocket()
    result, elapsed, opened = run_discovery(
        [d.InterfaceAddress('169.254.84.40', 16, 51), d.InterfaceAddress('172.27.80.147', 21, 4)],
        [wired, wifi], inventory_elapsed=.7)
    assert result == ['fe80::caa8:ddd0:eef6:49b3%51', '192.168.2.2']
    assert opened == 2 and elapsed == 2.
    for connection, address in ((wired, '169.254.84.40'), (wifi, '172.27.80.147')):
        assert connection.bound == (address, 0)
        assert not connection.blocking and connection.closed
        assert (socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(address)) in connection.options
        assert (socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255) in connection.options
        assert connection.sent[0][1] == ('224.0.0.251', 5353)
        assert struct.unpack_from('!6H', connection.sent[0][0]) == (4242, 0, 1, 0, 0, 0)


def test_matching_response_can_supply_on_link_sender_address_and_deduplicates():
    answer = (response(record('192.168.2.2')), ('169.254.168.182', 5353))
    sock = FakeSocket([answer, answer])
    result, _, _ = run_discovery([d.InterfaceAddress('169.254.84.40', 16, 51)], [sock])
    assert result == ['169.254.168.182', '192.168.2.2']


def test_unrelated_hostname_and_wrong_source_port_cannot_supply_sender_candidate():
    sock = FakeSocket([(response(record('10.0.0.3'), host='other.local'), ('10.0.0.3', 5353)),
                       (response(record('10.0.0.4')), ('10.0.0.4', 9999))])
    assert run_discovery([d.InterfaceAddress('10.0.0.2', 24, 7)], [sock])[0] == []


def test_address_scope_is_per_receiving_interface_not_a_stored_index():
    packet = response(record('fe80::1234'))
    result, _, _ = run_discovery(
        [d.InterfaceAddress('169.254.1.2', 16, 17), d.InterfaceAddress('10.0.0.2', 24, 18)],
        [FakeSocket([(packet, ('192.168.2.2', 5353))]), FakeSocket([(packet, ('10.0.0.3', 5353))])])
    assert 'fe80::1234%17' in result and 'fe80::1234%18' in result


def test_no_network_after_inventory_exhausts_deadline_and_socket_failure_is_closed():
    interface = d.InterfaceAddress('169.254.1.2', 16, 17)
    result, _, opened = run_discovery([interface], [], inventory_elapsed=2.)
    assert result == [] and opened == 0
    failed = FakeSocket(fail=True)
    assert run_discovery([interface], [failed])[0] == []
    assert failed.closed


def test_packet_flood_and_total_timeout_are_bounded():
    packet = (response(record('10.0.0.3')), ('10.0.0.3', 5353))
    sock = FakeSocket([packet] * (d.MAX_PACKETS + 5))
    result, elapsed, _ = run_discovery([d.InterfaceAddress('10.0.0.2', 24, 7)], [sock])
    assert result == ['10.0.0.3'] and len(sock.packets) == 5 and sock.closed
    idle = FakeSocket()
    _, elapsed, _ = run_discovery([d.InterfaceAddress('10.0.0.2', 24, 7)], [idle], timeout=100)
    assert elapsed == 5.


@pytest.mark.parametrize('timeout', [0, -1, float('nan'), float('inf'), '2'])
def test_invalid_deadline_never_starts_inventory(timeout):
    with patch.object(d, 'list_ipv4_interfaces') as inventory:
        assert d.discover_addresses(timeout_s=timeout) == []
    inventory.assert_not_called()
