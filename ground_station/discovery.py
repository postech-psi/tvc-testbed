"""Bounded mDNS lookup for the configured Pi, called from the source worker thread.

This only gathers untrusted address candidates. The caller must verify the Pi's
existing SSH host key before using any result. No interfaces, routes or firewall
settings are changed; no subnet is scanned and no vehicle command is sent.
"""
from dataclasses import dataclass
import ipaddress
import json
import math
import re
import select
import socket
import struct
import subprocess
import sys
import time


MDNS_HOSTNAME = '2026ugrp3.local'
QUERY_ID = 4242
MAX_PACKET = 9000
MAX_INTERFACES = 16
MAX_PACKETS = 128
WINDOWS_INTERFACES = r"""Get-NetIPAddress -AddressFamily IPv4 -AddressState Preferred |
Select-Object @{Name='address';Expression={$_.IPAddress}},
              @{Name='prefix';Expression={$_.PrefixLength}},
              @{Name='index';Expression={$_.InterfaceIndex}} | ConvertTo-Json -Compress
"""


@dataclass(frozen=True)
class InterfaceAddress:
    address: str
    prefix: int
    index: int


def _hostname_labels(hostname):
    if not isinstance(hostname, str):
        raise ValueError('mDNS hostname must be a .local name')
    hostname = hostname.lower().removesuffix('.')
    labels = hostname.split('.')
    if (len(hostname) > 253 or len(labels) < 2 or labels[-1] != 'local'
            or any(not re.fullmatch(r'[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?', label)
                   for label in labels)):
        raise ValueError('mDNS hostname must be a .local name')
    return tuple(label.encode('ascii') for label in labels)


def _address(text):
    try:
        value = ipaddress.ip_address(text)
    except ValueError:
        return None
    if value.is_unspecified or value.is_loopback or value.is_multicast:
        return None
    if value.version == 4 and (value.packed[0] == 0 or value.packed[0] >= 224):
        return None
    if value.version == 6 and value.ipv4_mapped is not None:
        return None
    return value


def _interfaces(rows):
    result = []
    for row in rows:
        try:
            address = _address(row['address'])
            prefix, index = int(row['prefix']), int(row['index'])
            if address is None or address.version != 4 or not 0 <= prefix <= 32 or index <= 0:
                continue
            item = InterfaceAddress(str(address), prefix, index)
            if item not in result:
                result.append(item)
        except (KeyError, TypeError, ValueError, OverflowError):
            continue
    # Direct cables remain useful when campus Wi-Fi suppresses multicast.
    result.sort(key=lambda item: (not ipaddress.ip_address(item.address).is_link_local,
                                  item.index, item.address))
    return result[:MAX_INTERFACES]


def list_ipv4_interfaces(timeout_s=3.0):
    """Read active interface addresses. A failed/timed-out inventory yields no candidates."""
    if timeout_s <= 0:
        return []
    if sys.platform == 'win32':
        command = ['powershell.exe', '-NoProfile', '-NonInteractive', '-Command', WINDOWS_INTERFACES]
    elif sys.platform.startswith('linux'):
        command = ['ip', '-j', '-4', 'address', 'show', 'up']
    else:
        command = ['ifconfig']
    try:
        options = dict(capture_output=True, text=True, timeout=timeout_s, check=True)
        if sys.platform == 'win32':
            options['creationflags'] = getattr(subprocess, 'CREATE_NO_WINDOW', 0)
        output = subprocess.run(command, **options).stdout
        if len(output) > 128_000:
            return []
        if sys.platform == 'win32':
            rows = json.loads(output or '[]')
            rows = [rows] if isinstance(rows, dict) else rows
        elif sys.platform.startswith('linux'):
            rows = [dict(address=entry.get('local'), prefix=entry.get('prefixlen'), index=item.get('ifindex'))
                    for item in json.loads(output) for entry in item.get('addr_info', [])
                    if entry.get('family') == 'inet']
        else:
            rows, index = [], None
            for line in output.splitlines():
                match = re.match(r'^(\S+):\s+flags=.*<([^>]+)>', line)
                if match:
                    index = socket.if_nametoindex(match[1]) if 'UP' in match[2].split(',') else None
                elif index is not None:
                    match = re.match(r'\s+inet (\S+) netmask (0x[0-9a-fA-F]+|[0-9.]+)', line)
                    if match:
                        mask = match[2]
                        if mask.startswith('0x'):
                            mask = str(ipaddress.IPv4Address(int(mask, 16)))
                        prefix = ipaddress.IPv4Network('0.0.0.0/' + mask).prefixlen
                        rows.append(dict(address=match[1], prefix=prefix, index=index))
        return _interfaces(rows) if isinstance(rows, list) else []
    except (OSError, subprocess.SubprocessError, ValueError, TypeError, AttributeError):
        return []


def _read_name(packet, start):
    """Read one bounded DNS name, following compression without cycles or overreads."""
    labels, visited, cursor, following, size = [], set(), start, None, 1
    while True:
        if cursor >= len(packet) or cursor in visited or len(visited) >= 128:
            raise ValueError('invalid compressed DNS name')
        visited.add(cursor)
        length = packet[cursor]
        if length & 0xc0 == 0xc0:
            if cursor + 1 >= len(packet):
                raise ValueError('truncated DNS pointer')
            pointer = ((length & 0x3f) << 8) | packet[cursor + 1]
            if pointer < 12 or pointer >= cursor:
                raise ValueError('DNS pointer must reference an earlier name')
            if following is None:
                following = cursor + 2
            cursor = pointer
        elif length & 0xc0:
            raise ValueError('unsupported DNS label')
        else:
            cursor += 1
            if length == 0:
                return tuple(labels), following if following is not None else cursor
            if cursor + length > len(packet) or size + length + 1 > 255:
                raise ValueError('truncated or oversized DNS name')
            labels.append(packet[cursor:cursor + length].lower())
            size += length + 1
            cursor += length


def parse_mdns_addresses(packet, hostname=MDNS_HOSTNAME):
    """Return only live A/AAAA records owned by the exact queried hostname.

    All packet sections are bounded and validated before any address is returned.
    CNAMEs, unrelated hosts, goodbye records and malformed responses are ignored.
    """
    target = _hostname_labels(hostname)
    if not 12 <= len(packet) <= MAX_PACKET:
        return []
    try:
        ident, flags, questions, answers, authority, additional = struct.unpack_from('!6H', packet)
        records = answers + authority + additional
        if (ident not in (0, QUERY_ID) or not flags & 0x8000 or flags & 0x7a0f
                or questions > 16 or records > 128):
            return []
        offset, result = 12, []
        for _ in range(questions):
            _, offset = _read_name(packet, offset)
            if offset + 4 > len(packet):
                raise ValueError('truncated question')
            offset += 4
        for _ in range(records):
            owner, offset = _read_name(packet, offset)
            if offset + 10 > len(packet):
                raise ValueError('truncated resource record')
            kind, record_class, ttl, length = struct.unpack_from('!HHIH', packet, offset)
            offset += 10
            end = offset + length
            if end > len(packet):
                raise ValueError('truncated resource data')
            if owner == target and record_class & 0x7fff == 1 and ttl > 0:
                if (kind, length) in ((1, 4), (28, 16)):
                    value = _address(str(ipaddress.ip_address(packet[offset:end])))
                    if value is not None and str(value) not in result:
                        result.append(str(value))
                elif kind in (1, 28):
                    raise ValueError('invalid address record length')
            offset = end
        return result
    except (ValueError, struct.error, IndexError):
        return []


def discover_addresses(hostname=MDNS_HOSTNAME, *, timeout_s=5.0):
    """Lookup untrusted Pi addresses within one deadline, on the source's worker thread.

    IPv6 link-local results include the receiving interface index, e.g. ``fe80::1%51``.
    When overriding OpenSSH's HostName option the caller must escape '%' as '%%'.
    This function must not run on the UI/HTTP thread. The deadline includes interface
    enumeration; timeout is capped at five seconds and packet/interface counts are capped.
    """
    labels = _hostname_labels(hostname)
    if not isinstance(timeout_s, (int, float)) or not math.isfinite(timeout_s) or timeout_s <= 0:
        return []
    deadline = time.monotonic() + min(timeout_s, 5.0)
    interfaces = list_ipv4_interfaces(timeout_s=min(3.0, timeout_s * .6))
    question = b''.join(bytes([len(label)]) + label for label in labels) + b'\0'
    query = struct.pack('!6H', QUERY_ID, 0, 1, 0, 0, 0) + question + struct.pack('!HH', 255, 1)
    sockets, candidates = {}, {}
    own_addresses = {item.address for item in interfaces}
    try:
        for interface in interfaces[:MAX_INTERFACES]:
            if time.monotonic() >= deadline:
                break
            connection = None
            try:
                connection = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                connection.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF,
                                      socket.inet_aton(interface.address))
                connection.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255)
                connection.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 0)
                connection.bind((interface.address, 0))
                connection.setblocking(False)
                connection.sendto(query, ('224.0.0.251', 5353))
                sockets[connection] = interface
            except OSError:
                if connection is not None:
                    connection.close()
        packets = 0
        while sockets and packets < MAX_PACKETS:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            try:
                readable, _, _ = select.select(list(sockets), [], [], remaining)
            except OSError:
                break
            if not readable:
                break
            for connection in readable:
                packets += 1
                try:
                    packet, peer = connection.recvfrom(MAX_PACKET + 1)
                except OSError:
                    continue
                if peer[1] != 5353:
                    continue
                answers = parse_mdns_addresses(packet, hostname)
                if not answers:
                    continue
                interface = sockets[connection]
                network = ipaddress.ip_network(f'{interface.address}/{interface.prefix}', strict=False)
                # A responder may advertise a static address but reply using a usable
                # link-local address. Both still require the same strict SSH verification.
                for text in [*answers, peer[0]]:
                    address = _address(text)
                    if address is None or str(address) in own_addresses:
                        continue
                    if address.version == 6 and address.is_link_local:
                        candidate, rank = f'{address}%{interface.index}', 0
                    elif address.version == 4:
                        candidate = str(address)
                        rank = 0 if address in network else 2
                    else:
                        candidate, rank = str(address), 1
                    candidates[candidate] = min(rank, candidates.get(candidate, rank))
                if packets >= MAX_PACKETS:
                    break
    finally:
        for connection in sockets:
            connection.close()
    return sorted(candidates, key=lambda value: candidates[value])[:16]
