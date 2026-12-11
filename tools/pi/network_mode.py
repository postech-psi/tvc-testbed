#!/usr/bin/env python3
"""Pi-only network selection; install as /usr/local/sbin/tvc-network-mode.

status                    read current wlan0 mode and nonsecret transition state
request campus|hotspot    acknowledge, then schedule a switch independently of SSH
apply MODE TOKEN          internal systemd worker; requires a matching pending request

Only existing NetworkManager profiles are activated. Boot/autoconnect settings,
credentials, Ethernet and vehicle processes are never changed by this helper.
"""
from contextlib import contextmanager
import ipaddress
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time
import uuid


PROFILES = {'campus': 'postech', 'hotspot': 'ugrp3'}
DEVICE = 'wlan0'
HELPER = '/usr/local/sbin/tvc-network-mode'
STATE_PATH = Path('/run/tvc-network-state.json')
LOCK_PATH = Path('/run/tvc-network-mode.lock')
CONNECT_TIMEOUT_S = 30
PENDING_TIMEOUT_S = 90
STATES = ('idle', 'pending', 'switching', 'complete', 'failed')


class TransitionBusy(Exception):
    pass


@contextmanager
def transition_lock(wait_s=0.0):
    """A short request lock or a worker lock held throughout the whole transition."""
    handle = open(LOCK_PATH, 'a+b')
    acquired = False
    deadline = time.monotonic() + wait_s
    try:
        if os.name == 'nt':             # permits isolated laptop tests; the installed host is Linux
            import msvcrt
            if handle.seek(0, 2) == 0:
                handle.write(b'\0')
                handle.flush()
            handle.seek(0)
            while True:
                try:
                    msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
                    break
                except OSError as error:
                    if time.monotonic() >= deadline:
                        raise TransitionBusy from error
                    time.sleep(0.05)
        else:
            import fcntl
            while True:
                try:
                    fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError as error:
                    if time.monotonic() >= deadline:
                        raise TransitionBusy from error
                    time.sleep(0.05)
        acquired = True
        yield
    finally:
        if acquired:
            if os.name == 'nt':
                handle.seek(0)
                msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(handle.fileno(), fcntl.LOCK_UN)
        handle.close()


def read_record():
    try:
        if STATE_PATH.stat().st_size > 8192:
            return {}
        value = json.loads(STATE_PATH.read_text(encoding='utf-8'))
        if (not isinstance(value, dict) or value.get('state') not in STATES
                or value.get('requested_mode') not in PROFILES
                or not re.fullmatch('[0-9a-f]{32}', value.get('transition_id', ''))):
            return {}
        return value
    except (OSError, ValueError, TypeError):
        return {}


def write_record(record):
    """Readers see a complete JSON object; ordinary users can read it."""
    temporary = STATE_PATH.with_name(STATE_PATH.name + '.' + uuid.uuid4().hex)
    try:
        with open(temporary, 'x', encoding='utf-8', newline='\n') as handle:
            json.dump(record, handle, separators=(',', ':'), allow_nan=False)
            handle.write('\n')
            handle.flush()
            os.fsync(handle.fileno())
        os.chmod(temporary, 0o644)
        os.replace(temporary, STATE_PATH)
    finally:
        if temporary.exists():
            temporary.unlink()


def device_status():
    """Read selected fields only; never return nmcli output or saved credentials."""
    try:
        result = subprocess.run(
            ['/usr/bin/nmcli', '--terse', '--escape', 'no', '--fields',
             'GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS', 'device', 'show', DEVICE],
            stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=2, check=True,
            env=dict(os.environ, LC_ALL='C'))
        fields = {}
        addresses = []
        for line in result.stdout.splitlines():
            key, separator, value = line.partition(':')
            if not separator:
                continue
            fields[key] = value.strip()
            if key.startswith('IP4.ADDRESS['):
                try:
                    address = ipaddress.IPv4Interface(value.strip()).ip
                    if not address.is_loopback and not address.is_unspecified and str(address) not in addresses:
                        addresses.append(str(address))
                except ValueError:
                    pass
        connected = fields.get('GENERAL.STATE', '').split(' ', 1)[0] == '100'
        mode = next((mode for mode, profile in PROFILES.items()
                     if fields.get('GENERAL.CONNECTION') == profile), 'other') if connected else 'disconnected'
        return dict(mode=mode, addresses=addresses if connected else [], available=True)
    except (OSError, subprocess.SubprocessError):
        return dict(mode='disconnected', addresses=[], available=False)


def pending(record):
    expiry = record.get('expires_monotonic', 0)
    return (record.get('state') in ('pending', 'switching')
            and isinstance(expiry, (int, float)) and math.isfinite(expiry)
            and time.monotonic() < expiry)


def render(record, current):
    state, reason = record.get('state', 'idle'), record.get('reason', 'Ready')
    if state in ('pending', 'switching') and not pending(record):
        state, reason = 'failed', 'Previous network request expired; retry when ready'
    if not current['available']:
        reason = 'NetworkManager status unavailable'
    return dict(mode=current['mode'], addresses=current['addresses'], available=current['available'],
                state=state, reason=reason, transition_id=record.get('transition_id'),
                requested_mode=record.get('requested_mode'), time_s=time.time())


def status():
    return render(read_record(), device_status())


def _root():
    return hasattr(os, 'geteuid') and os.geteuid() == 0


def request(mode):
    if mode not in PROFILES:
        return dict(accepted=False, reason='Unknown network mode')
    current = device_status()
    if not _root():
        return dict(render(read_record(), current), accepted=False, reason='Network selection requires sudo')
    try:
        with transition_lock():
            previous = read_record()
            if pending(previous):
                return dict(render(previous, current), accepted=False, reason='Network transition already pending')
            record = dict(state='pending', requested_mode=mode, transition_id=uuid.uuid4().hex,
                          reason='Network switch scheduled', updated_s=time.time(),
                          expires_monotonic=time.monotonic() + PENDING_TIMEOUT_S)
            record.update(current)
            if current['available'] and current['mode'] == mode and current['addresses']:
                record.update(state='complete', reason='Already in the requested network mode')
                write_record(record)
                return dict(render(record, current), accepted=True)
            write_record(record)
            try:
                subprocess.run(
                    ['/usr/bin/systemd-run', '--quiet', '--collect',
                     '--unit=tvc-network-mode-' + record['transition_id'], '--on-active=2s',
                     '--timer-property=AccuracySec=100ms', '--property=Type=oneshot',
                     '--property=TimeoutStartSec=75s', HELPER, 'apply', mode, record['transition_id']],
                    stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=3, check=True)
            except (OSError, subprocess.SubprocessError):
                record.update(state='failed', reason='Could not schedule network switch', updated_s=time.time())
                write_record(record)
                return dict(render(record, current), accepted=False)
            return dict(render(record, current), accepted=True)
    except TransitionBusy:
        return dict(render(read_record(), current), accepted=False, reason='Network transition already running')


def activate(mode):
    """Activate a fixed saved profile; no --ask, profile modification or secret output."""
    try:
        subprocess.run(['/usr/bin/nmcli', '--wait', str(CONNECT_TIMEOUT_S),
                        'connection', 'up', 'id', PROFILES[mode], 'ifname', DEVICE],
                       stdin=subprocess.DEVNULL, capture_output=True, text=True,
                       timeout=CONNECT_TIMEOUT_S, check=True, env=dict(os.environ, LC_ALL='C'))
    except (OSError, subprocess.SubprocessError):
        return False
    current = device_status()
    return current['available'] and current['mode'] == mode and bool(current['addresses'])


def apply(mode, token):
    if mode not in PROFILES or not isinstance(token, str) or not re.fullmatch('[0-9a-f]{32}', token):
        return dict(accepted=False, reason='Invalid transition request')
    if not _root():
        return dict(accepted=False, reason='Network selection requires sudo')
    try:
        # A timer may fire just before the scheduling SSH request releases its lock.
        with transition_lock(wait_s=4.0):
            record = read_record()
            if (not pending(record) or record.get('transition_id') != token
                    or record.get('requested_mode') != mode or record.get('state') != 'pending'):
                return dict(accepted=False, reason='No matching pending transition')
            record.update(state='switching', reason='Switching network mode', updated_s=time.time())
            write_record(record)
            print('tvc-network-mode: switching to ' + mode, file=sys.stderr, flush=True)
            if activate(mode):
                record.update(state='complete', reason='Requested network mode connected')
            elif mode == 'campus':
                print('tvc-network-mode: campus failed; restoring hotspot', file=sys.stderr, flush=True)
                restored = activate('hotspot')
                record.update(state='failed', reason=('Campus connection failed; hotspot restored' if restored
                    else 'Campus connection failed; hotspot restore failed; use Ethernet'))
            else:
                record.update(state='failed', reason='Hotspot activation failed; use Ethernet')
            current = device_status()
            record.update(current, updated_s=time.time())
            write_record(record)
            return dict(render(record, current), accepted=record['state'] == 'complete')
    except TransitionBusy:
        return dict(accepted=False, reason='Network transition already running')


def main(argv=None):
    arguments = sys.argv[1:] if argv is None else argv
    try:
        if arguments == ['status']:
            result = status()
        elif len(arguments) == 2 and arguments[0] == 'request':
            result = request(arguments[1])
        elif len(arguments) == 3 and arguments[0] == 'apply':
            result = apply(arguments[1], arguments[2])
        else:
            result = dict(accepted=False, reason='Use status or request campus|hotspot')
    except OSError:
        result = dict(accepted=False, reason='Network transition state could not be read or saved')
    print(json.dumps(result, separators=(',', ':'), allow_nan=False), flush=True)
    return 0 if result.get('accepted', True) else 1


if __name__ == '__main__':
    raise SystemExit(main())
