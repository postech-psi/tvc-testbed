"""Where the ground station's data comes from. Each source runs in its own thread and puts
frames (plain dicts) on a queue; the station program only ever reads the queue.

    PiSource      the Pi's telemetry_stream over SSH: the controller's internals at 20 Hz, and
                  the way back for ARM, STOP, GPS HOLD and ALT HOLD
    RadioSource   the serial MAVLink stream (SiK or Pixhawk USB): what PX4 itself says,
                  with no Pi and no Wi-Fi involved
    ReplaySource  a recording made by this program
    DemoSource    a Python rehearsal of the flight, played at real speed, for trying the
                  station without the vehicle

Frame layout: {"src": name, "t": seconds on this computer's clock, ...}. A Pi frame carries
"ap", "ctl", "cmd" as telemetry_stream prints them. A radio frame carries "radio".
"""
from contextlib import nullcontext
import ipaddress
import json
import math
from pathlib import Path
import queue
import re
import struct
import subprocess
import sys
import threading
import time

import yaml

from .discovery import discover_addresses

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "tvc_control"))
sys.path.insert(0, str(ROOT / "tools" / "px4"))

# Look at actual processes: a run started in an interactive ROS shell has "bash"
# as its container command. Abort the whole inventory if any container disappears.
PI_INVENTORY = r"""set -e
containers=$(docker ps --filter status=running --no-trunc --format '{{.ID}} {{.Names}}')
while read -r id name; do
    [ -n "$id" ] || continue
    printf 'TVC-CONTAINER %s %s\n' "$id" "$name"
    docker top "$id" -eo pid,args -ww
done <<EOF
$containers
EOF"""
NETWORK_STATUS = '/usr/local/sbin/tvc-network-mode status'
NETWORK_PENDING_S = 95.0  # Pi helper expires its bounded transition after at most 90 s.
MAIN_MODES = {1: "Manual", 2: "Altitude", 3: "Position", 4: "Auto", 5: "Acro", 6: "Offboard",
              7: "Stabilized"}


class Source(threading.Thread):
    """A thread that produces frames. Subclasses implement produce()."""

    name = "source"
    provides = ()           # which kinds of frame it produces: "pi", "radio"
    can_stop = False        # it can carry STOP to the vehicle
    can_arm = False

    def __init__(self, frames: queue.Queue):
        super().__init__(daemon=True)
        self.frames = frames
        self.stopping = threading.Event()

    def emit(self, **frame):
        frame.setdefault("src", self.name)
        frame.setdefault("t", time.time())
        self.frames.put(frame)

    def note(self, text):
        """A line for the event log."""
        self.emit(event="%s: %s" % (self.name, text))

    def run(self):
        try:
            self.produce()
        except Exception as error:      # a dead source must say so, not vanish
            self.note("stopped: %s" % error)

    def send(self, text):
        """Send a line back to the vehicle. Sources that cannot, ignore it."""
        return False

    def close(self):
        self.stopping.set()


def vehicle_launches(inventory):
    """Identify actual ros2 launch processes, including separate launches in one container."""
    runs = []
    container = None
    for line in inventory.splitlines():
        if not line.strip():
            continue
        if line.startswith("TVC-CONTAINER "):
            _, container_id, name = line.split()
            if not re.fullmatch("[0-9a-f]{64}", container_id):
                raise ValueError("invalid container ID in Pi process inventory")
            container = (container_id, name)
            continue
        pid, command = line.split(None, 1)
        if pid == "PID":
            continue
        if container is None or not pid.isdecimal():
            raise ValueError("unexpected Pi process inventory")
        argv = command.split()
        if re.fullmatch(r"python(?:\d+(?:\.\d+)?)?", argv[0].rsplit("/", 1)[-1]):
            argv = argv[1:]
        if (len(argv) >= 4 and argv[0].rsplit("/", 1)[-1] == "ros2" and
                argv[1:4] == ["launch", "tvc_control", "vehicle.launch.py"]):
            runs.append((*container, pid))
    return runs


class PiSource(Source):
    """telemetry_stream on the Pi, through `ssh host`. Input carries operator commands."""

    name = "pi"
    provides = ("pi",)
    can_stop = True
    can_arm = True

    def __init__(self, frames, host, container=None, *, discovery_hostname=None,
                 candidate_aliases=None, cache_path=None):
        super().__init__(frames)
        from tvc_control.config import load_flight
        from tvc_control.control.sequence import AltitudeHoldSettings
        from tvc_control.control.motion import FLIGHT_TEST_PATTERNS, XZ_PATTERNS, xz_preview, xz_rise
        from tvc_control.control.position import PositionHoldSettings

        self.altitude_hold_settings = AltitudeHoldSettings(**load_flight()['altitude_hold'])
        self.altitude_hold_choices = dict(
            height_presets_m=list(self.altitude_hold_settings.height_presets_m),
            default_height_m=self.altitude_hold_settings.default_height_m)
        self.position_test_patterns = FLIGHT_TEST_PATTERNS
        # XZ paths drawn from the controller's own shape definitions and the deployed rise.
        navigation = PositionHoldSettings(**load_flight().get('navigation', {}))
        self.xz_choices = dict(rise_m=navigation.xz_rise_m, tall_rise_m=navigation.xz_tall_rise_m,
                               max_height_m=navigation.xz_max_height_m,
                               max_descent_mps=navigation.xz_max_descent_mps,
                               text_height_m=navigation.xz_text_height_m,
                               tall_text_height_m=navigation.xz_tall_text_height_m,
                               paths={p: xz_preview(p, xz_rise(p, navigation)) for p in XZ_PATTERNS})
        self.host, self.container = host, container
        self.ssh = ["ssh", "-o", "StrictHostKeyChecking=yes", "-o", "UpdateHostKeys=no",
                    "-o", "VerifyHostKeyDNS=no", "-o", "CheckHostIP=no",
                    "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                    "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=3", "--", host]
        self._original_ssh = list(self.ssh)
        settings = yaml.safe_load((ROOT / 'src/tvc_control/tvc_control/settings/station.yaml').read_text(
            encoding='utf-8'))
        connection = settings.get('connection') or {}
        if discovery_hostname is None:
            discovery_hostname = (settings.get('connection') or {}).get('discovery_hostname', '')
        self.discovery_hostname = discovery_hostname
        self.candidate_aliases = tuple(connection.get('candidate_aliases', ()) if candidate_aliases is None
                                       else candidate_aliases)
        self.cache_path = Path(cache_path) if cache_path is not None else ROOT / 'out/ground_station/pi_addresses.json'
        self._known_addresses = self._load_addresses()
        self._host_key_alias = None
        self._next_discovery_at = -math.inf
        self._candidate_cursor = 0
        self.endpoint = None
        self.network = dict(available=False, mode='unknown', addresses=[], endpoint=None,
                            state='unknown', pending=False, requested_mode=None,
                            reason='Waiting for Pi network status', updated_t=0.0)
        self._network_refresh_at = -math.inf
        self._network_request_at = -math.inf
        self._network_request_inflight = False
        self._network_pending_until = -math.inf
        self.lock = threading.RLock()
        self.changed = threading.Event()
        self.target = self.link = None
        self.ending = None
        self.process = None
        self._command_sequences = {}

    @staticmethod
    def _address(value):
        ip = ipaddress.ip_address(value)
        if ip.is_unspecified or ip.is_multicast or ip.is_loopback:
            raise ValueError('Expected a unicast network address')
        if ip.version == 6 and ip.is_link_local and not ip.scope_id:
            raise ValueError('A link-local IPv6 address needs its receiving interface')
        return str(ip)

    def _safe_cache_path(self):
        path = self.cache_path
        if path.resolve() != path.absolute() or any(part.is_symlink() or getattr(part, 'is_junction', lambda: False)()
               for part in (path, *path.parents)):
            raise ValueError('Address cache must not follow links')
        return path

    def _load_addresses(self):
        try:
            path = self._safe_cache_path()
            if path.stat().st_size > 8192:
                return []
            data = json.loads(path.read_text(encoding='utf-8'))
            if data.get('schema_version') != 1 or not isinstance(data.get('addresses'), list):
                return []
            return list(dict.fromkeys(self._address(value) for value in data['addresses'][:16]))
        except (OSError, ValueError, TypeError, AttributeError):
            return []

    def _remember_addresses(self, addresses):
        valid = []
        for value in addresses:
            try:
                valid.append(self._address(value))
            except (ValueError, TypeError):
                continue
        with self.lock:
            updated = list(dict.fromkeys([*valid, *self._known_addresses]))[:16]
            if updated == self._known_addresses:
                return
            self._known_addresses = updated
        try:
            path = self._safe_cache_path()
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(dict(schema_version=1, addresses=updated)) + '\n',
                            encoding='utf-8', newline='\n')
        except (OSError, ValueError):
            pass  # Address memory is optional; every candidate still needs SSH verification.

    def _ssh_config(self, host):
        result = subprocess.run([*self._original_ssh[:-2], '-G', '--', host],
                                stdin=subprocess.DEVNULL, capture_output=True, text=True,
                                timeout=3, check=True)
        # Never retain or emit account names, credentials or the full expanded config.
        return {key: value for line in result.stdout.splitlines() if len(line.split(None, 1)) == 2
                for key, value in [line.split(None, 1)] if key in ('hostname', 'hostkeyalias', 'port')}

    def network_pending(self):
        with self.lock:
            pending = time.monotonic() < self._network_pending_until
            if not pending and self.network.get('pending'):
                self.network = dict(self.network, pending=False, available=False, state='failed',
                                    reason='Network transition confirmation timed out; reconnecting to the Pi')
                self.emit(network=dict(self.network, endpoint=self.endpoint))
            return pending

    def network_snapshot(self):
        with self.lock:
            pending = self.network_pending()
            value = dict(self.network, addresses=list(self.network['addresses']), endpoint=self.endpoint)
            value['pending'] = pending
            return value

    def _set_network(self, data, started_at, *, acknowledgement=False):
        if (not isinstance(data, dict) or data.get('mode') not in ('campus', 'hotspot', 'other', 'disconnected')
                or data.get('state') not in ('idle', 'pending', 'switching', 'complete', 'failed')
                or not isinstance(data.get('addresses'), list)):
            raise ValueError('Invalid Pi network status')
        addresses = [self._address(value) for value in data['addresses'][:16]]
        with self.lock:
            if started_at < self._network_request_at or (self._network_request_inflight and not acknowledgement):
                return False
            pending = data['state'] in ('pending', 'switching')
            if pending:
                if not self.network_pending():
                    self._network_pending_until = time.monotonic() + NETWORK_PENDING_S
            else:
                self._network_pending_until = -math.inf
            requested = data.get('requested_mode')
            self.network = dict(available=data.get('available', True) is True, mode=data['mode'], addresses=addresses,
                                endpoint=self.endpoint, state=data['state'], pending=pending,
                                requested_mode=requested if requested in ('campus', 'hotspot') else None,
                                transition_id=str(data.get('transition_id') or '')[:80],
                                reason=str(data.get('reason') or '')[:300], updated_t=time.time())
        self._remember_addresses(addresses)
        self.emit(network=self.network_snapshot())
        return True

    def _refresh_network(self):
        started = time.monotonic()
        with self.lock:
            if started - self._network_refresh_at < 10.0:
                return
            self._network_refresh_at = started
            ssh = list(self.ssh)
        try:
            result = subprocess.run([*ssh, NETWORK_STATUS], stdin=subprocess.DEVNULL,
                                    capture_output=True, text=True, timeout=8, check=True)
            data = json.loads(result.stdout)
            with self.lock:
                if self.ssh != ssh:
                    return
            self._set_network(data, started)
        except (OSError, subprocess.SubprocessError, ValueError, TypeError):
            with self.lock:
                if started < self._network_request_at:
                    return
                self.network = dict(self.network, available=False, reason='Pi network status unavailable')
            self.emit(network=self.network_snapshot())

    def begin_network_request(self, mode, started_at):
        with self.lock:
            self._network_request_at = started_at
            self._network_request_inflight = True
            self._network_refresh_at = -math.inf
            self._next_discovery_at = -math.inf
            self._network_pending_until = time.monotonic() + NETWORK_PENDING_S
            self.network = dict(self.network, state='pending', pending=True, requested_mode=mode,
                                reason='Network change requested; waiting for Pi confirmation')
        self.emit(network=self.network_snapshot())
        self.changed.set()

    def network_requested(self, data, started_at):
        with self.lock:
            # Reject polls begun before the ACK arrived, including those begun during the request.
            self._network_request_at = time.monotonic()
            self._set_network(data, self._network_request_at, acknowledgement=True)
        self.changed.set()

    def network_request_finished(self):
        with self.lock:
            self._network_request_inflight = False
            self._network_request_at = time.monotonic()
            self._network_refresh_at = -math.inf
        self.changed.set()

    def discover(self):
        with self.lock:
            ssh = list(self.ssh)
        return self._inventory(ssh)

    @staticmethod
    def _inventory(ssh):
        inventory = subprocess.run([*ssh, PI_INVENTORY], stdin=subprocess.DEVNULL,
                                   capture_output=True, text=True, timeout=8, check=True)
        return vehicle_launches(inventory.stdout)

    def _trusted_host_key_alias(self):
        if self._host_key_alias is None:
            # Expand the original SSH alias locally. A discovered address must prove
            # the identity already trusted for that alias, never establish new trust.
            config = self._ssh_config(self.host)
            identity = config.get('hostkeyalias')
            if not identity or identity == 'none':
                identity = config.get('hostname')
                port = int(config.get('port', '22'))
                if not 1 <= port <= 65535:
                    raise ValueError('Invalid original SSH port')
                if identity and identity != 'none' and port != 22:
                    # An explicit HostKeyAlias is looked up verbatim by OpenSSH;
                    # reproduce the original hostname/port known_hosts identity.
                    identity = '[%s]:%d' % (identity, port)
            if not identity or identity == 'none':
                raise ValueError('Cannot determine the original trusted SSH host identity')
            self._host_key_alias = identity
        return self._host_key_alias

    def _candidate_ssh(self, address, identity):
        # OpenSSH expands percent tokens in HostName; preserve an IPv6 zone literally.
        hostname = self._address(address).replace('%', '%%')
        return ['ssh', '-o', 'StrictHostKeyChecking=yes', '-o', 'UpdateHostKeys=no',
                '-o', 'VerifyHostKeyDNS=no', '-o', 'CheckHostIP=no',
                '-o', 'HostKeyAlias=' + identity, '-o', 'HostName=' + hostname,
                *self._original_ssh[1:]]

    def _recover_endpoint(self):
        """Bounded background recovery; commands never initiate discovery or change endpoints."""
        with self.lock:
            if (self.process is not None or self.stopping.is_set()
                    or time.monotonic() < self._next_discovery_at):
                return False
            previous = list(self.ssh)
            self._next_discovery_at = math.inf
        try:
            identity = self._trusted_host_key_alias()

            def candidates():
                # Retry the configured alias before another mDNS search after fallback loss.
                if previous != self._original_ssh:
                    yield self._original_ssh, self.host
                addresses = list(self._known_addresses)
                for alias in self.candidate_aliases[:4]:
                    try:
                        addresses.append(self._address(self._ssh_config(alias).get('hostname')))
                    except (OSError, subprocess.SubprocessError, ValueError, TypeError):
                        continue
                if self.discovery_hostname:
                    try:
                        addresses.extend(discover_addresses(self.discovery_hostname, timeout_s=5.0))
                    except (OSError, ValueError):
                        pass  # Known addresses still get retried when multicast is unavailable.
                addresses = list(dict.fromkeys(addresses))
                if addresses:
                    offset = self._candidate_cursor % len(addresses)
                    addresses = addresses[offset:] + addresses[:offset]
                    self._candidate_cursor = (offset + 4) % len(addresses)
                for address in addresses[:4]:
                    try:
                        candidate = self._candidate_ssh(address, identity)
                    except ValueError:
                        continue
                    if candidate != previous:
                        yield candidate, address

            for candidate, label in candidates():
                if self.stopping.is_set():
                    return False
                try:
                    self._inventory(candidate)
                except (OSError, subprocess.SubprocessError, ValueError):
                    continue
                with self.lock:
                    if self.process is not None or self.ssh != previous or self.stopping.is_set():
                        return False
                    self.ssh = list(candidate)
                    self.endpoint = label if label != self.host else None
                    self._network_refresh_at = -math.inf
                    self._status('searching', 'SSH verified; checking vehicle launches at ' + label)
                    self.changed.set()
                if label != self.host:
                    self._remember_addresses([label])
                return True
        except (OSError, subprocess.SubprocessError, ValueError):
            pass
        finally:
            self._next_discovery_at = time.monotonic() + 30.0
        return False

    def select(self, runs):
        if len(runs) > 1:
            return None, "ambiguous", "Multiple vehicle launches: " + ", ".join(name for _, name, _ in runs)
        if not runs:
            detail = " (pinned to %s)" % self.container if self.container else ""
            return None, "missing", "No vehicle launch running on %s%s" % (self.host, detail)
        run = runs[0]
        if run == self.ending:
            return None, 'closing', 'Closing the disarmed run and its recording: ' + run[1]
        if self.container and self.container != run[1] and not (
                re.fullmatch("[0-9a-f]{12,64}", self.container) and run[0].startswith(self.container)):
            return None, "missing", "Station pinned to %s; active launch is %s" % (self.container, run[1])
        return run, "connecting", "Connecting to vehicle launch %s" % run[1]

    def _status(self, state, message, target=None):
        with self.lock:
            link = dict(state=state, target=target, message=message)
            if self.link and all(self.link[k] == v for k, v in link.items()):
                return
            token = time.time()
            if self.link and token <= self.link['t']:
                token = math.nextafter(self.link['t'], math.inf)
            self.link = dict(link, t=token)
            self._command_sequences.clear()
            self.emit(pi_link=self.link, event="pi: " + message)

    def _attach(self, target):
        with self.lock:
            self._status("connecting", "Connecting to vehicle launch %s" % target[1], target[1])
            command = ("docker exec -i %s bash -c 'source /workspace/install/setup.bash && "
                       "exec ros2 run tvc_control telemetry_stream'") % target[0]
            process = subprocess.Popen([*self.ssh, command], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                       stderr=subprocess.STDOUT, text=True, errors="replace", bufsize=1)
            self.target, self.process = target, process
        threading.Thread(target=self._read_stream, args=(process, target[1]), daemon=True).start()

    def _read_stream(self, process, name):
        error = ""
        try:
            for line in process.stdout:
                try:
                    data = json.loads(line)
                except ValueError:
                    error = line.strip()[-220:]
                    continue
                if not isinstance(data, dict) or "t" not in data:
                    continue
                with self.lock:
                    if self.process is not process:
                        break
                    if self.link["state"] not in ('unverified', 'closing'):
                        self._status("live", "Vehicle telemetry from %s" % name, name)
                    data["t_vehicle"] = data.pop("t")
                    self.emit(**data)
        finally:
            with self.lock:
                if self.process is process:
                    self._detach()
                    self._status("disconnected", "Telemetry ended in %s%s" %
                                 (name, ": " + error if error else ""), name)
            process.stdout.close()
            process.wait()
            if not self.stopping.wait(3.0):
                self.changed.set()

    def _detach(self):
        with self.lock:
            process, self.process = self.process, None
            self.target = None
            if process is not None:
                try:
                    process.stdin.close()
                except BrokenPipeError:
                    pass
                if process.poll() is None:
                    process.terminate()

    def produce(self):
        self._status("searching", "Checking vehicle launches on " + self.host)
        try:
            while not self.stopping.is_set():
                self.network_pending()  # Expired transition requests produce one explicit failure status.
                try:
                    target, state, message = self.select(self.discover())
                    with self.lock:
                        if self.stopping.is_set():
                            break
                        closing_stream = (state == 'closing' and self.target == self.ending and
                                          self.process is not None and self.process.poll() is None)
                        if target != self.target and not closing_stream:
                            self._detach()
                        if target is None:
                            # Keep STOP usable until the known closing process
                            # actually exits. Feature commands are excluded by
                            # ending, including while its disarm check runs.
                            self._status(state, message, self.target[1] if closing_stream else None)
                        elif self.process is None:
                            self._attach(target)
                        elif self.link["state"] == "unverified":
                            self._status("connecting", message, target[1])
                    self._refresh_network()
                except (OSError, subprocess.SubprocessError, ValueError) as exc:
                    detail = (getattr(exc, "stderr", None) or "").strip().splitlines()
                    if isinstance(exc, subprocess.TimeoutExpired):
                        message = "Pi inventory timed out"
                    else:
                        message = "Pi inventory unavailable: " + (detail[-1] if detail else type(exc).__name__)
                    with self.lock:
                        if self.process is None:
                            self._status("offline", message)
                        else:
                            # An inventory failure need not take down an existing STOP path.
                            self._status("unverified", message + "; retaining telemetry from " +
                                         self.target[1], self.target[1])
                    # A Docker inventory/parse error does not imply a changed Pi address.
                    if (isinstance(exc, (OSError, subprocess.TimeoutExpired)) or
                            isinstance(exc, subprocess.CalledProcessError) and exc.returncode == 255):
                        self._recover_endpoint()
                self.changed.wait(10.0 if self.process else 3.0)
                self.changed.clear()
        finally:
            self._detach()

    def send_arm(self, link_time, request_id=None):
        """Check the actual run again on click, without blocking STOP or receiving new telemetry."""
        if request_id is not None and (not isinstance(request_id, str) or
                not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', request_id)):
            return False
        with self.lock:
            if (self.process is None or self.link["state"] not in ('live', 'unverified') or self.link["t"] != link_time
                    or self.network_pending()):
                return False
            process, target = self.process, self.target
        try:
            selected, _, _ = self.select(self.discover())
        except (OSError, subprocess.SubprocessError, ValueError):
            with self.lock:
                if self.process is process:
                    self._status("unverified", "Could not recheck vehicle launches; retaining telemetry from " +
                                 target[1], target[1])
                    self.changed.set()
            return False
        with self.lock:
            if selected != target:
                self.changed.set()
                return False
            if (self.process is not process or self.link["state"] not in ('live', 'unverified') or self.link["t"] != link_time or
                    self.target == self.ending):
                return False
            return self._write('arm' if request_id is None else 'arm ' + request_id)

    def _send_bound(self, command, link_time, feature, client=None, sequence=None):
        """Write once to this exact stream; Pi decides whether the operation is usable.

        A newer explicit OFF/STOP supersedes an earlier request that reaches HTTP
        late. No request is queued, retried, or carried into a replacement stream.
        """
        with self.lock:
            if (self.process is None or self.target is None or not self.link or
                    self.link['state'] not in ('live', 'unverified') or self.link['t'] != link_time or
                    self.target == self.ending):
                return False
            if client is not None or sequence is not None:
                if (not isinstance(client, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', client)
                        or type(sequence) is not int or not 0 < sequence <= 2**53 - 1):
                    return False
                key = (client, feature, link_time)
                if sequence <= self._command_sequences.get(key, 0):
                    return False
                # Keep ordering for pages used in this link epoch. Eviction can
                # resurrect an old ON after a newer OFF; a page-count limit can
                # block OFF after many reloads. Link generation changes clear it.
                self._command_sequences[key] = sequence
            return self._write(command)

    def send_position_hold(self, command, link_time, client=None, sequence=None):
        """Address only the stream selected by this page; no cached readiness gate."""
        if command not in ('position_hold_on', 'position_hold_off'):
            return False
        return self._send_bound(command, link_time, 'position_hold', client, sequence)

    def valid_altitude_target(self, target_m):
        return self.altitude_hold_settings.valid_target(target_m)

    def send_altitude_hold(self, action, link_time, target_m=None, client=None, sequence=None):
        if action not in ('on', 'off', 'target') or (action != 'off' and not self.valid_altitude_target(target_m)):
            return False
        command = 'altitude_hold_' + action
        if action != 'off':
            command += ' %.1f' % target_m
        return self._send_bound(command, link_time, 'altitude_hold', client, sequence)

    def send_position_test(self, action, link_time, pattern=None, client=None, sequence=None):
        if action not in ('start', 'stop') or (action == 'start' and pattern not in self.position_test_patterns):
            return False
        command = 'position_test_start ' + pattern if action == 'start' else 'position_test_stop'
        return self._send_bound(command, link_time, 'position_test', client, sequence)

    def send_controller(self, method, gains, link_time):
        """Switch the attitude law and gains on the Pi; the controller refuses while armed."""
        if (not isinstance(method, str) or not isinstance(gains, str)
                or not re.fullmatch(r'[a-z_]{1,32}', method) or not re.fullmatch(r'[a-z_]{1,32}', gains)):
            return False
        return self._send_bound('controller %s %s' % (method, gains), link_time, 'controller')

    def send_landing(self, action, link_time, client=None, sequence=None):
        if action not in ('on', 'off'):
            return False
        return self._send_bound('landing_' + action, link_time, 'landing', client, sequence)

    def send(self, text):
        with self.lock:
            protected = ('arm', 'position_hold_on', 'position_hold_off',
                         'altitude_hold_on', 'altitude_hold_off', 'altitude_hold_target',
                         'position_test_start', 'position_test_stop', 'landing_on', 'landing_off',
                         'controller')
            parts = text.split(maxsplit=1)
            return (bool(parts) and parts[0] not in protected and '\n' not in text
                    and '\r' not in text and self._write(text))

    def _write(self, text):
        process = self.process
        if process is None or process.poll() is not None:
            return False
        try:
            process.stdin.write(text + "\n")
            process.stdin.flush()
            return True
        except (OSError, ValueError):
            return False

    def close(self):
        super().close()
        self.changed.set()
        self._detach()


class RadioSource(Source):
    """Listen on the chosen serial port and reconnect there if it is unplugged."""

    name = "radio"
    provides = ("radio",)

    def __init__(self, frames, port, baud=57600, save=None):
        super().__init__(frames)
        self.port, self.baud, self.save = port, baud, save

    def produce(self):
        import serial
        waiting = False
        with (open(self.save, "ab") if self.save else nullcontext()) as log:
            while not self.stopping.is_set():
                try:
                    with serial.Serial(self.port, self.baud, timeout=0.1) as link:
                        waiting = False
                        self.note("listening on %s at %d baud" % (self.port, self.baud))
                        self._listen(link, log)
                except serial.SerialException as error:
                    if not waiting:
                        self.emit(radio={})
                        self.note("waiting for %s: %s" % (self.port, error))
                        waiting = True
                    self.stopping.wait(3.0)

    def _listen(self, link, log):
        from sik_listen import frames as mavlink_frames

        convert = px4_attitude_converter()
        buffer, state, count, bad, window = bytearray(), {}, 0, 0, time.time()
        while not self.stopping.is_set():
            buffer.extend(link.read(4096))
            for version, system, message, payload, raw in mavlink_frames(buffer):
                if payload is None:
                    bad += 1
                    continue
                count += 1
                if log and version == 2:
                    log.write(struct.pack(">Q", int(time.time() * 1e6)) + raw)
                text = decode_mavlink(system, message, payload, state, convert)
                if text:
                    self.note(text)
            now = time.time()
            if now - window >= 0.25:
                state.update(frames_per_s=count / (now - window), crc_failures=bad)
                count, window = 0, now
                self.emit(radio=dict(state))


def px4_attitude_converter():
    """Function taking a PX4 attitude quaternion to (pitch, yaw, roll, tilt) in degrees, in the
    project's convention, with the heading at the first sample as the reference (as the bridge)."""
    from tvc_control.config import load_px4
    from tvc_control.control.mathx import quat_to_euler, tilt_angle
    from tvc_control.ros.px4_convert import frame_matrix, px4_heading, state_from_px4

    mounting = math.radians(load_px4()["mounting"]["forward_to_body_x_deg"])
    body = frame_matrix(mounting)
    world = []

    def convert(q):
        if not world:
            world.append(frame_matrix(px4_heading(q) + mounting))
        quat = state_from_px4(q, (0, 0, 0), (0, 0, 0), (0, 0, 0), False, body, world[0])[2]
        pitch, yaw, roll = (math.degrees(a) for a in quat_to_euler(quat))
        return pitch, yaw, roll, math.degrees(tilt_angle(quat))

    return convert


def decode_gps(data):
    """PX4 GPS_RAW_INT, with the MAVLink payload zero-padded by the caller."""
    timestamp, latitude_e7, longitude_e7, altitude_mm = struct.unpack_from("<Qiii", data)
    fix, satellites = data[28:30]
    hacc_mm, vacc_mm = struct.unpack_from("<II", data, 34)  # accuracy extensions, distinct from DOP
    latitude, longitude = latitude_e7 / 1e7, longitude_e7 / 1e7
    # PX4 uses 8 for extrapolation. Only receiver fixes provide a measured track.
    has_position = (timestamp != 0 and 2 <= fix <= 6 and
                    -90 <= latitude <= 90 and -180 <= longitude <= 180)
    has_height = has_position and fix >= 3 and -0x80000000 < altitude_mm < 0x7FFFFFFF
    return dict(fix=fix, satellites=None if satellites == 255 else satellites,
                lat_deg=latitude if has_position else None,
                lon_deg=longitude if has_position else None,
                altitude_msl_m=altitude_mm / 1000.0 if has_height else None,
                hacc_m=hacc_mm / 1000.0 if has_position and 0 < hacc_mm < 0xFFFFFFFF else None,
                vacc_m=vacc_mm / 1000.0 if has_height and 0 < vacc_mm < 0xFFFFFFFF else None,
                sample_t=time.time() if timestamp else None)


def decode_mavlink(system, message, payload, state, convert):
    """Fold one MAVLink message into `state`. Returns a text for the event log, or None."""
    data = payload + bytes(64)
    if message == 0 and system == 1:                       # HEARTBEAT from PX4
        custom_mode, _type, autopilot, base_mode = struct.unpack_from("<IBBB", data)
        if autopilot != 12:
            return None
        armed = bool(base_mode & 0x80)
        mode = MAIN_MODES.get((custom_mode >> 16) & 0xFF, str((custom_mode >> 16) & 0xFF))
        changed = (armed, mode) != (state.get("armed"), state.get("mode")) and "armed" in state
        state.update(armed=armed, mode=mode, heartbeat_t=time.time())
        return "PX4 %s, mode %s" % ("ARMED" if armed else "disarmed", mode) if changed else None
    if message == 1 and system == 1:                       # SYS_STATUS
        voltage, current = struct.unpack_from("<Hh", data, 14)
        state.update(battery_v=voltage / 1000.0 if voltage != 0xFFFF else None,
                     battery_a=current / 100.0 if current != -1 else None)
    elif message == 24 and system == 1:                    # GPS_RAW_INT from PX4
        state["gps"] = decode_gps(data)
    elif message == 31 and system == 1:                    # ATTITUDE_QUATERNION
        q = struct.unpack_from("<4f", data, 4)
        if abs(sum(v * v for v in q) - 1.0) < 0.05:
            pitch, yaw, roll, tilt = convert(q)
            state.update(pitch=pitch, yaw=yaw, roll=roll, tilt=tilt, attitude_t=time.time())
    elif message == 65 and system == 1:                    # RC_CHANNELS
        channels = struct.unpack_from("<18H", data, 4)
        state.update(rc_channels=list(channels[:8]), rc_rssi=data[41])
    elif message == 109:                                   # RADIO_STATUS, from the radio itself
        _errors, _fixed, rssi, remote, _txbuf, noise, remote_noise = struct.unpack_from("<HHBBBBB", data)
        state.update(rssi=rssi, remote_rssi=remote, noise=noise, remote_noise=remote_noise)
    elif message == 253 and system == 1:                   # STATUSTEXT
        return "PX4: " + data[1:51].split(b"\0")[0].decode(errors="replace").strip()
    return None


class ReplaySource(Source):
    """Play a recording back at the speed it was made (or faster)."""

    name = "replay"
    provides = ("pi", "radio")

    def __init__(self, frames, path, speed=1.0):
        super().__init__(frames)
        self.path, self.speed = path, speed

    def produce(self):
        first = start = None
        with open(self.path, encoding="utf-8") as recording:
            for line in recording:
                if self.stopping.is_set():
                    return
                frame = json.loads(line)
                if first is None:
                    first, start = frame["t"], time.time()
                replay_t = start + (frame["t"] - first) / self.speed
                wait = replay_t - time.time()
                if wait > 0 and self.stopping.wait(wait):
                    break
                gps = (frame.get("radio") or {}).get("gps")
                if gps and gps.get("sample_t") is not None:
                    # Replay the same cached sample at one instant, keeping its actual age for the fix display.
                    gps["recorded_age_s"] = frame["t"] - gps["sample_t"]
                    gps["sample_t"] = start + (gps["sample_t"] - first) / self.speed
                radio = frame.get("radio") or {}
                heartbeat = radio.get("heartbeat_t")
                if isinstance(heartbeat, (int, float)) and not isinstance(heartbeat, bool) and math.isfinite(heartbeat):
                    # Preserve the recorded heartbeat age even at fast replay speeds.
                    radio["heartbeat_t"] = replay_t - (frame["t"] - heartbeat)
                frame["t"] = replay_t
                self.frames.put(frame)
        self.emit(src="replay", event="replay: end of %s" % self.path)


class DemoSource(Source):
    """A rehearsed flight played at real speed, shaped like the Pi's and the radio's frames."""

    name = "demo"
    provides = ("pi", "radio")
    can_stop = True         # STOP ends the rehearsed flight, as it would end a real one

    def __init__(self, frames, loop=True):
        super().__init__(frames)
        self.loop = loop
        self.stop_requested = threading.Event()

    def send(self, text):
        if text.startswith("stop"):
            self.stop_requested.set()
        return True

    def produce(self):
        from tvc_control.flight_sim import PHASES, FlightConfig, push, simulate_flight

        self.note("computing a rehearsal: take-off, 0.5 m held, two light pushes, landing")
        r = simulate_flight(FlightConfig(hold_s=20.0, t_final=34.0, pilot_holds_position=True,
                                         pushes=(push(11.0, 0.3, 0.12, 30.0), push(18.0, 0.3, 0.15, 200.0))))
        events, t = list(r["events"]), r["t_s"]
        value = lambda key, i: float(r[key][i])
        number = lambda key, i: None if math.isnan(r[key][i]) else float(r[key][i])
        while not self.stopping.is_set():
            start, done, reason, stopped = time.time(), 0, "", False
            self.stop_requested.clear()
            for i in range(0, len(t), 5):                   # 100 Hz rehearsal -> 20 Hz frames
                if self.stopping.wait(max(0.0, start + t[i] - time.time())):
                    return
                if self.stop_requested.is_set() and not stopped and bool(r["armed"][i]):
                    stopped, reason = True, "operator stop (ground station)"
                    self.emit(src="pi", event="vehicle: stop: " + reason)
                while done < len(events) and events[done][0] <= t[i]:
                    text = events[done][1]
                    self.emit(src="pi", event="vehicle: " + text)
                    if text.startswith(("landed", "stop: ")):
                        reason = text.replace("stop: ", "")
                    done += 1
                armed = bool(r["armed"][i]) and not stopped
                phase = PHASES[int(r["phase"][i])]
                thrust = value("thrust_N", i) if phase in ("climb", "fly", "land") and armed else 0.0
                self.emit(src="pi", t_vehicle=float(t[i]), ap=dict(
                    armed=armed, offboard=armed, preflight_ok=True, mode="Offboard", height_valid=True,
                    rc=True, throttle=0.0, sticks=[value("stick_right", i), value("stick_forward", i), 0.0],
                    kill_visible=True, kill=False, battery_v=round(value("battery_V", i), 2),
                    battery_a=round(1.95 * value("thrust_N", i) + 1.2, 1), stopping=False,
                    end_reason=reason, state_age_ms=8.0, loop_ms=1.2), ctl=dict(
                    phase=phase if armed else "idle", note="",
                    att=[value(k, i) for k in ("pitch_deg", "yaw_deg", "roll_deg")], err=[0.0, 0.0, 0.0],
                    rate=[value(k, i) for k in ("rate_x_dps", "rate_y_dps", "rate_z_dps")],
                    rate_target=[0.0, 0.0, 0.0], tilt=value("tilt_deg", i),
                    height=value("height_est_m", i), height_target=number("height_target_m", i),
                    climb=value("climb_mps", i), thrust=thrust, hold=False,
                    dt_ms=10.0, age_ms=8.0, compute_ms=0.4), cmd=dict(
                    inner=value("gimbal_inner_cmd_deg", i) if armed else 0.0,
                    outer=value("gimbal_outer_cmd_deg", i) if armed else 0.0,
                    motor_a=value("motor_a", i) if armed else 0.0, motor_b=value("motor_b", i) if armed else 0.0,
                    tau_p=value("tau_p_Nm", i), sat=[bool(r["sat_gimbal"][i]) and armed, False, False]))
                if i % 25 == 0:                             # the radio is slower
                    self.emit(src="radio", radio=dict(
                        armed=armed, mode="Offboard", heartbeat_t=time.time(), attitude_t=time.time(),
                        pitch=value("pitch_deg", i), yaw=value("yaw_deg", i), roll=value("roll_deg", i),
                        tilt=value("tilt_deg", i), battery_v=round(value("battery_V", i), 2), battery_a=None,
                        rssi=205, remote_rssi=198, noise=52, remote_noise=55, frames_per_s=14.0, crc_failures=0))
            if not self.loop:
                return
            self.note("rehearsal ended: starting again")
            self.stopping.wait(4.0)
