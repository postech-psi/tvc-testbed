"""Operator-requested vehicle launches and mode selection from the laptop station."""
import datetime
import json
import shlex
import subprocess
import threading
import time

import yaml

from .sources import ROOT

DISARMED_UNKNOWN = 'Require a live disarmed status check'

# This check runs inside the new container before any bridge/controller starts.
# Reuse the installed read-only DDS collector, including PX4's own message constants.
DISARMED_CHECK = """import rclpy
from rclpy.node import Node
from px4_msgs.msg import VehicleStatus
from tvc_control.ros.px4_status import collect, report
rclpy.init()
node = Node('station_start_check')
got = collect(node, 3.0)
print('\\n'.join(report(got)), flush=True)
status = got.get('status')
node.destroy_node()
rclpy.shutdown()
if status is None or status.arming_state != VehicleStatus.ARMING_STATE_DISARMED:
    raise SystemExit('Run withheld: require a live, disarmed Pixhawk')
"""


class RunControl:
    def __init__(self, source):
        self.source = source
        self.lock = threading.Lock()
        self.poweroff_until = 0.0
        path = ROOT / 'src/tvc_control/tvc_control/settings/station.yaml'
        self.config = yaml.safe_load(path.read_text(encoding='utf-8'))

    def choices(self):
        return dict(presets=self.config['presets'], gains=self.config['gains'],
                    attitude_controllers=self.config['attitude_controllers'],
                    can_start=self.source.container is None,
                    can_poweroff=True,
                    poweroff_wait_s=max(0.0, self.poweroff_until - time.monotonic()))

    def request(self, action, options, hub):
        if not self.lock.acquire(blocking=False):
            return dict(sent=False, reason='Another run operation is in progress')
        try:
            if time.monotonic() < self.poweroff_until:
                raise ValueError('Pi shutdown requested. Wait for the solid red LED before disconnecting power')
            if self.source.network_pending():
                raise ValueError('Pi network transition is still pending')
            if action == 'network':
                return self.network_mode(options, hub)
            if action == 'poweroff':
                return self.poweroff(options, hub)
            if action == 'start':
                return self.start(options)
            return self.existing(action, options, hub)
        except (OSError, TypeError, ValueError, subprocess.SubprocessError) as error:
            detail = getattr(error, 'stderr', '') or str(error)
            if isinstance(detail, bytes):
                detail = detail.decode('utf-8', errors='replace')
            detail = detail.strip()
            return dict(sent=False, reason=detail[-500:])
        finally:
            self.lock.release()

    def start(self, options):
        preset = self.config['presets'].get(options.get('preset'))
        gain = options.get('gains')
        method = options.get('attitude_controller', 'pi')
        methods = self.config['attitude_controllers']
        if not isinstance(method, str) or method not in methods:
            raise ValueError('Choose one of the displayed attitude controllers')
        if preset is None or gain not in self.config['gains']:
            raise ValueError('Choose one of the displayed run setups and gain profiles')
        if self.source.container is not None:
            raise ValueError('Run creation requires the station automatic connection mode')
        if self.source.discover():
            raise ValueError('A vehicle launch already exists. Attach to it or end it while disarmed')

        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        name = 'station_%s_%s_%s' % (method, gain, stamp)
        log = '/logs/%s_start.log' % name
        values = {key: preset[key] for key in
                  ('motors_enabled', 'motor_limit', 'vertical', 'pilot_lean_supported')}
        values.update(run=name, gains=gain)
        if method != 'pi':
            values['attitude_controller'] = method
        launch = ['ros2', 'launch', 'tvc_control', 'vehicle.launch.py']
        launch += ['%s:=%s' % (key, str(value).lower()) for key, value in values.items()]
        inner = ('exec >' + shlex.quote(log) + ' 2>&1; '
                 'source /workspace/install/setup.bash && python3 -c ' + shlex.quote(DISARMED_CHECK) +
                 ' && exec ' + shlex.join(launch))
        # A fixed Docker name also prevents duplicate starts from separate station processes.
        command = ('cd ~/tvc-testbed/docker/pi && vcgencmd get_throttled && '
                   'docker compose run --detach --rm --name tvc-station-run ros bash -c ' + shlex.quote(inner))
        self.remote(command, 20)
        # Starting a run is separate from choosing Offboard or requesting ARM.
        self.source.changed.set()
        for _ in range(10):
            runs = self.source.discover()
            if len(runs) == 1 and runs[0][1] == 'tvc-station-run':
                return dict(sent=True, reason='%s with %s started. ARM when live data arrives'
                            % (methods[method], gain))
            if runs:
                raise ValueError('Vehicle run inventory changed. Check the displayed active run')
            self.source.stopping.wait(0.5)
        result = self.remote('tail -c 1500 ~/tvc-logs/%s_start.log' % name, 5)
        raise ValueError('Controller did not start. ' + result.stdout.strip())

    def remote(self, command, timeout):
        return subprocess.run([*self.source.ssh, command], stdin=subprocess.DEVNULL,
                              capture_output=True, text=True, timeout=timeout, check=True)

    def network_mode(self, options, hub):
        mode = options.get('mode')
        if mode not in ('campus', 'hotspot'):
            raise ValueError('Choose campus Wi-Fi or the Pi hotspot')
        try:
            token = float(options.get('link'))
        except (TypeError, ValueError):
            raise ValueError('Pi connection changed; check its current status') from None
        with self.source.lock:
            link = self.source.link
            network = self.source.network_snapshot()
            if (not link or link['state'] not in ('live', 'missing') or link['t'] != token):
                raise ValueError('Pi connection changed; check its current status')
            if not network['available'] or not 0 <= time.time() - network['updated_t'] <= 15.0:
                raise ValueError('Require fresh Pi network status')
        allowed, reason = hub.network_disarmed()
        if not allowed:
            if reason != DISARMED_UNKNOWN:
                raise ValueError(reason)
            # END RUN closes bridge telemetry. Check PX4 directly on demand so
            # the operator can still change Wi-Fi without a connected radio.
            active = self.source.discover()
            if len(active) > 1:
                raise ValueError('Multiple vehicle launches; check the active run')
            inner = ('source /workspace/install/setup.bash && python3 -c ' +
                     shlex.quote(DISARMED_CHECK))
            prefix = ('docker exec ' + shlex.quote(active[0][0]) if active else
                      'cd ~/tvc-testbed/docker/pi && docker compose run --rm -T '
                      '--name tvc-network-status-check ros')
            self.remote(prefix + ' bash -c ' + shlex.quote(inner), 15)
            with self.source.lock:
                if self.source.link['t'] != token:
                    raise ValueError('Pi connection changed; check its current status')
            allowed, reason = hub.network_disarmed()
            if not allowed and reason != DISARMED_UNKNOWN:
                raise ValueError(reason)
        started = time.monotonic()
        self.source.begin_network_request(mode, started)
        try:
            try:
                result = self.remote('sudo -n /usr/local/sbin/tvc-network-mode request ' + mode, 8)
                output = result.stdout
            except subprocess.CalledProcessError as error:
                if error.returncode != 1 or not error.stdout:
                    raise
                output = error.stdout  # The helper returns a safe JSON rejection with exit status 1.
            data = json.loads(output)
            if not isinstance(data, dict) or data.get('accepted') is not True:
                if isinstance(data, dict):
                    self.source.network_requested(data, started)
                raise ValueError((data.get('reason') if isinstance(data, dict) else None)
                                 or 'Pi did not accept the network request')
            self.source.network_requested(data, started)
        finally:
            self.source.network_request_finished()
        return dict(sent=True, reason='Pi network change requested; waiting for confirmed status',
                    network=self.source.network_snapshot())

    def poweroff(self, options, hub):
        if options.get('confirmed') is not True:
            raise ValueError('Confirm closing the disarmed run and powering off the Pi')
        self.reject_known_armed(hub)
        exit_warning = ''
        active = self.source.discover()
        if active:
            self.existing('end', options, hub)
            try:
                result = self.remote('docker wait ' + active[0][0], 30)
            except subprocess.CalledProcessError as error:
                # A Compose --rm container may disappear before docker wait attaches.
                if 'No such container' not in (error.stderr or ''):
                    raise
            else:
                code = result.stdout.strip()
                if not code.isdecimal() or not 0 <= int(code) <= 255:
                    raise ValueError('Run exit was not confirmed. Pi shutdown withheld')
                if code != '0':
                    exit_warning = 'Run exited with status %s; inspect its saved logs. ' % code
        if self.source.discover():
            raise ValueError('A vehicle launch is still running. Pi shutdown withheld')

        # With no controller running, reuse the same read-only DDS precheck as START RUN.
        check = 'source /workspace/install/setup.bash && python3 -c ' + shlex.quote(DISARMED_CHECK)
        self.remote('cd ~/tvc-testbed/docker/pi && docker compose run --rm -T ros bash -c ' +
                    shlex.quote(check), 15)
        if self.source.discover():
            raise ValueError('A vehicle launch appeared during the check. Pi shutdown withheld')
        self.reject_known_armed(hub)
        hub.stop_recording()
        # The short timer lets SSH acknowledge the request before the Pi takes its link down.
        self.remote('test -x /usr/sbin/poweroff && sudo -n systemd-run --quiet '
                    '--unit=tvc-station-poweroff --on-active=2s '
                    '--timer-property=AccuracySec=1s /usr/sbin/poweroff', 8)
        self.poweroff_until = time.monotonic() + 10.0
        return dict(sent=True, poweroff_wait_s=10.0,
                    reason=exit_warning + 'Pi shutdown requested. Wait for its solid red LED before disconnecting power')

    @staticmethod
    def reject_known_armed(hub):
        allowed, reason = hub.network_disarmed()
        if not allowed and reason != DISARMED_UNKNOWN:
            raise ValueError('Operation requires the vehicle to be disarmed')

    def require_target(self, target, token):
        with self.source.lock:
            link = self.source.link
            if (target is None or target != self.source.target or target == self.source.ending or
                    not link or link['state'] not in ('live', 'unverified') or token != link['t']):
                raise ValueError('Run connection changed. Check the displayed run before trying again')

    def existing(self, action, options, hub):
        if action not in ('offboard', 'end'):
            raise ValueError('Unknown run operation')
        if action == 'end' and options.get('confirmed') is not True:
            raise ValueError('Confirm closing this disarmed run and its recording')
        target, _, _ = self.source.select(self.source.discover())
        self.require_target(target, options.get('link'))
        self.reject_known_armed(hub)
        check = ('docker exec %s bash -c ' % target[0] + shlex.quote(
            'source /workspace/install/setup.bash && python3 -c ' + shlex.quote(DISARMED_CHECK)))
        if action == 'offboard':
            command = (check + ' && docker exec %s bash -c ' % target[0] + shlex.quote(
                'source /workspace/install/setup.bash && '
                'ros2 run tvc_control px4_command --ros-args -p action:=offboard'))
            result = self.remote(command, 15)
            if "offboard: answer ['accepted']" not in result.stdout:
                raise ValueError(result.stdout.strip() or 'PX4 did not accept Offboard')
            return dict(sent=True, reason='PX4 accepted Offboard; wait for the ARM readiness display')
        with self.source.lock:
            self.require_target(target, options.get('link'))
            self.source.ending = target
            self.source._status('closing', 'Closing the disarmed run and its recording: ' + target[1], target[1])
        try:
            self.remote(check + ' && docker kill --signal=SIGINT ' + target[0], 15)
        except (OSError, ValueError, subprocess.SubprocessError):
            with self.source.lock:
                if self.source.ending == target:
                    self.source.ending = None
                    if self.source.target == target:
                        self.source._status('unverified', 'Run closure failed; checking the current run', target[1])
            self.source.changed.set()
            raise
        self.source.changed.set()
        return dict(sent=True, reason='Run closure requested; wait for recording to finish')
