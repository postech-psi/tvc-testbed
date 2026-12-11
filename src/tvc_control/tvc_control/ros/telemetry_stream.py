"""Print the vehicle's live state as one JSON object per line, and take a stop on standard input.

Made to be run through SSH, so the ground station needs no open port and no network setting
on the laptop:

    ssh ugrp3-wifi "cd ~/tvc-testbed/docker/pi && docker compose run --rm -T ros \\
        ros2 run tvc_control telemetry_stream"

Each line has the newest AutopilotState ("ap"), ControlDebug ("ctl") and ActuatorCommand
("cmd"); a part is missing until its first message arrives. Lines typed into standard input:

    stop [reason]    end the flight: motors off, gimbal centred, disarm
    arm [request_id] request ordinary arming with current bridge and pilot checks
    position_hold_on  request GPS horizontal hold; controller confirms readiness
    position_hold_off return horizontal control to the transmitter
    altitude_hold_on <height_m> select a configured relative-height preset after takeoff
    altitude_hold_target <height_m> change the preset while altitude hold is enabled
    altitude_hold_off return vertical control to the transmitter
    position_test_start <pattern> select a finite flight experiment
    position_test_stop cancel the experiment without sending flight STOP
    landing_on request constant descent; operator confirms contact and disarms
    landing_off return vertical control to the transmitter
    controller METHOD GAINS  switch the attitude law and gain profile while disarmed

This is a convenience, not the safety path: it depends on Wi-Fi. The transmitter's kill
switch does not.
"""
import json
import math
import queue
import re
from collections import deque
import sys
import threading
import time

import rclpy
from px4_msgs.msg import VehicleCommand, VehicleCommandAck
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from tvc_control.ros.lifecycle import spin
from tvc_msgs.msg import ActuatorCommand, AutopilotState, ControlDebug
from tvc_control.config import load_flight, load_px4
from tvc_control.control.arming import arm_block_reason
from tvc_control.control.motion import FLIGHT_TEST_PATTERNS
from tvc_control.control.sequence import AltitudeHoldSettings
from tvc_control.ros.px4_command import RESULTS, vehicle_command
from tvc_control.ros.px4_status import px4_qos

ARM_REQUEST_ID = re.compile(r'[A-Za-z0-9_-]{1,64}')


def clean(value, digits=4):
    """A float JSON can carry: rounded, and None instead of NaN or infinity."""
    value = float(value)
    return round(value, digits) if math.isfinite(value) else None


def autopilot_dict(m: AutopilotState):
    return dict(armed=m.armed, offboard=m.offboard, preflight_ok=m.preflight_ok, mode=m.mode,
                height_valid=m.height_valid, rc=m.rc_valid, throttle=clean(m.throttle),
                sticks=[clean(m.stick_roll), clean(m.stick_pitch), clean(m.stick_yaw)],
                kill_visible=m.kill_switch_visible, kill=m.kill_switch,
                battery_v=clean(m.battery_v, 2), battery_a=clean(m.battery_a, 2),
                stopping=m.stopping, end_reason=m.end_reason,
                state_age_ms=clean(1e3 * m.state_age_s, 2), loop_ms=clean(1e3 * m.loop_s, 2))


def debug_dict(m: ControlDebug):
    return dict(phase=m.phase, note=m.note, att=[clean(v, 3) for v in m.attitude_deg],
                err=[clean(v, 3) for v in m.error_deg], rate=[clean(v, 2) for v in m.rate_dps],
                rate_target=[clean(v, 2) for v in m.rate_target_dps], tilt=clean(m.tilt_deg, 3),
                height=clean(m.height_m, 3), height_target=clean(m.height_target_m, 3),
                climb=clean(m.climb_mps, 3),
                thrust=clean(m.thrust_n, 3), hold=m.hold_integrators, dt_ms=clean(1e3 * m.dt_s, 2),
                age_ms=clean(1e3 * m.state_age_s, 2), compute_ms=clean(1e3 * m.compute_s, 3),
                position_hold_state=getattr(m, 'position_hold_state', 'unavailable'),
                position_hold_reason=getattr(m, 'position_hold_reason', 'Controller does not report GPS hold'),
                position_hold_enabled=getattr(m, 'position_hold_enabled', False),
                position_hold_ready=getattr(m, 'position_hold_ready', False),
                position_error_x_m=clean(getattr(m, 'position_error_x_m', math.nan), 3),
                position_error_y_m=clean(getattr(m, 'position_error_y_m', math.nan), 3),
                position_reference_x_m=clean(getattr(m, 'position_reference_x_m', math.nan), 3),
                position_reference_y_m=clean(getattr(m, 'position_reference_y_m', math.nan), 3),
                altitude_hold_state=getattr(m, 'altitude_hold_state', 'unavailable'),
                altitude_hold_reason=getattr(m, 'altitude_hold_reason', 'Controller does not report altitude hold'),
                altitude_hold_enabled=getattr(m, 'altitude_hold_enabled', False),
                altitude_hold_active=getattr(m, 'altitude_hold_active', False),
                altitude_hold_target_m=clean(getattr(m, 'altitude_hold_target_m', math.nan), 3),
                altitude_reference_ready=getattr(m, 'altitude_reference_ready', False),
                position_test_state=getattr(m, 'position_test_state', 'unavailable'),
                position_test_reason=getattr(m, 'position_test_reason', 'Controller does not report GPS tests'),
                position_test_pattern=getattr(m, 'position_test_pattern', ''),
                position_test_active=getattr(m, 'position_test_active', False),
                position_test_ready=getattr(m, 'position_test_ready', False),
                position_test_leg=getattr(m, 'position_test_leg', 0),
                position_test_legs=getattr(m, 'position_test_legs', 0),
                position_target_x_m=clean(getattr(m, 'position_target_x_m', math.nan), 3),
                position_target_y_m=clean(getattr(m, 'position_target_y_m', math.nan), 3),
                xz_offset_m=clean(getattr(m, 'xz_offset_m', math.nan), 3),
                position_test_origin_x_m=clean(getattr(m, 'position_test_origin_x_m', math.nan), 3),
                position_test_origin_y_m=clean(getattr(m, 'position_test_origin_y_m', math.nan), 3),
                xz_start_reason=getattr(m, 'xz_start_reason', 'controller does not report XZ paths'),
                landing_state=getattr(m, 'landing_state', 'unavailable'),
                landing_reason=getattr(m, 'landing_reason', 'Controller does not report LAND'),
                landing_enabled=getattr(m, 'landing_enabled', False),
                landing_active=getattr(m, 'landing_active', False),
                landing_descend_mps=clean(getattr(m, 'landing_descend_mps', math.nan), 3))


def command_dict(m: ActuatorCommand):
    return dict(inner=clean(math.degrees(m.gimbal_inner_rad), 3),
                outer=clean(math.degrees(m.gimbal_outer_rad), 3),
                motor_a=clean(m.motor_a), motor_b=clean(m.motor_b), tau_p=clean(m.tau_p_nm, 5),
                sat=[m.sat_gimbal, m.sat_roll, m.sat_thrust])


CONTROLLER_WORD = re.compile(r'[a-z_]{1,32}')
OFFBOARD_MAIN_MODE = 6.0   # PX4_CUSTOM_MAIN_MODE_OFFBOARD, as in px4_command

class TelemetryStream(Node):
    """Collect the newest messages and print them at a fixed rate."""

    def __init__(self):
        super().__init__('telemetry_stream')
        rate_hz = float(self.declare_parameter('rate_hz', 20.0).value)
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        events = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                            history=HistoryPolicy.KEEP_LAST, depth=10)
        self.latest = {}
        self.arm_limits = load_px4()["arming"]
        self.altitude_hold_settings = AltitudeHoldSettings(**load_flight().get('altitude_hold', {}))
        self.arm_requests = queue.SimpleQueue()
        self.arm_events = deque()
        self.operator_results = deque()
        self.debug_transitions = {}
        self.ap_received = self.cmd_received = -math.inf
        self.last_command = None
        self.arm_pending_at = None
        self.arm_request_id = None
        self.offboard_pending = False
        self.create_subscription(AutopilotState, '/tvc/autopilot',
                                 self.on_autopilot, qos)
        self.create_subscription(ControlDebug, '/tvc/debug',
                                 self.on_debug, qos)
        self.create_subscription(String, '/tvc/operator_result',
                                 lambda m: self.operator_results.append(m.data), events)
        self.create_subscription(ActuatorCommand, '/tvc/command',
                                 self.on_command, qos)
        self.stop_pub = self.create_publisher(String, '/tvc/stop', events)
        self.position_hold_pub = self.create_publisher(String, '/tvc/position_hold', events)
        self.altitude_hold_pub = self.create_publisher(String, '/tvc/altitude_hold', events)
        self.position_test_pub = self.create_publisher(String, '/tvc/position_test', events)
        self.landing_pub = self.create_publisher(String, '/tvc/landing', events)
        self.controller_pub = self.create_publisher(String, '/tvc/controller', events)
        self.arm_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', px4_qos())
        self.create_subscription(VehicleCommandAck, '/fmu/out/vehicle_command_ack',
                                 self.on_ack, px4_qos())
        self.create_timer(1.0 / rate_hz, self.emit)

    def on_autopilot(self, message):
        self.latest['ap'] = autopilot_dict(message)
        self.ap_received = time.monotonic()
        if message.armed and self.arm_pending_at is not None:
            self.arm_events.append(('PX4 ARMED (ground station request)', self.arm_request_id))
            self.arm_pending_at = None

    def on_command(self, message):
        self.last_command = command_dict(message)
        self.latest['cmd'] = self.last_command
        self.cmd_received = time.monotonic()

    def on_debug(self, message):
        """Keep actual mode transitions and their reasons, without countdown spam."""
        state = debug_dict(message)
        self.latest['ctl'] = state

        def category(reason):
            # Countdown/sample values and waypoint numbers do not define a new
            # operating state. Preserve the full received reason in the event.
            return re.sub(r'[-+]?(?:\d+(?:\.\d*)?|\.\d+)', '#', reason)

        def transition(feature, key, description):
            if self.debug_transitions.get(feature) != key:
                self.debug_transitions[feature] = key
                self.operator_results.append(description)

        gps_state = state['position_hold_state']
        gps_selected = state['position_hold_enabled']
        gps_reason = state['position_hold_reason']
        transition('gps', (gps_state, gps_selected, category(gps_reason)),
                   'GPS HOLD state=%s selected=%s: %s' % (
                       gps_state, 'ON' if gps_selected else 'OFF', gps_reason or 'no reason reported'))

        alt_state = state['altitude_hold_state']
        alt_selected, alt_active = state['altitude_hold_enabled'], state['altitude_hold_active']
        alt_reason = state['altitude_hold_reason']
        transition('altitude', (alt_state, alt_selected, alt_active, category(alt_reason)),
                   'ALT HOLD state=%s selected=%s active=%s: %s' % (
                       alt_state, 'ON' if alt_selected else 'OFF', 'yes' if alt_active else 'no',
                       alt_reason or 'no reason reported'))

        test_state, test_active = state['position_test_state'], state['position_test_active']
        transition('landing', (state['landing_state'], state['landing_enabled'], state['landing_reason']),
                   'LAND state=%s: %s' % (state['landing_state'], state['landing_reason']))
        test_reason = state['position_test_reason']
        paused = test_active and test_reason.startswith('test paused:')
        transition('motion', (test_state, test_active, paused, category(test_reason)),
                   'GPS TEST state=%s: %s' % (
                       'paused' if paused else test_state, test_reason or 'no reason reported'))

        phase, note = state['phase'], state['note']
        if phase or note:
            # Low-thrust notes contain a continuously changing demand in newtons.
            # Log entry/exit, not every demand while the allocator remains idle.
            note_category = note.split(':', 1)[0] if ':' in note else category(note)
            transition('flight', (phase, note_category),
                       'FLIGHT phase=%s: %s' % (phase or 'inactive', note or 'control running'))

    def arm_state(self):
        reason = arm_block_reason(self.latest.get('ap'), self.last_command,
                                  time.monotonic() - min(self.ap_received, self.cmd_received),
                                  max_throttle=self.arm_limits['max_throttle'],
                                  timeout_s=self.arm_limits['state_timeout_s'])
        pending = self.arm_pending_at is not None
        return dict(ready=not reason and not pending,
                    reason='ARM REQUESTED' if pending else reason,
                    pending=pending, max_throttle=self.arm_limits['max_throttle'],
                    arm_request_id=self.arm_request_id)

    def request_arm(self, request_id=None):
        state = self.arm_state()
        if not state['ready']:
            if state['pending'] and request_id is not None and request_id == self.arm_request_id:
                self.arm_events.append(('station ARM already requested', request_id))
                return
            # An unrelated withheld request cannot replace the ID of the ARM
            # already awaiting acknowledgment or an observed armed state.
            if not state['pending']:
                self.arm_request_id = request_id
            self.arm_events.append(('station ARM withheld: ' + state['reason'], request_id))
            return
        now_us = self.get_clock().now().nanoseconds // 1000
        self.arm_pending_at = time.monotonic()
        self.arm_request_id = request_id
        if not self.latest.get('ap', {}).get('offboard'):
            # One ARM button: select Offboard first; arm when PX4 reports it (emit()).
            self.arm_pub.publish(vehicle_command(now_us, VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                                                 p1=1.0, p2=OFFBOARD_MAIN_MODE))
            self.offboard_pending = True
            self.arm_events.append(('station selected Offboard; arming when PX4 confirms', request_id))
            return
        self._send_arm(now_us, request_id)

    def _send_arm(self, now_us, request_id):
        # The existing CLI uses the same builder. param2 is zero: ordinary arming.
        self.offboard_pending = False
        self.arm_pub.publish(vehicle_command(now_us, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                                             p1=1.0))
        self.arm_events.append(('station ARM sent to PX4', request_id))

    def on_ack(self, ack):
        if self.arm_pending_at is None or ack.command != VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
            return
        self.arm_events.append(('PX4 ARM: ' + RESULTS.get(ack.result, str(ack.result)), self.arm_request_id))
        if ack.result not in (0, 5):
            self.arm_pending_at = None

    def emit(self):
        if (self.offboard_pending and self.arm_pending_at is not None
                and self.latest.get('ap', {}).get('offboard')):
            self._send_arm(self.get_clock().now().nanoseconds // 1000, self.arm_request_id)
            self.arm_pending_at = time.monotonic()
        if self.arm_pending_at is not None and time.monotonic() - self.arm_pending_at > 3.0:
            self.offboard_pending = False
            self.arm_pending_at = None
            self.arm_events.append(('PX4 ARM: no armed-state confirmation; check vehicle status',
                                    self.arm_request_id))
        while not self.arm_requests.empty():
            self.request_arm(self.arm_requests.get_nowait())
        line = dict(t=round(self.get_clock().now().nanoseconds * 1e-9, 3),
                    arming=self.arm_state(), **self.latest)
        if 'ap' in line:
            # A cached bridge heartbeat is not a fresh PX4 VehicleStatus sample.
            # Expose its receipt age without presenting it as source-status age.
            line['ap'] = dict(line['ap'], received_age_ms=clean(
                1000.0 * max(0.0, time.monotonic() - self.ap_received), 2))
        if not line.get('event') and self.arm_events:
            line['event'], line['arm_request_id'] = self.arm_events.popleft()
        if not line.get('event') and self.operator_results:
            line['event'] = self.operator_results.popleft()
        try:
            sys.stdout.write(json.dumps(line, separators=(',', ':')) + '\n')
            sys.stdout.flush()
        except (BrokenPipeError, OSError):
            raise SystemExit(0)             # the reader went away
        self.latest = {key: value for key, value in self.latest.items() if key == 'ap'}

    def on_line(self, text):
        """One line from standard input. (Not `handle`: that name is rclpy's own.)"""
        word, _, rest = text.strip().partition(' ')
        if word == 'stop':
            self.stop_pub.publish(String(data=rest.strip() or 'operator stop (ground station)'))
        elif word == 'arm':
            request_id = rest.strip()
            if not request_id or ARM_REQUEST_ID.fullmatch(request_id):
                self.arm_requests.put(request_id or None)
        elif word in ('position_hold_on', 'position_hold_off') and not rest.strip():
            self.position_hold_pub.publish(String(data=word.removeprefix('position_hold_')))
        elif word == 'altitude_hold_off' and not rest.strip():
            self.altitude_hold_pub.publish(String(data=json.dumps({'enabled': False})))
        elif word in ('altitude_hold_on', 'altitude_hold_target'):
            try:
                target = float(rest.strip())
            except ValueError:
                return
            if self.altitude_hold_settings.valid_target(target):
                request = {'target_m': target}
                if word == 'altitude_hold_on':
                    request['enabled'] = True
                self.altitude_hold_pub.publish(String(data=json.dumps(request)))
        elif word == 'position_test_start' and rest.strip() in FLIGHT_TEST_PATTERNS:
            self.position_test_pub.publish(String(data=json.dumps({'pattern': rest.strip()})))
        elif word == 'position_test_stop' and not rest.strip():
            self.position_test_pub.publish(String(data=json.dumps({'stop': True})))
        elif word == 'controller':
            fields = rest.split()
            if len(fields) == 2 and all(CONTROLLER_WORD.fullmatch(f) for f in fields):
                self.controller_pub.publish(String(data=json.dumps(
                    {'attitude_controller': fields[0], 'gains': fields[1]})))
        elif word in ('landing_on', 'landing_off') and not rest.strip():
            self.landing_pub.publish(String(data=json.dumps({'enabled': word == 'landing_on'})))


def main(args=None):
    """ROS 2 entry point for `ros2 run tvc_control telemetry_stream`."""
    rclpy.init(args=args)
    node = TelemetryStream()

    def read_input():
        for text in sys.stdin:
            node.on_line(text)

    threading.Thread(target=read_input, daemon=True).start()
    spin(node)


if __name__ == '__main__':
    main()
