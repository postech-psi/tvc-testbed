"""Altitude and horizontal-test requests cross the existing stream and ROS boundary."""
import csv
import importlib.util
import io
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, patch

import pytest
import numpy as np  # Import native extensions before the scoped ROS module stubs.

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/tvc_control'))
from tvc_control.control.position import PositionHoldSettings
from tvc_control.control.motion import FLIGHT_TEST_PATTERNS, MOTION_PATTERNS
from tvc_control.control.sequence import AltitudeHoldSettings


class FakeTime:
    def __init__(self, nanoseconds=0):
        self.nanoseconds = nanoseconds

    @classmethod
    def from_msg(cls, message):
        return cls(message.sec * 1_000_000_000 + message.nanosec)

    def to_msg(self):
        return NS(sec=self.nanoseconds // 1_000_000_000,
                  nanosec=self.nanoseconds % 1_000_000_000)


class FakeMessage(NS):
    def __init__(self, **kwargs):
        super().__init__(header=NS(), **kwargs)


class FakeNode:
    parameter_overrides = {}

    def __init__(self, *_):
        self.publishers = {}
        self.subscriptions = {}
        self.parameters = {}
        self.logger = MagicMock()
        self.now_s = 20.0

    def declare_parameter(self, name, value):
        self.parameters[name] = NS(value=self.parameter_overrides.get(name, value))
        return self.parameters[name]

    def get_parameter(self, name):
        return self.parameters[name]

    def create_publisher(self, _, topic, qos):
        self.publishers[topic] = MagicMock()
        return self.publishers[topic]

    def create_subscription(self, _, topic, callback, qos):
        self.subscriptions[topic] = callback

    def create_timer(self, *_):
        pass

    def get_clock(self):
        return NS(now=lambda: FakeTime(round(self.now_s * 1e9)))

    def get_logger(self):
        return self.logger


def ros_module(name):
    modules = {
        'rclpy': MagicMock(), 'rclpy.node': NS(Node=FakeNode),
        'rclpy.time': NS(Time=FakeTime), 'rclpy.qos': MagicMock(),
        'nav_msgs': MagicMock(), 'nav_msgs.msg': NS(Odometry=NS),
        'px4_msgs': MagicMock(), 'px4_msgs.msg': MagicMock(),
        'std_msgs': MagicMock(), 'std_msgs.msg': NS(String=NS),
        'tvc_msgs': MagicMock(), 'tvc_msgs.msg': NS(
            ActuatorCommand=type('Command', (FakeMessage,), {'AXIS_CONVENTION_ROCKET_V2': 2}),
            AutopilotState=NS, ControlDebug=FakeMessage),
        'tvc_control.ros.lifecycle': NS(spin=MagicMock(), refuse_a_second=MagicMock()),
        'tvc_control.ros.px4_command': NS(RESULTS={}, vehicle_command=MagicMock()),
        'tvc_control.ros.px4_status': NS(px4_qos=MagicMock()),
    }
    spec = importlib.util.spec_from_file_location('altitude_interface_' + name,
        ROOT / 'src/tvc_control/tvc_control/ros' / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


def controller_node():
    module = ros_module('controller')
    node = module.ControllerNode.__new__(module.ControllerNode)
    FakeNode.__init__(node)
    node.navigation_settings = PositionHoldSettings()
    node.altitude_hold_settings = AltitudeHoldSettings()
    node._last_state_arrival_s = node._last_stamp = 20.0
    node.operator_result_pub = node.create_publisher(NS, '/tvc/operator_result', 10)
    node._autopilot = NS(header=NS(stamp=FakeTime(20_000_000_000).to_msg()),
        height_sample_s=20.0, height_valid=True, armed=True, offboard=True,
        stopping=False, rc_valid=True, throttle=.55, navigation_stamp_s=20.0,
        gps_stamp_s=20.0, position_valid=True, heading_valid=True, gps_valid=True)
    node.flight = NS(request_altitude_hold=MagicMock(return_value=(True, '')),
        request_landing=MagicMock(return_value=(True, 'descending')),
        landing_status=MagicMock(return_value={'enabled':False}),
        request_position_hold=MagicMock(return_value=(True, '')),
        request_test=MagicMock(return_value=(True, '')),
        stop_test=MagicMock(return_value=(True, '')), position_hold=NS(settings=node.navigation_settings))
    return module, node


def request(node, enabled=True, target=.8):
    payload = dict(enabled=enabled)
    if enabled:
        payload['target_m'] = target
    node.on_altitude_hold(NS(data=json.dumps(payload)))


@pytest.mark.parametrize('feature,payload,prefix', [
    ('position_hold', 'on', 'GPS HOLD'),
    ('altitude_hold', '{"enabled":true,"target_m":0.8}', 'ALT HOLD'),
    ('position_test', '{"pattern":"forward_2m"}', 'GPS TEST'),
    ('landing', '{"enabled":true}', 'LAND'),
])
@pytest.mark.parametrize('outcome', ['accepted', 'core_refusal', 'stale_state', 'unsupported', 'outside_flight'])
def test_operator_receives_callback_acceptance_and_every_early_refusal(feature, payload, prefix, outcome):
    _, node = controller_node()
    core = (node.flight.request_test if feature == 'position_test'
            else getattr(node.flight, 'request_' + feature))
    if outcome == 'core_refusal':
        core.return_value = False, 'specific core refusal'
    elif outcome == 'stale_state':
        node._last_state_arrival_s = node._last_stamp = 19.0
    elif outcome == 'unsupported':
        payload = 'unsupported'
    elif outcome == 'outside_flight':
        node.flight = None
    getattr(node, 'on_' + feature)(NS(data=payload))
    node.operator_result_pub.publish.assert_called_once()
    text = node.operator_result_pub.publish.call_args.args[0].data
    assert text.startswith(prefix)
    if outcome == 'accepted':
        assert ': accepted (' in text
        node.logger.info.assert_called_once_with(text)
    else:
        node.logger.warning.assert_called_once_with(text)
        if outcome == 'core_refusal':
            assert 'refused (specific core refusal)' in text
        elif outcome == 'stale_state':
            assert 'controller state is stale' in text
        if outcome not in ('core_refusal', 'accepted'):
            core.assert_not_called()


def test_stdin_routes_presets_and_off_without_arm_stop_or_gps_commands():
    module = ros_module('telemetry_stream')
    node = module.TelemetryStream()
    for target in node.altitude_hold_settings.height_presets_m:
        node.on_line('altitude_hold_on ' + str(target))
    node.on_line('altitude_hold_target 1.2')
    node.on_line('altitude_hold_off')
    for command in ('altitude_hold_on', 'altitude_hold_on .5', 'altitude_hold_on 2.2',
                    'altitude_hold_on nan', 'altitude_hold_on inf', 'altitude_hold_on True',
                    'altitude_hold_on .700001', 'altitude_hold_on .7 extra',
                    'altitude_hold_off .7', 'altitude_hold_toggle', 'altitude_hold_target .65'):
        node.on_line(command)
    sent = [json.loads(c.args[0].data) for c in node.altitude_hold_pub.publish.call_args_list]
    assert sent == [dict(enabled=True, target_m=t)
                    for t in node.altitude_hold_settings.height_presets_m] + [
                        dict(target_m=1.2), dict(enabled=False)]
    node.arm_pub.publish.assert_not_called()
    node.stop_pub.publish.assert_not_called()
    node.position_hold_pub.publish.assert_not_called()


def test_landing_stdin_strict_boolean_route_and_stale_manual_release():
    module = ros_module('telemetry_stream')
    stream = module.TelemetryStream()
    for text in ('landing_on', 'landing_off', 'landing_on 0.1', 'landing_off extra', 'landing'):
        stream.on_line(text)
    assert [json.loads(c.args[0].data) for c in stream.landing_pub.publish.call_args_list] == [
        {'enabled':True},{'enabled':False}]
    _, node = controller_node()
    node._autopilot = None
    node._last_state_arrival_s = node._last_stamp = 0.
    node.on_landing(NS(data='{"enabled":false}'))
    node.flight.request_landing.assert_called_once_with(False)
    node.stop_pub = MagicMock()
    for payload in ('{}','{"enabled":1}','{"enabled":true,"speed":0.1}','bad'):
        node.on_landing(NS(data=payload))
    node.flight.request_landing.assert_called_once()
    node.stop_pub.publish.assert_not_called()


def test_fresh_controller_request_reaches_core_and_never_requests_gps():
    _, node = controller_node()
    for target in node.altitude_hold_settings.height_presets_m:
        request(node, target=target)
    request(node, False)
    assert [call.args for call in node.flight.request_altitude_hold.call_args_list] == [
        (True, target) for target in node.altitude_hold_settings.height_presets_m] + [(False, None)]
    node.flight.request_position_hold.assert_not_called()


@pytest.mark.parametrize('payload', [
    '{}', '[]', 'null', 'true', 'not-json', '{"enabled":1,"target_m":0.8}',
    '{"enabled":true}', '{"enabled":true,"target_m":true}',
    '{"enabled":true,"target_m":"0.7"}', '{"enabled":true,"target_m":NaN}',
    '{"enabled":true,"target_m":Infinity}', '{"enabled":true,"target_m":0.800001}',
    '{"enabled":true,"target_m":0.8,"arm":true}', '{"enabled":false,"target_m":0.8}',
])
def test_malformed_ros_commands_do_not_reach_core(payload):
    _, node = controller_node()
    node.on_altitude_hold(NS(data=payload))
    node.flight.request_altitude_hold.assert_not_called()


@pytest.mark.parametrize('callback,payload', [
    ('on_altitude_hold', '{"target_m":' + '9' * 400 + '}'),
    ('on_altitude_hold', '[' * 1500 + ']' * 1500),
    ('on_position_test', '{"pattern":' + '[' * 1500 + '0' + ']' * 1500 + '}'),
])
def test_oversized_operator_input_is_refused_and_the_next_command_is_handled(callback, payload):
    _, node = controller_node()
    getattr(node, callback)(NS(data=payload))
    assert 'unsupported request' in node.operator_result_pub.publish.call_args.args[0].data
    node.flight.request_altitude_hold.assert_not_called()
    node.flight.request_test.assert_not_called()
    request(node, target=.8)
    node.flight.request_altitude_hold.assert_called_once_with(True, .8)


@pytest.mark.parametrize("file_operation", ["write", "flush"])
def test_csv_io_error_does_not_escape_control_callback(file_operation):
    _, node = controller_node()
    file = MagicMock()
    writer = MagicMock()
    node._log_file, node._log = file, writer
    node._last_flush = 0.0
    failing_call = writer.writerow if file_operation == "write" else file.flush
    failing_call.side_effect = OSError("disk full")
    file.close.side_effect = OSError("disk full")
    node._write_log_row(1.0, ["controller sample"])
    assert node._log_file is None
    file.close.assert_called_once()
    node.logger.error.assert_called_once()


@pytest.mark.parametrize('field,value', [
    ('_last_stamp', 19.0), ('_last_stamp', 21.0), ('_last_stamp', math.nan),
    ('_last_state_arrival_s', None), ('_last_state_arrival_s', 19.0),
    ('_last_state_arrival_s', 21.0),
])
def test_stale_or_future_state_blocks_on_but_not_off(field, value):
    _, node = controller_node()
    setattr(node, field, value)
    request(node)
    node.flight.request_altitude_hold.assert_not_called()
    request(node, False)
    node.flight.request_altitude_hold.assert_called_once_with(False, None)


@pytest.mark.parametrize('field,value', [
    ('height_sample_s', 19.0), ('height_sample_s', 21.0), ('height_sample_s', math.nan),
    ('height_valid', False), ('armed', False), ('offboard', False), ('stopping', True),
    ('rc_valid', False), ('throttle', math.nan),
])
def test_bad_height_or_current_autopilot_state_blocks_on_but_not_off(field, value):
    _, node = controller_node()
    setattr(node._autopilot, field, value)
    request(node)
    node.flight.request_altitude_hold.assert_not_called()
    assert 'ALT HOLD refused:' in node.operator_result_pub.publish.call_args.args[0].data
    request(node, False)
    node.flight.request_altitude_hold.assert_called_once_with(False, None)


@pytest.mark.parametrize('stamp', [None, 19.0, 21.0])
def test_missing_or_stale_autopilot_blocks_on_but_not_off(stamp):
    _, node = controller_node()
    if stamp is None:
        node._autopilot = None
    else:
        node._autopilot.header.stamp = FakeTime(round(stamp * 1e9)).to_msg()
    request(node)
    node.flight.request_altitude_hold.assert_not_called()
    request(node, False)
    node.flight.request_altitude_hold.assert_called_once_with(False, None)


def test_vehicle_status_reaches_json_and_is_not_replayed_as_fresh():
    module = ros_module('telemetry_stream')
    message = NS(phase='fly', note='', attitude_deg=[0, 0, 0], error_deg=[0, 0, 0],
        rate_dps=[0, 0, 0], rate_target_dps=[0, 0, 0], tilt_deg=0, height_m=.7,
        height_target_m=.7, climb_mps=0, thrust_n=15, hold_integrators=False,
        dt_s=.01, state_age_s=.001, compute_s=.0001)
    old = module.debug_dict(message)
    assert old['altitude_hold_state'] == 'unavailable'
    assert old['altitude_hold_target_m'] is None
    assert not old['altitude_reference_ready']
    fields = dict(altitude_hold_state='on', altitude_hold_reason='',
        altitude_hold_enabled=True, altitude_hold_active=True,
        altitude_hold_target_m=.7, altitude_reference_ready=True)
    vars(message).update(fields)
    node = module.TelemetryStream()
    node.latest['ctl'] = module.debug_dict(message)
    with patch.object(module.sys, 'stdout', new=io.StringIO()) as output:
        node.emit()
        frame = json.loads(output.getvalue())
    assert {key: frame['ctl'][key] for key in fields} == fields
    assert 'ctl' not in node.latest


def test_controller_debug_and_csv_preserve_actual_core_status():
    from tvc_control.control.types import ActuatorSetpoint
    module, node = controller_node()
    node.nominal_dt = .01
    node._landed_sent = False
    node._log_start = None
    node._last_flush = 0.0
    node._log_file = io.StringIO()
    node._log = csv.writer(node._log_file)
    node.cmd_pub = MagicMock()
    node.debug_pub = MagicMock()
    node.stop_pub = MagicMock()
    # Exercise the real diagnostic interface, including the force-map CSV fields.
    node.controller = module.TvcController(module.load_vehicle_params(), module.load_gains())
    fields = dict(state='on', reason='holding selected height', enabled=True, active=True,
                  target_m=.7, reference_ready=True)
    node.flight = NS(step=MagicMock(return_value=(ActuatorSetpoint(thrust_n=10),
        NS(phase='fly', note='', hold_integrators=False, mode='height', finished=False, vz_target=None))),
        sequence=NS(ground_z=2.0), height_m=.7,
        position_hold=NS(status=lambda: dict(state='on', ready=True), motion=None),
        setpoint=NS(pitch_des=0., yaw_des=0.),
        test_status=lambda: dict(state='running', reason='moving target',
            pattern='right_2m', active=True, ready=False, leg=1, legs=2, target_xy=(.2, -.3)),
        altitude_hold_status=lambda: fields,
        landing_status=lambda: dict(state='ready',enabled=False,active=False,descend_mps=.10))
    ap = node._autopilot
    vars(ap).update(stick_roll=0., stick_pitch=0., navigation_stamp_s=20., gps_stamp_s=20.,
        navigation_x_m=0., navigation_y_m=0., navigation_vx_mps=0., navigation_vy_mps=0.,
        position_valid=True, heading_valid=True, gps_valid=True, horizontal_accuracy_m=.4,
        xy_reset_counter=0, vxy_reset_counter=0, heading_reset_counter=0, height_reset_counter=0,
        battery_v=12., battery_a=2.)
    vector = lambda x=0., y=0., z=0.: NS(x=x, y=y, z=z)
    state = NS(header=NS(stamp=FakeTime(20_000_000_000).to_msg()),
        pose=NS(pose=NS(position=vector(z=2.8), orientation=NS(w=1., x=0., y=0., z=0.))),
        twist=NS(twist=NS(linear=vector(), angular=vector())))
    node.on_state(state)
    message = node.debug_pub.publish.call_args.args[0]
    for key in ('state', 'reason', 'enabled', 'active', 'target_m'):
        assert getattr(message, 'altitude_hold_' + key) == fields[key]
    assert message.altitude_reference_ready
    assert message.height_target_m == .7
    assert message.position_test_state == 'running'
    assert message.position_hold_ready
    assert not hasattr(message, 'position_calibration_s')
    assert message.position_test_pattern == 'right_2m'
    assert message.position_test_active and not message.position_test_ready
    assert (message.position_test_leg, message.position_test_legs) == (1, 2)
    assert (message.position_target_x_m, message.position_target_y_m) == (.2, -.3)
    row = next(csv.reader(io.StringIO(node._log_file.getvalue())))
    assert len(row) == len(module.LOG_COLUMNS)
    data = {name: value if name in module.STRING_COLUMNS else float(value)
            for name, value in zip(module.LOG_COLUMNS, row)}
    assert data['altitude_hold_state'] == module.ALTITUDE_STATES.index('on')
    assert data['altitude_hold_target_m'] == .7
    assert data['altitude_hold_active'] == 1
    assert data['altitude_reference_ready'] == 1
    assert data['position_test_state'] == module.POSITION_TEST_STATES.index('running')
    assert data['position_hold_ready'] == 1
    assert data['position_test_pattern'] == MOTION_PATTERNS.index('right_2m')
    assert data['position_target_y_m'] == -.3
    node.stop_pub.publish.assert_not_called()


def test_altitude_command_is_in_rosbag_record_list():
    source = (ROOT / 'src/tvc_control/launch/vehicle.launch.py').read_text(encoding='utf-8')
    assert '"/tvc/altitude_hold"' in source
    assert '"/tvc/position_test"' in source
    assert '"/tvc/operator_result"' in source


def test_horizontal_test_stdin_routes_only_known_patterns_and_stop():
    module = ros_module('telemetry_stream')
    node = module.TelemetryStream()
    for pattern in MOTION_PATTERNS:
        node.on_line('position_test_start ' + pattern)
    node.on_line('position_test_stop')
    for command in ('position_test_start', 'position_test_start forward_10m',
                    'position_test_start forward_2m extra', 'position_test_stop extra',
                    'position_test_toggle'):
        node.on_line(command)
    sent = [json.loads(c.args[0].data) for c in node.position_test_pub.publish.call_args_list]
    assert sent == [dict(pattern=p) for p in MOTION_PATTERNS] + [dict(stop=True)]
    node.altitude_hold_pub.publish.assert_not_called()
    node.position_hold_pub.publish.assert_not_called()
    node.arm_pub.publish.assert_not_called()
    node.stop_pub.publish.assert_not_called()


def test_horizontal_test_request_routes_to_core_without_enabling_holds_or_arming():
    _, node = controller_node()
    for pattern in FLIGHT_TEST_PATTERNS:
        node.on_position_test(NS(data=json.dumps(dict(pattern=pattern))))
    assert [c.args for c in node.flight.request_test.call_args_list] == [
        (pattern,) for pattern in FLIGHT_TEST_PATTERNS]
    node.flight.request_altitude_hold.assert_not_called()
    node.flight.request_position_hold.assert_not_called()


@pytest.mark.parametrize('payload', [
    '{}', '[]', 'null', 'true', 'not-json', '{"stop":false}', '{"stop":1}',
    '{"pattern":"forward_10m"}', '{"pattern":null}', '{"pattern":true}',
    '{"pattern":["forward_2m"]}', '{"pattern":"forward_2m","stop":true}',
    '{"stop":true,"enabled":false}',
])
def test_malformed_horizontal_requests_never_reach_core(payload):
    _, node = controller_node()
    node.on_position_test(NS(data=payload))
    node.flight.request_test.assert_not_called()
    node.flight.stop_test.assert_not_called()


@pytest.mark.parametrize('field,value', [
    ('navigation_stamp_s', 19.0), ('gps_stamp_s', 19.0), ('gps_stamp_s', 21.0),
    ('position_valid', False), ('heading_valid', False), ('gps_valid', False),
    ('stopping', True), ('rc_valid', False),
])
def test_horizontal_start_requires_current_navigation_stop_remains_available(field, value):
    _, node = controller_node()
    setattr(node._autopilot, field, value)
    node.on_position_test(NS(data='{"pattern":"forward_2m"}'))
    node.flight.request_test.assert_not_called()
    assert 'GPS TEST refused:' in node.operator_result_pub.publish.call_args.args[0].data
    node.on_position_test(NS(data='{"stop":true}'))
    node.flight.stop_test.assert_called_once_with()
    node.flight.request_position_hold.assert_not_called()


def test_horizontal_stop_survives_stale_state_and_missing_autopilot():
    _, node = controller_node()
    node._last_stamp = node._last_state_arrival_s = 19.0
    node._autopilot = None
    node.on_position_test(NS(data='{"pattern":"forward_2m"}'))
    node.flight.request_test.assert_not_called()
    node.on_position_test(NS(data='{"stop":true}'))
    node.flight.stop_test.assert_called_once_with()


def test_horizontal_test_status_reaches_json_without_optimistic_activation():
    module = ros_module('telemetry_stream')
    message = NS(phase='fly', note='', attitude_deg=[0, 0, 0], error_deg=[0, 0, 0],
        rate_dps=[0, 0, 0], rate_target_dps=[0, 0, 0], tilt_deg=0, height_m=.7,
        height_target_m=.7, climb_mps=0, thrust_n=15, hold_integrators=False,
        dt_s=.01, state_age_s=.001, compute_s=.0001)
    old = module.debug_dict(message)
    assert old['position_test_state'] == 'unavailable'
    assert not old['position_test_ready']
    assert old['position_target_x_m'] is None
    fields = dict(position_test_state='settling', position_test_reason='waiting at waypoint',
        position_test_pattern='square_2m', position_test_active=True, position_test_ready=False,
        position_test_leg=2, position_test_legs=4, position_target_x_m=1., position_target_y_m=-1.)
    vars(message).update(fields)
    data = module.debug_dict(message)
    assert {key: data[key] for key in fields} == fields


@pytest.mark.parametrize('critical_warning', [2, 3])
def test_controller_with_real_flight_core_confirms_independent_modes_after_manual_takeoff(critical_warning):
    module = ros_module('controller')
    with patch.object(FakeNode, 'parameter_overrides', {'vertical': 'stick'}):
        node = module.ControllerNode()
    vector = lambda x=0., y=0., z=0.: NS(x=x, y=y, z=z)

    def sample(t, armed=False, z=2.0, throttle=None, xy=(0., 0.), gps_valid=True,
               battery_warning=0, flight_time_low=False):
        node.now_s = t
        stamp = FakeTime(round(t * 1e9)).to_msg()
        node._autopilot = NS(header=NS(stamp=stamp), height_sample_s=t,
            height_valid=True, armed=armed, offboard=True, stopping=False,
            rc_valid=True, throttle=(.55 if armed else 0.) if throttle is None else throttle,
            stick_roll=0., stick_pitch=0.,
            navigation_stamp_s=t, gps_stamp_s=t, navigation_x_m=xy[0], navigation_y_m=xy[1],
            navigation_vx_mps=0., navigation_vy_mps=0., position_valid=True,
            heading_valid=True, gps_valid=gps_valid, horizontal_accuracy_m=.4,
            xy_reset_counter=0, vxy_reset_counter=0, heading_reset_counter=0,
            height_reset_counter=0, battery_v=12., battery_a=2.,
            battery_warning=battery_warning, flight_time_low=flight_time_low)
        node.on_state(NS(header=NS(stamp=stamp),
            pose=NS(pose=NS(position=vector(z=z), orientation=NS(w=1., x=0., y=0., z=0.))),
            twist=NS(twist=NS(linear=vector(), angular=vector()))))
        return node.debug_pub.publish.call_args.args[0]

    # GPS is ready from the first usable sample; manual height keeps its floor reference.
    sample(30.)
    assert node.flight.position_hold.ready
    assert node.flight.sequence.ground_reference_valid
    request(node)
    assert not node.flight.altitude_hold_status()['enabled']
    for i in range(1, 401):
        debug = sample(30. + i / 100, armed=True, z=2.0 if i <= 210 else 2.8,
                       throttle=0. if i <= 210 else .55)
    assert debug.altitude_hold_state == 'ready'
    current = (14., -3.)
    sample(34.005, armed=True, z=2.8, xy=current)
    node.on_position_hold(NS(data='on'))
    request(node, target=.8)
    debug = sample(34.01, armed=True, z=2.8, xy=current)
    assert debug.altitude_hold_enabled and debug.altitude_hold_active
    assert debug.position_hold_enabled
    assert (debug.position_target_x_m, debug.position_target_y_m) == current
    assert debug.position_error_x_m == 0 and debug.position_error_y_m == 0
    node.on_position_test(NS(data='{"pattern":"forward_2m"}'))
    debug = sample(34.02, armed=True, z=2.8, xy=current)
    assert debug.position_test_active
    assert debug.position_target_x_m > current[0]
    node.on_altitude_hold(NS(data='{"target_m":1.2}'))
    debug = sample(34.025, armed=True, z=2.8, xy=current)
    assert debug.altitude_hold_active and debug.altitude_hold_target_m == 1.2
    assert debug.height_target_m == pytest.approx(1.2)
    assert debug.position_test_active
    debug = sample(34.027, armed=True, z=math.nan, xy=current)
    assert not debug.altitude_hold_enabled and math.isnan(debug.height_m)
    assert debug.thrust_n > 0.0
    request(node, False)
    debug = sample(34.03, armed=True, z=2.8, xy=current)
    assert not debug.altitude_hold_enabled
    assert debug.position_test_active
    assert debug.position_hold_enabled
    node.on_altitude_hold(NS(data='{"target_m":0.8}'))
    assert 'ALT HOLD is off' in node.operator_result_pub.publish.call_args.args[0].data
    assert not node.flight.altitude_hold_status()['enabled']
    target = (debug.position_target_x_m, debug.position_target_y_m)
    debug = sample(34.04, armed=True, z=2.8, xy=current, gps_valid=False)
    assert debug.position_hold_state == 'suspended' and debug.position_hold_enabled
    assert debug.position_test_active and 'paused' in debug.position_test_reason
    assert not node.flight.position_hold.active
    assert (debug.position_target_x_m, debug.position_target_y_m) == target
    # No second ON or START: recovery resumes HOLD and the remaining reference path.
    for i in range(61):
        debug = sample(34.05 + i / 100, armed=True, z=2.8, xy=current)
    assert debug.position_hold_state == 'on' and debug.position_hold_enabled
    assert node.flight.position_hold.active
    assert debug.position_test_active and debug.position_target_x_m > target[0]
    node.on_position_test(NS(data='{"stop":true}'))
    debug = sample(34.66, armed=True, z=2.8, xy=current)
    assert not debug.position_test_active
    target = (debug.position_target_x_m, debug.position_target_y_m)
    debug = sample(34.67, armed=True, z=2.8, xy=current)
    assert (debug.position_target_x_m, debug.position_target_y_m) == target
    request(node, target=.8)
    for index, warning in enumerate((0, 1)):
        debug = sample(34.68 + index * .01, armed=True, z=2.8, xy=current,
                       battery_warning=warning, flight_time_low=True)
        assert debug.altitude_hold_active and not debug.landing_enabled
        assert node._protect_reason == ''
        assert node._autopilot.flight_time_low
    # Battery CRITICAL/EMERGENCY are warnings only: ALT HOLD continues (team, 2026-12-04).
    debug = sample(34.70, armed=True, z=2.8, xy=current,
                   battery_warning=critical_warning, flight_time_low=True)
    assert debug.altitude_hold_active and not debug.landing_enabled
    assert node._protect_reason == ''
    node.stop_pub.publish.assert_not_called()


@pytest.mark.parametrize('armed,offboard', [(False,False), (False,True), (True,False)])
def test_horizontal_reference_can_queue_without_arming_or_selecting_mode(armed, offboard):
    _, node = controller_node()
    node._autopilot.armed = armed
    node._autopilot.offboard = offboard
    node.on_position_test(NS(data='{"pattern":"forward_2m"}'))
    node.flight.request_test.assert_called_once_with('forward_2m')
    node.flight.request_position_hold.assert_not_called()
