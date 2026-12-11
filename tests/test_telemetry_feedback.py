"""Operator results survive telemetry batching; cached heartbeats retain their age."""
import io
import json
from types import SimpleNamespace as NS
from unittest.mock import patch

import pytest

from test_altitude_hold_interface import ros_module


def emit(module, node):
    with patch.object(module.sys, 'stdout', new=io.StringIO()) as output:
        node.emit()
        return json.loads(output.getvalue())


def test_operator_results_are_delivered_in_order_once_even_with_an_arm_event():
    module = ros_module('telemetry_stream')
    node = module.TelemetryStream()
    result = node.subscriptions['/tvc/operator_result']
    result(NS(data='GPS HOLD on: refused (navigation stale)'))
    result(NS(data='GPS HOLD off: accepted (manual)'))
    node.latest['event'] = 'PX4 ARM: denied'
    frames = [emit(module, node) for _ in range(4)]
    assert [frame.get('event') for frame in frames] == [
        'PX4 ARM: denied', 'GPS HOLD on: refused (navigation stale)',
        'GPS HOLD off: accepted (manual)', None]
    node.arm_pub.publish.assert_not_called()
    node.stop_pub.publish.assert_not_called()


def test_cached_autopilot_age_advances_without_claiming_a_new_source_sample():
    module = ros_module('telemetry_stream')
    node = module.TelemetryStream()
    node.latest['ap'] = dict(armed=False, state_age_ms=3.0)
    node.ap_received = 20.0
    with patch.object(module.time, 'monotonic', return_value=20.1):
        first = emit(module, node)
    with patch.object(module.time, 'monotonic', return_value=22.0):
        stale = emit(module, node)
    assert first['ap']['received_age_ms'] == 100.0
    assert stale['ap']['received_age_ms'] == 2000.0
    assert stale['ap']['state_age_ms'] == 3.0
    assert 'received_age_ms' not in node.latest['ap']
    assert not stale['arming']['ready']


def debug_message(**changes):
    values = dict(phase='fly', note='', attitude_deg=[0, 0, 0], error_deg=[0, 0, 0],
        rate_dps=[0, 0, 0], rate_target_dps=[0, 0, 0], tilt_deg=0, height_m=.7,
        height_target_m=.7, climb_mps=0, thrust_n=15, hold_integrators=False,
        dt_s=.01, state_age_s=.001, compute_s=.0001,
        position_hold_state='on', position_hold_reason='holding GPS ON location',
        position_hold_enabled=True, position_hold_ready=True,
        altitude_hold_state='on', altitude_hold_reason='holding selected height',
        altitude_hold_enabled=True, altitude_hold_active=True,
        position_test_state='running', position_test_reason='moving to waypoint 1/2',
        position_test_active=True)
    return NS(**(values | changes))


def test_fresh_debug_records_autonomous_pause_resume_and_altitude_release_reasons():
    module = ros_module('telemetry_stream')
    node = module.TelemetryStream()
    callback = node.subscriptions['/tvc/debug']
    callback(debug_message())
    while node.operator_results:
        emit(module, node)
    released = dict(altitude_hold_state='ready', altitude_hold_enabled=False,
                    altitude_hold_active=False, altitude_hold_reason='throttle override')
    callback(debug_message(position_hold_state='suspended', position_hold_reason='navigation is stale',
        position_test_reason='test paused: navigation unavailable', **released))
    events = [emit(module, node)['event'] for _ in range(3)]
    assert any('GPS HOLD state=suspended' in text and 'navigation is stale' in text for text in events)
    assert any('GPS TEST state=paused' in text and 'navigation unavailable' in text for text in events)
    assert any('ALT HOLD state=ready selected=OFF active=no: throttle override' == text for text in events)
    assert 'event' not in emit(module, node)  # Cached status cannot manufacture another transition.
    callback(debug_message(**released))
    resumed = [emit(module, node)['event'] for _ in range(2)]
    assert any('GPS HOLD state=on' in text for text in resumed)
    assert any('GPS TEST state=running' in text for text in resumed)
    assert 'event' not in emit(module, node)
    node.arm_pub.publish.assert_not_called()
    node.stop_pub.publish.assert_not_called()


def test_countdown_and_waypoint_numbers_do_not_repeat_mode_transition_events():
    module = ros_module('telemetry_stream')
    node = module.TelemetryStream()
    for i in range(5):
        node.on_debug(debug_message(position_hold_state='suspended',
            position_hold_reason='GPS hold suspended: valid navigation %.1f / 0.5 s' % (i / 10),
            position_test_reason='test paused: waiting for valid navigation recovery'))
    events = list(node.operator_results)
    assert sum(text.startswith('GPS HOLD ') for text in events) == 1
    assert sum(text.startswith('GPS TEST ') for text in events) == 1
    node.operator_results.clear()
    for i in range(1, 5):
        node.on_debug(debug_message(position_test_reason='moving to waypoint %d/4' % i))
    assert sum(text.startswith('GPS TEST ') for text in node.operator_results) == 1


def test_low_thrust_and_rc_loss_notes_log_entry_and_exit_without_float_spam():
    module = ros_module('telemetry_stream')
    node = module.TelemetryStream()
    node.on_debug(debug_message())
    node.operator_results.clear()
    for thrust in (.1, .2, 1.5, 3.9):
        node.on_debug(debug_message(note='low thrust: %.2f < 5.00 N; idle motors, attitude off' % thrust))
    node.on_debug(debug_message(note='RC throttle unavailable: motors off; PX4 handles RC loss'))
    node.on_debug(debug_message(note='RC throttle unavailable: motors off; PX4 handles RC loss'))
    node.on_debug(debug_message())
    events = list(node.operator_results)
    assert len(events) == 3
    assert 'low thrust: 0.10 < 5.00 N' in events[0]
    assert 'RC throttle unavailable' in events[1]
    assert events[2] == 'FLIGHT phase=fly: control running'


def ready_arm_stream():
    module = ros_module('telemetry_stream')
    module.RESULTS.update({0: 'accepted', 2: 'denied', 5: 'in progress'})
    node = module.TelemetryStream()
    node.latest['ap'] = dict(armed=False, stopping=False, offboard=True, preflight_ok=True,
                            rc=True, kill_visible=True, kill=False, throttle=0.)
    node.last_command = dict(motor_a=0., motor_b=0.)
    node.ap_received = node.cmd_received = 20.
    return module, node


def ack(module, node, result):
    node.on_ack(NS(command=module.VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, result=result))


def test_buffered_denial_retains_its_id_after_a_different_arm_request_starts():
    module, node = ready_arm_stream()
    with patch.object(module.time, 'monotonic', return_value=20.):
        node.on_line('arm first_request')
        first = emit(module, node)
        assert first['arm_request_id'] == 'first_request'
        ack(module, node, 2)
        node.on_line('arm second_request')
        old_result = emit(module, node)
        assert old_result['event'] == 'PX4 ARM: denied'
        assert old_result['arm_request_id'] == 'first_request'
        assert old_result['arming']['pending']
        assert old_result['arming']['arm_request_id'] == 'second_request'
        current = emit(module, node)
        assert current['event'] == 'station ARM sent to PX4'
        assert current['arm_request_id'] == 'second_request'
        assert node.arm_pub.publish.call_count == 2


@pytest.mark.parametrize('other', ['arm', 'arm different_request'])
def test_withheld_unrelated_request_does_not_replace_pending_request_identity(other):
    module, node = ready_arm_stream()
    with patch.object(module.time, 'monotonic', return_value=20.):
        node.on_line('arm pending_request')
        emit(module, node)
        node.on_line(other)
        withheld = emit(module, node)
        assert withheld['event'] == 'station ARM withheld: ARM REQUESTED'
        assert withheld['arm_request_id'] == (None if other == 'arm' else 'different_request')
        assert withheld['arming']['arm_request_id'] == 'pending_request'
        assert withheld['arming']['pending']
        ack(module, node, 2)
        denied = emit(module, node)
        assert denied['arm_request_id'] == 'pending_request'
        assert not denied['arming']['pending']
        assert node.arm_pub.publish.call_count == 1


def test_duplicate_pending_id_is_idempotent_and_not_a_terminal_withheld_result():
    module, node = ready_arm_stream()
    with patch.object(module.time, 'monotonic', return_value=20.):
        node.on_line('arm same_request')
        emit(module, node)
        node.on_line('arm same_request')
        repeated = emit(module, node)
    assert repeated['event'] == 'station ARM already requested'
    assert repeated['arm_request_id'] == 'same_request'
    assert repeated['arming']['pending']
    assert node.arm_pub.publish.call_count == 1


def test_one_arm_request_selects_offboard_then_arms_when_px4_confirms():
    # 2026-11-29: one ARM button. Offboard is selected first; ARM follows PX4's confirmation.
    module, node = ready_arm_stream()
    with patch.object(module.time, 'monotonic', return_value=20.):
        node.latest['ap']['offboard'] = False
        node.on_line('arm one_button')
        selected = emit(module, node)
        assert selected['event'] == 'station selected Offboard; arming when PX4 confirms'
        assert selected['arm_request_id'] == 'one_button'
        node.arm_pub.publish.assert_called_once()          # the mode command only
        node.latest['ap']['offboard'] = True
        armed = emit(module, node)
    assert armed['event'] == 'station ARM sent to PX4'
    assert armed['arm_request_id'] == 'one_button' and armed['arming']['pending']
    assert node.arm_pub.publish.call_count == 2


def test_bare_arm_in_offboard_arms_directly():
    module, node = ready_arm_stream()
    with patch.object(module.time, 'monotonic', return_value=20.):
        node.latest['ap']['offboard'] = True
        node.on_line('arm')
        bare = emit(module, node)
    assert bare['event'] == 'station ARM sent to PX4'
    assert bare['arm_request_id'] is None and bare['arming']['pending']
    node.arm_pub.publish.assert_called_once()


def test_accepted_ack_keeps_identity_pending_until_actual_armed_feedback():
    module, node = ready_arm_stream()
    with patch.object(module.time, 'monotonic', return_value=20.):
        node.on_line('arm observed_request')
        emit(module, node)
        ack(module, node, 0)
        accepted = emit(module, node)
        assert accepted['event'] == 'PX4 ARM: accepted'
        assert accepted['arm_request_id'] == 'observed_request'
        assert accepted['arming']['pending']
        with patch.object(module, 'autopilot_dict', return_value=dict(armed=True)):
            node.on_autopilot(NS(armed=True))
        observed = emit(module, node)
    assert observed['event'] == 'PX4 ARMED (ground station request)'
    assert observed['arm_request_id'] == observed['arming']['arm_request_id'] == 'observed_request'
    assert observed['ap']['armed'] and not observed['arming']['pending']


def test_timeout_retains_request_identity():
    module, node = ready_arm_stream()
    with patch.object(module.time, 'monotonic', return_value=20.):
        node.on_line('arm timeout_request')
        emit(module, node)
    with patch.object(module.time, 'monotonic', return_value=23.01):
        timed_out = emit(module, node)
    assert timed_out['event'].startswith('PX4 ARM: no armed-state confirmation')
    assert timed_out['arm_request_id'] == timed_out['arming']['arm_request_id'] == 'timeout_request'
    assert not timed_out['arming']['pending']


@pytest.mark.parametrize('command', ['arm id trailing', 'arm id/other', 'arm id.other',
                                    'arm ' + 'x' * 65, 'arm 한글', 'arm id\tother', 'arm\tid'])
def test_malformed_or_multiple_arm_ids_never_queue_or_publish(command):
    module, node = ready_arm_stream()
    with patch.object(module.time, 'monotonic', return_value=20.):
        node.on_line(command)
        frame = emit(module, node)
    assert node.arm_requests.empty()
    node.arm_pub.publish.assert_not_called()
    assert not frame['arming']['pending'] and 'event' not in frame
