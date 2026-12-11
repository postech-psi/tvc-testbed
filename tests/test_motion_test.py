"""Horizontal reference tests: permissions, bounded paths, overrides and synthetic feedback."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/tvc_control'))
from tvc_control.config import load_gains, load_vehicle_params
from tvc_control.control.flight import FlightController, Pilot
from tvc_control.control.motion import FEEDFORWARD_PATTERNS, MOTION_PATTERNS, MotionTest, waypoints
from tvc_control.control.position import NavigationSample, PositionHold, PositionHoldSettings
from tvc_control.control.sequence import FlightProfile
from tvc_control.control.types import EstimatedState


def nav(t, xy=(0.0, 0.0), velocity=(0.0, 0.0), **kw):
    fields = dict(stamp_s=t, gps_stamp_s=t, x=xy[0], y=xy[1], vx=velocity[0], vy=velocity[1],
                  position_valid=True, heading_valid=True, gps_valid=True, horizontal_accuracy_m=.4)
    return NavigationSample(**(fields | kw))


def active_hold():
    hold = PositionHold()
    hold.update(nav(10.0), 10.0, False, False, dt=.1)
    assert hold.ready
    assert not hold.request_motion('forward_2m')[0]
    assert hold.request(True)[0]
    hold.update(nav(10.1), 10.1, True, True)
    assert hold.motion_status()['ready']
    return hold


@pytest.mark.parametrize('pattern', FEEDFORWARD_PATTERNS)
def test_ff_preserves_the_path_and_bounds_derivatives(pattern):
    plain, ff = [MotionTest(PositionHoldSettings()) for _ in range(2)]
    assert plain.start(pattern.removesuffix('_ff'), (2., -1.))[0]
    assert ff.start(pattern, (2., -1.))[0]
    max_speed = max_accel = 0.0
    while plain.active:
        assert ff.update(None, None, .01, True) == plain.update(None, None, .01, True)
        max_speed = max(max_speed, math.hypot(*ff.velocity_xy))
        max_accel = max(max_accel, math.hypot(*ff.acceleration_xy))
    assert ff.state == plain.state == 'complete'
    assert ff.velocity_xy == ff.acceleration_xy == (0., 0.)
    assert max_speed == pytest.approx(.20)
    assert max_accel == pytest.approx(.10)


def test_ff_changes_velocity_reference_but_clears_on_pause_and_stop():
    base, ff = active_hold(), active_hold()
    base.request_motion('forward_2m')
    ff.request_motion('forward_2m_ff')
    for i in range(1, 124):
        t = 10.1 + i * .01
        base.update(nav(t), t, True, True, dt=.01)
        ff.update(nav(t), t, True, True, dt=.01)
    assert ff.commanded_xy == base.commanded_xy
    assert ff.pitch_yaw[1] > base.pitch_yaw[1]
    ff.update(nav(11.34, gps_valid=False), 11.34, True, True, dt=.01)
    assert ff.motion.velocity_xy == ff.motion.acceleration_xy == (0., 0.)
    assert ff.stop_motion()[0]
    assert ff.motion.state == 'stopped'


def hovering_flight():
    flight = FlightController(load_vehicle_params(), load_gains(),
                              FlightProfile(vertical='stick', spool_s=0.0), level_thrust=False)
    clock = 0.0

    def step(height=1.0, throttle=.55, right=0., engaged=True, **options):
        nonlocal clock
        clock += .01
        state = EstimatedState(pos_i=(0., 0., height), stamp_s=clock)
        return flight.step(state, .01, engaged, Pilot(throttle, right), **options)

    step(height=0., throttle=0., engaged=False)
    step(height=0., throttle=0.)
    for _ in range(120):
        step()
    assert not flight.request_test('lean_forward')[0]
    assert flight.request_altitude_hold(True, 1.0)[0]
    step()
    return flight, step


def test_programmed_lean_sets_exact_target_and_manual_takeover_cancels_it():
    flight, step = hovering_flight()
    assert flight.request_test('lean_forward')[0]
    assert not flight.request_test('alt_step')[0]
    for _ in range(50):
        step()
        assert math.degrees(flight.setpoint.yaw_des) == pytest.approx(5.)
        assert flight.setpoint.pitch_des == 0.
    step()
    assert flight.test_status()['state'] == 'settling'
    assert flight.setpoint.yaw_des == 0.
    step(right=.5)
    assert flight.test_status()['state'] == 'stopped'
    assert flight.setpoint.pitch_des > 0.
    assert flight.altitude_hold_status()['active']


def test_programmed_altitude_step_restores_hold_without_motors_off():
    flight, step = hovering_flight()
    assert not flight.request_test('alt_step')[0]
    assert flight.request_altitude_hold(True, 1.4)[0]
    step(height=1.4)
    assert flight.request_test('alt_step')[0]
    for _ in range(300):
        command, sequence = step(height=.9)
        assert sequence.z_des == pytest.approx(.9)
        assert command.thrust_n > 0.
    _, sequence = step(height=.9)
    assert sequence.z_des == pytest.approx(1.4)
    assert flight.test_status()['state'] == 'settling'
    assert flight.stop_test()[0]
    assert flight.test_status()['state'] == 'stopped'
    assert flight.altitude_hold_status()['enabled']


def test_programmed_maneuver_stops_if_height_reference_is_lost():
    flight, step = hovering_flight()
    assert flight.request_test('lean_right')[0]
    step()
    assert math.degrees(flight.setpoint.pitch_des) == pytest.approx(5.)
    step(height_reset_counter=1)
    assert not flight.test_status()['active']
    assert not flight.altitude_hold_status()['enabled']
    assert flight.setpoint.pitch_des == 0.


@pytest.mark.parametrize('pattern', MOTION_PATTERNS)
def test_timed_paths_return_with_bounded_speed_acceleration_without_waiting_for_vehicle(pattern):
    p = PositionHoldSettings()
    test = MotionTest(p)
    origin = (3.0, -2.0)
    assert test.start(pattern, origin)[0]
    previous = np.array(origin)
    velocity = np.zeros(2)
    expected = [np.array(origin) + point for point in waypoints(pattern)]
    visited = []
    for _ in range(15000):
        before_leg = test.status()['leg']
        target = np.array(test.update((100., -100.), (5., -5.), .01, True))
        next_velocity = (target - previous) / .01
        assert np.linalg.norm(next_velocity) <= p.test_speed_mps + 1e-9
        assert np.linalg.norm(next_velocity - velocity) <= p.test_accel_mps2 * .01 + 1e-8
        if before_leg != test.status()['leg'] or test.state == 'complete':
            visited.append(target.copy())
        previous, velocity = target, next_velocity
        if test.state == 'complete':
            break
    assert test.state == 'complete'
    assert np.array(visited) == pytest.approx(np.array(expected))
    assert test.target_xy == pytest.approx(origin)
    assert not test.active


def test_start_allows_tracking_error_and_speed_but_rejects_unknown_or_running_pattern():
    hold = active_hold()
    assert not hold.request_motion('circle')[0]
    hold.update(nav(10.2, xy=(20., 0), velocity=(3., 0)), 10.2, True, True)
    assert hold.motion_status()['ready']
    assert hold.request_motion('forward_2m')[0]
    assert not hold.request_motion('right_2m')[0]


@pytest.mark.parametrize('condition', ['off', 'invalid', 'recovering'])
def test_start_still_requires_selected_hold_and_usable_navigation(condition):
    hold = active_hold()
    if condition == 'off':
        hold.request(False)
    hold.update(nav(10.2, gps_valid=condition == 'off'), 10.2, True, True)
    if condition == 'recovering':
        hold.update(nav(10.3), 10.3, True, True)
    status = hold.motion_status()
    assert not status['ready']
    assert not hold.request_motion('forward_2m')[0]
    assert not hold.motion.active
    if condition == 'off':
        hold.request(True)
    for i in range(4, 10):
        hold.update(nav(10 + i / 10), 10 + i / 10, True, True)
    assert hold.motion_status()['ready']
    assert hold.motion_status()['reason'] == 'ready to start a horizontal test'


@pytest.mark.parametrize('pattern', ['forward_4m', 'circle_4m', 'figure_eight_4m'])
def test_stop_freezes_target_and_explicit_off_on_captures_current_location(pattern):
    hold = active_hold()
    reference = hold.reference_xy
    assert hold.request_motion(pattern)[0]
    for i in range(1, 101):
        t = 10.1 + i * .01
        hold.update(nav(t), t, True, True)
    target = hold.commanded_xy
    assert target[0] > reference[0]
    assert hold.stop_motion()[0]
    for i in range(101, 151):
        t = 10.1 + i * .01
        hold.update(nav(t), t, True, True)
    assert hold.enabled and hold.active
    assert hold.commanded_xy == target
    assert hold.motion_status()['state'] == 'stopped'
    current = (.6, -.2)
    hold.update(nav(11.7, xy=current), 11.7, True, True)
    hold.request(False)
    hold.request(True)
    assert hold.commanded_xy == current
    assert hold.commanded_xy != reference


@pytest.mark.parametrize('cause', ['manual', 'reset', 'disarm'])
@pytest.mark.parametrize('pattern', ['square_2m', 'circle_2m', 'figure_eight_2m'])
def test_interruptions_stop_the_pattern_without_automatic_restart(cause, pattern):
    hold = active_hold()
    hold.request_motion(pattern)
    args = dict(sample=nav(10.2), now_s=10.2, armed=True, controlling=True)
    if cause == 'manual': args['pilot_right'] = .2
    if cause == 'reset': args['sample'] = nav(10.2, xy_reset_counter=1)
    if cause == 'disarm': args['armed'] = False
    hold.update(**args)
    assert not hold.motion.active
    for i in range(3, 10):
        t = 10 + i / 10
        hold.update(nav(t, xy_reset_counter=int(cause == 'reset')), t, True, True)
    assert not hold.motion.active
    assert not hold.enabled


@pytest.mark.parametrize('cause', ['quality', 'velocity_reset'])
@pytest.mark.parametrize('pattern', ['forward_2m', 'circle_2m', 'figure_eight_2m'])
def test_navigation_interruption_pauses_pattern_and_resumes_remaining_reference_time(cause, pattern):
    hold = active_hold()
    assert hold.request_motion(pattern)[0]
    hold.update(nav(10.2), 10.2, True, True, dt=.1)
    target = hold.commanded_xy
    before = hold.motion._leg_time
    changed = dict(vxy_reset_counter=1) if cause == 'velocity_reset' else {}
    invalid = changed if cause == 'velocity_reset' else dict(gps_valid=False)
    assert hold.update(nav(10.3, **invalid), 10.3, True, True, dt=.1) is None
    assert hold.enabled and hold.motion.active and not hold.active
    assert hold.commanded_xy == target and hold.motion._leg_time == before
    assert 'paused' in hold.motion_status()['reason']
    for k in range(104, 109):
        assert hold.update(nav(k / 10, **changed), k / 10, True, True, dt=.1) is None
        assert hold.commanded_xy == target and hold.motion._leg_time == before
    assert hold.update(nav(10.9, **changed), 10.9, True, True, dt=.1) is not None
    assert hold.motion.active and hold.commanded_xy[0] > target[0]
    assert hold.motion._leg_time == pytest.approx(before + .1)


def test_explicit_stop_during_navigation_pause_never_restarts_the_pattern():
    hold = active_hold()
    hold.request_motion('forward_2m')
    hold.update(nav(10.2), 10.2, True, True, dt=.1)
    hold.update(nav(10.3, gps_valid=False), 10.3, True, True)
    frozen = hold.commanded_xy
    assert hold.stop_motion()[0]
    for k in range(104, 111):
        hold.update(nav(k / 10), k / 10, True, True)
    assert hold.enabled and hold.active and not hold.motion.active
    assert hold.commanded_xy == frozen


def test_large_tracking_error_does_not_abort_reference_motion():
    hold = active_hold()
    hold.request_motion('forward_4m')
    hold.update(nav(10.2, xy=(-50., 0), velocity=(3., 0)), 10.2, True, True)
    assert hold.motion.state == 'running'
    assert hold.commanded_xy[0] > 0
    assert hold.enabled and hold.active


def test_selected_hold_can_queue_test_without_thrust_and_pauses_reference_clock():
    hold = active_hold()
    hold.update(nav(10.2, xy=(10., 0), velocity=(2., 0)), 10.2, True, False)
    assert not hold.active and hold.motion_status()['ready']
    assert hold.request_motion('right_2m')[0]
    origin = hold.commanded_xy
    for i in range(103, 111):
        hold.update(nav(i / 10), i / 10, True, False, dt=.1)
        assert hold.commanded_xy == origin and hold.motion.active
    assert 'paused' in hold.motion.reason
    hold.update(nav(11.1), 11.1, True, True, dt=.1)
    assert hold.commanded_xy[1] < origin[1]
    target = hold.commanded_xy
    hold.update(nav(11.2), 11.2, True, False, dt=.1)
    assert hold.commanded_xy == target and hold.motion.active
    assert hold.stop_motion()[0]
    hold.update(nav(11.3), 11.3, True, True, dt=.1)
    assert hold.commanded_xy == target and not hold.motion.active


def test_prearm_start_queues_target_without_arming_or_advancing_it():
    hold = PositionHold()
    hold.update(nav(10.0), 10.0, False, False, dt=.1)
    assert hold.request(True)[0]
    assert hold.request_motion('forward_2m')[0]
    for i in range(101, 106):
        assert hold.update(nav(i / 10), i / 10, False, False, dt=.1) is None
        assert hold.commanded_xy == (0.0, 0.0) and hold.motion.active
    assert hold.update(nav(10.6), 10.6, True, True, dt=.1) is not None
    assert hold.commanded_xy[0] > 0


@pytest.mark.parametrize('dt', [0.0, -.01, PositionHoldSettings.max_sample_gap_s + .001,
                               float('nan'), float('inf')])
def test_invalid_dt_pauses_target_and_valid_steps_resume_without_time_jump(dt):
    motion = MotionTest(PositionHoldSettings())
    assert motion.start('forward_2m', (3.0, -2.0))[0]
    motion.update((3.0, -2.0), (0.0, 0.0), .1, True)
    frozen = motion.target_xy
    assert frozen != (3.0, -2.0)
    motion.update(frozen, (0.0, 0.0), dt, True)
    before = motion._leg_time
    assert motion.active
    assert motion.reason == 'test paused: invalid control step'
    assert motion.target_xy == frozen
    motion.update(frozen, (0.0, 0.0), .01, True)
    assert motion.active
    assert motion._leg_time == pytest.approx(before + .01)
    assert motion.target_xy[0] > frozen[0]


@pytest.mark.parametrize('pattern', MOTION_PATTERNS)
def test_actual_outer_loop_follows_pattern_in_declared_synthetic_point_mass(pattern):
    # This checks controller/path interaction, NOT physical vehicle performance.
    # Ideal planar point mass, ten-hertz position/velocity, 0.2 s assumed tilt lag.
    hold = active_hold()
    hold.request_motion(pattern)
    xy, velocity, tilt = np.zeros(2), np.zeros(2), np.zeros(2)
    sampled = nav(10.1)
    max_error = 0.0
    for i in range(1, 15001):
        t = 10.1 + i * .01
        if i % 10 == 0:
            sampled = nav(t, xy, velocity)
        command = hold.update(sampled, t, True, True, dt=.01)
        assert command is not None
        tilt += .01 / .21 * (np.array(command) - tilt)
        velocity += 9.81 * np.array((math.sin(tilt[1]), -math.sin(tilt[0]))) * .01
        xy += velocity * .01
        max_error = max(max_error, math.dist(xy, hold.commanded_xy))
        assert math.hypot(*command) <= math.radians(3) + 1e-12
        assert hold.motion.state != 'stopped', hold.motion.reason
        if hold.motion.state == 'complete':
            break
    assert hold.motion.state == 'complete'
    assert np.linalg.norm(xy) < 0.6
    assert max_error < 1.0  # declared ideal-plant result, not a runtime abort condition


@pytest.mark.parametrize('pattern', ['square_4m', 'circle_4m', 'figure_eight_4m'])
def test_path_closes_with_ned_feedback_and_a_nonzero_start_heading(pattern):
    # Reuse the real PX4 conversion fixture: 10 Hz NED position/velocity and 1 Hz flags.
    # Planar point mass and assumed 0.2 s tilt lag only; no physical qualification.
    from test_navigation_closed_loop import navigation
    from tvc_control.config import load_flight
    from tvc_control.control.mathx import euler_to_quat, quat_rotate
    from tvc_control.ros.px4_convert import frame_matrix

    settings = PositionHoldSettings(**load_flight()['navigation'])
    hold = PositionHold(settings)
    heading, dt = math.pi / 2, .01
    to_world = frame_matrix(heading)[:2, :2]
    origin_ned, zero = np.array((3.0, -2.0)), np.zeros(2)
    origin = to_world @ origin_ned
    sampled_at = 110.0
    hold.update(navigation(sampled_at, sampled_at, origin_ned, zero, heading, settings),
                sampled_at, False, False, dt=dt)
    assert hold.ready and hold.reference_xy is None
    assert hold.request(True)[0]
    assert hold.reference_xy == pytest.approx(origin)
    hold.update(navigation(110.01, sampled_at, origin_ned, zero, heading, settings),
                110.01, True, True, dt=dt)
    assert hold.request_motion(pattern)[0]

    xy, velocity, tilt = origin.copy(), zero.copy(), zero.copy()
    sampled_xy, sampled_velocity = origin_ned.copy(), zero.copy()
    previous_command = zero.copy()
    corners = []
    for i in range(1, 15001):
        now = 110.01 + i * dt
        if i % 10 == 0:
            sampled_at = now
            sampled_xy, sampled_velocity = to_world.T @ xy, to_world.T @ velocity
        before_leg = hold.motion.status()['leg']
        target = hold.update(navigation(now, sampled_at, sampled_xy, sampled_velocity, heading, settings),
                             now, True, True, dt=dt, previous_target=previous_command)
        assert target is not None
        command = np.array(target)
        assert np.linalg.norm(command) <= math.radians(settings.max_tilt_deg) + 1e-12
        if settings.tilt_slew_deg_s is not None:
            assert np.linalg.norm(command - previous_command) <= math.radians(settings.tilt_slew_deg_s) * dt + 1e-12
        previous_command = command
        tilt += (1.0 - math.exp(-dt / .2)) * (command - tilt)
        axis = quat_rotate(euler_to_quat(tilt[0], tilt[1], 0.0), (0.0, 0.0, 1.0))
        acceleration = 9.80665 * np.array(axis[:2])
        xy += velocity * dt + .5 * acceleration * dt ** 2
        velocity += acceleration * dt
        assert math.dist(xy, hold.commanded_xy) < 1.0
        assert hold.motion.state != 'stopped', hold.motion.reason
        if before_leg != hold.motion.status()['leg'] or hold.motion.state == 'complete':
            corners.append(hold.commanded_xy)
        if hold.motion.state == 'complete':
            break
    assert hold.motion.state == 'complete'
    assert np.array(corners) == pytest.approx(origin + np.array(waypoints(pattern)))
    assert hold.commanded_xy == pytest.approx(origin)
    assert np.linalg.norm(xy - origin) < 0.6
    assert hold.enabled and hold.active


@pytest.mark.parametrize('shape', ['circle', 'figure_eight'])
@pytest.mark.parametrize('size', [2, 4])
def test_curves_have_declared_footprint_and_no_internal_stop(shape, size):
    motion = MotionTest(PositionHoldSettings())
    origin = np.array((3.0, -2.0))
    assert motion.start('%s_%dm' % (shape, size), origin)[0]
    points, cruise_speeds = [], []
    previous = origin
    while motion.active:
        point = np.array(motion.update(origin, (0, 0), .01, True))
        points.append(point - origin)
        if 8.0 < motion._leg_time < motion._duration - 8.0:
            cruise_speeds.append(np.linalg.norm(point - previous) / .01)
        previous = point
    points, radius = np.array(points), size / 2.0
    x, y = points.T
    if shape == 'circle':
        assert np.hypot(x, y + radius) == pytest.approx(np.full(len(x), radius))
        expected_min, expected_max = (-radius, -size), (radius, 0.0)
    else:
        assert (y / radius) ** 2 == pytest.approx((x / radius) ** 2 * (1 - (x / radius) ** 2))
        expected_min, expected_max = (-radius, -radius / 2), (radius, radius / 2)
        # Both lobes pass through the central crossing at nonzero reference speed.
        middle = points[len(points) // 2]
        assert np.linalg.norm(middle) < .01
    assert points.min(axis=0) == pytest.approx(expected_min, abs=.001)
    assert points.max(axis=0) == pytest.approx(expected_max, abs=.001)
    assert min(cruise_speeds) > .03
    assert motion.target_xy == pytest.approx(origin)
    assert motion.status()['legs'] == 1


@pytest.mark.parametrize('shape', ['circle', 'figure_eight'])
def test_curve_acceleration_cap_includes_turning_with_uneven_control_steps(shape):
    # A high requested speed forces the curvature acceleration limit to bind.
    settings = PositionHoldSettings(test_speed_mps=1.3, test_accel_mps2=.3)
    motion = MotionTest(settings)
    assert motion.start(shape + '_2m', (0.0, 0.0))[0]
    previous, velocity, previous_dt = np.zeros(2), np.zeros(2), .01
    for index in range(10000):
        dt = (.006, .019, .011)[index % 3]
        point = np.array(motion.update((100, -100), (5, -5), dt, True))
        next_velocity = (point - previous) / dt
        assert np.linalg.norm(next_velocity) <= settings.test_speed_mps + 1e-9
        assert np.linalg.norm(next_velocity - velocity) <= settings.test_accel_mps2 * (dt + previous_dt) / 2 + 1e-8
        previous, velocity, previous_dt = point, next_velocity, dt
        if not motion.active:
            assert np.linalg.norm(velocity) <= settings.test_accel_mps2 * dt / 2 + 1e-8
            break
    assert motion.state == 'complete'
