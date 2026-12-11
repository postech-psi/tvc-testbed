"""Regression checks for the transfer, source limits, and comparison boundary."""

from dataclasses import replace
import math

import numpy as np
import pytest

from .benchmark import METHODS, SETTINGS, Observation, STATE, settings, simulate, vehicle_inputs
from .controllers import Cascaded, Chen, backstepping, force_to_rings, world_direction_angles
from .guidance import CommonReference, PlannedReference, native_plan
from tvc_control.config import load_gains
from tvc_control.control.mathx import euler_to_quat, quat_to_rotmat, thrust_axis
from tvc_control.control.types import EstimatedState
from tvc_control.physics.rigidbody import dynamics


def test_direction_inversion_respects_the_vehicle_ring_order_and_heading():
    rings = [-.201, .107]
    force = 11.8*np.array(thrust_axis(rings))
    np.testing.assert_allclose(force_to_rings(force), rings, atol=1e-14)
    direction = force/np.linalg.norm(force)
    heading = .9
    roll, pitch = world_direction_angles(direction, heading)
    rotation = np.array(quat_to_rotmat(euler_to_quat(roll, pitch, heading)))
    np.testing.assert_allclose(rotation[:, 2], direction, atol=1e-14)


def test_common_path_position_and_derivatives_join_at_both_holds():
    path = CommonReference(settings()['tasks']['approach'])
    for t, point in [(path.lead, path.start), (path.lead+path.move, path.goal)]:
        target = path(t)
        np.testing.assert_allclose(target['position'], point, atol=1e-14)
        for derivative in ('velocity', 'acceleration', 'jerk', 'snap'):
            np.testing.assert_allclose(target[derivative], 0., atol=1e-14)
    t, h = 3., 1e-4
    np.testing.assert_allclose(path(t)['velocity'],
                              (path(t+h)['position']-path(t-h)['position'])/(2*h), atol=1e-9)


def test_control_point_cancels_ideal_lateral_thrust_in_the_vehicle_frame():
    _, model, _, _, spec = vehicle_inputs()
    model = replace(model, dx=0., dy=0., aero_enabled=False)
    x = np.r_[0., 0., .85, np.zeros(3), 1., np.zeros(6)]
    deriv = dynamics(0., x, model.m*model.g, (.025, -.015), model)
    inertia = np.asarray(spec['inertia'])[:2, :2]
    shift = np.mean(np.diag(inertia))/(model.m*model.L)
    offset_accel = shift*np.cross(deriv[10:], [0., 0., 1.])
    assert np.linalg.norm(deriv[3:5]+offset_accel[:2]) < .03*np.linalg.norm(deriv[3:5])
    law = backstepping(model.g, settings()['controllers']['QuadRocket'])
    z = np.zeros(18)
    z[8] = 1.
    u, alpha, db = law(z, np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3))
    np.testing.assert_allclose(float(u), model.g, atol=1e-14)
    np.testing.assert_allclose(alpha, 0., atol=1e-14)
    np.testing.assert_allclose(db, 0., atol=1e-14)


def test_chen_force_only_inversion_and_body_restoration_have_opposite_tilt_response():
    _, model, _, _, spec = vehicle_inputs()
    model = replace(model, dx=0., dy=0.)
    task = settings()['tasks']['hover_push']
    goal = CommonReference(task)(0.)
    attitude = euler_to_quat(0., .04, 0.)
    state = EstimatedState(pos_i=tuple(goal['position']), quat=attitude)
    x = np.r_[goal['position'], np.zeros(3), attitude, np.zeros(3)]
    controls = settings()['controllers']
    for name, sign in [('Chen', 1.), ('Chen stabilized', -1.)]:
        law = Chen(model, spec, controls[name])
        action = law.step(state, np.r_[0., 0., model.m*model.g, 0.], goal, .01)
        derivative = dynamics(0., x, action[2], action[:2], model, action[3])
        assert sign*derivative[11] > .1


def test_navigation_observes_past_truth_and_repeats_paired_noise():
    cfg = settings()
    vehicle = vehicle_inputs()[0]
    nominal, noisy = cfg['conditions'].values()
    initial = np.r_[0., 0., .85, np.zeros(3), 1., np.zeros(6)]
    observer = Observation(vehicle, nominal, initial, .002, cfg['nav_noise'])
    future = initial.copy()
    future[0] = 5.
    for _ in range(4):
        observer.history.append(future)
    assert observer.sample(.008, 1.).pos_i[0] == 0.
    observer.history.append(future)
    assert observer.sample(.010, 1.).pos_i[0] == 5.
    first = Observation(vehicle, noisy, initial, .002, cfg['nav_noise'])
    second = Observation(vehicle, noisy, initial, .002, cfg['nav_noise'])
    for t in (0., .01, .02):
        assert first.sample(t, 1.) == second.sample(t, 1.)


def test_flight_pi_keeps_horizontal_integrating_during_vertical_slew():
    _, params, flight, _, _ = vehicle_inputs()
    gains = load_gains(settings()['gains'], SETTINGS/'gains.yaml')
    previous = np.array([0., 0., params.m*params.g, 0.])
    law = Cascaded(params, gains, flight, previous)
    goal = {'position': np.array([.003, 0., .85])}
    state = EstimatedState(pos_i=(0., 0., .75), stamp_s=0.)
    command = law.step(state, previous, goal, .01)
    first = law.flight.position_hold.integral_xy[0]
    assert law.flight.controller.altitude.thrust_saturated
    law.step(replace(state, stamp_s=.01), command, goal, .01)
    assert law.flight.position_hold.integral_xy[0] > first > 0.


@pytest.mark.parametrize('name', METHODS)
def test_each_tracker_runs_with_current_vehicle_bounds_and_solver_cadence(name):
    cfg = settings()
    task = dict(start=[0., 0., .85], goal=[.01, 0., .85], lead_s=0., move_s=.12, settle_s=0.)
    trace, metrics = simulate(name, task, cfg['conditions']['nominal'], CommonReference(task))
    _, model, _, _, spec = vehicle_inputs()
    assert metrics['completed']
    assert np.isfinite(trace[list(STATE)].to_numpy()).all()
    for axis, column in enumerate(('ring_inner_deg', 'ring_outer_deg')):
        assert trace[column].min() >= math.degrees(model.delta_min[axis])-1e-9
        assert trace[column].max() <= math.degrees(model.delta_max[axis])+1e-9
    assert trace[['pwm_a_us', 'pwm_b_us']].to_numpy().max() <= 1000.*(1.+spec['motor_max'])
    if name in ('Linsen', 'Spannagl'):
        attempts = trace.loc[trace.solve_attempted, 't_s'].to_numpy()
        np.testing.assert_allclose(np.diff(attempts), .02 if name == 'Linsen' else .04, atol=1e-10)
        assert attempts[0] == 0.
        assert metrics['solver_failures'] == 0


@pytest.mark.parametrize('name', ['Linsen', 'Spannagl'])
@pytest.mark.parametrize('task_id', ['transfer_2m', 'approach'])
def test_native_plans_feed_position_and_velocity_to_tracking(name, task_id):
    cfg = settings()
    task = cfg['tasks'][task_id]
    plan = native_plan(name, task, vehicle_inputs()[-1], cfg['native_guidance'][task_id])
    path = PlannedReference(task, plan)
    np.testing.assert_allclose(path(0.)['position'], task['start'], atol=1e-6)
    assert np.linalg.norm(path(path.duration)['position']-task['goal']) <= .016
    assert np.linalg.norm(path(path.lead+.5*path.time[-1])['velocity']) > .04
