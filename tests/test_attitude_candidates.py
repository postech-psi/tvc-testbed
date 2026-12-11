"""Production lateral laws, using current vehicle settings and causal actuator inputs."""

from dataclasses import replace
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/tvc_control'))
from tvc_control.config import load_flight, load_gains, load_vehicle_params
from tvc_control.control.actuator_observer import ActuatorObserver, RateESO
from tvc_control.control.allocation import Allocation
from tvc_control.control.attitude_candidates import CandidateSettings
from tvc_control.control.controller import TvcController
from tvc_control.control.types import EstimatedState, Setpoint


@pytest.fixture
def setup():
    return load_vehicle_params(), load_gains('fast_plus'), load_flight()['attitude_candidates']


def test_observer_uses_issued_commands_after_transport_and_servo_delay(setup):
    params, _, tuning = setup
    settings = CandidateSettings(**tuning)
    observer = ActuatorObserver(params, settings, .2, True)
    observer.record(Allocation(delta_cmd=(.05, -.04), u_a=.8, u_b=.7))
    # Transport plus servo dead time (the latter includes the flight-calibrated extra).
    steps = int((settings.transport_delay_s + params.gimbal_deadtime_s) / .002 + 1e-9)
    for _ in range(steps):
        observer.advance((0.0, 0.0, 0.0), .002)
    assert observer.chain.gimbal.delta.tolist() == [0.0, 0.0]
    assert observer.past_rings(.01) == (.05, -.04)
    observer.advance((0.0, 0.0, 0.0), .002)
    assert observer.chain.gimbal.delta[0] > 0.0
    assert observer.chain.gimbal.delta[1] < 0.0
    expected_cap_thrust, _ = params.surface.forward_norm(-.6, -.6)
    assert 0 < observer.chain.motor.T < expected_cap_thrust


def test_eso_observes_a_constant_bias_with_uneven_state_steps():
    eso = RateESO(.5, 3.0)
    rate = np.zeros(2)
    for step in (.008, .012) * 350:
        rate += step * np.array([.6, -1.1])
        eso.update(rate, np.zeros(2), step)
    assert eso.disturbance == pytest.approx((.6, -1.1), abs=1e-5)


@pytest.mark.parametrize('method', ('pi_eso', 'lqr', 'lqr_eso', 'indi'))
def test_selected_controller_runs_with_uneven_receive_timing_and_calibrated_limits(setup, method):
    p, gains, settings = setup
    controller = TvcController(p, gains, attitude_controller=method,
                               candidate_settings=settings, motor_limit=.9)
    controller.warm_up()
    state = EstimatedState()
    target = Setpoint(thrust_n=p.m * p.g)
    for _ in range(50):
        controller.update(state, target, .009)
        controller.update(state, target, .011)
    assert controller.attitude.authority == 1.0
    if method in ('lqr', 'lqr_eso'):
        integral = 2 if controller.attitude.settings.lqr_tilt_integral_weight > 0 else 0
        assert controller.attitude.gain.shape == (2, 8 + integral + 2 * controller.attitude.queue)
        assert controller.attitude.pole_radius < 1.0
    for step in (.002, .010, .016, .05) * 15:
        command = controller.update(replace(state, omega_b=(1.0, -.8, .01)), target, step)
        assert p.delta_min[0] <= command.gimbal_inner_rad <= p.delta_max[0]
        assert p.delta_min[1] <= command.gimbal_outer_rad <= p.delta_max[1]
        assert 0.0 <= command.motor_a <= 1.0 and 0.0 <= command.motor_b <= 1.0
    controller.reset()
    assert controller.attitude.authority == 0.0
    assert not controller.attitude.model.history


def test_lqr_without_eso_keeps_disturbance_zero(setup):
    params, gains, settings = setup
    controller = TvcController(params, gains, attitude_controller='lqr',
                               candidate_settings=settings, motor_limit=.9)
    target = Setpoint(thrust_n=params.m * params.g)
    for index in range(100):
        state = EstimatedState(omega_b=(index * .001, -index * .002, 0.0))
        controller.update(state, target, .01)
    assert controller.attitude.authority == 1.0
    assert controller.attitude.eso.disturbance.tolist() == [0.0, 0.0]


@pytest.mark.parametrize('method', ('pi_eso', 'lqr_eso', 'indi'))
def test_motor_inhibited_starts_with_the_existing_pi_law(setup, method):
    p, gains, settings = setup
    pi = TvcController(p, gains)
    candidate = TvcController(p, gains, attitude_controller=method,
                              candidate_settings=settings, motors_enabled=False)
    for _ in range(60):
        state = EstimatedState(omega_b=(.3, .2, -.1))
        target = Setpoint(thrust_n=p.m * p.g, pitch_des=.04)
        assert candidate.update(state, target, .01) == pi.update(state, target, .01)
    assert candidate.attitude.model.chain.motor.T == 0.0
    assert candidate.attitude.authority == 0.0
