"""Residual execution through the vehicle controller, including unavailable sensors."""

from dataclasses import asdict
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/tvc_control'))

from tvc_control.config import load_flight, load_gains, load_vehicle_params
from tvc_control.control.actuator_observer import RateESO
from tvc_control.control.controller import TvcController
from tvc_control.control.types import EstimatedState, Setpoint


@pytest.mark.parametrize('method', ('lqr_eso_fixed', 'lqr_eso_adaptive'))
@pytest.mark.parametrize('missing', ('voltage', 'navigation'))
def test_unavailable_model_inputs_preserve_base_lqr_commands(method, missing):
    params, gains = load_vehicle_params(), load_gains('fast_plus')
    options = load_flight()['attitude_candidates']
    base_options = dict(options)
    base_options.update((options.get('method_overrides') or {}).get(method, {}))
    base_options.pop('method_overrides', None)
    base = TvcController(params, gains, attitude_controller='lqr_eso',
                         candidate_settings=base_options, motor_limit=.9)
    candidate = TvcController(params, gains, attitude_controller=method,
                              candidate_settings=options, motor_limit=.9)
    if missing == 'navigation':
        candidate.battery_voltage = 11.0
        candidate.residual_validity = (False, False, False, True, True, True)
        base.residual_validity = candidate.residual_validity   # the six-channel ESO reads it too
    target = Setpoint(thrust_n=params.m * params.g)
    for index in range(80):
        state = EstimatedState(omega_b=(.02 * np.sin(index * .1), -.01, 0.0))
        original = base.update(state, target, .01)
        corrected = candidate.update(state, target, .01)
        np.testing.assert_allclose(list(asdict(corrected).values()), list(asdict(original).values()), atol=1e-12)


def test_adaptation_uses_valid_completed_blocks_and_resets_between_runs():
    params = load_vehicle_params()
    controller = TvcController(params, load_gains('fast_plus'),
                               attitude_controller='lqr_eso_adaptive',
                               candidate_settings=load_flight()['attitude_candidates'], motor_limit=.9)
    controller.battery_voltage = 11.0
    controller.residual_validity = (False,) * 6
    target = Setpoint(thrust_n=params.m * params.g)
    state = EstimatedState(pos_i=(0., 0., .7))
    for _ in range(100):
        controller.update(state, target, .01)
    assert controller.residual.learner.updates == 0
    controller.residual_validity = (True,) * 6
    for _ in range(100):
        command = controller.update(state, target, .01)
        assert all(np.isfinite(value) for value in asdict(command).values())
        assert 0 <= command.motor_a <= 1 and 0 <= command.motor_b <= 1
    assert controller.residual.learner.updates > 0
    assert np.max(np.abs(controller.residual.learner.theta)) <= 1.0
    controller.reset()
    assert controller.residual.learner.updates == 0
    assert isinstance(controller.attitude.eso.source, RateESO)
    assert controller.residual.previous_state is None


def test_missing_height_keeps_manual_attitude_commands_finite():
    params = load_vehicle_params()
    controller = TvcController(params, load_gains('fast_plus'),
                               attitude_controller='lqr_eso_adaptive',
                               candidate_settings=load_flight()['attitude_candidates'], motor_limit=.9)
    controller.battery_voltage = 11.0
    state = EstimatedState(pos_i=(0., 0., float('nan')))
    for _ in range(30):
        command = controller.update(state, Setpoint(thrust_n=params.m * params.g), .01)
        assert all(np.isfinite(value) for value in asdict(command).values())
    assert controller.residual.learner.updates == 0
