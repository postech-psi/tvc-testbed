"""Single-owner PID/observer bias invariants for the post-hoc offline variant."""
import copy
from dataclasses import replace
import json
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/tvc_control'))
sys.path.insert(0, str(ROOT))
from tvc_control.config import load_gains, load_vehicle_params
from tvc_control.control.allocation import Allocation
from tvc_control.control.experimental import ExperimentalAttitudeController
from tvc_control.control.mathx import euler_to_quat
from studies.attitude_learning.shared_bias import KINDS, make_controller
from studies.attitude_learning.learning import FEATURE_NAMES, SCHEMA


@pytest.fixture
def attitude():
    gains = replace(load_gains(), kp_angle=2.25, kp_rate=9., ki_rate=4.8,
                    command_lowpass_hz=5.)
    controller = ExperimentalAttitudeController(load_vehicle_params(), gains,
                                               integral_limit_rad_s2=3.)
    for k in range(50):
        controller.update(euler_to_quat(.01, -.02, .03), (.02, -.01, .02),
                          .01, -.01, 12., .01, roll_hold=False)
    return controller


@pytest.fixture
def representation(tmp_path):
    path = tmp_path / 'representation.json'
    path.write_text(json.dumps(dict(schema=SCHEMA, feature_names=list(FEATURE_NAMES),
        input_mean=[0.]*12, input_scale=[1.]*12,
        encoder=[[.1]*12, [-.2]*12], encoder_bias=[.1, -.1])), encoding='utf-8')
    return path


def residual_source(controller, value):
    residual = np.asarray(value, dtype=float)
    def observe(*args, **kwargs):
        controller._diagnostics = dict(applied_residual=residual.copy())
        return controller._diagnostics
    controller.observe = observe
    return residual


@pytest.mark.parametrize('kind', KINDS[1:])
def test_first_active_command_is_exact_baseline_after_real_observer_warmup(attitude, representation, kind):
    wrapper = make_controller(attitude, kind, model_path=representation)
    for k in range(30):
        wrapper.set_context(thrust=12., voltage=10.8, reference=(0., 0.))
        wrapper.observe(euler_to_quat(.02, -.01, 0.), (.2*np.sin(k*.1), -.1, 0.),
                        .01, previous_allocation=attitude.last_alloc)
    baseline = copy.deepcopy(attitude)
    args = (euler_to_quat(.03, -.01, 0.), (.1, -.05, 0.), 0., 0., 12., .01)
    assert wrapper.update(*args, roll_hold=False) == baseline.update(*args, roll_hold=False)
    assert vars(wrapper.last_alloc) == vars(baseline.last_alloc)
    assert vars(wrapper.lowpass_x) == vars(baseline.lowpass_x)


def test_constant_nonzero_residual_reproduces_entire_pid_trajectory_exactly(attitude):
    wrapper = make_controller(attitude, 'adaptive_physical')
    residual_source(wrapper, (1.3, -.8))
    baseline = copy.deepcopy(attitude)
    old_integral = None
    saturated = 0
    for k in range(500):
        if k % 71 == 50:
            forced = Allocation(gimbal_saturated=True, requested_moment=(.2, -.2, 0.),
                                achieved_moment=(0., 0., 0.))
            wrapper.inner.last_alloc = copy.deepcopy(forced)
            baseline.last_alloc = copy.deepcopy(forced)
        args = (euler_to_quat(.4*np.sin(k*.03), -.3*np.cos(k*.05), .04),
                (.3*np.cos(k*.11), -.2*np.sin(k*.07), .02),
                .05*np.cos(k*.02), -.04*np.sin(k*.05), 12., .008+.004*(k % 3)/2)
        kwargs = dict(roll_hold=(k % 9 < 4), hold_integrators=(k % 37 == 11),
                      tilt_offset=(.005, -.003))
        assert wrapper.update(*args, **kwargs) == baseline.update(*args, **kwargs)
        assert vars(wrapper.last_alloc) == vars(baseline.last_alloc)
        assert vars(wrapper.lowpass_x) == vars(baseline.lowpass_x)
        np.testing.assert_array_equal(wrapper._shared_integral,
            [baseline.pid_pitch_rate.integral, baseline.pid_yaw_rate.integral])
        if old_integral is None:
            old_integral = (wrapper.pid_pitch_rate.integral, wrapper.pid_yaw_rate.integral)
        assert (wrapper.pid_pitch_rate.integral, wrapper.pid_yaw_rate.integral) == old_integral
        saturated += int(baseline.last_alloc.gimbal_saturated)
    assert saturated > 20


def test_single_shared_bias_obeys_increment_identity_without_limits(attitude):
    wrapper = make_controller(attitude, 'adaptive_physical')
    residual = residual_source(wrapper, (.2, -.3))
    args = ((1., 0., 0., 0.), (-.02, .01, 0.), 0., 0., 12., .01)
    wrapper.update(*args, roll_hold=False)
    initial_bias = wrapper._total_bias.copy()
    initial_residual = residual.copy()
    integral_sum = np.zeros(2)
    for k in range(20):
        residual[:] += (.001, -.002)
        wrapper.update(*args, roll_hold=False)
        integral_sum += wrapper.diagnostics['feedback_bias_increment']
        expected = initial_bias + integral_sum - wrapper._feedback_map @ (residual-initial_residual)
        np.testing.assert_allclose(wrapper._total_bias, expected, rtol=0., atol=1e-14)


def test_combined_increment_can_unwind_despite_outward_error_integral(attitude):
    wrapper = make_controller(attitude, 'adaptive_physical')
    residual = residual_source(wrapper, (0., 0.))
    args = ((1., 0., 0., 0.), (-.1, 0., 0.), 0., 0., 12., .01)
    wrapper.update(*args, roll_hold=False)
    before = wrapper._total_bias.copy()
    wrapper.inner.last_alloc = Allocation(gimbal_saturated=True,
        requested_moment=(.2, 0., 0.), achieved_moment=(0., 0., 0.))
    residual[0] = .05
    wrapper.update(*args, roll_hold=False)
    assert wrapper.diagnostics['feedback_bias_increment'][0] > 0.
    assert wrapper.diagnostics['requested_bias_increment'][0] < 0.
    assert not wrapper.diagnostics['bias_inhibited'][0]
    assert wrapper._total_bias[0] < before[0]
    before = wrapper._total_bias.copy()
    wrapper.inner.last_alloc = Allocation(gimbal_saturated=True,
        requested_moment=(.2, 0., 0.), achieved_moment=(0., 0., 0.))
    residual[0] = -.05
    wrapper.update(*args, roll_hold=False)
    assert wrapper.diagnostics['bias_inhibited'][0]
    assert wrapper._total_bias[0] == before[0]


def test_no_residual_backlog_after_authority_hold_and_common_limit(attitude):
    wrapper = make_controller(attitude, 'adaptive_physical')
    residual = residual_source(wrapper, (0., 0.))
    args = ((1., 0., 0., 0.), (0., 0., 0.), 0., 0., 12., .01)
    wrapper.update(*args, roll_hold=False)
    initial = wrapper._total_bias.copy()
    residual[:] = (1., -1.)
    wrapper.update(*args, roll_hold=False, hold_integrators=True)
    np.testing.assert_array_equal(wrapper._total_bias, initial)
    wrapper.update(*args, roll_hold=False)
    np.testing.assert_array_equal(wrapper._total_bias, initial)
    residual[:] = (-100., 100.)
    wrapper.update(*args, roll_hold=False)
    np.testing.assert_array_equal(wrapper._total_bias, (3., -3.))
    residual[:] += (.2, -.2)
    wrapper.update(*args, roll_hold=False)
    assert wrapper._total_bias[0] < 3.
    assert wrapper._total_bias[1] > -3.


def test_tracking_method_rejected_to_avoid_duplicate_error_integrator(attitude):
    with pytest.raises(ValueError, match='adaptive_tracking'):
        make_controller(attitude, 'adaptive_tracking')


def test_reset_restores_first_sample_transfer(attitude):
    wrapper = make_controller(attitude, 'adaptive_physical')
    args = ((1., 0., 0., 0.), (.1, -.1, 0.), 0., 0., 12., .01)
    wrapper.update(*args, roll_hold=False)
    wrapper.update(*args, roll_hold=False)
    wrapper.reset()
    baseline = copy.deepcopy(attitude)
    baseline.reset()
    assert wrapper.update(*args, roll_hold=False) == baseline.update(*args, roll_hold=False)
    assert wrapper.diagnostics['first_active_sample']
