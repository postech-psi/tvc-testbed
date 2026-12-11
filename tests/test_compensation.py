"""Research transfer invariants; these are not flight qualification tests."""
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
from studies.attitude_learning.compensation import make_controller
from studies.attitude_learning.controllers import KINDS
from studies.attitude_learning.learning import FEATURE_NAMES, SCHEMA


@pytest.fixture
def attitude():
    gains = replace(load_gains(), kp_angle=2.25, kp_rate=9., ki_rate=4.8,
                    command_lowpass_hz=5.)
    controller = ExperimentalAttitudeController(load_vehicle_params(), gains,
                                               integral_limit_rad_s2=3.)
    for k in range(60):
        controller.update(euler_to_quat(.01*np.sin(k*.1), -.02, .03),
                          (.02, -.01, .02), .01, -.01, 12., .01, roll_hold=False)
    return controller


@pytest.fixture
def representation(tmp_path):
    path = tmp_path / 'representation.json'
    document = dict(schema=SCHEMA, feature_names=list(FEATURE_NAMES),
                    input_mean=[0.]*12, input_scale=[1.]*12,
                    encoder=[[.1]*12, [-.2]*12], encoder_bias=[.1, -.1])
    path.write_text(json.dumps(document), encoding='utf-8')
    return path


def update(controller, k=0, hold=False):
    return controller.update(euler_to_quat(.015+.001*k, -.016, .04),
        (.03, -.01, .02), .01, -.01, 12., .01, roll_hold=False,
        hold_integrators=hold)


def scripted_residual(controller, residual):
    """Isolate ownership/filter behavior from estimator accuracy in these tests."""
    current = np.asarray(residual, dtype=float)
    def observe(*args, **kwargs):
        controller._diagnostics = dict(applied_residual=current.copy())
        return controller._diagnostics
    controller.observe = observe
    return current


def test_baseline_is_bit_identical_over_full_continuation(attitude):
    baseline = copy.deepcopy(attitude)
    wrapper = make_controller(attitude, 'baseline')
    for k in range(100):
        assert update(wrapper, k) == update(baseline, k)
        assert vars(wrapper.last_alloc) == vars(baseline.last_alloc)
        assert vars(wrapper.pid_pitch_rate) == vars(baseline.pid_pitch_rate)
        assert vars(wrapper.lowpass_x) == vars(baseline.lowpass_x)


@pytest.mark.parametrize('kind', KINDS[1:])
def test_first_command_and_filter_memory_equal_baseline_after_nonzero_warmup(
        attitude, representation, kind):
    wrapper = make_controller(attitude, kind, model_path=representation)
    initial_integral = attitude.pid_pitch_rate.integral
    # A chronological observer-only prefix must not alter the old controller.
    for k in range(80):
        wrapper.set_context(thrust=12., voltage=10.7, reference=(.01, -.01))
        wrapper.observe(euler_to_quat(.02*np.sin(k*.1), -.01, .04),
                        (.3*np.sin(k*.2), -.2, .01), .01,
                        previous_allocation=attitude.last_alloc)
    baseline = copy.deepcopy(attitude)
    assert update(wrapper) == update(baseline)
    assert vars(wrapper.last_alloc) == vars(baseline.last_alloc)
    assert vars(wrapper.lowpass_x) == vars(baseline.lowpass_x)
    assert vars(wrapper.lowpass_y) == vars(baseline.lowpass_y)
    assert vars(wrapper.pid_pitch_rate) == vars(baseline.pid_pitch_rate)
    assert attitude.pid_pitch_rate.integral == initial_integral
    assert wrapper.diagnostics['first_active_sample']
    np.testing.assert_array_equal(wrapper.diagnostics['total_bias_acceleration'],
                                  wrapper.diagnostics['old_integral_acceleration'])


def test_constant_nonzero_estimate_never_adds_a_second_integral_bias(attitude):
    wrapper = make_controller(attitude, 'adaptive_physical')
    scripted_residual(wrapper, (2., -1.))
    update(wrapper)
    b0 = wrapper.diagnostics['total_bias_acceleration'].copy()
    old = (wrapper.pid_pitch_rate.integral, wrapper.pid_yaw_rate.integral)
    for k in range(20):
        update(wrapper, k)
        np.testing.assert_allclose(wrapper.diagnostics['total_bias_acceleration'], b0,
                                   rtol=0., atol=1e-15)
        assert (wrapper.pid_pitch_rate.integral, wrapper.pid_yaw_rate.integral) == old
        e = np.asarray(wrapper.last_rate_des)[:2] - (.03, -.01)
        np.testing.assert_allclose(wrapper.diagnostics['prefilter_acceleration'],
                                   9.*e + b0, rtol=0., atol=1e-14)


def test_residual_change_is_mapped_and_passes_existing_command_filter(attitude):
    wrapper = make_controller(attitude, 'adaptive_physical')
    residual = scripted_residual(wrapper, (.4, -.2))
    update(wrapper)
    b0 = wrapper.diagnostics['total_bias_acceleration'].copy()
    previous = residual.copy()
    filter_x, filter_y = copy.deepcopy(wrapper.lowpass_x), copy.deepcopy(wrapper.lowpass_y)
    notch_x, notch_y = copy.deepcopy(wrapper.notch_x), copy.deepcopy(wrapper.notch_y)
    residual[:] += (.3, -.2)
    update(wrapper)
    expected_bias = b0 - wrapper._feedback_map @ (residual - previous)
    np.testing.assert_allclose(wrapper.diagnostics['total_bias_acceleration'], expected_bias)
    raw = wrapper.diagnostics['prefilter_acceleration']
    expected_moment = np.array((wrapper.p.Ix*filter_x.update(notch_x.update(raw[0], .01), .01),
                               wrapper.p.Iy*filter_y.update(notch_y.update(raw[1], .01), .01)))
    np.testing.assert_allclose(wrapper.last_alloc.requested_moment[:2], expected_moment,
                               rtol=0., atol=1e-14)
    assert abs(wrapper._feedback_map[0, 1]) > 0.


def test_bias_antiwindup_blocks_outward_and_allows_inward_change(attitude):
    wrapper = make_controller(attitude, 'adaptive_physical')
    residual = scripted_residual(wrapper, (0., 0.))
    update(wrapper)
    initial = wrapper._total_bias.copy()
    wrapper.inner.last_alloc = Allocation(gimbal_saturated=True,
        requested_moment=(.2, -.2, 0.), achieved_moment=(0., 0., 0.))
    residual[:] = (-.2, .2)  # requests MORE positive x / negative y bias
    update(wrapper)
    np.testing.assert_array_equal(wrapper._total_bias, initial)
    np.testing.assert_array_equal(wrapper.diagnostics['bias_inhibited'], (True, True))
    wrapper.inner.last_alloc = Allocation(gimbal_saturated=True,
        requested_moment=(.2, -.2, 0.), achieved_moment=(0., 0., 0.))
    residual[:] = (.2, -.2)
    update(wrapper)
    assert wrapper._total_bias[0] < initial[0]
    assert wrapper._total_bias[1] > initial[1]


def test_hold_and_projection_track_bias_without_hidden_backlog(attitude):
    wrapper = make_controller(attitude, 'adaptive_physical')
    residual = scripted_residual(wrapper, (0., 0.))
    update(wrapper)
    initial = wrapper._total_bias.copy()
    residual[:] = (1., -1.)
    update(wrapper, hold=True)
    np.testing.assert_array_equal(wrapper._total_bias, initial)
    update(wrapper)
    np.testing.assert_allclose(wrapper._total_bias, initial, atol=1e-15)
    residual[:] = (-100., 100.)
    update(wrapper)
    np.testing.assert_array_equal(wrapper._total_bias, (3., -3.))
    assert wrapper.diagnostics['bias_projected'].all()
    # Moving estimate back from the bound must immediately unwind, without
    # consuming an accumulated beyond-limit offset first.
    residual[:] += (.2, -.2)
    update(wrapper)
    assert wrapper._total_bias[0] < 3.
    assert wrapper._total_bias[1] > -3.


def test_reset_clears_transfer_and_reengages_exactly(attitude):
    wrapper = make_controller(attitude, 'adaptive_physical')
    update(wrapper)
    update(wrapper, 1)
    wrapper.reset()
    baseline = copy.deepcopy(attitude)
    baseline.reset()
    assert update(wrapper) == update(baseline)
    assert wrapper.diagnostics['first_active_sample']
