"""Causal boundaries and scoring contracts; no new flight-response tuning."""
from collections import deque
from types import SimpleNamespace

import numpy as np
import pandas as pd
import pytest

from . import full_loop as f


def test_future_response_and_external_inputs_cannot_change_primary_inputs():
    original = pd.DataFrame(dict(arm_s=[1., 1.01, 1.02], dt_s=[.01]*3,
        throttle=[.5, .9, .1], stick_right=[0., 1., -1.],
        stick_forward=[0., .2, .8], battery_V=[10.4, 11., 9.],
        thrust_N=[12., 40., 0.], reconstructed_pitch_target_deg=[0., 40., -40.],
        nav_x_m=[0., 999., -999.], armed=[1, 0, 0]))
    poisoned = original.copy()
    for name in poisoned.columns:
        if name not in ('arm_s', 'dt_s'):
            poisoned.loc[1:, name] = -1234.
    pd.testing.assert_frame_equal(f.forecast_inputs(original), f.forecast_inputs(poisoned))
    assert set(f.forecast_inputs(original)) == {
        'arm_s', 'dt_s', 'throttle', 'stick_right', 'stick_forward', 'battery_V'}


def test_prefix_hook_gets_strict_past_and_not_origin(monkeypatch):
    d = pd.DataFrame(dict(arm_s=np.arange(6.), dt_s=np.ones(6)))
    observed = np.arange(78.).reshape(6, 13)
    previous = SimpleNamespace(delta_cmd=(.1, .2))
    monkeypatch.setattr(f, 'observed_allocation', lambda ctx, row: previous)
    class Capture:
        def prime_history(self, rows, states, allocation):
            self.rows, self.states, self.allocation = rows, states, allocation
    candidate = Capture()
    info = f.prime_controller(candidate, {'d':d, 'x':observed}, 5, prefix_s=3.)
    assert candidate.rows.arm_s.tolist() == [2., 3., 4.]
    np.testing.assert_array_equal(candidate.states, observed[2:5])
    assert info['last_arm_s'] < 5.
    candidate.rows.loc[2, 'arm_s'] = 999.
    assert d.arm_s.iloc[2] == 2.  # No mutation of the shared log cache.


def test_common_handoff_changes_allocation_and_history_not_truth():
    class Candidate:
        def __init__(self, answer):
            self.answer = answer
            self.last_alloc = SimpleNamespace(delta_cmd=answer)
            self._previous = self.last_alloc
            self._last_command = np.array(answer)
            self._history = deque([(0., np.array(answer))])
        def update(self, *args, **kwargs):
            return self.answer
    candidate = Candidate((.08, -.08))
    baseline = Candidate((.01, .02))
    adapter = f.ContextualInner(candidate, baseline)
    q, omega = (1., 0., 0., 0.), (0., 0., 0.)
    assert adapter.update(q, omega, 0., 0., 12., .01) == baseline.answer
    assert candidate._previous.delta_cmd == baseline.answer
    np.testing.assert_array_equal(candidate._history[-1][1], baseline.answer)
    assert adapter.update(q, omega, 0., 0., 12., .01) == candidate.answer


def test_ground_proxy_is_geometry_not_cg_height_or_contact_dynamics():
    feet = np.array([[.2, 0., -.3], [-.1, .2, -.3], [-.1, -.2, -.3]])
    x = np.r_[0., 0., 1.2, 0., 0., 0., 1., 0., 0., 0., 0., 0., 0.]
    assert f.clearance_proxy(x, .7, feet) == pytest.approx(.5)
    x[6:10] = f.euler_to_quat(np.radians(30.), 0., 0.)
    value = f.clearance_proxy(x, .7, feet)
    assert value < .5
    assert value == pytest.approx(.5-.2*.5+.3*(1.-np.cos(np.radians(30.))))


def test_early_domain_exit_cannot_win_by_shortening_integral():
    row = dict(arm_s=0., target_pointing_error_deg=1., tilt_deg=2., height_m=.5,
        clearance_proxy_m=.49, xy_error_m=.1, horizontal_speed_mps=.2,
        lateral_rate_dps=3., sat_gimbal=0, sat_thrust=0, update_ms=1.,
        mpc_solver_failures=0, mpc_slack_max_normalized=np.nan,
        mpc_predicted_violation_max_normalized=np.nan, mpc_total_solves=0,
        mpc_solver_iterations=-1)
    trace = pd.DataFrame([row, dict(row, arm_s=.5)])
    normal = f.summarize(trace, 1., 'window_end')
    failed = f.summarize(trace, 1., 'ground_proxy_domain')
    assert normal['penalized_rms_error_deg'] == pytest.approx(1.)
    assert failed['penalized_rms_error_deg'] > 30.
    assert failed['max_mpc_slack_normalized'] is None


def test_no_random_sample_split_or_duplicate_origins():
    jobs = f.jobs()
    assert len(jobs) == 8
    assert len({job['origin'] for job in jobs}) == 8
    assert {job['event'] for job in jobs} == {'push_1', 'push_2', 'push_3_strong'}
    assert all(job['exogenous'] == 'frozen_rc_voltage' for job in jobs)
    assert sum(job['end']-job['origin'] < 1. for job in jobs) == 2


def test_actual_gimbal_delay_uses_parameter_not_unused_attribute():
    """The stress grid must change physical FIFO behavior, not a dead field."""
    from tvc_control.physics.actuators import GimbalActuator
    # Real class constructor names are deliberately checked through source
    # behavior, using an actual loaded parameter object for compatibility.
    from tvc_control.config import load_vehicle_params
    import copy
    params = load_vehicle_params()
    short = GimbalActuator(copy.deepcopy(params))
    long = GimbalActuator(copy.deepcopy(params))
    short.p.gimbal_deadtime_s = .02
    long.p.gimbal_deadtime_s = .06
    for _ in range(4):
        short.update((.05, .05), .01)
        long.update((.05, .05), .01)
    assert np.linalg.norm(short.delta) > 0.
    assert np.linalg.norm(long.delta) == 0.


def test_origin_delay_resize_keeps_physical_state_and_uses_strict_past():
    from tvc_control.config import load, load_vehicle_params
    import copy
    p, vehicle = load_vehicle_params(), load()
    d = pd.DataFrame(dict(arm_s=np.arange(101)*.01, motor_a=.6, motor_b=.6,
        gimbal_inner_deg=1., gimbal_outer_deg=-1., battery_V=10.4))
    d.loc[100, ['gimbal_inner_deg', 'gimbal_outer_deg']] = 999.
    ctx = dict(d=d, p=p, vehicle=vehicle, delay=.013)
    lengths = []
    for delay in (.02, .065):
        chain = f.model_api.base.make_chain(p, vehicle)
        chain.gimbal.delta[:] = (.01, -.02)
        chain.gimbal.rate[:] = (.03, .04)
        before = (chain.gimbal.delta.copy(), chain.gimbal.rate.copy())
        f.change_plant_delay(ctx, chain, copy.deepcopy(p), 100, delay)
        np.testing.assert_array_equal(chain.gimbal.delta, before[0])
        np.testing.assert_array_equal(chain.gimbal.rate, before[1])
        lengths.append(len(chain.gimbal._pending))
        assert np.max(np.abs(chain.gimbal._pending)) < .1  # No origin command.
    assert lengths[0] < lengths[1]


def test_protocol_declares_all_comparisons_without_fitting(monkeypatch):
    from . import evaluate_full_loop as e
    monkeypatch.setattr(e, 'initial_states', lambda: [])
    monkeypatch.setattr(e, 'snapshot', lambda: {})
    protocol = e.build_protocol()
    assert len(protocol['branches']) == 168
    assert len({b['id'] for b in protocol['branches']}) == 168
    assert sum(b['group'] == 'delay_sensitivity' for b in protocol['branches']) == 24
    assert all(b['job']['exogenous'] == 'frozen_rc_voltage' for b in protocol['branches'])


def test_source_guard_detects_changed_input(tmp_path, monkeypatch):
    from . import evaluate_full_loop as e
    monkeypatch.setattr(e, 'ROOT', tmp_path)
    path = tmp_path/'controller.py'
    path.write_bytes(b'original')
    expected = {'controller.py':e.sha(path)}
    assert e.verify_hashes(expected)
    path.write_bytes(b'changed')
    with pytest.raises(RuntimeError, match='controller.py'):
        e.verify_hashes(expected)
