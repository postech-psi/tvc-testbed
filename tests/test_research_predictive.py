"""Convex formulation, delayed state relaxation and information boundary."""
import copy
from dataclasses import replace
from pathlib import Path
import sys

import numpy as np
import osqp
import pandas as pd
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'src/tvc_control'), str(ROOT)]
from tvc_control.config import load_vehicle_params, load_gains
from tvc_control.control.experimental import ExperimentalAttitudeController
from studies.attitude_learning.research_selection.predictive import make_controller, soft_state_qp
from studies.attitude_learning.adaptive_setups.mpc import delay_model


def attitude():
    gains = replace(load_gains(), kp_angle=2.25, kp_rate=9., ki_rate=4.8, command_lowpass_hz=5.)
    return ExperimentalAttitudeController(load_vehicle_params(), gains, integral_limit_rad_s2=3.)


def test_soft_qp_is_convex_with_hard_commands_and_exact_unavoidable_slack():
    P, q, A, lo, hi = soft_state_qp(np.eye(2), np.zeros(2), np.array([-.1, -.1]),
        np.array([.1, .1]), np.zeros((2, 2)), np.array([2., -3.]),
        np.array([-1., -1.]), np.array([1., 1.]), np.ones(2))
    assert np.linalg.eigvalsh(P.toarray()).min() > 0
    solver = osqp.OSQP()
    solver.setup(P=P, q=q, A=A, l=lo, u=hi, verbose=False, eps_abs=1e-8, eps_rel=1e-8)
    answer = solver.solve(raise_error=False)
    assert answer.info.status_val == 1
    np.testing.assert_allclose(answer.x[:2], 0., atol=1e-8)
    np.testing.assert_allclose(answer.x[2:], [1., 2.], atol=1e-6)
    assert np.max(np.maximum(lo-A@answer.x, A@answer.x-hi)) < 1e-6


def test_uncontrollable_ring_excursion_is_reported_not_solver_infeasibility():
    candidate = make_controller(attitude(), config={'voltage_model':False})
    diagnostic = dict(estimated_thrust=12., estimated_torque=0.,
        estimated_rings=np.asarray(candidate.p.delta_max)-.001,
        estimated_ring_rates=.9*np.asarray(candidate.p.delta_rate_max))
    result = candidate.solve((1., 0., 0., 0.), np.zeros(3), np.zeros(2), 0., diagnostic)
    assert result is not None
    assert candidate.failures == 0
    assert candidate.diagnostics['mpc_prediction_violation_count'] > 0
    assert candidate.diagnostics['mpc_predicted_angle_excess_rad'] > 0
    assert not candidate.diagnostics['mpc_physical_state_constraints_hard']
    np.testing.assert_array_equal(result, candidate._last_command)


@pytest.mark.parametrize('kind', ('mpc_soft', 'mpc_scenario'))
def test_common_prefix_handoff_commands_and_no_double_integral(kind):
    base = attitude()
    candidate = make_controller(base, kind, {'voltage_model':False}, warmup_s=.03)
    args = ((1., 0., 0., 0.), (0., 0., 0.), .02, -.01, 12., .01)
    for _ in range(4):
        assert candidate.update(*args, roll_hold=False) == base.update(*args, roll_hold=False)
    previous = candidate._last_command.copy()
    np.testing.assert_array_equal(candidate.update(*args, roll_hold=False), previous)
    d = candidate.diagnostics
    assert d['mpc_handoff_fraction'] == 0.
    assert d['mpc_solver_failures'] == 0
    assert not d['mpc_lateral_pid_integral_used']
    assert d['mpc_command_constraints_hard']
    assert not d['mpc_finite_grid_certificate']
    assert d['mpc_scenario_count'] == (3 if kind == 'mpc_scenario' else 1)
    for _ in range(6):
        command = np.asarray(candidate.update(*args, roll_hold=False))
        assert np.all(command >= candidate.p.delta_min)
        assert np.all(command <= candidate.p.delta_max)


@pytest.mark.parametrize('delay', (.033, .048, .063))
def test_all_scenario_fractional_delays_match_impulse_integral(delay):
    A, B, _, _ = delay_model(np.zeros((2, 2)), np.eye(2), np.eye(2), .01, delay)
    x = np.zeros(len(A))
    for k in range(10):
        x = A@x+B@np.array([1., 0.])
        assert x[0] == pytest.approx(max(0., (k+1)*.01-delay), abs=1e-14)


def test_causal_scenario_bank_prime_ignores_latent_simulator_fields():
    first = make_controller(attitude(), 'mpc_scenario', {'voltage_model':False})
    second = make_controller(attitude(), 'mpc_scenario', {'voltage_model':False})
    rows = pd.DataFrame([dict(dt_s=.01, thrust_N=12., battery_V=11.6,
        motor_a=.5, motor_b=.5, gimbal_inner_deg=2.*np.sin(k/3), gimbal_outer_deg=1.) for k in range(30)])
    states = np.zeros((30, 25))
    states[:, 6] = 1.
    poisoned = states.copy()
    poisoned[:, :6] = 1e6
    poisoned[:, 13:] = -1e6
    previous = copy.deepcopy(first.inner.last_alloc)
    first.prime_history(rows, states, previous)
    second.prime_history(rows, poisoned, previous)
    for a, b in zip(first.scenario_observers, second.scenario_observers):
        np.testing.assert_array_equal(a.chain.gimbal.delta, b.chain.gimbal.delta)
        assert a.time > .2
    assert not np.allclose(first.scenario_observers[0].chain.gimbal.delta,
                           first.scenario_observers[-1].chain.gimbal.delta)
    np.testing.assert_array_equal(first.eso.disturbance, second.eso.disturbance)
    assert first.time == pytest.approx(.3)
    with pytest.raises(ValueError, match='Unknown predictive'):
        make_controller(attitude(), config={'actual_rings':[0., 0.]})
