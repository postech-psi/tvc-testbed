"""Regression checks for the controller, observation boundary and scoring."""

import numpy as np

from .campaign import episode, scenarios, score
from .env import HoverRecovery, LIMITS, MOMENT_LIMIT


def test_zero_residual_matches_pid_tick_for_tick():
    case = dict(scenarios()[0], duration=.24)
    baseline, baseline_reason, _ = episode(case, 'pid')
    residual, residual_reason, _ = episode(case, 'ppo_current', lambda _: np.zeros(2))
    assert baseline_reason == residual_reason == 'window_end'
    assert residual.equals(baseline)


def test_hidden_plant_does_not_leak_into_observation():
    env = HoverRecovery(history=True, scenario=scenarios()[0])
    original, _ = env.reset()
    env.plant.m += .2
    env.plant.L *= .5
    env.chain.gimbal.delta[:] = .01
    assert np.array_equal(env._observation(), original)
    env.history[-4] = (.03, -.02)
    assert np.array_equal(env._observation()[:10], original[:10])
    assert not np.array_equal(env._observation()[10:], original[10:])


def test_bounded_policy_uses_archived_authority():
    env = HoverRecovery(scenario=scenarios()[0], trace=True)
    env.reset()
    for _ in range(6):
        _, _, terminated, truncated, _ = env.step(np.array([20., -20.]))
        assert not (terminated or truncated)
    assert np.max(np.abs(env.residual.moment)) <= MOMENT_LIMIT + 1e-12
    assert np.all(np.asarray(env.previous_rings) >= env.case['p'].delta_min)
    assert np.all(np.asarray(env.previous_rings) <= env.case['p'].delta_max)
    assert env.last_thrust <= LIMITS['cap_fraction'] * env.flight.weight_n + 1e-12


def test_failure_cannot_be_scored_as_settled():
    case = dict(scenarios()[0], duration=.08)
    trace, _, reward = episode(case, 'pid')
    result = score(trace, 'tilt45', reward, case)
    assert not result['complete']
    assert not result['settled']
    assert result['settling_s'] is None
