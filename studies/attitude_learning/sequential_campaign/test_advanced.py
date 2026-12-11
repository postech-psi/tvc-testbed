import numpy as np
import pytest

from . import benchmark as bench, engine as e
from .advanced_models import GaussianResidual, GPMPC, L1TVC, wrench_map
from .advanced_policies import NonlinearPolicy, RapidPolicy, policy_rollout, train_policy
from .advanced_trials import TRAINING
from .predictive import delayed_transition
from .outer_nmpc import OuterNMPC


def test_l1_matches_only_available_tvc_channels_and_freezes_output_when_disabled():
    case = e.prepare_case(dict(id='adv-test', duration=.1, role='synthetic', synthetic=True), bench.LIMITS)
    x = case['x']
    l1 = L1TVC(case, x, enabled=False)
    assert np.linalg.matrix_rank(wrench_map(case['p'], x[6:10], np.zeros(2), case['previous'][2])) == 4
    prior = case['previous']
    np.testing.assert_array_equal(l1.command(x,None,prior,prior,0.,0.), prior)
    changed = x.copy();changed[10] += .01
    np.testing.assert_array_equal(l1.command(changed,None,prior,prior,0.,.01), prior)
    assert abs(l1.h[3]) > .05
    assert l1.diagnostics['adaptive_updates'] == 0


def test_gp_gradient_and_optimizer_integration():
    gp = GaussianResidual.train(TRAINING[:14])
    x = gp.x[0]*gp.scale
    _, derivative, std = gp.predict(x)
    assert std >= 0.
    step = np.eye(8)[0]*1e-5
    numerical = (gp.predict(x+step)[0]-gp.predict(x-step)[0])/2e-5
    np.testing.assert_allclose(derivative[:,0], numerical, atol=2e-4)
    frame, reason = bench.run(dict(kind='hover', duration=.12), 'PI',
                              augmentation=lambda attitude:GPMPC(attitude,gp))
    assert reason == 'window_end'
    assert frame.solver_attempts.max() > 0
    assert frame.gp_std.notna().any()


def test_mass_changes_nonlinear_prediction_but_unit_mass_matches_original():
    case = e.prepare_case(dict(id='adv-test', duration=.1, role='synthetic', synthetic=True), bench.LIMITS)
    spec = case['spec']
    fixed, count = delayed_transition(spec)
    adaptive, _ = delayed_transition(spec, adaptive_mass=True)
    z = np.r_[case['x'], np.zeros(4), spec['mass']*spec['gravity'], 0.]
    command = np.r_[0.,0.,.8,.8]
    args = (z, command, np.tile(command[:,None], (1,count)), np.zeros(6))
    assert float(adaptive(*args,1.12)[5]) < float(adaptive(*args,1.)[5])
    np.testing.assert_allclose(np.asarray(adaptive(*args,1.)), np.asarray(fixed(*args)), atol=1e-13)
    for active in (False,True):
        frame, _ = bench.run(dict(kind='hover',duration=.42),'PI',
                              policy_factory=lambda c,x:NonlinearPolicy(c,x,active))
        assert frame.solver_attempts.max() > 0
        assert (frame.adaptive_updates.max() > 0) == active


def test_rapid_policy_uses_analytic_gradient_and_adapts_only_when_enabled():
    rollout = policy_rollout()
    state = np.array([.04, .07, .1, -.2, .13, .06, .01, .02, .1])
    weights, training = train_policy()
    assert training['trained_loss'] < training['initial_loss']
    args = (state,[1.1,.9,.01],[.35,.42,-.1])
    value, jacobian = rollout(weights,*args)
    other = rollout(weights+np.eye(15)[4]*1e-6,*args)[0]
    assert float((other-value)/1e-6) == pytest.approx(float(jacobian[4]), abs=5e-5)
    for adapt in (False,True):
        frame,_=bench.run(dict(kind='hover',duration=.45),'PI',
                          policy_factory=lambda c,x:RapidPolicy(c,x,weights,adapt))
        assert (frame.adaptive_updates.max() > 0) == adapt


def test_outer_nmpc_solves_and_applies_a_delayed_bounded_acceleration():
    trace, reason = bench.run(dict(kind='hover',duration=.5),'PI',
                              policy_factory=lambda case,state:OuterNMPC(case,state,True))
    assert reason == 'window_end'
    assert trace.solver_attempts.max() >= 4
    assert trace.solver_failures.max() < trace.solver_attempts.max()
    assert trace.adaptive_updates.max() > 0
    assert trace.motor_a.max() <= .9 and trace.motor_b.max() <= .9
