import numpy as np
import pytest
from studies.attitude_learning.adaptive_setups.ilc import make_basis, NormOptimalILC, project_coefficients
from studies.attitude_learning.research_selection.robust_ilc import ConstrainedILC


def fixture():
    b=make_basis(np.linspace(0,8,101));return b,b*.8


def test_unconstrained_qp_matches_norm_optimal_equations():
    b,s=fixture();initial=np.arange(8)*1e-5;e=np.sin(np.arange(len(b))*.05)*.001
    qp=ConstrainedILC(s,b,lambda_=.1,beta=.3,eta=.35,initial_coefficients=initial)
    old=NormOptimalILC(s,b,lambda_=.1,beta=.3,eta=.35,initial_coefficients=initial)
    qp.update(e,trial_id=0,completed=True);old.update(e,trial_id=0,completed=True)
    np.testing.assert_allclose(qp.coefficients,old.coefficients,atol=1e-8)


def test_exact_constraints_improve_over_radial_projection_objective():
    b,s=fixture();e=s@np.array([.3,-.2,.1,.05,-.1,.2,0,0])
    q=ConstrainedILC(s,b,lambda_=.1,beta=.3,eta=1.)
    before=q.coefficients;record=q.update(e,trial_id=0,completed=True)
    raw=np.linalg.solve(s.T@s+.4*np.eye(8),s.T@e)
    radial=project_coefficients(raw,b)
    assert q.violation(q.coefficients)<2e-7
    assert record['objective_qp']<=q.objective(e,radial,before)+1e-7
    assert np.max(np.abs(b@q.coefficients))<=np.radians(2)+2e-7


def test_multi_model_objective_and_zero_dc_survive_relaxation():
    b,s=fixture();q=ConstrainedILC([s,.5*s,1.5*s],b,lambda_=.1,beta=3.,eta=.35)
    e=np.sin(np.arange(len(b))*.07)*.2
    r=q.update(e,trial_id=0,completed=True)
    assert r['objective_applied']<=r['objective_before']+1e-8
    assert r['scenario_count']==3
    assert np.max(np.abs(np.trapezoid(q.offsets(),dx=.08,axis=0)))<1e-9


def test_predicted_command_bounds_are_linear_constraints_only():
    b,s=fixture();lo=np.full(len(b),-.01);hi=-lo
    q=ConstrainedILC(s,b,lambda_=.1,beta=.3,eta=1.,command_models=[(np.zeros(len(b)),2*b)],command_limits=(lo,hi))
    q.update(s@np.full(8,.3),trial_id=0,completed=True)
    assert np.max(np.abs(2*b@q.coefficients))<.0100003


def test_query_freeze_and_complete_trial_boundary():
    b,s=fixture();q=ConstrainedILC(s,b,lambda_=.1,beta=.3)
    with pytest.raises(ValueError):q.update(np.zeros(len(b)),trial_id=0,completed=False)
    q.update(np.zeros(len(b)),trial_id=0,completed=True)
    with pytest.raises(ValueError):q.update(np.zeros(len(b)),trial_id=0,completed=True)
    with pytest.raises(ValueError):q.update(np.zeros(len(b)),trial_id=1,completed=True,coefficients_used=np.ones(8))
    q.freeze()
    with pytest.raises(RuntimeError):q.update(np.zeros(len(b)),trial_id=1,completed=True)


def test_reject_infeasible_initial_and_bad_models():
    b,s=fixture()
    with pytest.raises(ValueError):ConstrainedILC(s,b,lambda_=.1,beta=.3,initial_coefficients=np.ones(8))
    with pytest.raises(ValueError):ConstrainedILC(s[:4],b,lambda_=.1,beta=.3)
