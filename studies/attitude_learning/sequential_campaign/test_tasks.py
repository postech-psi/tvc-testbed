"""Independent task-calculus and past-trial learning boundary checks."""
import numpy as np
import pytest

from .tasks import (minimum_jerk,outback,smooth_transfer,reference,learning_basis,
                    learning_acceleration,basis_matrix,sampled_path)
from .learning_guidance import AccelerationILC,tracking_output


def test_minimum_jerk_endpoint_conditions_and_derivatives():
    p,v,a=minimum_jerk(np.array([0.,1.]))
    np.testing.assert_allclose(p,[0.,1.]);np.testing.assert_allclose(v,0.);np.testing.assert_allclose(a,0.)
    for s in [.13,.47,.82]:
        eps=1e-5
        p,v,a=minimum_jerk(s)
        assert (minimum_jerk(s+eps)[0]-minimum_jerk(s-eps)[0])/(2*eps)==pytest.approx(v,rel=1e-7)
        assert (minimum_jerk(s+eps)[1]-minimum_jerk(s-eps)[1])/(2*eps)==pytest.approx(a,rel=1e-7)


def test_outback_has_two_metre_goal_and_smooth_turnaround():
    path=outback()
    assert path['duration']==20.
    for t,x in [(0.,0.),(2.,0.),(10.,2.),(18.,0.),(20.,0.)]:
        value=reference(path,t)
        np.testing.assert_allclose(value['position'],[x,0.,1.2],atol=1e-12)
        np.testing.assert_allclose(value['velocity'],0.,atol=1e-12)
        np.testing.assert_allclose(value['acceleration'],0.,atol=1e-12)
    eps=1e-4
    np.testing.assert_allclose(reference(path,10-eps)['acceleration'],reference(path,10+eps)['acceleration'],atol=1e-4)


def test_sampled_guidance_position_velocity_acceleration_are_consistent():
    # Exactly representable quintic, unlike unrelated interpolated p and v.
    grid=np.array([0.,.3,.8,1.]);p,v,a=minimum_jerk(grid)
    positions=np.column_stack([p,2*p,1.2-.5*p]);velocities=np.column_stack([v,2*v,-.5*v]);accelerations=np.column_stack([a,2*a,-.5*a])
    path=sampled_path(grid,positions,velocities,accelerations,dwell_s=0.)
    for t in [.15,.43,.9]:
        actual=reference(path,t);p,v,a=minimum_jerk(t)
        np.testing.assert_allclose(actual['position'],[p,2*p,1.2-.5*p],atol=2e-12)
        np.testing.assert_allclose(actual['velocity'],[v,2*v,-.5*v],atol=3e-12)
        np.testing.assert_allclose(actual['acceleration'],[a,2*a,-.5*a],atol=1e-10)


def test_learning_acceleration_has_no_constant_or_net_velocity_displacement():
    path=outback();times=np.linspace(0,path['duration'],20001)
    basis=np.array([learning_basis(t,path) for t in times])
    np.testing.assert_allclose(basis[[0,-1]],0.)
    np.testing.assert_allclose(np.trapezoid(basis,times,axis=0),0.,atol=2e-8)
    np.testing.assert_allclose(np.trapezoid((path['duration']-times[:,None])*basis,times,axis=0),0.,atol=3e-7)
    coeffs=np.arange(8)/100.
    assert learning_acceleration(10,path,coeffs)[2]==0.
    assert np.linalg.matrix_rank(basis)==4


def test_learning_basis_does_not_modify_the_scored_path():
    path=outback();before=reference(path,8.)
    _=learning_acceleration(8.,path,np.full(8,.1))
    after=reference(path,8.)
    for key in before:np.testing.assert_array_equal(before[key],after[key])


def test_ilc_qp_enforces_bound_and_requires_completed_current_trial():
    times=np.linspace(0,20,201);basis=basis_matrix(times,outback())
    learner=AccelerationILC(basis,basis,bound=.15,relaxation=.35)
    with pytest.raises(ValueError):learner.update(np.ones(len(basis)),trial_id=0,completed=False,coefficients_used=learner.coefficients)
    before=learner.coefficients
    record=learner.update(basis@np.ones(8),trial_id=0,completed=True,coefficients_used=before)
    assert record['accepted']
    assert np.max(np.abs(basis@learner.coefficients))<=.15+2e-7
    with pytest.raises(ValueError):learner.update(np.ones(len(basis)),trial_id=0,completed=True,coefficients_used=learner.coefficients)
    with pytest.raises(ValueError):learner.update(np.ones(len(basis)),trial_id=1,completed=True,coefficients_used=before)
    frozen=learner.freeze()
    with pytest.raises(RuntimeError):learner.update(np.ones(len(basis)),trial_id=1,completed=True,coefficients_used=frozen)
    np.testing.assert_array_equal(learner.coefficients,frozen)


def test_local_linear_repeat_error_decreases_without_query_update():
    times=np.linspace(0,20,201);basis=basis_matrix(times,outback());sensitivity=.4*basis
    learner=AccelerationILC(sensitivity,basis)
    desired_weights=np.array([.015,-.005,.003,.01,-.008,.006,.002,.004])
    initial=sensitivity@desired_weights
    norms=[]
    for trial in range(4):
        used=learner.coefficients;error=initial-sensitivity@used;norms.append(np.linalg.norm(error))
        learner.update(error,trial_id=trial,completed=True,coefficients_used=used)
    frozen=learner.freeze()
    assert np.all(np.diff(norms)<0.)
    assert np.linalg.norm(initial-sensitivity@frozen)<norms[0]*.5


def test_incomplete_trace_cannot_be_used_as_full_trial_learning_error():
    import pandas as pd
    path=outback();trace=pd.DataFrame(dict(t_s=[0.,1.,2.],x=[0.,0.,0.],y=[0.,0.,0.]))
    with pytest.raises(ValueError):tracking_output(trace,np.linspace(0,20,101),path)
