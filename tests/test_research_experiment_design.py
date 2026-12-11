import numpy as np
import pytest

from studies.attitude_learning.research_selection import experiment_design as study


def test_symmetric_information_design_matches_known_optimum():
    F=np.array([[np.diag([4.,1.]),np.diag([1.,4.]),np.diag([4.,1.]),np.diag([1.,4.])]])
    w,receipt=study.allocate_information(F,np.ones(4),['x','x','y','y'])
    assert receipt['is_dcp'] and receipt['constraint_residual']<1e-6
    assert np.allclose(w,.25,atol=2e-4)


def test_allocation_respects_energy_and_axis_bounds():
    F=np.array([[np.diag([15.,1.]),np.diag([1.,15.]),np.eye(2),np.eye(2)]])
    cost=np.array([10.,10.,1.,1.])
    w,_=study.allocate_information(F,cost,['x','y','x','y'])
    assert cost@w<=cost.mean()+1e-6
    assert w[[0,2]].sum()>=.2-1e-6 and w[[1,3]].sum()>=.2-1e-6


def test_information_is_psd_and_finite_with_bounded_reference():
    probe=dict(study.library()[2],duration_s=2.)
    F=study.information(study.DESIGN[0],probe)
    assert F.shape==(3,3) and np.linalg.eigvalsh(F).min()>-1e-7
    trace=study.response(study.DESIGN[0],probe)
    assert np.max(abs(trace['reference']))<=np.radians(.8)+1e-12
    assert np.isfinite(trace['output']).all()


def test_invalid_parameters_and_indefinite_information_rejected():
    with pytest.raises(ValueError):study.model([1.,-.03,1.])
    with pytest.raises(ValueError):study.allocate_information(-np.ones((1,4,1,1)),np.ones(4),['x','x','y','y'])


def test_integer_rounding_preserves_count_but_is_not_the_convex_solution():
    w=np.array([.35,.35,.15,.15])
    n=study.rounded_schedule(w,12)
    assert n.sum()==12 and np.all(n>=0)
    assert not np.array_equal(n/12,w)
