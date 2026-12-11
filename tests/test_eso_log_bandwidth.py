"""Scoring cannot bridge missing input, cross ARM records or use future estimates."""

import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools/analysis'))
from eso_log_bandwidth import conditional_pairs,conditional_errors,reference_from_error,age_mask,trace_targets,episode_record_errors
from tvc_control.control.mathx import attitude_error,euler_to_quat,quat_to_rotmat
from tvc_control.control.translation import horizontal_target,limit_target


def test_conditional_pairs_exclude_interior_gaps_and_record_boundaries():
    t=np.arange(20)*.01;valid=np.ones(20,dtype=bool);valid[5]=False
    breaks=np.zeros(20,dtype=bool);breaks[10]=True
    ids=np.array(['a']*15+['b']*5)
    start,end=conditional_pairs(t,valid,breaks,ids,.03)
    assert len(start)>0
    for a,b in zip(start,end):
        assert valid[a:b+1].all()
        assert not breaks[a+1:b+1].any()
        assert ids[a]==ids[b]


def test_score_uses_only_start_estimate_and_future_forcing_only_in_label():
    t=np.arange(100)*.01;nominal=.3;disturbance=.4
    y=np.zeros((100,6));y[:,3]=t*(nominal+disturbance)
    integral=np.zeros_like(y);integral[:,3]=t*nominal
    estimate=np.zeros((100,2,6));estimate[:,0,3]=disturbance
    start=np.array([10,20,30]);end=start+25
    label,error=conditional_errors(y,integral,estimate,t,start,end,np.array([3]))
    assert label[:,0]==pytest.approx(np.full(3,.1))
    assert np.max(np.abs(error[:,0]))<1e-12
    assert error[:,1,0]==pytest.approx(np.full(3,.1))
    changed=estimate.copy();changed[end]=1e6
    _,again=conditional_errors(y,integral,changed,t,start,end,np.array([3]))
    np.testing.assert_array_equal(error,again)


@pytest.mark.parametrize('heading',[0.,.6,math.pi/2])
def test_logged_tilt_error_inverts_to_reference_after_removing_old_feedforward(heading):
    q=euler_to_quat(.02,-.04,heading);request=(.03,-.06)
    ff=(.04,-.025)
    applied=(request[0]-ff[1],request[1]+ff[0])
    error=attitude_error(q,euler_to_quat(*applied,0.))
    result=reference_from_error(np.array([quat_to_rotmat(q)]),np.array([error[:2]]),np.array([ff]))
    assert result[0]==pytest.approx(request,abs=1e-12)


def test_common_warmup_restarts_after_gap_or_invalid_observation():
    t=np.arange(1201)*.01;valid=np.ones((len(t),6),dtype=bool)
    breaks=np.zeros(len(t),dtype=bool);breaks[0]=True;breaks[600]=True
    valid[300,3:5]=False
    scored=age_mask(t,valid,breaks)
    assert not scored[:500].any()
    assert scored[550,:3].all()and not scored[550,3:5].any()
    assert not scored[600:1100].any()
    assert scored[1101].all()


def test_vectorized_trace_requests_match_production_force_and_final_limit():
    rng=np.random.default_rng(20261209)
    reference=rng.uniform(-.14,.14,(200,2));specific=rng.uniform(4.,15.,200)
    correction=rng.uniform(-2.,2.,(200,2));correction[:10]=0.
    raw,applied=trace_targets(reference,specific,correction)
    expected=np.array([horizontal_target(tuple(r),z,d)for r,z,d in zip(reference,specific,correction)])
    limited=np.array([limit_target(v,(0.,0.),math.radians(8.),math.inf,.01)for v in expected])
    assert raw==pytest.approx(expected,abs=1e-12)
    assert applied==pytest.approx(limited,abs=1e-12)


def test_multiple_tests_are_combined_with_equal_weight_within_their_arm():
    rows=[dict(arm='a',hz=1.,conditional_increment_rms=3.,samples=100),
          dict(arm='a',hz=1.,conditional_increment_rms=4.,samples=10000),
          dict(arm='b',hz=1.,conditional_increment_rms=2.,samples=200)]
    result=episode_record_errors(rows,['a','b'],[1.])
    assert result['a',1.]==pytest.approx(math.sqrt(12.5))
    assert result['b',1.]==2.
