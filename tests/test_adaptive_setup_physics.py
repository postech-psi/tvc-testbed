"""Physical consistency and information boundaries in the offline setup study."""
import copy
import numpy as np

from studies.attitude_learning.adaptive_setups import setups
from studies.attitude_learning.adaptive_setups.parameter_mpc_study import tasks,nominal_reference_ff
from studies.attitude_learning.controllers import inertia_tensor


def test_point_payload_updates_mass_cg_and_parallel_axis_inertia_once():
    p=setups.context()['p'];before=copy.deepcopy(p)
    r=np.array([.05,-.04,0.]);mass=.025
    changed=setups.payload_params(p,mass,r);shift=mass*r/(p.m+mass)
    reduced=p.m*mass/(p.m+mass)
    expected=inertia_tensor(p)+reduced*(np.dot(r,r)*np.eye(3)-np.outer(r,r))
    assert np.allclose(inertia_tensor(changed),expected,rtol=0,atol=1e-15)
    assert np.allclose([changed.dx,changed.dy,changed.L],[p.dx-shift[0],p.dy-shift[1],p.L+shift[2]])
    assert changed.m==p.m+mass
    assert np.allclose(inertia_tensor(p),inertia_tensor(before))
    assert np.linalg.eigvalsh(inertia_tensor(changed)).min()>0


def test_nominal_model_receives_known_mass_but_not_unknown_effectiveness_or_servo_delay():
    task=tasks('final')[1]
    belief,truth=setups.parameters(task)
    _,nominal=setups.parameters(task,nominal=True)
    assert belief.m==truth.m==nominal.m
    assert np.allclose(inertia_tensor(belief),inertia_tensor(truth))
    assert nominal.L==belief.L and nominal.dx==belief.dx and nominal.dy==belief.dy
    assert nominal.gimbal_deadtime_s==belief.gimbal_deadtime_s
    assert truth.L!=nominal.L and truth.dx!=nominal.dx


def test_training_final_cases_and_noise_seeds_are_disjoint():
    development=tasks('development');final=tasks('final')
    assert not set(t['seed'] for t in development)&set(t['seed'] for t in final)
    for group in (development,final):
        for a,b in zip(group[::2],group[1::2]):
            assert a['case']==b['case'] and a['seed']==b['seed']
            assert a['payload_position_m']==b['payload_position_m']
            assert not a['excitation'] and b['excitation']
            assert a['amplitude_deg']==0 and b['amplitude_deg']>0


def test_known_reference_feedforward_vanishes_before_assessment_and_is_bounded():
    task=tasks('development')[1]
    ff=nominal_reference_ff(task,{'id':'strong_pid','kind':'baseline'})
    times=np.arange(len(ff))*setups.DT
    assert np.max(np.abs(ff))<=np.radians(2.)+1e-12
    assert np.max(np.abs(ff[times>=12.]))==0
    assert setups.Pulse(dict(task,pulse_Nm=0)).wrench(14.1)==((0.,0.,0.),(0.,0.,0.))
