"""Offline linear-MPC equations, information boundary and solver checks."""
from dataclasses import replace
from pathlib import Path
import sys
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src/tvc_control'),str(ROOT)]
from tvc_control.config import load_vehicle_params,load_gains
from tvc_control.control.experimental import ExperimentalAttitudeController
from tvc_control.control.mathx import euler_to_quat
from studies.attitude_learning.controllers import inertia_tensor
from studies.attitude_learning.adaptive_setups.mpc import (
    continuous_model,delay_model,prediction_matrices,zoh,make_controller,configurations)


def attitude():
    gains=replace(load_gains(),kp_angle=2.25,kp_rate=9.,ki_rate=4.8,command_lowpass_hz=5.)
    return ExperimentalAttitudeController(load_vehicle_params(),gains,integral_limit_rad_s2=3.)


def test_model_contains_correct_ring_reaction_and_static_geometry():
    p=load_vehicle_params();I=inertia_tensor(p);A,B,E,G=continuous_model(p,I,12.,.02)
    x=np.array((.01,-.02,.1,-.2,.03,-.04,.2,-.3));u=np.array((-.01,.02))
    derivative=A@x+B@u
    acceleration=derivative[6:8]
    j1,j2=p.delta_reaction_inertia
    reaction=np.linalg.solve(I,(-j2*acceleration[1],-j1*acceleration[0],0.))[:2]
    np.testing.assert_allclose(derivative[2:4],G@x[4:6]+reaction,rtol=0,atol=1e-12)
    equilibrium=np.r_[np.zeros(4),u,np.zeros(2)]
    np.testing.assert_allclose((A@equilibrium+B@u)[2:4],G@u,atol=1e-12)


@pytest.mark.parametrize('delay',(.04,.043))
def test_fractional_delay_matches_continuous_integrator_impulse(delay):
    A=np.zeros((2,2));B=np.eye(2);E=np.eye(2)
    Ad,Bd,Ed,queue=delay_model(A,B,E,.01,delay)
    x=np.zeros(len(Ad));values=[]
    for k in range(12):
        x=Ad@x+Bd@np.array((1.,0.));values.append(x[0])
    expected=[max(0.,(k+1)*.01-delay) for k in range(12)]
    np.testing.assert_allclose(values,expected,atol=1e-15)
    assert queue==(4 if delay==.04 else 5)


def test_condensed_move_blocking_matches_direct_rollout():
    p=load_vehicle_params();A,B,E,_=continuous_model(p,inertia_tensor(p),12.)
    A,B,E,_=delay_model(A,B,E,.01,.043)
    F,G,D=prediction_matrices(A,B,12,2)
    rng=np.random.default_rng(3);x=rng.normal(size=len(A))*.01;inputs=rng.normal(size=12)*.02;d=E@np.array((.1,-.2))
    forecast=np.einsum('kij,j->ki',F,x)+np.einsum('kij,j->ki',G,inputs)+np.einsum('kij,j->ki',D,d)
    for k in range(12):
        x=A@x+B@inputs[2*(k//2):2*(k//2)+2]+d
        np.testing.assert_allclose(forecast[k],x,atol=1e-12)


def test_fixed_configuration_grid_and_no_oracle_inputs():
    grid=configurations();assert len(grid)==6
    assert {x['config']['effort_weight'] for x in grid}=={.01,.05,.2}
    with pytest.raises(ValueError,match='Unknown MPC'):
        make_controller(attitude(),config={'actual_rings':(.0,.0)})


@pytest.mark.parametrize('kind',('mpc_nominal','mpc_offset'))
def test_common_prefix_and_first_command_are_exact(kind):
    base=attitude();candidate=make_controller(base,kind,config={'voltage_model':False})
    args=(euler_to_quat(.01,-.01,.0),(0.,0.,0.),.02,-.01,12.,.01)
    for _ in range(51):
        assert candidate.update(*args,roll_hold=False)==base.update(*args,roll_hold=False)
        assert vars(candidate.last_alloc)==vars(base.last_alloc)
    assert candidate.diagnostics['first_active_sample']
    assert candidate.diagnostics['mpc_total_solves']==0


def test_equilibrium_target_feasibility_preview_and_bounds():
    candidate=make_controller(attitude(),config={'voltage_model':False})
    queries=[]
    def reference(t):queries.append(t);return np.array((.02,-.01))
    candidate.set_reference_provider(reference)
    args=((1.,0.,0.,0.),(0.,0.,0.),0.,0.,12.,.01)
    for _ in range(54):command=candidate.update(*args,roll_hold=False)
    d=candidate.diagnostics
    assert d['mpc_total_solves']==2
    assert d['mpc_solver_failures']==0
    assert d['mpc_constraint_residual']<2e-4
    assert d['mpc_equilibrium_feasible']
    np.testing.assert_allclose(d['mpc_equilibrium_residual_rad_s2'],0.,atol=1e-12)
    assert min(queries)>=.52-1e-12 and max(queries)<=1.13+1e-12
    assert np.all(np.asarray(command)>=candidate.p.delta_min)
    assert np.all(np.asarray(command)<=candidate.p.delta_max)
    assert not d['mpc_lateral_pid_integral_used']
    np.testing.assert_allclose(command,candidate._solution[:2],atol=1e-8)


def test_handoff_equality_is_a_qp_constraint_without_postsolve_offset():
    candidate=make_controller(attitude(),config={'voltage_model':False})
    args=((1.,0.,0.,0.),(0.,0.,0.),0.,0.,12.,.01)
    for _ in range(51):previous=candidate.update(*args,roll_hold=False)
    command=candidate.update(*args,roll_hold=False)
    assert candidate.diagnostics['mpc_handoff_fraction']==0.
    np.testing.assert_allclose(command,previous,atol=2e-5)
    np.testing.assert_allclose(command,candidate._solution[:2],atol=1e-8)


def test_uncontrollable_delayed_ring_limit_violation_is_visible_failure():
    candidate=make_controller(attitude(),config={'voltage_model':False})
    diagnostic=dict(estimated_thrust=12.,estimated_torque=0.,
        estimated_rings=np.asarray(candidate.p.delta_max)-.001,
        estimated_ring_rates=.9*np.asarray(candidate.p.delta_rate_max))
    result=candidate.solve((1.,0.,0.,0.),np.zeros(3),np.zeros(2),0.,diagnostic)
    assert result is None
    assert candidate.failures==1
    assert 'solved' not in candidate.diagnostics['mpc_solve_status']


def test_unexpected_solver_failure_holds_actual_previous_command(monkeypatch):
    candidate=make_controller(attitude(),config={'voltage_model':False})
    args=((1.,0.,0.,0.),(0.,0.,0.),0.,0.,12.,.01)
    for _ in range(51):previous=candidate.update(*args,roll_hold=False)
    def fail(*args,**kwargs):raise np.linalg.LinAlgError('unit-test failure')
    monkeypatch.setattr(candidate,'solve',fail)
    assert candidate.update(*args,roll_hold=False)==previous
    assert candidate.diagnostics['mpc_solver_failures']==1
    assert 'LinAlgError' in candidate.diagnostics['mpc_solve_status']


def test_augmented_rate_disturbance_model_is_detectable():
    p=load_vehicle_params();Ac,Bc,Ec,_=continuous_model(p,inertia_tensor(p),12.)
    A,B,E,_=delay_model(Ac,Bc,Ec,.01,.043)
    augmented=np.block([[A,E],[np.zeros((2,len(A))),np.eye(2)]])
    C=np.zeros((4,len(augmented)));C[:,:4]=np.eye(4)
    # PBH test only for marginal/unstable modes; stable delay/servo modes may
    # remain command-modeled rather than measured. This is a linear-model test.
    for pole in np.linalg.eigvals(augmented):
        if abs(pole)>=1.-1e-8:
            assert np.linalg.matrix_rank(np.vstack((pole*np.eye(len(augmented))-augmented,C)),tol=1e-8)==len(augmented)
