"""Effective-parameter regression and single-owner control checks, offline."""
import copy
from dataclasses import replace
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src/tvc_control'),str(ROOT)]
from tvc_control.config import load_vehicle_params,load_gains
from tvc_control.control.experimental import ExperimentalAttitudeController
from tvc_control.control.allocation import Allocation,allocated_body_moment
from tvc_control.control.mathx import euler_to_quat,thrust_axis
from studies.attitude_learning.adaptive_setups.controllers import (
    ParameterObserver,ConstrainedParameters,make_controller)
from studies.attitude_learning.flight_domain.actuator_integration import RecordingObserver
from studies.attitude_learning.flight_domain.learning import FilterState
from studies.attitude_learning.flight_domain import controllers as original


def attitude():
    gains=replace(load_gains(),kp_angle=2.25,kp_rate=9.,ki_rate=4.8,command_lowpass_hz=5.)
    return ExperimentalAttitudeController(load_vehicle_params(),gains,integral_limit_rad_s2=3.)


def regression(force,L):
    fx,fy,fz=force
    return np.array(((L*fy,0.,L*fz),(-L*fx,-L*fz,0.)))


def test_effective_torque_regression_identity_independent_of_inertia():
    p=load_vehicle_params();gain=.81;cx=.006;cy=-.004
    theta=np.array((gain,cx/p.L,cy/p.L))
    for rings in ((.02,-.04),(-.06,.07),(0.,0.)):
        force=13.2*np.asarray(thrust_axis(rings))
        physical=np.cross((cx,cy,-gain*p.L),force)
        np.testing.assert_allclose(regression(force,p.L)@theta,physical[:2],rtol=0,atol=1e-16)


def test_matched_filtered_noiseless_identification_converges():
    p=load_vehicle_params();est=ConstrainedParameters(p)
    truth=np.array((.82,.005/p.L,-.0035/p.L))
    hf=FilterState(6,5.);yf=FilterState(2,5.)
    for k in range(1800):
        t=k*.01
        force=(11.5+2.*np.sin(.7*t))*np.asarray(thrust_axis((.065*np.sin(2.3*t),.055*np.sin(1.7*t))))
        H=regression(force,p.L)
        est.update(hf.update(H.ravel(),.01).reshape(2,3),yf.update(H@truth,.01),.01)
    np.testing.assert_allclose(est.theta,truth,atol=.002,rtol=0)
    assert np.linalg.eigvalsh(est.information)[0]>.1


def test_static_hover_cannot_identify_lever_gain():
    p=load_vehicle_params();est=ConstrainedParameters(p)
    H=regression((0.,0.,12.),p.L);truth=np.array((.7,.006/p.L,-.004/p.L))
    for _ in range(500):est.update(H,H@truth,.01)
    assert est.theta[0]==1.
    assert np.linalg.eigvalsh(est.information)[0]==0.
    np.testing.assert_allclose(est.physical_parameters[1:],(.006,-.004),atol=1e-6)


def test_parameter_observer_preserves_nominal_and_filters_expanded_regression():
    p=load_vehicle_params();old=RecordingObserver(p,voltage_model=False)
    new=ParameterObserver(p,voltage_model=False)
    hf=FilterState(6,5.);yf=FilterState(2,5.)
    previous=None
    for k in range(90):
        omega=np.array((.1*np.sin(.13*k),.07*np.cos(.17*k),.03))
        command=Allocation(delta_cmd=(.04*np.sin(k*.07),-.03*np.cos(k*.09)),T_cmd=12.,u_a=.8,u_b=.8)
        args=((1.,0.,0.,0.),omega,.01,command)
        a=old.observe(*args,thrust=12.,voltage=11.)
        b=new.observe(*args,thrust=12.,voltage=11.)
        for key in ('residual_label','interval_nominal_acceleration','interval_drift_moment'):
            np.testing.assert_array_equal(a[key],b[key])
        if b['label_valid']:
            expected=(new.inertia@((omega-previous)/.01)+b['interval_gyro_moment']
                -b['interval_rotor_moment']-b['interval_ring_reaction_moment'])[:2]
            np.testing.assert_allclose(b['parameter_target_raw_Nm'],expected,rtol=0,atol=1e-15)
            np.testing.assert_array_equal(b['parameter_regressor'],
                hf.update(b['parameter_regressor_raw'].ravel(),.01).reshape(2,3))
            np.testing.assert_array_equal(b['parameter_target_Nm'],yf.update(expected,.01))
        previous=omega


def test_observer_estimated_force_uses_previous_voltage_only():
    a=ParameterObserver(load_vehicle_params());b=ParameterObserver(load_vehicle_params())
    command=Allocation(delta_cmd=(.03,-.02),T_cmd=12.,u_a=.8,u_b=.8)
    for k in range(60):
        args=((1.,0.,0.,0.),(.01,-.02,0.),.01,command)
        left=a.observe(*args,thrust=12.,voltage=11.1)
        right=b.observe(*args,thrust=12.,voltage=9.5 if k==59 else 11.1)
        np.testing.assert_array_equal(left['parameter_regressor'],right['parameter_regressor'])
        np.testing.assert_array_equal(left['parameter_target_Nm'],right['parameter_target_Nm'])


def test_projection_and_manual_freeze_are_explicit():
    p=load_vehicle_params();est=ConstrainedParameters(p)
    H=np.array(((1.,1.,0.),(0.,0.,1.)))
    for _ in range(1200):est.update(H,(10.,-10.),.01)
    assert np.all(est.theta>=est.lower) and np.all(est.theta<=est.upper)
    assert est.last['robust_weight']<1.
    before=copy.deepcopy(est.__dict__)
    assert not est.update(H,(0.,0.),.01,frozen=True)
    for key in ('theta','covariance','information'):
        np.testing.assert_array_equal(getattr(est,key),before[key])
    assert est.updates==before['updates']


@pytest.mark.parametrize('kind',('baseline','param_frozen','param_adaptive','param_oracle'))
def test_pid_prefix_and_first_engagement_are_exact(kind):
    base=attitude();cfg=dict(voltage_model=False)
    if kind=='param_oracle':cfg['oracle_parameters']=(.8,.006,-.004)
    candidate=make_controller(base,kind,config=cfg,warmup_s=.5)
    hook=original.allocate
    for k in range(51):
        args=(euler_to_quat(.01*np.sin(.03*k),-.01,.0),(0.,0.,0.),.02,-.01,12.,.01)
        candidate.set_context(thrust=12.,voltage=11.,reference=(.02,-.01))
        assert candidate.update(*args,roll_hold=False)==base.update(*args,roll_hold=False)
        assert vars(candidate.last_alloc)==vars(base.last_alloc)
        assert original.allocate is hook
    if kind!='baseline':assert candidate.diagnostics['first_active_sample']


def test_active_parameters_are_one_bias_owner_and_allocator_is_private():
    base=attitude();p=copy.deepcopy(base.p)
    candidate=make_controller(base,'param_adaptive',config=dict(voltage_model=False),warmup_s=.5)
    args=(euler_to_quat(.01,-.01,.0),(0.,0.,0.),.02,-.01,12.,.01)
    for _ in range(51):candidate.update(*args,roll_hold=False)
    before=np.array((candidate.pid_pitch_rate.integral,candidate.pid_yaw_rate.integral))
    candidate.set_adaptation_enabled(False)
    updates=candidate.parameters.updates;parameters=candidate.parameters.theta.copy()
    hook=original.allocate
    for _ in range(40):
        candidate.update(*args,roll_hold=False)
        assert original.allocate is hook
    assert candidate.parameters.updates==updates
    np.testing.assert_array_equal(candidate.parameters.theta,parameters)
    np.testing.assert_array_equal(before,(candidate.pid_pitch_rate.integral,candidate.pid_yaw_rate.integral))
    np.testing.assert_allclose((candidate.p.L,candidate.p.dx,candidate.p.dy),(p.L,p.dx,p.dy),atol=0,rtol=0)
    assert np.max(np.abs(candidate.diagnostics['total_bias_acceleration']))<=3.
    assert not candidate.diagnostics['parameter_adaptation_enabled']


def test_oracle_truth_cannot_enter_ordinary_methods():
    for kind in ('baseline','dob','composite_constant','param_frozen','param_adaptive'):
        with pytest.raises(ValueError,match='oracle'):
            make_controller(attitude(),kind,config={'oracle_parameters':(1.,0.,0.)})
    with pytest.raises(ValueError,match='oracle'):
        make_controller(attitude(),'param_oracle',config={'voltage_model':False})


def test_invalid_regression_and_bounds_rejected():
    p=load_vehicle_params()
    with pytest.raises(ValueError):ConstrainedParameters(p,gain_bounds=(-1.,2.))
    est=ConstrainedParameters(p)
    with pytest.raises(ValueError):est.update(np.zeros((2,3)),np.zeros(2),0.)
    with pytest.raises(ValueError):est.update(np.full((2,3),np.nan),np.zeros(2),.01)
    with pytest.raises(ValueError):est.set_oracle((2.,0.,0.))


def test_complete_pid_trajectory_is_bit_exact():
    base=attitude();candidate=make_controller(base,'baseline',config=dict(voltage_model=False))
    for k in range(220):
        args=(euler_to_quat(.03*np.sin(k*.1),-.02*np.cos(k*.07),.04),
            (.02*np.cos(k*.1),-.03*np.sin(k*.07),.01),.01,-.01,12.,.008+.002*(k%3))
        assert candidate.update(*args,roll_hold=False)==base.update(*args,roll_hold=False)
        assert vars(candidate.last_alloc)==vars(base.last_alloc)
