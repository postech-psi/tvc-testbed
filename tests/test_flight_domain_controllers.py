"""Equation, signal alignment, actuator mapping and transfer checks, offline."""
import copy
from dataclasses import replace
import json
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src/tvc_control'),str(ROOT)]
from tvc_control.config import load_gains,load_vehicle_params
from tvc_control.control.allocation import Allocation
from tvc_control.control.experimental import ExperimentalAttitudeController
from tvc_control.control.mathx import euler_to_quat,thrust_axis
from tvc_control.physics.rigidbody import dynamics
from studies.attitude_learning.flight_domain.controllers import (
    FlightObserver,RateESO,ring_effectiveness,make_controller,configurations,KINDS)
from studies.attitude_learning.flight_domain.learning import FilterState,SCHEMA
from studies.attitude_learning.learning import FEATURE_NAMES,physical_features


@pytest.fixture
def attitude():
    gains=replace(load_gains(),kp_angle=2.25,kp_rate=9.,ki_rate=4.8,command_lowpass_hz=5.)
    att=ExperimentalAttitudeController(load_vehicle_params(),gains,integral_limit_rad_s2=3.)
    for k in range(50):
        att.update(euler_to_quat(.02,-.01,.03),(.01,-.02,.03),.01,.0,12.,.01,roll_hold=False)
    return att


@pytest.fixture
def representation(tmp_path):
    path=tmp_path/'representation.json'
    path.write_text(json.dumps(dict(schema=SCHEMA,feature_names=list(FEATURE_NAMES),
        input_mean=[0.]*12,input_scale=[1.]*12,cutoff_hz=5.,
        encoder=[[.1]*12,[-.2]*12],encoder_bias=[.1,-.1])),encoding='utf-8')
    return path


def args(k):
    return (euler_to_quat(.02*np.sin(k*.1),-.03*np.cos(k*.07),.04),
        (.02*np.cos(k*.1),-.03*np.sin(k*.07),.01),.01,-.01,12.,.008+.002*(k%3))


def test_grid_is_fixed_32_and_excludes_leaked_plant_parameters():
    grid=configurations()
    assert len(grid)==32 and len({x['id'] for x in grid})==32
    assert sum(x['kind']=='actuator_indi' for x in grid)==3
    assert all(set(x['config'])<= {'dob_bandwidth_hz','indi_gain_scale','process_noise','measurement_noise'} for x in grid)


def test_geometric_effectiveness_matches_numerical_full_model_derivative(attitude):
    p=attitude.p;rings=np.array((.04,-.06));T=12.;Q=.02
    G=ring_effectiveness(p,rings,T,Q)
    inertia=np.array(((p.Ix,p.Ixy,p.Ixz),(p.Ixy,p.Iy,p.Iyz),(p.Ixz,p.Iyz,p.Iz)))
    def acceleration(delta):
        n=np.asarray(thrust_axis(tuple(delta)))
        return np.linalg.solve(inertia,np.cross((p.dx,p.dy,-p.L),T*n)+Q*n)[:2]
    numerical=np.column_stack([(acceleration(rings+np.eye(2)[j]*1e-6)-
        acceleration(rings-np.eye(2)[j]*1e-6))/2e-6 for j in range(2)])
    np.testing.assert_allclose(G,numerical,rtol=1e-9,atol=1e-9)


def test_nominal_observer_components_match_full_rigidbody_with_ring_reaction(attitude):
    observer=FlightObserver(attitude.p,voltage_model=False)
    observer.chain.motor.T=12.;observer.chain.motor.tau_p=.02
    observer.chain.gimbal.delta[:]=(.03,-.04);observer.chain.gimbal.accel[:]=(.8,-.5)
    omega=np.array((.2,-.3,.1));state=np.r_[np.zeros(6),1.,0.,0.,0.,omega]
    expected=dynamics(0.,state,12.,(.03,-.04),attitude.p,.02,delta_accel=(.8,-.5))[10:13]
    actual,_=observer.model_components(omega)
    np.testing.assert_allclose(actual,expected,rtol=0,atol=1e-12)


def test_bench_voltage_uses_pwm_dependent_reference_and_does_not_invent_torque(attitude):
    observer=FlightObserver(attitude.p)
    command=Allocation(T_cmd=999.,tau_p=999.,u_a=.99,u_b=.7)
    _,T,Q=observer.command(command,10.5)
    nominal,torque=attitude.p.surface.forward_norm(.8,.4)
    assert T==pytest.approx(observer.voltage_correction.thrust(nominal,1900.,1700.,10.5,anchor='grid'))
    assert Q==pytest.approx(torque)
    assert command.T_cmd==999.


def test_actuator_interval_uses_previously_known_voltage_not_next_sample(attitude):
    observer=FlightObserver(attitude.p,motor_tau_s=0.,transport_delay_s=0.)
    command=Allocation(T_cmd=12.,u_a=.8,u_b=.8)
    observer.observe((1.,0.,0.,0.),(0.,0.,0.),.01,command,thrust=12.,voltage=12.)
    second=observer.observe((1.,0.,0.,0.),(0.,0.,0.),.01,command,thrust=12.,voltage=9.)
    assert second['estimated_thrust']==pytest.approx(observer.command(command,12.)[1])
    third=observer.observe((1.,0.,0.,0.),(0.,0.,0.),.01,command,thrust=12.,voltage=9.)
    assert third['estimated_thrust']==pytest.approx(observer.command(command,9.)[1])


def test_matched_butterworth_residual_is_filter_of_raw_difference(attitude):
    observer=FlightObserver(attitude.p,voltage_model=False)
    filt=FilterState(2,5.)
    previous_features=None
    for k in range(100):
        q,w,_,_,T,dt=args(k)
        diag=observer.observe(q,w,dt,attitude.last_alloc,thrust=T,voltage=11.)
        if diag['label_valid']:
            expected=filt.update(diag['raw_residual_label'],dt)
            np.testing.assert_allclose(diag['residual_label'],expected,rtol=1e-12,atol=1e-12)
            np.testing.assert_array_equal(diag['feature_vector'],previous_features)
        previous_features=diag['current_features']


def test_eso_discrete_update_matches_current_observer_poles():
    observer=RateESO(1.)
    observer.update((0.,0.),(0.,0.),.01)
    result=observer.update((.01,-.02),(0.,0.),.01)
    z=np.exp(-2*np.pi*.01)
    np.testing.assert_allclose(result,(1-z)**2/.01*np.array((.01,-.02)))
    L=np.array((1-z*z,(1-z)**2/.01));A=np.array(((1.,.01),(0.,1.)))
    poles=np.linalg.eigvals((np.eye(2)-L[:,None]@np.array(((1.,0.),)))@A)
    np.testing.assert_allclose(poles,[z,z],atol=1e-8)


def test_eso_estimates_constant_unknown_bias_from_rate_only():
    observer=RateESO(1.);omega=np.zeros(2);nominal=np.array((.2,-.1));unknown=np.array((1.,-.6))
    observer.update(omega,nominal,.01)
    for _ in range(800):
        omega+=(nominal+unknown)*.01
        estimate=observer.update(omega,nominal,.01)
    np.testing.assert_allclose(estimate,unknown,atol=1e-10)


def test_pid_baseline_stays_bit_identical_for_full_trajectory(attitude):
    baseline=copy.deepcopy(attitude);wrapper=make_controller(attitude,'baseline',config=dict(voltage_model=False))
    for k in range(200):
        assert wrapper.update(*args(k),roll_hold=False)==baseline.update(*args(k),roll_hold=False)
        assert vars(wrapper.last_alloc)==vars(baseline.last_alloc)
        assert vars(wrapper.lowpass_x)==vars(baseline.lowpass_x)


@pytest.mark.parametrize('kind',KINDS[1:])
def test_all_candidates_engage_bumplessly_and_freeze_legacy_integral(attitude,representation,kind):
    wrapper=make_controller(attitude,kind,model_path=representation,config=dict(voltage_model=False))
    for k in range(40):
        q,w,_,_,T,dt=args(k)
        wrapper.set_context(thrust=T,voltage=11.,reference=(.01,-.01))
        wrapper.observe(q,w,dt,previous_allocation=attitude.last_alloc)
    baseline=copy.deepcopy(attitude)
    assert wrapper.update(*args(40),roll_hold=False)==baseline.update(*args(40),roll_hold=False)
    assert vars(wrapper.last_alloc)==vars(baseline.last_alloc)
    legacy=(wrapper.pid_pitch_rate.integral,wrapper.pid_yaw_rate.integral)
    for k in range(41,55):
        wrapper.update(*args(k),roll_hold=False)
        assert (wrapper.pid_pitch_rate.integral,wrapper.pid_yaw_rate.integral)==legacy
        assert np.all(np.abs(wrapper.diagnostics['total_bias_acceleration'])<=3.+1e-12)
        assert np.all(np.asarray(wrapper.last_alloc.delta_cmd)>=wrapper.p.delta_min)
        assert np.all(np.asarray(wrapper.last_alloc.delta_cmd)<=wrapper.p.delta_max)


def test_indi_uses_filtered_actuator_increment_not_residual_added_to_pid(attitude):
    wrapper=make_controller(attitude,'actuator_indi',config=dict(voltage_model=False))
    diagnostic=dict(filtered_estimated_rings=np.array((.01,-.02)),filtered_estimated_thrust=12.,
        filtered_estimated_torque=.01,tracking_rate_error=np.array((.1,-.2)),
        measured_acceleration_filtered=np.array((.2,-.1,0.)))
    expected=diagnostic['filtered_estimated_rings']+np.linalg.solve(
        ring_effectiveness(attitude.p,(.01,-.02),12.,.01),9.*diagnostic['tracking_rate_error']-np.array((.2,-.1)))
    np.testing.assert_allclose(wrapper._indi_target(diagnostic),expected,rtol=0,atol=1e-14)


def test_physical_feedforward_accounts_for_cg_that_allocator_does_not_cancel(attitude):
    wrapper=make_controller(attitude,'nominal_dynamics',config=dict(voltage_model=False))
    wrapper.observer.chain.motor.T=12.;wrapper.observer.chain.motor.tau_p=0.
    _,drift=wrapper.observer.model_components(np.zeros(3))
    bias=wrapper._physical_bias(dict(predicted_residual=np.zeros(2),interval_drift_moment=drift))
    np.testing.assert_allclose(bias,(-attitude.p.dy*12./attitude.p.Ix,attitude.p.dx*12./attitude.p.Iy))


def test_lateral_inverse_uses_offdiagonal_inertia_once(attitude):
    wrapper=make_controller(attitude,'nominal_dynamics',config=dict(voltage_model=False))
    diagnostic=dict(predicted_residual=np.array((.3,-.2)),interval_drift_moment=np.array((.01,-.02,.003)),
                    tracking_rate_error=np.array((.2,-.1)),rate_reference_derivative=np.array((-.4,.3)))
    proportional=9.*diagnostic['tracking_rate_error']
    bias=wrapper._physical_bias(diagnostic)+wrapper._reference_feedforward(diagnostic)
    actual=np.array((attitude.p.Ix,attitude.p.Iy))*(proportional+bias)
    residual_moment=wrapper.observer.inertia@np.r_[diagnostic['predicted_residual'],0.]
    expected=wrapper.observer.inertia[:2,:2]@(proportional+diagnostic['rate_reference_derivative'])\
             -diagnostic['interval_drift_moment'][:2]-residual_moment[:2]
    np.testing.assert_allclose(actual,expected,rtol=0,atol=1e-15)


def test_online_basis_is_expanded_then_filtered_and_prefix_has_no_tracking_action(attitude):
    wrapper=make_controller(attitude,'composite_physical',config=dict(voltage_model=False))
    filt=FilterState(15,5.)
    for k in range(30):
        q,w,_,_,T,dt=args(k)
        wrapper.set_context(thrust=T,voltage=11.,reference=(.01,-.01))
        diagnostic=wrapper.observe(q,w,dt,previous_allocation=attitude.last_alloc)
        if diagnostic['label_valid']:
            np.testing.assert_allclose(diagnostic['filtered_regressor'],
                filt.update(physical_features(diagnostic['feature_vector']),dt),rtol=0,atol=0)
        assert not diagnostic['tracking_active']
    with pytest.raises(TypeError):
        wrapper.observe(q,w,dt,true_ring_angle=(.1,.2))


def test_reject_mismatched_training_filter(attitude,representation):
    with pytest.raises(ValueError,match='identical cutoff'):
        make_controller(attitude,'composite_learned',representation,config=dict(observer_cutoff_hz=3.))
