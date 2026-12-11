"""Mechanism-adapter tests, without changing the frozen controller families."""
import copy
from dataclasses import replace
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src/tvc_control'),str(ROOT)]
from tvc_control.config import load_vehicle_params,load_gains
from tvc_control.control.experimental import ExperimentalAttitudeController
from tvc_control.control.allocation import Allocation
from tvc_control.control.mathx import euler_to_quat
from studies.attitude_learning.flight_domain.controllers import FlightObserver,make_controller as original
from studies.attitude_learning.flight_domain.actuator_integration import RecordingObserver,make_controller
from studies.attitude_learning.flight_domain.effective_allocation import allocate_with_estimated_thrust
from studies.attitude_learning.flight_domain import effective_allocation,controllers
from tvc_control.control.allocation import allocate,allocated_body_moment


def attitude():
    gains=replace(load_gains(),kp_angle=2.25,kp_rate=9.,ki_rate=4.8,command_lowpass_hz=5.)
    return ExperimentalAttitudeController(load_vehicle_params(),gains,integral_limit_rad_s2=3.)


def test_recording_observer_does_not_change_model_or_residual():
    p=load_vehicle_params();a=FlightObserver(p,voltage_model=False);b=RecordingObserver(p,voltage_model=False)
    command=Allocation(delta_cmd=(.04,-.03),T_cmd=12.,u_a=.8,u_b=.8)
    nonzero=False
    for k in range(80):
        args=(euler_to_quat(.01,-.02,.0),(.01,-.02,.0),.01,command)
        left=a.observe(*args,thrust=12.,voltage=11.)
        right=b.observe(*args,thrust=12.,voltage=11.)
        np.testing.assert_array_equal(left['residual_label'],right['residual_label'])
        np.testing.assert_array_equal(left['interval_drift_moment'],right['interval_drift_moment'])
        nonzero |= bool(np.linalg.norm(right['interval_ring_reaction_moment'])>1e-8)
    assert nonzero


def test_warmup_keeps_exact_pid_history_then_engages_with_finite_indi_offset():
    baseline=attitude();candidate=make_controller(baseline,'actuator_indi',config=dict(voltage_model=False),warmup_s=.5)
    args=(euler_to_quat(.01,-.02,.0),(.0,.0,.0),.02,-.01,12.,.01)
    for _ in range(51):
        candidate.set_context(thrust=12.,voltage=11.,reference=(.02,-.01))
        assert candidate.update(*args,roll_hold=False)==baseline.update(*args,roll_hold=False)
        assert vars(candidate.last_alloc)==vars(baseline.last_alloc)
    assert candidate.diagnostics['first_active_sample']
    assert candidate.diagnostics['filtered_estimated_thrust']>5.
    assert np.linalg.norm(candidate.diagnostics['ring_transfer_offset'])<.5
    assert candidate.elapsed>=.5


def test_cold_indi_offset_bug_is_reproducible_but_not_modified_in_archive():
    candidate=original(attitude(),'actuator_indi',config=dict(voltage_model=False))
    candidate.update((1.,0.,0.,0.),(0.,0.,0.),.02,-.01,12.,.01,roll_hold=False)
    assert candidate.diagnostics['filtered_estimated_thrust']==0.
    assert np.linalg.norm(candidate.diagnostics['ring_transfer_offset'])>1000.


def test_no_reaction_removes_only_feedforward_component():
    candidate=make_controller(attitude(),'nominal_dynamics',config=dict(voltage_model=False),
                             reaction_feedforward=False,reference_feedforward=True)
    diagnostic=dict(predicted_residual=np.zeros(2),interval_drift_moment=np.array((.10,-.20,.03)),
                    interval_ring_reaction_moment=np.array((.04,-.08,0.)))
    expected=-np.array((.06,-.12))/np.array((candidate.p.Ix,candidate.p.Iy))
    np.testing.assert_allclose(candidate.controller._physical_bias(diagnostic),expected)
    np.testing.assert_array_equal(diagnostic['interval_drift_moment'],(.10,-.20,.03))


def test_no_refdot_retains_offdiagonal_inertia_conversion():
    candidate=make_controller(attitude(),'nominal_dynamics',config=dict(voltage_model=False),
                             reaction_feedforward=True,reference_feedforward=False)
    diagnostic=dict(tracking_rate_error=np.array((.2,-.1)),rate_reference_derivative=np.array((3.,-2.)))
    inertia=candidate.observer.inertia[:2,:2];diagonal=np.array((candidate.p.Ix,candidate.p.Iy))
    expected=((inertia-np.diag(diagonal))@(9.*diagnostic['tracking_rate_error']))/diagonal
    np.testing.assert_allclose(candidate.controller._reference_feedforward(diagnostic),expected)


def test_effectiveness_allocation_changes_only_private_lever_and_keeps_thrust_request():
    p=load_vehicle_params();lever=p.L;moment=(.02,-.01,0.);Tcmd=12.;That=9.
    original=allocate(moment,Tcmd,p)
    corrected=allocate_with_estimated_thrust(moment,Tcmd,p,That)
    assert p.L==lever
    assert corrected.T_cmd==original.T_cmd==Tcmd
    assert corrected.u_a==original.u_a and corrected.u_b==original.u_b
    physical=allocated_body_moment(corrected.delta_cmd,That,corrected.tau_p,p)
    np.testing.assert_allclose(physical,moment,rtol=0,atol=1e-12)
    assert np.linalg.norm(corrected.delta_cmd)>np.linalg.norm(original.delta_cmd)


def test_effective_allocation_keeps_common_prefix_and_restores_scoped_hook():
    baseline=attitude();original_function=controllers.allocate
    candidate=effective_allocation.make_controller(baseline,'composite_physical',
        config=dict(voltage_model=False),warmup_s=.5)
    args=(euler_to_quat(.01,-.02,.0),(.0,.0,.0),.02,-.01,12.,.01)
    for _ in range(51):
        candidate.set_context(thrust=12.,voltage=11.,reference=(.02,-.01))
        assert candidate.update(*args,roll_hold=False)==baseline.update(*args,roll_hold=False)
        assert controllers.allocate is original_function
    candidate.update(*args,roll_hold=False)
    assert controllers.allocate is original_function
    assert candidate.p.L==baseline.p.L
    assert 'allocation_effective_lever_scale' in candidate.diagnostics
