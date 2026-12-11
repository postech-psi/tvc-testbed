"""Physical equilibrium, matched-filter equivalence and final-command integration."""

from dataclasses import replace
import math
import ast
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/tvc_control'))
from tvc_control.config import load_flight, load_gains, load_vehicle_params
from tvc_control.control.actuator_observer import RateESO
from tvc_control.control.controller import TvcController
from tvc_control.control.flight import FlightController, Pilot
from tvc_control.control.mathx import euler_to_quat, quat_to_rotmat, thrust_axis
from tvc_control.control.position import PositionHold, PositionHoldSettings
from tvc_control.control.position import NavigationSample
from tvc_control.control.sequence import FlightProfile
from tvc_control.control.translation import horizontal_target, lean_axis, limit_target
from tvc_control.control.types import ControlMode, EstimatedState, Setpoint


def controller(**changes):
    settings=dict(load_flight()['attitude_candidates'])
    settings.pop('method_overrides',None)
    settings.update(eso_channels=6, eso_horizontal_trim_tau_s=0.)
    settings.update(changes)
    return TvcController(load_vehicle_params(),load_gains('fast_plus'),
        ControlMode(altitude_hold=True),attitude_controller='pi_eso',candidate_settings=settings)


def observe_only(ctrl, force):
    ctrl.attitude=SimpleNamespace(estimating=True,
        model=SimpleNamespace(nominal_force_body=np.asarray(force,float)))
    ctrl._last_dt=.01


@pytest.mark.parametrize('ring_deg,body_deg,actual_ring_deg',[(0.,0.,0.),(4.,-4.,4.),(-4.,0.,0.)])
def test_true_equilibrium_is_preserved_with_correct_or_wrong_nonzero_ring_model(ring_deg,body_deg,actual_ring_deg):
    ctrl=controller();p=ctrl.p
    q=euler_to_quat(0.,math.radians(body_deg),0.)
    rotation=np.asarray(quat_to_rotmat(q))
    actual_axis=rotation@thrust_axis((math.radians(actual_ring_deg),0.))
    thrust=p.m*p.g/actual_axis[2]
    actual_acceleration=thrust/p.m*actual_axis-np.array((0.,0.,p.g))
    assert np.linalg.norm(actual_acceleration)<1e-12
    observe_only(ctrl,thrust*np.asarray(thrust_axis((math.radians(ring_deg),0.))))
    state=EstimatedState(quat=q)
    for _ in range(1800):ctrl._observe_translation(state,False)
    # Independent force balance gives the body lean required by the true vehicle.
    target=horizontal_target((0.,0.),p.g,ctrl.translation_compensation[:2])
    assert target==pytest.approx((0.,math.radians(body_deg)),abs=1e-6)


def test_translated_physical_eso_equals_observer_in_declared_virtual_input_even_during_motion():
    ctrl=controller();p=ctrl.p
    ctrl.translation_eso.limit[:]=100.
    canonical=RateESO(ctrl.translation_eso.bandwidth_hz,math.inf,channels=3)
    observe_only(ctrl,(0.,0.,p.m*p.g))
    velocity=np.zeros(3)
    for n in range(900):
        dt=.009 if n%2 else .011;ctrl._last_dt=dt;t=n*.01
        q=euler_to_quat(.04*math.sin(t),-.05*math.cos(t),.3*t)
        rotation=np.asarray(quat_to_rotmat(q));axis=rotation[:,2]
        body=p.m*(p.g+.4*math.sin(t*.7))*np.asarray(thrust_axis((.05*math.sin(t*2),-.03*math.cos(t))))
        ctrl.attitude.model.nominal_force_body=body
        full=rotation@body/p.m
        virtual=np.array((full[2]*axis[0]/axis[2],full[2]*axis[1]/axis[2],full[2]-p.g))
        acceleration=full-np.array((0.,0.,p.g))+(.2,-.1,.08)
        velocity+=dt*acceleration
        ctrl._observe_translation(EstimatedState(quat=q,vel_i=tuple(velocity)),False)
        canonical.update(velocity,virtual,dt)
        assert ctrl.translation_compensation==pytest.approx(canonical.disturbance,abs=1e-9)


def test_learning_repartitions_but_does_not_remove_total_compensation():
    fixed=controller();learned=controller(eso_horizontal_trim_tau_s=1.)
    p=fixed.p;force=p.m*np.array((.6,-.4,p.g))
    for ctrl in (fixed,learned):observe_only(ctrl,force)
    still=EstimatedState()
    for _ in range(2500):
        fixed._observe_translation(still,True);learned._observe_translation(still,True)
        assert learned.translation_compensation==pytest.approx(fixed.translation_compensation,abs=1e-9)
    assert np.linalg.norm(learned.horizontal_trim_body)>.5
    assert np.linalg.norm(learned.translation_eso.disturbance[:2])<.01
    # Rotate heading after learning; both still represent the same total effect.
    turned=EstimatedState(quat=euler_to_quat(.03,-.02,math.pi/2))
    for _ in range(500):
        fixed._observe_translation(turned,False);learned._observe_translation(turned,False)
        assert learned.translation_compensation==pytest.approx(fixed.translation_compensation,abs=1e-8)


@pytest.mark.parametrize('heading',[0.,.7,math.pi/2])
def test_force_correction_uses_requested_vertical_force_and_declared_world_frame(heading):
    request=(.04,-.03);fz=12.;correction=np.array((.5,-.2))
    result=horizontal_target(request,fz,correction,heading)
    before=lean_axis(request,heading);after=lean_axis(result,heading)
    assert fz*after[:2]/after[2]==pytest.approx(fz*before[:2]/before[2]-correction,abs=1e-12)
    assert horizontal_target(request,fz,(0.,0.),heading)==request


def test_final_force_target_respects_norm_and_slew_with_opposing_eso_and_outer_integral():
    ctrl=controller();ctrl.attitude.estimating=True;ctrl.horizontal_authority=1.
    ctrl.translation_eso.disturbance[:]=(-1.4,-1.4,0.)
    target=Setpoint(yaw_des=math.radians(8.),z_des=1.)
    old=(0.,0.)
    ctrl.update(EstimatedState(pos_i=(0.,0.,1.)),target,.01,horizontal_limit=math.radians(8.),
                horizontal_slew=math.radians(3.),previous_target=old)
    assert math.hypot(*ctrl.horizontal_raw_target)>math.radians(8.)
    assert math.hypot(*ctrl.applied_pitch_yaw)<=math.radians(.03)+1e-12
    assert ctrl.horizontal_supported_target[1]<target.yaw_des


def test_post_force_antiwindup_blocks_outward_increment_and_keeps_unwind():
    hold=PositionHold();hold.active=True
    hold._integral_before=(.02,0.);hold.integral_xy=(.021,0.)
    hold.reconcile_target((0.,.12),(0.,.10))
    assert hold.integral_xy==pytest.approx((.02,0.))
    hold._integral_before=(.02,0.);hold.integral_xy=(.019,0.)
    hold.reconcile_target((0.,.12),(0.,.10))
    assert hold.integral_xy==pytest.approx((.019,0.))


def test_horizontal_ablation_preserves_vertical_and_angular_observers():
    ctrl=controller(eso_horizontal_enabled=False)
    ctrl.attitude.estimating=True;ctrl.translation_eso.disturbance[:]=(.5,-.2,.3)
    command=ctrl.update(EstimatedState(pos_i=(0.,0.,1.)),Setpoint(z_des=1.),.01)
    assert ctrl.applied_pitch_yaw==(0.,0.)
    assert ctrl.horizontal_authority==0.
    assert ctrl.last_accel_bias==.3
    assert ctrl.attitude.eso is not None and ctrl.attitude.axial_eso is not None
    assert command.thrust_n==pytest.approx(ctrl.p.m*(ctrl.p.g-.3))


def test_invalid_translation_clears_old_world_bias_before_recovery():
    ctrl=controller();observe_only(ctrl,(0.,0.,ctrl.p.m*ctrl.p.g))
    ctrl.translation_eso.disturbance[:]=(.5,-.4,.2)
    ctrl.translation_map.observer.disturbance[:]=(.1,.2,0.)
    ctrl.residual_validity=(False,False,True,True,True,True)
    ctrl._observe_translation(EstimatedState(),False)
    assert ctrl.translation_compensation[:2]==(0.,0.)


def test_real_flight_path_limits_combined_eso_and_gps_and_preserves_manual_handover():
    cfg=load_flight();settings=dict(cfg['attitude_candidates'])
    settings['eso_horizontal_trim_tau_s']=0.
    flight=FlightController(load_vehicle_params(),load_gains('fast_plus'),
        FlightProfile(vertical='stick',spool_s=.1,thrust_slew_n_per_s=1000.),
        level_thrust=False,position_hold_settings=PositionHoldSettings(tilt_slew_deg_s=None),
        attitude_controller='pi_eso',candidate_settings=settings)
    def step(t,x=0.,right=0.,throttle=.6,armed=True):
        sample=NavigationSample(t,t,x,0.,0.,0.,True,True,True,.3)
        return flight.step(EstimatedState(pos_i=(x,0.,1.),stamp_s=t),.01,armed,
            Pilot(throttle=throttle,right=right),navigation=sample,now_s=t,armed=armed)
    step(10.,throttle=0.,armed=False)
    assert flight.request_position_hold(True)[0]
    for n in range(1,200):step(10.+n*.01,throttle=0. if n<20 else .6)
    assert flight.position_hold.active
    ctrl=flight.controller
    ctrl.translation_eso.disturbance[:]=(-1.4,0.,0.)
    ctrl.translation_map.observer.disturbance[:]=0.
    ctrl.horizontal_authority=1.
    step(12.,x=-10.)
    assert math.hypot(*ctrl.horizontal_raw_target)>math.radians(8.)
    assert math.hypot(*ctrl.applied_pitch_yaw)<=math.radians(8.)+1e-12
    assert flight._lean==list(ctrl.applied_pitch_yaw)
    before=ctrl.applied_pitch_yaw
    step(12.01,x=-10.,right=.2)
    assert not flight.position_hold.enabled
    assert ctrl.horizontal_authority==0.
    assert math.dist(before,ctrl.applied_pitch_yaw)<math.radians(1.)


def test_rejects_duplicate_static_lean_and_force_trim_with_nonzero_known_cg():
    p=replace(load_vehicle_params(),cg_trim_x=.003)
    with pytest.raises(ValueError,match='level_thrust=false'):
        TvcController(p,load_gains('fast_plus'),ControlMode(level_thrust=True),
            attitude_controller='pi_eso',candidate_settings=load_flight()['attitude_candidates'])


def test_eso_initial_measurement_is_owned_even_when_caller_reuses_its_array():
    observer=RateESO(.5,2.,channels=3)
    sample=np.zeros(3);observer.update(sample,np.zeros(3),.01)
    sample[:]=1.
    assert observer.rate.tolist()==[0.,0.,0.]


def test_final_boundary_does_not_mutate_the_callers_target_or_prior_state():
    target=np.array((.2,.3));previous=np.array((-.3,.2))
    saved_target=target.copy();saved_previous=previous.copy()
    applied=limit_target(target,previous,.1,.02,.01)
    assert math.hypot(*applied)<=.1+1e-12
    np.testing.assert_array_equal(target,saved_target)
    np.testing.assert_array_equal(previous,saved_previous)


def test_force_diagnostic_values_align_with_csv_columns_without_ros_runtime():
    path=Path(__file__).resolve().parents[1]/'src/tvc_control/tvc_control/ros/controller.py'
    tree=ast.parse(path.read_text())
    columns=next(ast.literal_eval(node.value) for node in tree.body if isinstance(node,ast.Assign)
        and any(isinstance(target,ast.Name) and target.id=='LOG_COLUMNS' for target in node.targets))
    klass=next(node for node in tree.body if isinstance(node,ast.ClassDef) and node.name=='ControllerNode')
    method=next(node for node in klass.body if isinstance(node,ast.FunctionDef) and node.name=='_force_internals')
    namespace={'math':math,'NAN':float('nan')}
    exec(compile(ast.Module(body=[method],type_ignores=[]),str(path),'exec'),namespace)
    ctrl=controller()
    values=namespace['_force_internals'](SimpleNamespace(controller=ctrl))
    names=columns[columns.index('eso_map_ax_mps2'):columns.index('outer_supported_yaw_deg')+1]
    assert len(names)==len(values)==15
    row=dict(zip(names,values))
    assert row['eso_horizontal_enabled']==1
    assert row['eso_horizontal_authority']==0.
    assert row['applied_yaw_deg']==0.
