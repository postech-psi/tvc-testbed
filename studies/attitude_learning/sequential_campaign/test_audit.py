"""Independent authority, history, causality and scoring integration checks."""
import copy
import math
from types import SimpleNamespace

import numpy as np
import pandas as pd
import pytest

from . import engine as e


def _memory(controller):
    return dict(integrals=[getattr(controller,name).integral for name in
        ('pid_pitch_rate','pid_yaw_rate','pid_roll_rate')],
        previous=[getattr(controller,name).prev_err for name in
        ('pid_pitch_rate','pid_yaw_rate','pid_roll_rate')],
        filter=[(getattr(controller,name)._s1,getattr(controller,name)._s2)
                for name in ('lowpass_x','lowpass_y','lowpass_z')])


def test_expanded_bounds_are_private_and_reach_every_control_layer():
    old=e.prepare_case(e.TEST[1],e.LIMITS[0]);new=e.prepare_case(e.TEST[1],e.LIMITS[-1])
    again=e.prepare_case(e.TEST[1],e.LIMITS[0]);p=new['p']
    assert old['p'].gimbal_axes['inner'].min_deg == pytest.approx(-6.98)
    assert new['p'].gimbal_axes['inner'].min_deg == pytest.approx(-15.)
    assert again['p'].gimbal_axes['inner'].min_deg == pytest.approx(-6.98)
    assert new['chain'].gimbal.p is p
    assert new['inner'].p is p
    assert new['flight'].p is p
    assert new['flight'].controller.p is p
    assert new['flight'].controller.altitude.p is p
    assert new['flight'].controller.attitude.p is p
    expected=min(p.T_max,1.5*p.m*p.g)
    assert new['flight'].sequence.cap_n == pytest.approx(expected)
    assert new['spec']['thrust_max'] == pytest.approx(expected)
    assert new['spec']['motor_max'] == 1.
    assert new['spec']['gimbal_min'][0] == pytest.approx(math.radians(-15.))


def test_limit_change_keeps_measured_origin_and_all_actuator_history():
    old=e.prepare_case(e.TEST[1],e.LIMITS[0]);new=e.prepare_case(e.TEST[1],e.LIMITS[-1])
    for name in ('x','ref','previous','prefix_x','prefix_u','prefix_t'):
        np.testing.assert_array_equal(old[name],new[name])
    for name in ('delta','rate','accel'):
        np.testing.assert_array_equal(getattr(old['chain'].gimbal,name),getattr(new['chain'].gimbal,name))
    np.testing.assert_array_equal(old['chain'].gimbal._pending,new['chain'].gimbal._pending)
    assert old['chain'].motor.T == new['chain'].motor.T
    assert old['chain'].motor.tau_p == new['chain'].motor.tau_p
    assert len(old['pending']) == len(new['pending'])
    for a,b in zip(old['pending'],new['pending']):
        assert a[0] == b[0]
        for x,y in zip(a[1],b[1]):np.testing.assert_array_equal(x,y)
    assert _memory(old['inner']) == _memory(new['inner'])


def test_expanded_actuator_does_not_keep_hidden_old_angle_clip():
    old=e.prepare_case(e.DEV[0],e.LIMITS[0]);new=e.prepare_case(e.DEV[0],e.LIMITS[-1])
    chains=[e.base.make_chain(case['p'],case['ctx']['vehicle']) for case in (old,new)]
    for chain in chains:
        for _ in range(500):chain.update((math.radians(-15.),0.),12.,0.,.002)
    assert math.degrees(chains[0].gimbal.delta[0]) >= -6.98-1e-10
    assert math.degrees(chains[1].gimbal.delta[0]) < -14.9
    assert math.degrees(chains[1].gimbal.delta[0]) >= -15.-1e-10


def test_force_and_torque_are_recomputed_after_motor_specific_clipping():
    p=e.prepare_case(e.DEV[0],e.LIMITS[-1])['p'];voltage=10.25
    requested=(1.2,.96);rings=(-.15,.04)
    for bound in (.9,1.):
        a,b=np.clip(requested,0.,bound)
        nominal,torque=p.surface.forward_norm(2*a-1,2*b-1)
        expected=e.base.VOLTAGE.thrust(nominal,1000+1000*a,1000+1000*b,voltage,anchor='grid')
        delta,thrust,actual_torque=e.mapped_command(p,requested,rings,voltage,bound)
        np.testing.assert_array_equal(delta,rings)
        assert thrust == pytest.approx(expected,abs=1e-12)
        assert actual_torque == pytest.approx(torque,abs=1e-12)
    wide=e.mapped_command(p,(1.,1.),rings,voltage,1.)
    narrow=e.mapped_command(p,(1.,1.),rings,voltage,.9)
    assert wide[1] > narrow[1]+.5


def test_gain_change_keeps_integral_contribution_and_filter_memory():
    case=e.prepare_case(e.TEST[1],e.LIMITS[0]);inner=case['inner'];before=_memory(inner)
    contribution=[getattr(inner,name).ki*getattr(inner,name).integral
                  for name in ('pid_pitch_rate','pid_yaw_rate')]
    e.configure_gains(inner,dict(angle_p=2.5,rate_p=10.,rate_i=3.6))
    after=[getattr(inner,name).ki*getattr(inner,name).integral
           for name in ('pid_pitch_rate','pid_yaw_rate')]
    np.testing.assert_allclose(after,contribution,atol=1e-12)
    assert _memory(inner)['filter'] == before['filter']
    assert _memory(inner)['previous'] == before['previous']
    for name in ('pid_pitch_rate','pid_yaw_rate'):
        assert getattr(inner,name).i_limit*3.6 == pytest.approx(3.)


def test_development_uses_the_actual_experimental_pid_interface():
    case=e.prepare_case(e.DEV[0],e.LIMITS[0]);inner=case['inner']
    assert type(inner).__name__ == 'ExperimentalAttitudeController'
    assert hasattr(inner,'allocation_residual_rad_s2')
    assert hasattr(inner,'integral_limit_rad_s2')


def test_first_applied_pid_sample_advances_its_memory_exactly_once():
    case=e.prepare_case(e.DEV[0],e.LIMITS[0]);inner=e.configure_gains(case['inner'],None)
    manual=copy.deepcopy(inner);baseline=copy.deepcopy(inner)
    adapter=e.InnerAdapter(inner,baseline,case,dict(id='audit_pid',kind='pid'))
    x=case['x'];thrust=case['previous'][2]
    actual=adapter.update(tuple(x[6:10]),tuple(x[10:13]),0.,0.,thrust,.01,roll_hold=False)
    expected=manual.update(tuple(x[6:10]),tuple(x[10:13]),0.,0.,thrust,.01,roll_hold=False)
    np.testing.assert_allclose(actual,expected,atol=1e-12)
    assert _memory(inner) == _memory(manual)


def test_failure_tail_scoring_cannot_reward_an_early_exit():
    def trace(times):
        n=len(times);zero=np.zeros(n)
        return pd.DataFrame(dict(t_s=times,xy_error_m=zero,height_error_m=zero,tilt_deg=zero,
            clearance_m=np.ones(n),speed_mps=zero,sat_gimbal=zero,sat_thrust=zero,
            solver_failures=zero,solves=zero,update_ms=zero,deadline_miss=zero,
            command_step_deg=zero))
    complete=e.archive.score(trace([0.,1.,2.,3.]),3.,'window_end')
    failed=e.archive.score(trace([0.,.1]),3.,'tilt45_domain')
    assert complete['objective'] == 0.
    assert failed['objective'] > 100.
    assert failed['planned_s'] == complete['planned_s'] == 3.


def test_strong_evidence_and_unobserved_continuation_are_separate_jobs():
    short=[j for j in e.TEST if j['role']=='censored_stress']
    long=[j for j in e.TEST if j['role']=='unobserved_continuation']
    assert len(short) == len(long) == 1
    assert short[0]['origin'] == long[0]['origin']
    assert short[0]['duration'] < .6 and long[0]['duration'] == 6.
    assert short[0]['id'] != long[0]['id']


def test_future_measurements_do_not_affect_new_engine_run(monkeypatch):
    job=dict(e.DEV[0],id='audit_future_poison',duration=.04)
    method=dict(id='audit_pid',kind='pid');limits=e.LIMITS[0]
    reference,_=e.run(job,method,limits,e.MODELS[0])
    context=e.archive.development_context()
    poisoned=dict(context,x=context['x'].copy(),d=context['d'].copy())
    origin=int(np.argmin(np.abs(poisoned['d'].arm_s.to_numpy()-job['origin'])))
    poisoned['x'][origin+1:]=np.nan
    for name in ('thrust_N','motor_a','motor_b','gimbal_inner_deg','gimbal_outer_deg','battery_V','throttle'):
        poisoned['d'].loc[poisoned['d'].index[origin+1:],name]=np.nan
    monkeypatch.setattr(e.archive,'TRAINING',poisoned)
    monkeypatch.setattr(e,'_CASES',{})
    candidate,_=e.run(job,method,limits,e.MODELS[0])
    columns=[name for name in reference if name not in ('update_ms','deadline_miss')]
    pd.testing.assert_frame_equal(reference[columns],candidate[columns],check_exact=False,atol=1e-11,rtol=0.)


def test_reactive_controller_observes_the_origin_once_at_handover():
    case=e.prepare_case(e.DEV[0],e.LIMITS[-1])
    inner=e.configure_gains(case['inner'],None);baseline=copy.deepcopy(inner)
    method=dict(id='audit_eso',kind='reactive',controller='dob',
                config=dict(dob_bandwidth_hz=.5))
    candidate=e.make_inner(inner,method,case);root=candidate
    while 'controller' in root.__dict__:root=root.__dict__['controller']
    # Prefix stops at the previous measurement; update() itself consumes x0.
    np.testing.assert_allclose(root.observer.previous_omega,case['prefix_x'][-1,10:13],atol=1e-12)
    before=root.observer.time
    adapter=e.InnerAdapter(candidate,baseline,case,method);x=case['x']
    adapter.update(tuple(x[6:10]),tuple(x[10:13]),0.,0.,case['previous'][2],.01,roll_hold=False)
    assert root.observer.time-before == pytest.approx(.01,abs=1e-12)
    np.testing.assert_allclose(root.observer.previous_omega,x[10:13],atol=1e-12)


def test_constructed_origin_synchronizes_direct_predictor_without_oracle_actuators():
    from .orchestrate import corrected_direct_warm
    from .predictive import ActuatorAwareNMPC
    case=e.prepare_case(e.DEV[0],e.LIMITS[-1]);controller=ActuatorAwareNMPC(case['spec'],{'solver':'rti'})
    corrected_direct_warm(controller,case)
    np.testing.assert_allclose(controller.observer.state[:13],case['x'],atol=1e-12)
    np.testing.assert_allclose(controller.previous,case['previous'],atol=1e-12)
    assert controller.observer.updates > 200
    # A private command-driven latent estimate is retained; no physical chain
    # object is passed through the controller API or shared by reference.
    assert not np.shares_memory(controller.observer.state[13:15],case['chain'].gimbal.delta)
    assert controller.observer.time > 2.9
