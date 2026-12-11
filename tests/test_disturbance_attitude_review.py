"""Conditional-input isolation and non-resetting attitude gain comparisons."""
import copy
from dataclasses import replace
import json
from pathlib import Path
import sys

import numpy as np
import pandas as pd
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools/analysis'))
if not (ROOT/'out/disturbance_attitude_review/validation/protocol.json').is_file():
    pytest.skip('Local frozen disturbance protocol absent',allow_module_level=True)
import disturbance_attitude_model as model
import disturbance_attitude_control as control

PROTOCOL=json.loads(model.PROTOCOL.read_text(encoding='utf-8'))


@pytest.fixture(scope='module')
def contexts():
    one=model.load_run('U139')
    model.prepare_run(one,[81.2501])
    return {'U139':one,'U135':model.load_run('U135')}


def history(att):
    return dict(filters=[(getattr(att,n)._s1,getattr(att,n)._s2) for n in
        ('lowpass_x','lowpass_y','lowpass_z','notch_x','notch_y')],
        prev=[getattr(att,n).prev_err for n in ('pid_pitch_rate','pid_yaw_rate','pid_roll_rate',
                                              'pid_pitch_angle','pid_yaw_angle','pid_roll_angle')],
        allocation=copy.deepcopy(vars(att.last_alloc)))


@pytest.mark.parametrize('run',['U135','U139'])
def test_gain_transform_supports_historical_alias_and_preserves_memory_and_i_contribution(contexts,run):
    original=copy.deepcopy(contexts[run]['controller'].controller.attitude)
    original.pid_pitch_rate.integral=.2;original.pid_yaw_rate.integral=-.25
    original.pid_pitch_rate.prev_err=.123;original.pid_yaw_rate.prev_err=-.456
    original.lowpass_x._s1=.07;original.lowpass_x._s2=-.09
    original.notch_y._s1=.11;original.notch_y._s2=-.13
    before=history(original)
    contribution=np.array(original.lateral_integral_rad_s2)
    for name in control.candidate_names(run):
        changed=control.configure_attitude(copy.deepcopy(original),name)
        assert history(changed)==before
        np.testing.assert_allclose(changed.lateral_integral_rad_s2,contribution,rtol=0,atol=1e-12)
    assert history(original)==before
    assert 'current_fast_plus_reference' in control.candidate_names('U135')
    assert 'current_fast_plus_reference' not in control.candidate_names('U139')


def test_fast_profile_integral_cap_switch_is_explicitly_bounded_and_reported(contexts):
    original=copy.deepcopy(contexts['U139']['controller'].controller.attitude)
    original.pid_pitch_rate.integral=2.8/original.pid_pitch_rate.ki
    changed=control.configure_attitude(copy.deepcopy(original),'fast_profile')
    assert original.lateral_integral_rad_s2[0]==pytest.approx(2.8)
    assert changed.lateral_integral_rad_s2[0]==pytest.approx(2.)
    assert changed._offline_switch['integral_accel_change'][0]==pytest.approx(-.8)


def test_transient_freeze_preserves_p_d_previous_error_and_axial_integral(contexts):
    pid=control.GuardedPID(2.,3.,.5,i_limit=1.)
    pid.integral=.2;pid.prev_err=-.1;pid._offline_freeze=True
    output=pid.update(1.,.01)
    assert pid.integral==.2 and pid.prev_err==1.
    assert output==pytest.approx(2.+.6+.5*1.1/.01)
    att=control.configure_attitude(copy.deepcopy(contexts['U139']['controller'].controller.attitude),'transient_i_freeze')
    before=att.lateral_integral_rad_s2
    axial=att.pid_roll_rate.integral
    moment=att.desired_moment((1.,0.,0.,0.),(np.radians(20.),0.,.1),0.,0.,0.,.01,roll_hold=False)
    assert att.lateral_integral_rad_s2==before
    assert att.pid_roll_rate.integral!=axial
    assert abs(moment[0])>0
    assert att.pid_pitch_rate.prev_err!=0
    att.desired_moment((1.,0.,0.,0.),(np.radians(1.),0.,0.),0.,0.,0.,.01,roll_hold=False)
    assert att.lateral_integral_rad_s2!=before
    assert not att._offline_i_guard_active


def test_existing_directional_antiwindup_still_blocks_outward_and_allows_unwinding(contexts):
    att=control.configure_attitude(copy.deepcopy(contexts['U139']['controller'].controller.attitude),'transient_i_freeze')
    att.last_alloc=replace(att.last_alloc,gimbal_saturated=True,
        requested_moment=(.01,0.,0.),achieved_moment=(0.,0.,0.))
    before=att.pid_pitch_rate.integral
    att.desired_moment((1.,0.,0.,0.),(0.,0.,0.),.1,0.,0.,.01,roll_hold=False)
    assert att.pid_pitch_rate.integral==before
    assert att.last_integral_inhibited[0]
    att.desired_moment((1.,0.,0.,0.),(0.,0.,0.),-.1,0.,0.,.01,roll_hold=False)
    assert att.pid_pitch_rate.integral<before
    assert not att.last_integral_inhibited[0]


@pytest.mark.parametrize('mode',['feedback','input_conditioned'])
def test_future_measurements_cannot_enter_forecast_when_conditional_inputs_are_fixed(contexts,mode):
    context=contexts['U139'];origin=81.2501;end=81.55
    baseline=model.forecast(context,origin,end,model.baseline_model(),mode)
    changed=dict(context,d=context['d'].copy(deep=True),x=context['x'].copy())
    a=int(baseline.attrs['origin_index'])
    changed['x'][a+1:]=np.nan
    columns=[c for c in changed['d'].columns if c not in ['arm_s','t_s']]
    changed['d'].loc[changed['d'].index[a+1:],columns]=12345.
    actual=model.forecast(changed,origin,end,model.baseline_model(),mode)
    np.testing.assert_array_equal(actual.to_numpy(),baseline.to_numpy())
    np.testing.assert_array_equal(actual.iloc[0][model.STATE_COLUMNS].to_numpy(float),context['x'][a])


def training_metrics():
    return pd.DataFrame([dict(split='training',run=e['run'],event=e['event'],mode=mode,model=name,
        duration_s=.999,stop_reason='window_end',pointing_rmse_deg=5.,lateral_rate_rmse_dps=20.)
        for name in ['baseline','bias_xy','scale_bias_xy'] for e in PROTOCOL['training']
        for mode in ['feedback','input_conditioned']])


def test_model_selection_ignores_heldout_metrics_and_rejects_incomplete_responses():
    metrics=training_metrics()
    selected,scores=model.select_candidate(metrics,PROTOCOL)
    assert selected=='baseline'
    heldout=metrics.copy();heldout['split']='primary';heldout['pointing_rmse_deg']=-1e9
    assert model.select_candidate(pd.concat([metrics,heldout]),PROTOCOL)==(selected,scores)
    incomplete=metrics.copy()
    incomplete.loc[incomplete.model.eq('scale_bias_xy'),'duration_s']=.5
    incomplete.loc[incomplete.model.eq('scale_bias_xy'),'pointing_rmse_deg']=0.
    assert model.select_candidate(incomplete,PROTOCOL)[0]=='baseline'
    incomplete=metrics.copy()
    incomplete.loc[incomplete.model.eq('bias_xy'),'pointing_rmse_deg']=np.nan
    assert model.select_candidate(incomplete,PROTOCOL)[0]=='baseline'
    with pytest.raises(ValueError):
        model.select_candidate(metrics.iloc[1:],PROTOCOL)


def test_angular_momentum_fit_refuses_any_heldout_block():
    block=dict(run='U139',start_arm_s=88.3,end_arm_s=88.4,duration_s=.1,
        residual_impulse_Nms=[0.,0.,0.],lever_impulse_Nms=[.001,.001,0.])
    with pytest.raises(ValueError,match='outside frozen training split'):
        model.fit_models([block],PROTOCOL)


def test_integrated_fit_torque_formula_matches_the_actual_rigid_body_plant(contexts):
    p=contexts['U139']['p']
    state=np.r_[[0.,0.,1.],[.2,-.1,.05],[1.,0.,0.,0.],[.3,-.4,.2]]
    T,delta,tau,accel=12.,(.04,-.06),.007,(.5,-.8)
    moment,lever=model.physical_moment(p,T,delta,tau,accel)
    derivative=model.base.dynamics(0.,state,T,delta,p,tau,None,accel)
    I=model.inertia(p);omega=state[10:13]
    np.testing.assert_allclose(I@derivative[10:13]+np.cross(omega,I@omega),moment,rtol=0,atol=1e-12)
    changed=copy.deepcopy(p);changed.L*=.7
    other,_=model.physical_moment(changed,T,delta,tau,accel)
    np.testing.assert_allclose(other-moment,-.3*lever,rtol=0,atol=1e-12)


def test_gain_branch_keeps_real_prefix_and_actuator_memory_unchanged(contexts):
    context=contexts['U139'];a=int(np.argmin(abs(context['d'].arm_s.to_numpy()-81.2501)))
    flight,chain,pending=context['snapshots'][a]
    original=history(flight.controller.attitude)
    contribution=flight.controller.attitude.lateral_integral_rad_s2
    actuator=(chain.motor.T,chain.motor.tau_p,tuple(chain.gimbal.delta),tuple(chain.gimbal.rate),len(pending))
    switched={}
    def transform(att):
        assert history(att)==original
        np.testing.assert_array_equal(att.lateral_integral_rad_s2,contribution)
        changed=control.configure_attitude(att,'fast_profile')
        switched.update(changed._offline_switch)
        return changed
    model.forecast(context,81.2501,81.55,model.baseline_model(),controller_transform=transform)
    assert history(flight.controller.attitude)==original
    np.testing.assert_array_equal(flight.controller.attitude.lateral_integral_rad_s2,contribution)
    assert actuator==(chain.motor.T,chain.motor.tau_p,tuple(chain.gimbal.delta),tuple(chain.gimbal.rate),len(pending))
    np.testing.assert_allclose(switched['integral_accel_after'],np.clip(contribution,-2.,2.))
