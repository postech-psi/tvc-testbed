"""Offline cap comparison: downstream clipping, input censor and stop semantics."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pandas as pd
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/analysis'))
if not all((ROOT / 'out/u139_model_review/propulsion' / name).is_file()
           for name in ('voltage_model.py', 'voltage_grid.json')):
    pytest.skip('Ignored U139 propulsion artifacts absent', allow_module_level=True)
spec = importlib.util.spec_from_file_location('u139_cap_review_tested', ROOT / 'tools/analysis/u139_cap_review.py')
review = importlib.util.module_from_spec(spec)
spec.loader.exec_module(review)


def command(a=.98, b=.80):
    return SimpleNamespace(motor_a=a, motor_b=b, gimbal_inner_rad=.02,
        gimbal_outer_rad=-.01, thrust_n=16., tau_p_nm=.01,
        sat_gimbal=False, sat_thrust=False)


def test_downstream_motor_clip_recalculates_both_force_and_torque():
    p = review.base.load_vehicle_params()
    plant, diagnostics = review.applied_command(p, command(), 10.5, .9)
    nominal, torque = p.surface.forward_norm(2*.9-1, 2*.8-1)
    _, unclipped_torque = p.surface.forward_norm(2*.98-1, 2*.8-1)
    assert diagnostics['applied'] == pytest.approx([.9,.8])
    assert diagnostics['clipped']
    assert diagnostics['nominal'] == pytest.approx(nominal)
    assert plant[2] == pytest.approx(torque)
    assert abs(plant[2]-unclipped_torque) > .001
    assert plant[1] == pytest.approx(review.base.VOLTAGE.thrust(nominal,1900,1800,10.5,anchor='grid'))


def test_extension_freezes_censored_rc_and_voltage_instead_of_later_pilot_cut():
    time = np.arange(11)*.01
    d = pd.DataFrame(dict(arm_s=time, dt_s=.01, throttle=np.where(time<=.03,.825,0.),
                         stick_right=.05,stick_forward=.002,battery_V=np.where(time<=.03,10.4,11.8),
                         pitch_deg=90.,armed=0,motor_a=0.))
    inputs = review.exogenous_inputs(d,0,.03,horizon=.1)
    assert list(inputs.columns) == ['arm_s','dt_s','throttle','stick_right','stick_forward','battery_V','source']
    assert inputs.throttle.eq(.825).all()
    assert inputs.battery_V.eq(10.4).all()
    assert inputs.arm_s.iloc[-1] == pytest.approx(.1)
    assert inputs.source.iloc[-1] == 'held_after_observation'
    poisoned=d.copy()
    poisoned.loc[:,['pitch_deg','armed','motor_a']]=[12345.,1.,.99]
    poisoned.loc[poisoned.arm_s>.03,['throttle','battery_V']]=[0.,99.]
    pd.testing.assert_frame_equal(inputs,review.exogenous_inputs(poisoned,0,.03,horizon=.1))


def mock_branch(monkeypatch, height=.6, angles=None):
    p = review.base.load_vehicle_params()
    ctrl = SimpleNamespace(sequence=SimpleNamespace(p=SimpleNamespace(cap_fraction=1.25),
        cap_n=1.25*p.m*p.g,ground_z=-3.),weight_n=p.m*p.g,
        _altitude_target=.6,position_hold=SimpleNamespace(commanded_xy=(2.,-1.)),
        controller=SimpleNamespace(attitude=SimpleNamespace(last_error=(0.,0.,0.))))
    chain=SimpleNamespace(motor=SimpleNamespace(T=12.,tau_p=0.))
    snapshot=(ctrl,{'voltage':chain},{'voltage':[]})
    x=np.r_[[2.,-1.,-3.+height],[.1,-.2,-.03],[1.,0.,0.,0.],[.04,-.02,.03]]
    if angles is not None:
        x[6:10]=review.base.euler_to_quat(np.radians(angles[0]),0.,0.)
    seen=[]
    def step(c,*args,**kwargs):
        seen.append((c.sequence.p.cap_fraction,c.sequence.cap_n))
        return command()
    count=[0]
    def advance(state,*args,**kwargs):
        state=state.copy();count[0]+=1
        if angles is not None:
            state[6:10]=review.base.euler_to_quat(np.radians(angles[min(count[0],len(angles)-1)]),0.,0.)
        return state
    monkeypatch.setattr(review.base,'control_step',step)
    monkeypatch.setattr(review.base,'advance',advance)
    inputs=pd.DataFrame(dict(arm_s=np.arange(10)*.01,dt_s=.01,throttle=.825,
        stick_right=.05,stick_forward=.002,battery_V=10.4,source='recorded_exogenous'))
    return x,p,snapshot,inputs,seen


def test_cap_change_preserves_initial_state_and_snapshot_and_existing_motor_limit(monkeypatch):
    x,p,snapshot,inputs,seen=mock_branch(monkeypatch)
    trace,stop=review.forecast_cap(x,p,snapshot,0.,inputs,'voltage',{},1.5)
    names=['x','y','z','vx','vy','vz','qw','qx','qy','qz','wx','wy','wz']
    np.testing.assert_array_equal(trace.iloc[0][names].to_numpy(float),x)
    assert all(cap==1.5 and value==pytest.approx(min(1.5*p.m*p.g,p.T_max)) for cap,value in seen)
    assert snapshot[0].sequence.p.cap_fraction == 1.25
    assert trace[['applied_motor_a','applied_motor_b']].to_numpy().max() <= .9
    assert stop == 'horizon'


def test_stop_requires_three_consecutive_tilt_samples(monkeypatch):
    x,p,snapshot,inputs,_=mock_branch(monkeypatch,angles=[46.,46.,0.,46.,46.,46.])
    trace,stop=review.forecast_cap(x,p,snapshot,0.,inputs,'voltage',{},1.25)
    assert stop == 'tilt_45deg_three_samples'
    assert len(trace) == 6
    assert trace.arm_s.iloc[-1] == pytest.approx(.05)


def test_zero_relative_height_ends_without_integrating_through_ground(monkeypatch):
    x,p,snapshot,inputs,_=mock_branch(monkeypatch,height=0.)
    trace,stop=review.forecast_cap(x,p,snapshot,0.,inputs,'voltage',{},1.25)
    assert stop == 'relative_height_zero_proxy'
    assert len(trace) == 1


def metric_trace():
    time=np.arange(151)*.01
    return pd.DataFrame(dict(arm_s=time,tracking_error_deg=0.,lateral_rate_dps=0.,
        height_m=.6,height_target_m=.6,vz=0.,target_error_m=.1,horizontal_speed_mps=.05,
        tilt_deg=2.,downstream_clipped=0,request_motor_a=.8,request_motor_b=.8,
        applied_motor_a=.8,applied_motor_b=.8,thrust_N=13.,achieved_model_force_N=12.,
        requested_torque_Nm=.01,postclip_target_torque_Nm=.01))


def test_descent_arrest_is_not_full_attitude_position_recovery():
    trace=metric_trace()
    trace['vz']=np.where(trace.arm_s<.1,-.2,.01)
    trace['tracking_error_deg']=10.
    trace['lateral_rate_dps']=20.
    trace['target_error_m']=2.
    result=review.recovery_metrics(trace,'horizon',.5)
    assert result['descent_arrest_start_s'] == pytest.approx(.1)
    assert not result['full_hold_recovered']


def test_brief_hold_followed_by_departure_is_not_terminal_recovery():
    trace=metric_trace()
    trace.loc[trace.arm_s>1.1,['tracking_error_deg','target_error_m']]=[10.,2.]
    result=review.recovery_metrics(trace,'horizon',.5)
    assert result['full_hold_settle_start_s'] is not None
    assert not result['full_hold_recovered']
