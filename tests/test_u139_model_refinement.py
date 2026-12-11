"""Frozen-split and causal checks for the offline U139 model refinement."""
import copy
import importlib.util
import json
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np
import pandas as pd
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/analysis'))
PROTOCOL = ROOT / 'out/u139_model_refinement/protocol.json'
if not PROTOCOL.is_file() or not all(
        (ROOT / 'out/u139_model_review/propulsion' / name).is_file()
        for name in ('voltage_model.py', 'voltage_grid.json')):
    pytest.skip('Ignored local U139 analysis artifacts are absent', allow_module_level=True)
spec = importlib.util.spec_from_file_location(
    'u139_model_refinement_tested', ROOT / 'tools/analysis/u139_model_refinement.py')
review = importlib.util.module_from_spec(spec)
spec.loader.exec_module(review)
protocol = json.loads(PROTOCOL.read_text(encoding='utf-8'))
STATES = ['x','y','z','vx','vy','vz','qw','qx','qy','qz','wx','wy','wz']


def training_rows():
    rows = []
    for c in protocol['family']['grid']:
        # The two candidate objectives tie after regularization. Lower c wins.
        normalized = .5-.02*(c/1.2)**2 if c in (.1,.2) else 1.
        for trial in review.plan_trials(protocol,'train'):
            rows.append(dict(trial,coefficient=c,stop_reason='window_end',
                horizontal_velocity_vector_rmse_mps=.25*normalized,
                xy_rmse_m=.5*normalized,pointing_rmse_deg=2.*normalized,
                height_rmse_m=.1*normalized))
    return pd.DataFrame(rows)


def test_selection_uses_only_complete_predeclared_training_grid_and_lower_tie():
    train = training_rows()
    baseline = review.select_candidate(train,protocol)
    assert baseline['selected_coefficient'] == .1
    assert baseline['selected_objective'] == pytest.approx(.5)
    future = train.copy()
    future['split'] = 'evaluation'
    future['event'] = 'push_3_strong'
    future['coefficient'] = 99.
    future[['xy_rmse_m','height_rmse_m','pointing_rmse_deg',
            'horizontal_velocity_vector_rmse_mps']] = -1e9
    changed = review.select_candidate(pd.concat([train,future],ignore_index=True),protocol)
    assert changed == baseline
    assert {r['coefficient'] for r in changed['grid_scores']} == set(protocol['family']['grid'])


@pytest.mark.parametrize('corruption',['missing','duplicate','outside_grid'])
def test_incomplete_or_extra_training_candidates_are_rejected(corruption):
    rows = training_rows()
    if corruption == 'missing':
        rows = rows.iloc[1:]
    elif corruption == 'duplicate':
        rows = pd.concat([rows,rows.iloc[:1]],ignore_index=True)
    else:
        rows.loc[rows.coefficient.eq(1.2),'coefficient'] = 1.5
    with pytest.raises(ValueError):
        review.select_candidate(rows,protocol)


def test_effective_drag_opposes_relative_velocity_and_preserves_other_loads(tmp_path):
    force,moment,anchor = [.4,-.6,.2],[.01,-.03,.005],[.02,-.01]
    model = review.VelocityDampedLoad(force,moment,.4,anchor)
    velocity = [1.2,-.5,9.]
    applied,torque = model.wrench(0.,[0.,0.,1.],velocity,np.eye(3),[0.,0.,0.])
    relative = np.array(velocity[:2])-anchor
    np.testing.assert_allclose(np.array(applied[:2])-force[:2],-.4*relative)
    assert np.dot(np.array(applied[:2])-force[:2],relative) <= 0.
    assert applied[2] == force[2]
    assert torque == tuple(moment)
    assert model.wrench(0.,None,[*anchor,9.],None,None)[0] == tuple(force)
    saved = tmp_path/'candidate.json'
    saved.write_text(json.dumps(dict(baseline_residual=dict(force_world_N=force,moment_body_Nm=moment),
        c_horizontal_Ns_per_m=.4,anchor_velocity_world_xy_mps=anchor)),encoding='utf-8')
    loaded = review.VelocityDampedLoad.from_json(saved)
    assert loaded.wrench(0.,None,velocity,None,None) == (applied,torque)
    with pytest.raises(ValueError):
        review.VelocityDampedLoad(force,moment,-.1,anchor)


@pytest.fixture(scope='module')
def branch(tmp_path_factory):
    base = review.base
    if not (base.RUN/'controller.csv').is_file() or not base.NAV.is_file():
        pytest.skip('Ignored native U139 data are absent')
    d,x,p,controller,vehicle = base.dataset()
    a = int(np.argmin(abs(d.arm_s.to_numpy()-80.2521)))
    b = int(np.searchsorted(d.arm_s,80.55,side='right')-1)
    d,x = d.iloc[:b+1].copy(),x[:b+1].copy()
    with patch.object(base,'OUT',tmp_path_factory.mktemp('u139_refinement')), \
            patch.object(base,'output',lambda *_: None):
        snapshots,delay,bias,_ = base.prepare(d,x,p,controller,vehicle,{a})
    quiet = d[d.arm_s.ge(75.)&d.arm_s.lt(78.)]
    anchor = quiet[['nav_vx_mps','nav_vy_mps']].mean().to_numpy()
    return dict(d=d,x=x,p=p,a=a,b=b,snap=snapshots[a],delay=delay,bias=bias,anchor=anchor)


def predict(branch,c=.4,mode='closed_loop',d=None,x=None):
    return review.forecast(branch['d'] if d is None else d,branch['x'] if x is None else x,
        branch['p'],branch['snap'],branch['delay'],branch['a'],branch['b'],mode,
        branch['bias'],c,branch['anchor'])


@pytest.mark.parametrize('mode',['closed_loop','input_conditioned'])
def test_zero_coefficient_is_exact_existing_baseline_and_preserves_all_initial_state(branch,mode):
    actual,stop = predict(branch,c=0.,mode=mode)
    old = review.base.forecast(branch['d'],branch['x'],branch['p'],branch['snap'],
        branch['delay'],branch['a'],branch['b'],'voltage_bias',branch['bias'],mode=mode)
    np.testing.assert_array_equal(actual[STATES].to_numpy(),old[STATES].to_numpy())
    np.testing.assert_array_equal(actual.iloc[0][STATES].to_numpy(float),branch['x'][branch['a']])
    assert stop == 'window_end'


@pytest.mark.parametrize('mode',['closed_loop','input_conditioned'])
def test_forecast_does_not_read_future_measured_state_or_unallowed_commands(branch,mode):
    expected,expected_stop = predict(branch,mode=mode)
    d = branch['d'].copy(deep=True)
    columns = ['x_m','y_m','z_m','nav_x_m','nav_y_m','nav_vx_mps','nav_vy_mps',
        'pitch_deg','yaw_deg','roll_deg','rate_x_dps','rate_y_dps','rate_z_dps',
        'height_m','climb_mps','err_x_deg','err_y_deg','err_z_deg',
        'reconstructed_pitch_target_deg','reconstructed_yaw_target_deg',
        'position_target_x_m','position_target_y_m','altitude_hold_target_m',
        'armed','offboard','position_hold_enabled','altitude_hold_enabled']
    if mode == 'closed_loop':
        columns += ['motor_a','motor_b','gimbal_inner_deg','gimbal_outer_deg',
                    'thrust_N','tau_p_Nm','sat_gimbal','sat_thrust']
    d.loc[d.index[branch['a']+1:],columns] = 12345.
    x = branch['x'].copy();x[branch['a']+1:] = np.nan
    actual,actual_stop = predict(branch,mode=mode,d=d,x=x)
    np.testing.assert_array_equal(actual.to_numpy(),expected.to_numpy())
    assert actual_stop == expected_stop


def test_acceptance_weights_events_equally_and_checks_negative_control():
    rows = []
    for split in ['evaluation','negative']:
        for trial in review.plan_trials(protocol,split):
            baseline = 1. if trial['event']=='push_2' else 3.
            candidate = .49 if trial['event']=='push_2' else 3.10
            if split == 'negative':baseline=candidate=.1
            for variant,horizontal in [('baseline',baseline),('candidate',candidate)]:
                rows.append(dict(trial,variant=variant,xy_rmse_m=horizontal,
                    horizontal_velocity_vector_rmse_mps=horizontal,pointing_rmse_deg=1.,
                    height_rmse_m=.02,lateral_rate_vector_rmse_dps=3.,duration_s=1.))
    data = pd.DataFrame(rows)
    result = review.acceptance(data,protocol)
    assert result['accepted']
    means = {r['variant']:r for r in result['heldout_equal_event_means']}
    assert means['baseline']['xy_rmse_m'] == pytest.approx(2.)
    assert means['candidate']['xy_rmse_m'] == pytest.approx(1.795)
    data.loc[data.split.eq('negative')&data.variant.eq('candidate'),
             'horizontal_velocity_vector_rmse_mps'] = .14
    result = review.acceptance(data,protocol)
    assert not result['accepted']
    assert any(not r['passed'] and r['check']=='negative_horizontal_velocity_vector_rmse_mps'
               for r in result['checks'])
