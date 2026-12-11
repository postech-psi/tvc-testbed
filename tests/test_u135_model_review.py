"""Historical U135 replay and causal frozen cross-flight forecast checks."""
import importlib.util
import json
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np
import pandas as pd
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools/analysis'))
needed=['out/u135_review/navigation/aligned_navigation.csv',
        'out/u135_review/events/initial_conditions.json',
        'out/u139_model_review/propulsion/voltage_model.py',
        'logs/bench/20261106_gps_hold_field_update/payload.tgz']
if not all((ROOT/p).is_file() for p in needed):
    pytest.skip('Ignored U135 flight/source artifacts are absent',allow_module_level=True)
spec=importlib.util.spec_from_file_location('u135_model_review_tested',ROOT/'tools/analysis/u135_model_review.py')
review=importlib.util.module_from_spec(spec)
spec.loader.exec_module(review)


@pytest.fixture(scope='module')
def branch(tmp_path_factory):
    with patch.object(review,'OUT',tmp_path_factory.mktemp('u135_archived')):
        d,x,p,ctrl,vehicle,provenance=review.dataset()
    a=int(np.argmin(abs(d.arm_s.to_numpy()-45.2521)))
    b=int(np.searchsorted(d.arm_s,45.55,side='right')-1)
    d,x=d.iloc[:b+1].copy(),x[:b+1].copy()
    snapshots,delay,summary,replay,hidden=review.prepare(d,x,p,ctrl,vehicle,{a})
    return dict(d=d,x=x,p=p,ctrl=ctrl,provenance=provenance,a=a,b=b,
        snap=snapshots[a],delay=delay,summary=summary,replay=replay,hidden=hidden,
        bias=review.transferred_bias())


def predict(branch,mode='closed_loop',d=None,x=None):
    return review.forecast(branch['d'] if d is None else d,
        branch['x'] if x is None else x,branch['p'],branch['snap'],branch['delay'],
        branch['a'],branch['b'],'voltage_bias',branch['bias'],mode=mode)


def test_archived_control_law_and_recorded_gains_are_used_with_prefix_replay(branch):
    ctrl=branch['ctrl'];settings=ctrl.position_hold.settings
    assert settings.kp_pos==.025 and settings.kd_pos==.05 and settings.max_tilt_deg==3.
    assert not hasattr(settings,'ki_velocity')
    assert not hasattr(ctrl.position_hold,'integral_xy')
    assert ctrl.controller.attitude.integral_limit_rad_s2==(2.,2.)
    assert branch['d'].position_test_active.eq(0).all()
    assert branch['provenance']['position.py']['sha256']=='5350e54e523789e759601533add973b1f59c3ff46d674518fbc468f0660493bb'
    assert branch['provenance']['flight.py']['sha256']=='032a7080bc0c3a70d99dca51b20f8cec3a29e4ebcd7eded2e8188e92f20f422f'
    # This verifies command-history reconstruction conditioned on recorded
    # pre-origin targets, not independently observed gimbal angles.
    assert branch['summary']['reviewed']['inner_error_deg']<.002
    assert branch['summary']['reviewed']['outer_error_deg']<.002
    assert branch['summary']['reviewed']['thrust_error_N']<.002


def test_fixed_u139_force_transport_preserves_common_ned_force_and_body_moment():
    evidence=json.loads(review.NAV_EVIDENCE.read_text(encoding='utf-8'))
    older=json.loads((ROOT/'out/u139_hold_review/navigation/evidence.json').read_text(encoding='utf-8'))
    r135=np.array(evidence['frame']['NED_to_project_row_vector_matrix'])
    r139=np.array(older['NED_to_project_row_vector_rotation'])
    bias=review.transferred_bias()
    original=np.array(bias['original_U139']['force_world_N'])
    converted=np.array(bias['force_world_N'])
    np.testing.assert_allclose(converted[:2]@r135.T,original[:2]@r139.T,rtol=0,atol=1e-12)
    assert converted[2]==original[2]
    assert bias['moment_body_Nm']==bias['original_U139']['moment_body_Nm']
    assert np.linalg.norm(converted)==pytest.approx(np.linalg.norm(original))


def test_all_seven_events_are_accounted_for_and_target_change_censors_future():
    definitions=json.loads(review.EVENTS.read_text(encoding='utf-8'))['event_definitions']
    assert len(definitions)==7
    assert sum(bool(e['closed_loop_eligible']) for e in definitions)==4
    assert all(e['input_conditioned_eligible'] for e in definitions)
    assert all(e['end_censor_reason'] and e['notes'] for e in definitions)
    d=pd.DataFrame(dict(arm_s=np.arange(6)*.1,altitude_hold_target_m=[.6,.6,.6,1.,1.,1.],
        altitude_hold_enabled=1,position_hold_enabled=1,offboard=1,armed=1,phase=3))
    e=dict(id='test',candidate_native_arm_s=[0.],end=.5,end_censor_reason='Window limit',closed_loop_eligible=True)
    job=review.jobs(d,[e])[0]
    assert job['a']==0 and job['b']==2
    assert 'altitude_hold_target_m' in job['censor_reason']
    assert job['end_arm_s']==pytest.approx(.2)


@pytest.mark.parametrize('mode',['closed_loop','input_conditioned'])
def test_all_thirteen_initial_state_components_are_measured_and_preserved(branch,mode):
    frame=predict(branch,mode)
    np.testing.assert_array_equal(frame.iloc[0][review.STATE_COLUMNS].to_numpy(float),branch['x'][branch['a']])
    assert frame.attrs['stop_reason']=='window_end'


@pytest.mark.parametrize('mode',['closed_loop','input_conditioned'])
def test_future_physical_states_targets_flags_and_unallowed_outputs_cannot_drive_forecast(branch,mode):
    expected=predict(branch,mode)
    d=branch['d'].copy(deep=True)
    columns=['x_m','y_m','z_m','nav_x_m','nav_y_m','nav_vx_mps','nav_vy_mps',
        'pitch_deg','yaw_deg','roll_deg','rate_x_dps','rate_y_dps','rate_z_dps',
        'height_m','climb_mps','err_x_deg','err_y_deg','err_z_deg',
        'reconstructed_pitch_target_deg','reconstructed_yaw_target_deg',
        'position_target_x_m','position_target_y_m','position_reference_x_m','position_reference_y_m',
        'height_target_m','altitude_hold_target_m','armed','offboard','phase',
        'position_hold_enabled','altitude_hold_enabled','altitude_hold_active']
    if mode=='closed_loop':
        columns+=['motor_a','motor_b','gimbal_inner_deg','gimbal_outer_deg','thrust_N','tau_p_Nm','sat_gimbal','sat_thrust']
    d.loc[d.index[branch['a']+1:],columns]=12345.
    x=branch['x'].copy();x[branch['a']+1:]=np.nan
    actual=predict(branch,mode,d,x)
    np.testing.assert_array_equal(actual.to_numpy(),expected.to_numpy())
    assert actual.attrs==expected.attrs


def test_input_conditioned_forecast_uses_only_its_explicit_additional_commands(branch):
    baseline=predict(branch,'input_conditioned')
    d=branch['d'].copy(deep=True)
    d.loc[d.index[branch['a']+1:],['motor_a','motor_b']]=.1
    changed=predict(branch,'input_conditioned',d=d)
    assert not np.array_equal(changed[['z','vz']].to_numpy(),baseline[['z','vz']].to_numpy())
    closed=predict(branch,'closed_loop')
    unchanged=predict(branch,'closed_loop',d=d)
    np.testing.assert_array_equal(unchanged.to_numpy(),closed.to_numpy())
