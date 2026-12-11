"""Causal branching and numerical checks for the offline U139 forecasts.

Flight-data cases skip when the ignored local originals are absent. They do not
write to the production analysis outputs or alter a source record.
"""
import importlib.util
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/analysis'))
if not all((ROOT / 'out/u139_model_review/propulsion' / name).is_file()
           for name in ('voltage_model.py', 'voltage_grid.json')):
    pytest.skip('Ignored U139 propulsion analysis artifacts are not installed', allow_module_level=True)
spec = importlib.util.spec_from_file_location('u139_model_review_tested', ROOT / 'tools/analysis/u139_model_review.py')
review = importlib.util.module_from_spec(spec)
spec.loader.exec_module(review)


def prepare_without_publication(d, x, p, controller, vehicle, indices, directory):
    with patch.object(review, 'OUT', directory), patch.object(review, 'output', lambda *_: None):
        return review.prepare(d, x, p, controller, vehicle, indices)


@pytest.fixture(scope='module')
def branch(tmp_path_factory):
    if not (review.RUN / 'controller.csv').is_file() or not review.NAV.is_file():
        pytest.skip('U139 ignored original flight records are not installed')
    d, x, p, ctrl, vehicle = review.dataset()
    a = int(np.argmin(abs(d.arm_s.to_numpy() - 79.9926)))
    b = int(np.searchsorted(d.arm_s, 80.25, side='right') - 1)
    # Preserve all the preceding warm-up while keeping this regression bounded.
    d, x = d.iloc[:b+1].copy(), x[:b+1].copy()
    temp = tmp_path_factory.mktemp('u139_model_review')
    snaps, delay, bias, _ = prepare_without_publication(d, x, p, ctrl, vehicle, {a}, temp)
    return dict(d=d, x=x, p=p, controller=ctrl, vehicle=vehicle,
                a=a, b=b, snap=snaps[a], delay=delay, bias=bias, temp=temp)


def predict(branch, *, d=None, x=None, step=.002, mode='closed_loop'):
    return review.forecast(branch['d'] if d is None else d,
                          branch['x'] if x is None else x,
                          branch['p'], branch['snap'], branch['delay'],
                          branch['a'], branch['b'], 'voltage_bias', branch['bias'], step=step, mode=mode)


def test_initial_state_preserves_all_thirteen_measured_components(branch):
    result = predict(branch)
    names = ['x','y','z','vx','vy','vz','qw','qx','qy','qz','wx','wy','wz']
    np.testing.assert_allclose(result.iloc[0][names].to_numpy(float),
                               branch['x'][branch['a']], rtol=0, atol=1e-13)
    assert np.linalg.norm(result.iloc[0][['qw','qx','qy','qz']].to_numpy(float)) == pytest.approx(1.)
    # Units/frame: inertial velocity and body rate are separate state segments.
    source = branch['d'].iloc[branch['a']]
    assert result.wy.iloc[0] == pytest.approx(np.radians(source.rate_y_dps))
    assert result.vz.iloc[0] == pytest.approx(source.climb_mps)


def test_closed_loop_future_measurements_and_outputs_cannot_drive_forecast(branch):
    baseline = predict(branch)
    poisoned = branch['d'].copy(deep=True)
    # Future timing/RC/battery are stipulated external inputs. All measured
    # physical state, targets reconstructed from that state, actuator output,
    # and internal reported status must be irrelevant to the closed-loop branch.
    columns = ['x_m','y_m','z_m','nav_x_m','nav_y_m','nav_vx_mps','nav_vy_mps',
               'pitch_deg','yaw_deg','roll_deg','rate_x_dps','rate_y_dps','rate_z_dps',
               'height_m','climb_mps','gimbal_inner_deg','gimbal_outer_deg',
               'thrust_N','tau_p_Nm','motor_a','motor_b','position_error_x_m','position_error_y_m',
               'position_reference_x_m','position_reference_y_m','position_target_x_m','position_target_y_m',
               'height_target_m','altitude_hold_target_m','err_x_deg','err_y_deg','err_z_deg',
               'reconstructed_pitch_target_deg','reconstructed_yaw_target_deg']
    poisoned.loc[poisoned.index[branch['a']+1:], columns] = 12345.
    for column in ['armed','offboard','phase','position_hold_enabled','altitude_hold_enabled','altitude_hold_active']:
        poisoned.loc[poisoned.index[branch['a']+1:], column] = 0
    future_x = branch['x'].copy()
    future_x[branch['a']+1:] = np.nan
    actual = predict(branch, d=poisoned, x=future_x)
    np.testing.assert_array_equal(actual.to_numpy(), baseline.to_numpy())


def test_input_conditioned_mode_uses_commands_but_not_future_measured_state(branch):
    baseline = predict(branch, mode='input_conditioned')
    poisoned = branch['d'].copy(deep=True)
    measured = ['x_m','y_m','z_m','nav_x_m','nav_y_m','nav_vx_mps','nav_vy_mps',
                'pitch_deg','yaw_deg','roll_deg','rate_x_dps','rate_y_dps','rate_z_dps',
                'height_m','climb_mps','err_x_deg','err_y_deg','err_z_deg',
                'reconstructed_pitch_target_deg','reconstructed_yaw_target_deg']
    poisoned.loc[poisoned.index[branch['a']+1:], measured] = 12345.
    future_x = branch['x'].copy()
    future_x[branch['a']+1:] = np.nan
    actual = predict(branch, d=poisoned, x=future_x, mode='input_conditioned')
    np.testing.assert_array_equal(actual.to_numpy(), baseline.to_numpy())
    changed_commands = branch['d'].copy(deep=True)
    changed_commands.loc[changed_commands.index[branch['a']+1:], ['motor_a','motor_b']] = .1
    changed = predict(branch, d=changed_commands, mode='input_conditioned')
    assert not np.array_equal(changed[['z','vz']].to_numpy(), baseline[['z','vz']].to_numpy())


def test_stipulated_future_rc_input_still_changes_closed_loop_response(branch):
    baseline = predict(branch)
    changed = branch['d'].copy(deep=True)
    changed.loc[changed.index[branch['a']+2:], 'throttle'] = 0.
    actual = predict(branch, d=changed)
    assert actual.thrust_N.iloc[-1] == 0.
    assert baseline.thrust_N.iloc[-1] > 1.
    assert not np.array_equal(actual[['z','vz']].to_numpy(), baseline[['z','vz']].to_numpy())


def test_prefix_snapshot_and_quiet_bias_do_not_use_future_state(branch):
    changed_d = branch['d'].copy(deep=True)
    changed_x = branch['x'].copy()
    # Finite values let prepare finish its diagnostic replay after the snapshot.
    # The frozen prefix state and pre-first-push bias must stay identical.
    changed_x[branch['a']+1:, :6] += 10.
    changed_x[branch['a']+1:, 10:] += 1.
    changed_d.loc[changed_d.index[branch['a']+1:], ['motor_a','motor_b']] = .1
    snapshots, _, bias, _ = prepare_without_publication(
        changed_d, changed_x, branch['p'], branch['controller'], branch['vehicle'],
        {branch['a']}, branch['temp'])
    original = branch['snap']
    changed = snapshots[branch['a']]
    assert review.memory_summary(original[0], original[1]['physical'], original[2]['physical']) == \
        review.memory_summary(changed[0], changed[1]['physical'], changed[2]['physical'])
    assert bias == branch['bias']


def test_short_branch_is_stable_to_plant_step_refinement(branch):
    coarse, fine = predict(branch, step=.002), predict(branch, step=.001)
    # Check the state, not just a summary score that could hide a phase shift.
    np.testing.assert_allclose(coarse[['x','y','z','vx','vy','vz']].to_numpy(),
                               fine[['x','y','z','vx','vy','vz']].to_numpy(), rtol=0, atol=.01)
    q0 = coarse[['qw','qx','qy','qz']].to_numpy()
    q1 = fine[['qw','qx','qy','qz']].to_numpy()
    angle = np.degrees(2*np.arccos(np.clip(np.abs(np.sum(q0*q1,axis=1)),0,1)))
    assert np.max(angle) < .5


def test_voltage_correction_is_separate_from_nominal_motor_map():
    p = review.load_vehicle_params()
    motors, rings = (.85,.85), (0.,0.)
    _, nominal, _ = review.command(p, motors, rings, 10., 'physical')
    _, nominal_other_v, _ = review.command(p, motors, rings, 11., 'physical')
    _, low_v, _ = review.command(p, motors, rings, 10., 'voltage')
    _, high_v, _ = review.command(p, motors, rings, 11., 'voltage')
    assert nominal == nominal_other_v
    assert high_v-low_v == pytest.approx(review.V_SLOPE)
    assert low_v != nominal
