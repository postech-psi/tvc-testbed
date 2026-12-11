"""Replay charts retain recorded values and the selected flight's ARM clock."""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools/analysis'))
import video_trace as module


def test_decimation_preserves_real_rows_extrema_and_missing_observations():
    time = np.arange(20000) * .01
    values = np.sin(time)
    values[1234] = 99.
    values[4567] = -80.
    values[8000:8010] = np.nan
    result = module.observed_payload('fixture', {'time': time, 'tilt_deg': values})
    selected = np.rint(np.asarray(result['time_s']) / .01).astype(int)
    observed = result['signals']['tilt_deg']['values']
    assert len(selected) <= module.MAX_POINTS
    assert np.array_equal(observed, values[selected], equal_nan=True)
    assert np.nanmax(observed) == 99.
    assert np.nanmin(observed) == -80.
    assert np.isnan(observed).any()
    assert result['time_s'][0] == time[0]
    assert result['time_s'][-1] == time[-1]
    clean = module.finite_json(result)
    assert None in clean['signals']['tilt_deg']['values']
    json.dumps(clean, allow_nan=False)


def test_quiet_dense_source_does_not_become_false_gaps_and_true_gap_stays():
    dense = np.arange(20000) * .01
    dense_signal = np.full(len(dense), 3.)
    result = module.observed_payload('quiet', dict(time=dense, tilt_deg=dense_signal))
    assert len(result['time_s']) <= module.MAX_POINTS
    assert np.diff(result['time_s']).max() < .5
    assert np.isin(result['time_s'], dense).all()
    assert np.all(result['signals']['tilt_deg']['values'] == 3.)

    # Actual source silence of one second must survive unchanged in the output.
    time = dense.copy()
    time[10000:] += 1.
    result = module.observed_payload('gapped', dict(time=time, tilt_deg=dense_signal))
    gaps = np.flatnonzero(np.diff(result['time_s']) > .5)
    assert len(gaps) == 1
    assert result['time_s'][gaps[0]] == time[9999]
    assert result['time_s'][gaps[0] + 1] == time[10000]
    assert len(result['time_s']) <= module.MAX_POINTS


def test_repeated_arms_use_cached_selected_origin_in_original_csv(tmp_path, monkeypatch):
    monkeypatch.setattr(module, 'ROOT', tmp_path)
    path = tmp_path / 'logs/pi/repeated/controller.csv'
    path.parent.mkdir(parents=True)
    path.write_text('t_s,armed,tilt_deg\n' + '\n'.join(
        f'{i},{int(i in (2,3,7,8))},{i * 2}' for i in range(11)) + '\n', encoding='utf-8', newline='\n')
    cached = {'t_s': np.array([6., 7., 8., 9.]), 'time': np.array([-1., 0., 1., 2.])}
    origin = module.cached_arm_origin(cached)
    result = module.raw_csv_trace('U117', 'logs/pi/repeated/controller.csv', origin)
    assert origin == 7.
    assert list(result['time_s']) == list(np.arange(11) - 7.)
    assert result['signals']['tilt_deg']['values'][7] == 14.
    assert 'height_m' not in result['signals']
    with pytest.raises(ValueError, match='absent'):
        module.raw_csv_trace('U117', 'logs/pi/repeated/controller.csv', 6.)
    export = tmp_path / 'selected.csv'
    export.write_text('t_s,time_from_arm_s\n6,-1\n7,0\n8,1\n', encoding='utf-8', newline='\n')
    assert module.export_arm_origin('selected.csv') == origin


def test_video_span_keeps_camera_union_and_does_not_extend_source_data():
    records = [dict(run='R8b', duration_s=6., sync=dict(offset_s=-3.)),
               dict(run='R8b', duration_s=9., sync=dict(offset_s=2.))]
    bounds = module.video_span(records, 'R8b')
    assert bounds == [-3., 11.]
    log = dict(time=np.arange(-2., 8.), tilt_deg=np.arange(10.))
    result = module.observed_payload('R8b', log, bounds=bounds)
    assert list(result['time_s']) == list(log['time'])
    assert list(result['signals']['tilt_deg']['values']) == list(log['tilt_deg'])
    assert result['source_coverage_s'] == [-2., 7.]
    assert result['requested_video_span_s'] == [-3., 11.]


def test_unreviewed_camera_clock_does_not_block_library_build(tmp_path, monkeypatch):
    monkeypatch.setattr(module, 'ROOT', tmp_path)
    records = [dict(run='U999', duration_s=4., sync=None),
               dict(run='U998', duration_s=4.)]
    assert module.video_span(records, 'U999') is None
    assert module.video_span(records, 'U998') is None
    manifest = module.prepare_traces(records)
    assert manifest['run_count'] == 0
    assert manifest['runs'] == {}


def test_derived_observations_exclude_model_outputs_and_synthetic_states():
    log = dict(time=np.arange(3.), tilt_deg=np.array([1., 2., 3.]),
               gimbal_inner_deg=np.array([2., 3., 4.]), battery_V=np.array([12., 11., 10.]),
               thrust_N=np.ones(3), tau_p_Nm=np.ones(3), phase=np.ones(3),
               offboard=np.ones(3), armed=np.ones(3))
    result = module.observed_payload('U115', log, derived=True)
    assert set(result['signals']) == {'tilt_deg', 'gimbal_inner_deg', 'battery_V'}
    assert 'reconstructed' in result['signals']['gimbal_inner_deg']['label']
    assert list(result['signals']['battery_V']['values']) == [12., 11., 10.]


def test_inconsistent_origin_and_nonmonotonic_time_are_rejected():
    with pytest.raises(ValueError, match='consistent ARM'):
        module.cached_arm_origin(dict(t_s=np.array([1., 2.]), time=np.array([0., 0.])))
    with pytest.raises(ValueError, match='strictly increasing'):
        module.observed_payload('fixture', dict(time=np.array([0., 0., 1.]), tilt_deg=np.ones(3)))
