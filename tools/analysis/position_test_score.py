"""Score every attempted 2 m reference test in a Pi controller CSV.

Optional external CSV columns t_s,x_m,y_m must already be synchronized and
expressed in the same world frame as the recorded reference.
"""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/tvc_control'))
from tvc_control.config import load_flight
from tvc_control.control.motion import FEEDFORWARD_PATTERNS, FLIGHT_TEST_PATTERNS, MotionTest
from tvc_control.control.position import PositionHoldSettings

PATTERNS = ('forward_2m', 'right_2m', *FEEDFORWARD_PATTERNS)
CODE_TO_PATTERN = {FLIGHT_TEST_PATTERNS.index(pattern): pattern for pattern in PATTERNS}


def read_csv(file):
    with file.open(newline='', encoding='utf-8') as record:
        rows = csv.DictReader(line for line in record if not line.startswith('#'))
        # Abrupt loss of Pi power can leave one partially written trailing record.
        return [row for row in rows if None not in row and None not in row.values()]


def series(rows, *columns):
    def read(row, key):
        try:
            return float(row.get(key, 'nan'))
        except (ValueError, TypeError):
            return np.nan
    return np.asarray([[read(row, key) for key in columns] for row in rows])


def reference(pattern, settings):
    motion = MotionTest(settings)
    motion.start(pattern, (0., 0.))
    points = [(0., 0.)]
    dt = min(0.005, settings.max_sample_gap_s)
    while motion.active:
        points.append(motion.update(None, None, dt, True))
    times = np.arange(len(points)) * dt
    return times, np.asarray(points)


def attempts(rows):
    i = 0
    while i < len(rows):
        row = rows[i]
        code = int(row['position_test_pattern'])
        if row['position_test_active'] != '1' or code not in CODE_TO_PATTERN:
            i += 1
            continue
        start = i
        while (i < len(rows) and int(rows[i]['position_test_pattern']) == code
               and rows[i]['position_test_active'] == '1'):
            i += 1
        end = i
        while (i < len(rows) and int(rows[i]['position_test_pattern']) == code
               and rows[i]['position_test_active'] == '0'):
            if float(rows[i]['t_s']) > float(rows[end]['t_s']) + 6.0:
                break
            i += 1
        yield CODE_TO_PATTERN[code], rows[start:end], rows[end:i]


def independent_pose(file):
    data = series(read_csv(file), 't_s', 'x_m', 'y_m')
    if len(data) < 2 or not np.isfinite(data).all() or not (np.diff(data[:, 0]) > 0).all():
        raise ValueError('External pose needs finite, strictly increasing t_s,x_m,y_m samples')
    return data


def measured_xy(rows, times, external):
    if external is None:
        return (series(rows, 'position_target_x_m', 'position_target_y_m')
                + series(rows, 'position_error_x_m', 'position_error_y_m'))
    clock = external[:, 0]
    upper = np.searchsorted(clock, times)
    bracket = np.clip(upper, 1, len(clock) - 1)
    inside = (times >= clock[0]) & (times <= clock[-1])
    covered = inside & ((clock[bracket] - clock[bracket - 1]) <= 0.10)
    xy = np.array([np.interp(times, clock, external[:, i]) for i in (1, 2)]).T
    xy[~covered] = np.nan
    return xy


def metrics(t, error, axis):
    if len(t) < 2 or not np.isfinite(t).all() or not np.isfinite(error).all():
        return None
    dt = np.diff(t)
    if (dt <= 0).any() or dt.max() > 0.10:
        return None
    total = np.linalg.norm(error, axis=1)
    return {'window_s': float(t[-1] - t[0]), 'samples': len(t),
            'xy_rms_m': float(np.sqrt(np.trapezoid(total ** 2, t) / (t[-1] - t[0]))),
            'cross_rms_m': float(np.sqrt(np.trapezoid(error[:, 1 - axis] ** 2, t) / (t[-1] - t[0]))),
            'xy_p95_m': float(np.percentile(total, 95)), 'xy_peak_m': float(total.max())}


def score(pattern, during, after, settings, external):
    first = during[0]
    origin = np.asarray((float(first['test_origin_x_m']), float(first['test_origin_y_m'])))
    start = float(first['t_s']) - float(first['test_path_elapsed_s'])
    if not np.isfinite(origin).all() or not np.isfinite(start):
        return {'pattern': pattern, 'completed': False, 'reason': 'reference origin or time unavailable'}
    completed = bool(after and after[0]['position_test_state'] == '3'
                     and after[0]['armed'] == '1' and after[0]['offboard'] == '1')
    completed_at = float(after[0]['t_s']) if completed else None
    grid, offsets = reference(pattern, settings)
    axis = 0 if pattern.startswith('forward') else 1
    sample_rows = during + after[:1] if completed else during
    t = series(sample_rows, 't_s')[:, 0]
    xy = measured_xy(sample_rows, t, external)
    target = series(sample_rows, 'position_target_x_m', 'position_target_y_m')
    clock_target = origin + np.array([np.interp(t - start, grid, offsets[:, i]) for i in (0, 1)]).T
    primary = t - start <= grid[-1] + 0.015
    observed_post = []
    if completed:
        for row in after:
            if row['armed'] != '1' or row['offboard'] != '1' or row['position_hold_enabled'] != '1':
                break
            observed_post.append(row)
    post_t = series(observed_post, 't_s').reshape(-1)
    post = metrics(post_t, measured_xy(observed_post, post_t, external).reshape(-1, 2) - origin, axis)
    primary_coverage = bool(len(t) and t[-1] - start >= grid[-1] - .03)
    return {'pattern': pattern, 'controller': first.get('controller'), 'gains': first.get('gains'),
            'reference_start_s': start, 'completed': completed, 'reference_completed_at_s': completed_at,
            'intended_duration_s': float(grid[-1]), 'planned_window_complete': primary_coverage,
            'nominal_time_error': metrics(t[primary], (xy - clock_target)[primary], axis)
            if primary_coverage else None,
            'applied_reference_error': metrics(t, xy - target, axis),
            'post_hold_error': post, 'post_hold_full_6s': bool(post and post['window_s'] >= 5.95),
            'saturation_samples': sum(any(row.get(column) == '1' for column in
                                         ('sat_gimbal', 'sat_thrust', 'sat_roll')) for row in during)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('controller', type=Path)
    parser.add_argument('--external', type=Path, help='independent synchronized t_s,x_m,y_m CSV')
    parser.add_argument('--flight-config', type=Path, help='defaults to the run snapshot settings/flight.yaml')
    args = parser.parse_args()
    rows = read_csv(args.controller)
    if not rows or 'test_origin_x_m' not in rows[0]:
        parser.error('the controller CSV does not contain this build’s experiment reference columns')
    config = args.flight_config or args.controller.parent / 'settings/flight.yaml'
    settings = PositionHoldSettings(**load_flight(config)['navigation'])
    external = independent_pose(args.external) if args.external else None
    output = {'position_source': 'independent pose' if args.external else 'PX4 position estimate',
              'attempts': [score(*trial, settings, external) for trial in attempts(rows)]}
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
