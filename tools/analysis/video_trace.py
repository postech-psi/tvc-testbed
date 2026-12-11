"""Publish recorded experiment traces for the date-organized video library.

This reads existing observations and archived CSVs only. It never executes a
model forecast, changes a camera offset, or fills a missing observation interval.
"""
from __future__ import annotations

import hashlib
import csv
import json
import math
from pathlib import Path
import pickle

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
MAX_POINTS = 5000

# These names are recorded controller columns, not calculated model outputs.
SIGNALS = {
    'pitch_deg': ('Pitch estimate', 'deg'),
    'yaw_deg': ('Yaw estimate', 'deg'),
    'roll_deg': ('Axial heading', 'deg'),
    'tilt_deg': ('Absolute tilt', 'deg'),
    'err_x_deg': ('X attitude error', 'deg'),
    'err_y_deg': ('Y attitude error', 'deg'),
    'rate_x_dps': ('X body rate', 'deg/s'),
    'rate_y_dps': ('Y body rate', 'deg/s'),
    'rate_z_dps': ('Axial body rate', 'deg/s'),
    'rate_target_x_dps': ('X rate target', 'deg/s'),
    'rate_target_y_dps': ('Y rate target', 'deg/s'),
    'gimbal_inner_deg': ('Inner gimbal command', 'deg'),
    'gimbal_outer_deg': ('Outer gimbal command', 'deg'),
    'motor_a': ('Motor A command', 'normalized'),
    'motor_b': ('Motor B command', 'normalized'),
    'thrust_N': ('Requested thrust', 'N'),
    'height_m': ('Relative height estimate', 'm'),
    'height_target_m': ('Applied height target', 'm'),
    'altitude_hold_target_m': ('Altitude hold target', 'm'),
    'climb_mps': ('Estimated climb', 'm/s'),
    'throttle': ('Throttle input', 'normalized'),
    'stick_right': ('Right stick', 'normalized'),
    'stick_forward': ('Forward stick', 'normalized'),
    'battery_V': ('Battery voltage', 'V'),
    'battery_A': ('Battery current', 'A'),
    'armed': ('Armed', 'state'),
    'sat_gimbal': ('Gimbal allocation limit', 'state'),
    'sat_thrust': ('Thrust allocation limit', 'state'),
    'x_m': ('Horizontal X estimate', 'm'),
    'y_m': ('Horizontal Y estimate', 'm'),
    'position_error_x_m': ('Horizontal X error', 'm'),
    'position_error_y_m': ('Horizontal Y error', 'm'),
    'position_target_x_m': ('Horizontal X target', 'm'),
    'position_target_y_m': ('Horizontal Y target', 'm'),
    'position_hold_enabled': ('GPS hold selected', 'state'),
    'position_hold_state': ('GPS hold state', 'state'),
    'altitude_hold_enabled': ('Altitude hold selected', 'state'),
    'altitude_hold_active': ('Altitude correction active', 'state'),
    'position_test_active': ('Position test active', 'state'),
}
GROUPS = [
    ('attitude', '자세 · 기울기', ['pitch_deg', 'yaw_deg', 'tilt_deg']),
    ('rates', '각속도 · 목표', ['rate_x_dps', 'rate_target_x_dps', 'rate_y_dps', 'rate_target_y_dps', 'rate_z_dps']),
    ('error', '자세 추종 오차', ['err_x_deg', 'err_y_deg']),
    ('gimbal', '짐벌 명령 · 실제 링각 아님', ['gimbal_inner_deg', 'gimbal_outer_deg']),
    ('motor', '모터 명령', ['motor_a', 'motor_b']),
    ('thrust', '요청 추력', ['thrust_N']),
    ('height', '상대 높이 · 목표', ['height_m', 'height_target_m', 'altitude_hold_target_m']),
    ('climb', '상승 속도', ['climb_mps']),
    ('rc', '조종기 입력', ['throttle', 'stick_right', 'stick_forward']),
    ('battery', '배터리 전압', ['battery_V']),
    ('current', '배터리 전류', ['battery_A']),
    ('heading', '추력축 방향', ['roll_deg']),
    ('position', '수평 위치 · 목표', ['x_m', 'position_target_x_m', 'y_m', 'position_target_y_m']),
    ('position_error', '수평 위치 오차', ['position_error_x_m', 'position_error_y_m']),
    ('hold', 'GPS · ALT HOLD · TEST 상태', ['position_hold_enabled', 'position_hold_state',
                                         'altitude_hold_enabled', 'altitude_hold_active', 'position_test_active']),
    ('states', '무장 · 명령 한계', ['armed', 'sat_gimbal', 'sat_thrust']),
]
DERIVED_OBSERVATIONS = {
    'pitch_deg', 'yaw_deg', 'roll_deg', 'tilt_deg',
    'rate_x_dps', 'rate_y_dps', 'rate_z_dps',
    'gimbal_inner_deg', 'gimbal_outer_deg', 'motor_a', 'motor_b',
    'throttle', 'stick_right', 'stick_forward', 'battery_V',
}


def safe_path(relative):
    path = ROOT / relative
    if not path.resolve().is_relative_to(ROOT.resolve()):
        raise ValueError(f'Outside repository: {relative}')
    for item in (path, *path.parents):
        if item == ROOT.parent:
            break
        if item.is_symlink() or item.is_junction():
            raise ValueError(f'Linked path: {relative}')
    return path


def read_json(relative):
    return json.loads(safe_path(relative).read_text(encoding='utf-8'))


def digest(relative):
    with safe_path(relative).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def finite_json(value):
    if isinstance(value, np.ndarray):
        return finite_json(value.tolist())
    if isinstance(value, dict):
        return {key: finite_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite_json(item) for item in value]
    if isinstance(value, (float, np.floating)):
        return float(value) if math.isfinite(value) else None
    if isinstance(value, np.integer):
        return int(value)
    return value


def sample_indices(time, signals, limit=MAX_POINTS):
    """Keep real rows, regular time anchors, true gap edges and block extrema."""
    count = len(time)
    if count <= limit:
        return np.arange(count)
    time = np.asarray(time, dtype=float)
    # Extrema alone can leave a long interval in a quiet, densely recorded
    # section. Keep actual rows at least every ~0.2 s so chart gap detection
    # cannot confuse display decimation with missing source observations.
    regular = np.searchsorted(time, np.arange(time[0], time[-1], .2), side='left')
    gaps = np.flatnonzero(np.diff(time) > .2)
    chosen = {0, count - 1, *regular.tolist(), *gaps.tolist(), *(gaps + 1).tolist()}
    remaining = limit - len(chosen)
    # Each block contributes its ends, two extrema and one missing sample per
    # signal. This bound keeps the whole union below the requested limit.
    blocks = remaining // (3 * len(signals) + 2)
    if blocks < 1:
        raise ValueError('Trace is too long for the display budget while preserving time coverage')
    width = math.ceil(count / blocks)
    for left in range(0, count, width):
        right = min(count, left + width)
        chosen.update((left, right - 1))
        for values in signals.values():
            window = np.asarray(values[left:right], dtype=float)
            valid = np.flatnonzero(np.isfinite(window))
            if len(valid):
                chosen.add(left + int(valid[np.argmin(window[valid])]))
                chosen.add(left + int(valid[np.argmax(window[valid])]))
            missing = np.flatnonzero(~np.isfinite(window))
            if len(missing):
                chosen.add(left + int(missing[0]))
    return np.array(sorted(chosen), dtype=int)


def cached_arm_origin(log):
    """Recover the already-selected arm from cached absolute and relative time."""
    origins = np.asarray(log['t_s']) - np.asarray(log['time'])
    valid = origins[np.isfinite(origins)]
    if not len(valid) or np.ptp(valid) > .001:
        raise ValueError('Cached trace does not have one consistent ARM origin')
    return float(np.median(valid))


def observed_payload(run_id, log, origin=None, derived=False, bounds=None):
    time = np.asarray(log['time'] if origin is None else np.asarray(log['t_s']) - origin, dtype=float)
    if not len(time) or not np.all(np.isfinite(time)) or np.any(np.diff(time) <= 0):
        raise ValueError(f'{run_id}: observations need strictly increasing finite time')
    allowed = DERIVED_OBSERVATIONS if derived else set(SIGNALS)
    arrays = {key: np.asarray(log[key], dtype=float) for key in SIGNALS if key in log and key in allowed}
    if any(len(array) != len(time) for array in arrays.values()):
        raise ValueError(f'{run_id}: observation columns differ in length')
    source_coverage = [float(time[0]), float(time[-1])]
    if bounds is not None:
        left = max(0, int(np.searchsorted(time, bounds[0], side='left')) - 1)
        right = min(len(time), int(np.searchsorted(time, bounds[1], side='right')) + 1)
        time = time[left:right]
        arrays = {key: values[left:right] for key, values in arrays.items()}
    indices = sample_indices(time, arrays)
    signals = {}
    for key, array in arrays.items():
        label, unit = SIGNALS[key]
        if derived and key.startswith('gimbal_'):
            label += ' (reconstructed from recorded servo output)'
        signals[key] = dict(values=array[indices], label=label, unit=unit)
    groups = [dict(id=ident, title=title, signals=[key for key in keys if key in signals])
              for ident, title, keys in GROUPS if any(key in signals for key in keys)]
    return dict(id=run_id, time_s=time[indices], signals=signals, groups=groups,
                source_coverage_s=source_coverage, requested_video_span_s=bounds,
                events=[dict(t_s=0., label='ARM · 이 회차의 기준 시각')],
                sample_method=f'실제 관측 행의 0.2초 간격 표본·기록 공백 경계·구간별 최솟값·최댓값 보존 ({len(time)} → {len(indices)}행). 시간 보간·범위 밖 값 연장 없음.')


def raw_csv_trace(run_id, relative, origin=None, bounds=None):
    from flight_report import read
    log = read(safe_path(relative))
    if origin is None:
        armed = np.flatnonzero(log['armed'] == 1)
        if not len(armed):
            raise ValueError(f'{run_id}: CSV has no armed observations')
        origin = float(log['t_s'][armed[0]])
    elif not np.any((log['armed'] == 1) & np.isclose(log['t_s'], origin, atol=.001, rtol=0)):
        raise ValueError(f'{run_id}: selected ARM origin absent from original CSV')
    result = observed_payload(run_id, log, origin, bounds=bounds)
    result.update(source_label='Pi 원본 controller.csv', sources=dict(pi=relative),
                  notes=['이 회차의 ARM을 0초로 둔 원본 기록입니다. 로그 범위 밖에는 관측값을 표시하지 않습니다.',
                         '짐벌·모터 곡선은 출력 명령이며 실제 링각·실측 추력이 아닙니다. 상대 높이는 독립 지상고 측정이 아닙니다.'])
    return result


def export_arm_origin(relative):
    """Read the original/relative time pair from an existing reviewed export."""
    origins = []
    with safe_path(relative).open(encoding='utf-8', newline='') as stream:
        for index, row in enumerate(csv.DictReader(stream)):
            origins.append(float(row['t_s']) - float(row['time_from_arm_s']))
            if index >= 9:
                break
    if not origins or not np.all(np.isfinite(origins)) or np.ptp(origins) > .001:
        raise ValueError('Export does not identify one ARM origin')
    return float(np.median(origins))


def video_span(records, run_id):
    intervals = []
    for row in records:
        if row.get('run') != run_id:
            continue
        offset = (row.get('sync') or {}).get('offset_s', row.get('offset_s'))
        duration = row.get('duration_s')
        if offset is not None and duration is not None and math.isfinite(offset) and math.isfinite(duration):
            intervals.append((offset, offset + duration))
    return [min(item[0] for item in intervals), max(item[1] for item in intervals)] if intervals else None


def normalized_sources(sources):
    result = {}
    for key, value in sources.items():
        if not value:
            continue
        value = value.replace('\\', '/').lstrip('/')
        if key == 'pi' and not value.endswith('.csv'):
            value += '/controller.csv'
        if key == 'gs' and not value.endswith('.jsonl'):
            value += '/telemetry.jsonl'
        safe_path(value)
        result[key] = value
    return result


def prepare_traces(records):
    """Write one trace per run; camera-specific offsets remain in the catalogue."""
    from flight_evidence import RUNS
    folder = safe_path('out/video_library/traces')
    folder.mkdir(parents=True, exist_ok=True)
    requested = sorted(run_id for run_id in {row['run'] for row in records if row.get('run')}
                       if video_span(records, run_id) is not None)
    prepared = None
    manifest = dict(method='Recorded observations only; no forecasts or fitted simulation output.', runs={})
    for run_id in requested:
        inputs = []
        bounds = video_span(records, run_id)
        session_path = f'out/session_20261106/{run_id}.json'
        if safe_path(session_path).is_file():
            original = read_json(session_path)
            relative = normalized_sources(original['sources'])['pi']
            export = f'out/session_20261106/{run_id}.csv'
            result = raw_csv_trace(run_id, relative, export_arm_origin(export), bounds)
            result['notes'].append('기존 내보내기의 ARM 기준을 사용하되, ARM 전후 3초로 자르지 않고 영상 전체 범위의 원본 CSV 관측을 표시합니다.')
            inputs.extend((session_path, export, relative))
        elif run_id in RUNS:
            relative = f'logs/pi/20261010_{RUNS[run_id]}/controller.csv'
            result = raw_csv_trace(run_id, relative, bounds=bounds)
            inputs.append(relative)
        elif run_id.startswith('U') and run_id[1:].isdigit():
            if prepared is None:
                # Import only supplies class definitions for the existing cache;
                # no prepare/forecast function is executed.
                import session_model_20261104
                with safe_path('out/session_model_20261104/prepared.pkl').open('rb') as stream:
                    prepared = pickle.load(stream)
            row = prepared.get(int(run_id[1:]))
            if row is None:
                raise ValueError(f'No reviewed observation source for {run_id}')
            inputs.append('out/session_model_20261104/prepared.pkl')
            if not row['derived']:
                relative = f"logs/pi/{row['name']}/controller.csv"
                # Cached relative time identifies the correct ARM even for a
                # single Pi launch containing U116, U117 and U118.
                result = raw_csv_trace(run_id, relative, cached_arm_origin(row['log']), bounds)
                inputs.append(relative)
                result['notes'].append('기존 검토 자료의 선택된 ARM 시각을 사용하고, 영상 앞뒤 관측은 같은 원본 CSV에서 복원했습니다.')
            else:
                result = observed_payload(run_id, row['log'], derived=True, bounds=bounds)
                inventory = read_json('out/todays_tests_20261104/summary.json')
                native = next(item for item in inventory['sources'] if item['id'] == int(run_id[1:]))
                ground = f"logs/ground/{session_model_20261104.GS[int(run_id[1:])]}/telemetry.jsonl"
                result.update(source_label='PX4·지상국 원본에서 복원한 관측 자료',
                              sources=normalized_sources(dict(px4=native['path'], gs=ground)),
                              notes=['Pi 원본 CSV가 이 비행을 담지 않아 기존 PX4·지상국 복원 관측을 사용합니다.',
                                     '0.01초 복원 격자는 독립 센서의 100 Hz 원본 표본률이 아닙니다. 기존 표본 유지·전압 보간·좌표 변환을 포함합니다.',
                                     '짐벌각은 기록된 서보 출력을 보정표로 환산한 명령이며 실제 링각 측정이 아닙니다.',
                                     '모델 추력·토크, 합성 phase·offboard·armed는 표시하지 않습니다. 관측 밖 구간은 비워 둡니다.'])
                inputs.extend(('out/todays_tests_20261104/summary.json', native['path'], ground))
        else:
            raise ValueError(f'Unknown reviewed run {run_id}')
        result = finite_json(result)
        result['coverage_s'] = [result['time_s'][0], result['time_s'][-1]]
        result['source_hashes'] = {relative.replace('\\', '/'): digest(relative) for relative in inputs}
        relative = f'out/video_library/traces/{run_id}.json'
        safe_path(relative).write_text(json.dumps(result, ensure_ascii=False, allow_nan=False, separators=(',', ':'))+'\n',
                                      encoding='utf-8', newline='\n')
        manifest['runs'][run_id] = dict(path=relative, sha256=digest(relative),
                                        samples=len(result['time_s']), coverage_s=result['coverage_s'],
                                        source_label=result['source_label'], source_hashes=result['source_hashes'])
    manifest['run_count'] = len(manifest['runs'])
    safe_path('out/video_library/trace_manifest.json').write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8', newline='\n')
    return manifest


if __name__ == '__main__':
    from video_catalog import build_library
    output = prepare_traces(build_library()['records'])
    print(f"Prepared {output['run_count']} recorded run traces.")
