"""Audit recorded attitude/rate frame consistency without touching the vehicle.

    python tools/analysis/frame_audit.py

Checks raw hover ULog and the saved hover/sweep state records. Quaternion
increments estimate body angular rates; recorded gyro rates are integrated over
the same intervals. These are consistency checks on shared inertial data, not an
independent measurement of the sensor's physical azimuth relative to the rings.
"""

import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
import pandas as pd
from pyulog import ULog
from scipy.integrate import cumulative_trapezoid
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/tvc_control'))
from tvc_control.ros.px4_convert import frame_matrix, px4_heading

HOVER = ROOT / 'logs/pi/20261006_192053_hover_01c'
HOVER_ULOG = ROOT / 'logs/px4/px4_082_20261006_192106.ulg'
SWEEPS = [
    '20261006_2332_gimbal_sweep_standing/sweep_inner.csv',
    '20261006_2332_gimbal_sweep_standing/sweep_outer.csv',
    '20261006_2345_gimbal_sweep_hanging/sweep_inner.csv',
    '20261006_2345_gimbal_sweep_hanging/sweep_outer.csv',
    '20261007_0013_gimbal_sweep_hanging_outer25/sweep_outer.csv',
]
PARAMETERS = ['SENS_BOARD_ROT', 'SENS_BOARD_X_OFF', 'SENS_BOARD_Y_OFF', 'SENS_BOARD_Z_OFF']


def topic(log, name):
    return next(data.data for data in log.data_list if data.name == name and data.multi_id == 0)


def rms(values):
    return float(np.sqrt(np.mean(np.asarray(values) ** 2)))


def command_path(log, csv, csv_px4_time, px4, vehicle, motor_start):
    """Decode actuator_servos using saved maps and match exact source-state stamps.

    This checks commands received inside PX4. It does not measure PWM pulses,
    external wiring, servo motion or ring angle.
    """
    servo = topic(log, 'actuator_servos')
    stamp = servo['timestamp_sample'].astype(float) * 1e-6
    index = np.searchsorted(csv_px4_time, stamp)
    right = np.clip(index, 0, len(csv_px4_time) - 1)
    left = np.clip(index - 1, 0, len(csv_px4_time) - 1)
    nearest = np.where(np.abs(csv_px4_time[left] - stamp) < np.abs(csv_px4_time[right] - stamp),
                       left, right)
    stamp_error = csv_px4_time[nearest] - stamp
    base = ((stamp - motor_start >= 2.6) & (stamp - motor_start <= 3.7)
            & (np.abs(stamp_error) < 0.0001))
    result = dict(window_from_first_motor_s=[2.6, 3.7], matching_tolerance_us=100.0,
                  interpretation='actuator_servos command path only, not actual output pulses or physical ring motion',
                  rings={})
    expected_normalized, received_normalized = [], []
    for ring in ('inner', 'outer'):
        interface, calibration = px4['servos'][ring], vehicle['gimbal']['axes'][ring]
        control = servo[f"control[{interface['servo'] - 1}]"]
        use = base & np.isfinite(control)
        center, low, high = [interface[key] for key in ('pwm_center', 'pwm_min', 'pwm_max')]
        gain, neutral = calibration['gain_deg_per_us'], calibration['neutral_pwm']
        pwm = center + control[use] * np.where(control[use] >= 0.0, high - center, center - low)
        decoded = (pwm - neutral) * gain
        request = csv[f'gimbal_{ring}_deg'].to_numpy()[nearest[use]]
        requested_pwm = neutral + np.clip(request, calibration['min_deg'], calibration['max_deg']) / gain
        clipped_pwm = np.clip(requested_pwm, low, high)
        predicted = (clipped_pwm - neutral) * gain
        norm_expected = (clipped_pwm - center) / np.where(clipped_pwm >= center, high - center, center - low)
        expected_normalized.append(norm_expected)
        received_normalized.append(control[use])
        result['rings'][ring] = dict(n_matches=int(use.sum()),
            max_state_timestamp_residual_us=float(np.abs(stamp_error[use]).max() * 1e6),
            rms_difference_from_csv_command_deg=rms(decoded - request),
            max_difference_from_csv_command_deg=float(np.abs(decoded - request).max()),
            rms_difference_after_expected_pwm_clamp_deg=rms(decoded - predicted),
            max_difference_after_expected_pwm_clamp_deg=float(np.abs(decoded - predicted).max()),
            decoded_calibrated_pwm_range_deg=[(low - neutral) * gain, (high - neutral) * gain],
            configured_gimbal_range_deg=[calibration['min_deg'], calibration['max_deg']])
    if len(expected_normalized[0]) == len(expected_normalized[1]):
        expected = np.column_stack(expected_normalized)
        received = np.column_stack(received_normalized)
        result['normalized_command_rms_error'] = rms(received - expected)
        result['normalized_command_rms_if_channels_swapped'] = rms(received[:, ::-1] - expected)
    return result


def output_parameters(log, px4, motor_start):
    """Compare logged AUX function/PWM parameters with the archived interface map."""
    expected = {}
    for ring, aux in [('inner', 5), ('outer', 6)]:
        settings = px4['servos'][ring]
        expected[f'PWM_AUX_FUNC{aux}'] = 200 + settings['servo']
        for suffix, name in [('MIN', 'pwm_min'), ('CENT', 'pwm_center'), ('MAX', 'pwm_max')]:
            expected[f'PWM_AUX_{suffix}{aux}'] = settings[name]
    actual = {key: log.initial_parameters.get(key) for key in expected}
    result = dict(expected_from_archived_px4=expected, ulog_initial_parameters=actual,
                  all_match=actual == expected,
                  changes_during_log=[list(change) for change in log.changed_parameters if change[1] in expected],
                  function_meaning='PX4 v1.17 output functions 201/202 are Servo 1/2',
                  actuator_outputs_instances=[],
                  remaining_limit='PX4 parameter and driver-message evidence does not measure cable routing, electrical PWM pulse or physical ring motion.')
    for dataset in log.data_list:
        if dataset.name != 'actuator_outputs':
            continue
        data = dataset.data
        stamp = data['timestamp'].astype(float) * 1e-6 - motor_start
        use = (stamp >= 2.6) & (stamp <= 3.7)
        item = dict(instance=dataset.multi_id, sample_count=len(stamp),
                    valid_output_counts=np.unique(data['noutputs']).astype(int).tolist(),
                    samples_in_comparison_window=int(use.sum()))
        if np.any(use):
            item['output_index_4_range'] = [float(np.min(data['output[4]'][use])),
                                             float(np.max(data['output[4]'][use]))]
            item['output_index_5_range'] = [float(np.min(data['output[5]'][use])),
                                             float(np.max(data['output[5]'][use]))]
            item['median_logged_interval_ms'] = float(np.median(np.diff(stamp)) * 1000)
        result['actuator_outputs_instances'].append(item)
    return result


def compare(tq, rotation, tr, rates, window):
    """Compare quaternion increments with mean rate over each finite interval.

    For a body-to-world R, log(R(t).T R(t+dt))/dt is the interval body rate.
    An optional time shift is profiled to expose sensor/filter sample timing;
    it must not be interpreted as command-to-servo delay.
    """
    tq, tr, rates = np.asarray(tq), np.asarray(tr), np.asarray(rates)
    uq = np.flatnonzero(np.r_[True, np.diff(tq) > 0.0])
    tq, rotation = tq[uq], rotation[uq]
    ur = np.flatnonzero(np.r_[True, np.diff(tr) > 0.0])
    tr, rates = tr[ur], rates[ur]
    dt = np.diff(tq)
    qrate = (rotation[:-1].inv() * rotation[1:]).as_rotvec() / dt[:, None]
    t0, t1 = tq[:-1], tq[1:]
    use = ((t0 >= max(window[0], tr[0] + 0.031))
           & (t1 <= min(window[1], tr[-1] - 0.031))
           & (dt > 0.0) & (dt < 3.0 * np.median(dt)))
    t0, t1, qrate = t0[use], t1[use], qrate[use]
    integrated = cumulative_trapezoid(rates, tr, axis=0, initial=0.0)

    def averaged(shift):
        return np.column_stack([(np.interp(t1 - shift, tr, integrated[:, axis])
                                 - np.interp(t0 - shift, tr, integrated[:, axis])) / (t1 - t0)
                                for axis in range(3)])

    def metrics(shift):
        recorded = averaged(shift)
        delta = qrate - recorded
        cross = np.sum(recorded[:, 0] * qrate[:, 1] - recorded[:, 1] * qrate[:, 0])
        dot = np.sum(recorded[:, :2] * qrate[:, :2])
        fitted_yaw = math.atan2(float(cross), float(dot))
        fit_rotation = Rotation.from_euler('z', fitted_yaw)
        wrong_rotation = Rotation.from_euler('z', 30.0, degrees=True)
        return dict(rate_sample_shift_ms=float(shift * 1000.0),
                    rms_error_dps=np.degrees(np.sqrt(np.mean(delta ** 2, axis=0))).tolist(),
                    lateral_rms_error_dps=math.degrees(rms(delta[:, :2])),
                    fitted_rate_yaw_correction_deg=math.degrees(fitted_yaw),
                    lateral_rms_after_yaw_fit_dps=math.degrees(rms(
                        qrate[:, :2] - fit_rotation.apply(recorded)[:, :2])),
                    lateral_rms_after_injecting_30deg_rate_error_dps=math.degrees(rms(
                        qrate[:, :2] - wrong_rotation.apply(recorded)[:, :2])))

    shifts = np.arange(-0.030, 0.0301, 0.001)
    errors = [rms((qrate - averaged(shift))[:, :2]) for shift in shifts]
    best = metrics(shifts[int(np.argmin(errors))])
    return dict(n_intervals=len(t0), interval_ms_median=float(np.median(t1 - t0) * 1000),
                window_s=list(map(float, window)),
                quaternion_derived_rate_rms_dps=np.degrees(
                    np.sqrt(np.mean(qrate ** 2, axis=0))).tolist(),
                same_timestamps=metrics(0.0), best_rate_sample_shift=best,
                shift_definition='rate is averaged over [attitude t0-shift, attitude t1-shift]; not actuator delay')


def main():
    output = ROOT / 'out/frame_audit.json'
    for item in [output, *output.parents]:
        if item.is_symlink() or getattr(item, 'is_junction', lambda: False)():
            raise ValueError('output path must not traverse links or junctions')
    output.parent.mkdir(exist_ok=True)
    px4 = yaml.safe_load((HOVER / 'settings/px4.yaml').read_text(encoding='utf-8'))
    vehicle = yaml.safe_load((HOVER / 'settings/vehicle.yaml').read_text(encoding='utf-8'))
    mount = float(px4['mounting']['forward_to_body_x_deg'])
    body = frame_matrix(math.radians(mount))
    log = ULog(str(HOVER_ULOG))
    attitude, gyro = topic(log, 'vehicle_attitude'), topic(log, 'vehicle_angular_velocity')
    tq = attitude['timestamp_sample'].astype(float) * 1e-6
    tr = gyro['timestamp_sample'].astype(float) * 1e-6
    q_wxyz = np.column_stack([attitude[f'q[{axis}]'] for axis in range(4)])
    raw_rotation = Rotation.from_quat(q_wxyz[:, [1, 2, 3, 0]])
    raw_rates = np.column_stack([gyro[f'xyz[{axis}]'] for axis in range(3)])
    motors = topic(log, 'actuator_motors')
    status = topic(log, 'vehicle_status')
    arm = status['timestamp'][status['arming_state'] == 2][0] * 1e-6
    first = np.flatnonzero((motors['timestamp'] * 1e-6 >= arm) & (motors['control[0]'] > 0))[0]
    motor_start = float(motors['timestamp'][first]) * 1e-6
    window = (motor_start + 2.6, motor_start + 3.68)
    world = frame_matrix(px4_heading(q_wxyz[0]) + math.radians(mount))
    converted_rotation = Rotation.from_matrix(world @ raw_rotation.as_matrix() @ body.T)
    converted_rates = raw_rates @ body.T
    alternative_world = frame_matrix(1.234)
    alternative_rotation = Rotation.from_matrix(alternative_world @ raw_rotation.as_matrix() @ body.T)
    relative = (converted_rotation[:-1].inv() * converted_rotation[1:]).as_rotvec()
    alternative_relative = (alternative_rotation[:-1].inv() * alternative_rotation[1:]).as_rotvec()
    plus30 = Rotation.from_euler('z', 30.0, degrees=True).as_matrix()
    level = Rotation.from_euler('xyz', [log.initial_parameters[key] for key in PARAMETERS[1:]],
                                degrees=True)
    summary = dict(
        method='Quaternion increment versus interval-mean body rate; shared-data frame consistency, not physical mount calibration.',
        mounting_deg=mount, heading_reference=px4['heading_reference'],
        frame_matrix=body.tolist(),
        frame_determinant=float(np.linalg.det(body)),
        frame_orthogonality_max_error=float(np.abs(body @ body.T - np.eye(3)).max()),
        heading_reference_increment_max_difference_rad=float(np.abs(relative - alternative_relative).max()),
        conditional_plus30_mount_change_matrix_max_error=float(np.abs(
            frame_matrix(math.radians(mount + 30)) - plus30 @ body).max()),
        conditional_mount_comment='Only IF logged body rates equal Rz(-30deg) times true gimbal-axis rates, correction B_new=Rz(+30deg)B_old corresponds to -150 -> -120deg. Not established by this check.',
        board_level_adjustment_total_angle_deg=math.degrees(level.magnitude()),
        board_level_adjustment_xy_projection=level.as_matrix()[:2, :2].tolist(),
        hover_attitude_reset_counts_in_window=np.unique(attitude['quat_reset_counter'][
            (tq >= window[0]) & (tq <= window[1])]).astype(int).tolist(),
        hover_raw_px4=compare(tq, raw_rotation, tr, raw_rates, window),
        hover_converted=compare(tq, converted_rotation, tr, converted_rates, window),
        board_parameters=[], sweeps=[], sources={})
    paths = [HOVER_ULOG, HOVER / 'controller.csv', HOVER / 'settings/px4.yaml',
             HOVER / 'settings/vehicle.yaml',
             ROOT / 'src/tvc_control/tvc_control/ros/px4_convert.py',
             ROOT / 'src/tvc_control/tvc_control/ros/px4_bridge.py', Path(__file__)]
    # Inspect every available flight-log parameter header; do not print unrelated parameters.
    for path in sorted((ROOT / 'logs/px4').glob('*.ulg')):
        meta = ULog(str(path), message_name_filter_list=[])
        summary['board_parameters'].append(dict(file=str(path.relative_to(ROOT)),
            parameters={key: meta.initial_parameters.get(key) for key in PARAMETERS},
            changes=[list(change) for change in meta.changed_parameters if change[1] in PARAMETERS]))
        paths.append(path)
    for name in SWEEPS:
        path = ROOT / 'logs/pi' / name
        data = pd.read_csv(path)
        t = data.stamp_s.to_numpy() - data.stamp_s.iloc[0]
        rotation = Rotation.from_quat(data[['qx', 'qy', 'qz', 'qw']].to_numpy())
        rates = np.radians(data[[f'rate_{axis}_dps' for axis in 'xyz']].to_numpy())
        active = (data.t_s >= 0.0) & (data.t_s <= 40.0)
        result = compare(t, rotation, t, rates, (float(t[active][0]), float(t[active][-1])))
        result['file'] = str(path.relative_to(ROOT))
        summary['sweeps'].append(result)
        paths.append(path)
    data = pd.read_csv(HOVER / 'controller.csv', comment='#')
    ci = np.flatnonzero((data.motor_a > 0) & (data.armed == 1))[0]
    t = (data.stamp_s - data.stamp_s.iloc[ci]
         + float(motors['timestamp_sample'][first]) * 1e-6 - motor_start).to_numpy()
    rotation = Rotation.from_euler('xyz', data[['pitch_deg', 'yaw_deg', 'roll_deg']].to_numpy(), degrees=True)
    rates = np.radians(data[[f'rate_{axis}_dps' for axis in 'xyz']].to_numpy())
    summary['hover_csv'] = compare(t, rotation, t, rates, (2.6, 3.68))
    raw_interpolated = np.column_stack([np.interp(t + motor_start, tr, converted_rates[:, axis])
                                       for axis in range(3)])
    active = (t >= 2.6) & (t <= 3.68)
    summary['hover_csv_vs_transformed_ulog_rates_rms_dps'] = np.degrees(
        np.sqrt(np.mean((rates[active] - raw_interpolated[active]) ** 2, axis=0))).tolist()
    summary['hover_command_path'] = command_path(log, data, t + motor_start, px4, vehicle, motor_start)
    summary['hover_output_parameters'] = output_parameters(log, px4, motor_start)
    summary['sources'] = {str(path.resolve().relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                          for path in paths}
    summary['references'] = [
        'https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleAttitude.msg',
        'https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleAngularVelocity.msg',
        'https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleOdometry.msg',
        'https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/ActuatorServos.msg',
        'https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/ActuatorOutputs.msg',
        'https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/mixer_module/output_functions.yaml',
        'https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/sensor_calibration/Gyroscope.cpp',
        'https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/sensor_calibration/Utilities.cpp',
    ]
    summary['limitations'] = [
        'Quaternion and body rate share PX4 inertial measurements; agreement is not independent attitude truth.',
        'Applying the same wrong fixed mount rotation to attitude and rate preserves their kinematic consistency.',
        'No physical ring-axis azimuth or actual ring angle is recorded; the -150deg mounting value is not established here.',
        'Finite quaternion increments and mean rates differ slightly for changing rotation axes; high-frequency sweep differentiation amplifies rounding/filtering effects.',
        'Profiled attitude/rate time shift is not actuator delay and cannot distinguish loaded thrust coupling.',
        'The available sweep CSVs contain converted attitude/rates but no exact firmware/source snapshot; log-header coverage is reported without assuming a ULog belongs to a sweep.',
    ]
    output.write_text(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False) + '\n',
                      encoding='utf-8', newline='\n')
    print(json.dumps({key: summary[key] for key in ['hover_raw_px4', 'hover_converted', 'hover_csv',
                                                   'hover_csv_vs_transformed_ulog_rates_rms_dps',
                                                   'hover_command_path', 'hover_output_parameters', 'sweeps']}, indent=2))
    print('Wrote', output)


if __name__ == '__main__':
    main()
