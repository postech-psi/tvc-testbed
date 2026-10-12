"""Reprocess the first hover; replay controller outputs, not a fitted flight model.

    python tools/analysis/hover_audit.py

Reads the saved CSV/settings and PX4 ULog. Writes a JSON summary, replay CSV and
Korean-labelled figure to out/hover_audit. No vehicle connection or settings edit.
Dependencies: numpy, scipy, pandas, matplotlib, pyyaml, pyulog.
"""

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
import pandas as pd
from pyulog import ULog
from scipy.integrate import cumulative_trapezoid
from scipy.signal import savgol_filter
from scipy.spatial.transform import Rotation, Slerp
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/tvc_control"))
from tvc_control.config import load_gains, load_vehicle_params
from tvc_control.control.allocation import allocate
from tvc_control.control.lowpass import LowPass
from tvc_control.control.pid import PID
from tvc_control.ros.px4_convert import frame_matrix


def topic(log, name):
    return next(d.data for d in log.data_list if d.name == name and d.multi_id == 0)


def stats(values, scale=1.0):
    x = np.asarray(values, dtype=float) * scale
    x = x[np.isfinite(x)]
    return dict(n=len(x), median=float(np.median(x)), p95=float(np.percentile(x, 95)),
                maximum=float(x.max()))


def file_hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def replay(d, params, gains, profile):
    """Use recorded rate targets and rates, exact repository PID/filter/allocator.

    The initial integral/filter states are zero. OFF resets them. Height mode
    enables integration from the previous commanded thrust; prior allocation
    saturation freezes both lateral integrators. This reconstructs hidden terms;
    it does not predict the trajectory after any hypothetical controller change.
    """
    pids = [PID(gains.kp_rate, gains.ki_rate, gains.kd_rate, gains.i_limit)
            for _ in range(2)]
    pids.append(PID(gains.kp_rate_roll, gains.ki_rate_roll, gains.kd_rate_roll,
                    gains.i_limit_roll))
    filters = [LowPass(gains.command_lowpass_hz) for _ in range(2)]
    filters.append(LowPass(gains.command_lowpass_hz_roll))
    inertia = np.array([params.Ix, params.Iy, params.Iz])
    previous_thrust, previous_sat, previous_roll_sat = 0.0, False, False
    result = []
    for row in d.itertuples():
        active = row.thrust_N > 0.0 and row.phase in (2, 3, 4)
        hold = previous_thrust < profile['integrate_fraction'] * params.m * params.g
        r = dict(t=row.t, active=active, hold=hold, freeze=hold or previous_sat)
        if not active:
            for obj in pids + filters:
                obj.reset()
            previous_thrust, previous_sat, previous_roll_sat = 0.0, False, False
            result.append(r)
            continue
        alpha = []
        for k, axis in enumerate('xyz'):
            target = getattr(row, f'rate_target_{axis}_dps')
            measured = getattr(row, f'rate_{axis}_dps')
            error = math.radians(target - measured)
            pid = pids[k]
            freeze = hold or (previous_sat if k < 2 else previous_roll_sat)
            raw = pid.update(error, row.dt_s, freeze=freeze)
            filtered = filters[k].update(raw, row.dt_s)
            alpha.append(filtered)
            r[f'P_{axis}_dps2'] = math.degrees(pid.kp * error)
            r[f'I_{axis}_dps2'] = math.degrees(pid.ki * pid.integral)
            r[f'filtered_{axis}_dps2'] = math.degrees(filtered)
        alloc = allocate(inertia * alpha, row.thrust_N, params)
        r['replay_inner_deg'], r['replay_outer_deg'] = map(math.degrees, alloc.delta_cmd)
        r['replay_sat'] = alloc.gimbal_saturated
        previous_thrust = row.thrust_N
        previous_sat, previous_roll_sat = alloc.gimbal_saturated, alloc.roll_saturated
        result.append(r)
    return pd.DataFrame(result)


def inertial_trajectory(log, motor_start, stop, gravity, start=2.3, baseline=(1.0, 1.8)):
    """IMU-point acceleration integration; no independent position reference.

    sensor_combined timestamps include the accelerometer's relative sample time.
    Attitude is SLERP-interpolated at those times. Specific force rotates FRD to
    NED, gravity is added, and a constant pre-motion world bias is removed.
    This does not correct the unknown sensor-to-CG lever arm or varying biases.
    """
    sensor, attitude = topic(log, 'sensor_combined'), topic(log, 'vehicle_attitude')
    t = (sensor['timestamp'].astype(float)
         + sensor['accelerometer_timestamp_relative'].astype(float)) * 1e-6 - motor_start
    tq = attitude['timestamp_sample'].astype(float) * 1e-6 - motor_start
    q = np.column_stack([attitude[f'q[{i}]'] for i in [1, 2, 3, 0]])
    valid = (t >= max(tq[0], baseline[0])) & (t <= min(tq[-1], stop + 0.42))
    accel = np.column_stack([sensor[f'accelerometer_m_s2[{i}]'] for i in range(3)])[valid]
    t = t[valid]
    rotation = Slerp(tq, Rotation.from_quat(q))(t)
    world = rotation.apply(accel) + np.array([0.0, 0.0, gravity])
    bias = world[(t >= baseline[0]) & (t <= baseline[1])].mean(axis=0)
    world -= bias
    use = t >= start
    t, world = t[use], world[use]
    velocity = cumulative_trapezoid(world, t, axis=0, initial=0.0)
    position = cumulative_trapezoid(velocity, t, axis=0, initial=0.0)
    at = lambda x: np.array([np.interp(stop, t, x[:, i]) for i in range(3)])
    v, p = at(velocity), at(position)
    return dict(start=start, baseline=list(baseline), bias_ned_mps2=bias.tolist(),
                at_stop=dict(height_m=float(-p[2]), climb_mps=float(-v[2]),
                             sideways_mps=float(np.linalg.norm(v[:2])),
                             sideways_m=float(np.linalg.norm(p[:2]))))


def regressions(d, lo=2.70, hi=3.68):
    """Show sensitivity of an in-sample equilibrium fit; not identification.

    11-sample cubic Savitzky-Golay differentiates rate on a uniform 100 Hz grid.
    Every fit uses the same window and derivative. Feedback correlates regressors;
    a low residual cannot establish true geometry or validate a forward model.
    """
    t = np.arange(2.0, 3.70, 0.01)
    omega = np.interp(t, d.t, d.rate_y_dps)
    alpha = savgol_filter(omega, 11, 3, deriv=1, delta=0.01)
    keep = (t >= lo) & (t <= hi)
    fits = []
    for delay in [0.04, 0.08, 0.16]:
        angle = np.interp(t - delay, d.t, d.gimbal_inner_deg)
        for include_rate in [False, True]:
            X = np.column_stack([np.ones(len(t)), angle] + ([omega] if include_rate else []))
            coef = np.linalg.lstsq(X[keep], alpha[keep], rcond=None)[0]
            residual = alpha[keep] - X[keep] @ coef
            fits.append(dict(delay_s=delay, include_rate=include_rate,
                             trim_deg=float(-coef[0] / coef[1]),
                             angle_coefficient_dps2_per_deg=float(coef[1]),
                             rms_dps2=float(np.sqrt(np.mean(residual ** 2)))))
    X = np.column_stack([np.ones(len(t)), np.interp(t, d.t, d.yaw_deg)])
    coef = np.linalg.lstsq(X[keep], alpha[keep], rcond=None)[0]
    return dict(window=[lo, hi], fits=fits,
                lean_only_rms_dps2=float(np.sqrt(np.mean((alpha[keep] - X[keep] @ coef) ** 2))))


def make_plot(d, r, stop, integral_on, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    if any(f.name == 'Malgun Gothic' for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family'] = 'Malgun Gothic'
    plt.rcParams['axes.unicode_minus'] = False
    plt.rcParams.update({'font.size': 11, 'axes.spines.top': False, 'axes.spines.right': False})
    view = (d.t >= 2.25) & (d.t <= stop)
    x = d.t[view] - 2.6
    fig, axes = plt.subplots(4, 1, figsize=(11, 12), sharex=True, layout='constrained')
    fig.suptitle('첫 이륙 기록 재분석 | 2026-10-07\n센서 기록 + 같은 PID·필터를 사용한 명령 재계산', fontsize=18)
    blue, orange, dark = '#2563a6', '#c86427', '#202b38'
    axes[0].plot(x, d.tilt_deg[view], color=dark, lw=2.5, label='전체 기울기')
    axes[0].plot(x, d.yaw_deg[view], color=blue, label='내측 링 담당 방향의 자세각')
    axes[0].plot(x, d.pitch_deg[view], color=orange, label='외측 링 담당 방향의 자세각')
    axes[0].set_ylabel('기울기 (도)')
    peak = d.loc[view, 'tilt_deg'].idxmax()
    axes[0].annotate(f'최대 {d.tilt_deg[peak]:.1f}°',
                     (d.t[peak] - 2.6, d.tilt_deg[peak]), xytext=(-90, -26),
                     textcoords='offset points', arrowprops={'arrowstyle': '->'})
    axes[1].plot(x, d.rate_y_dps[view], color=blue, label='내측 링 담당 방향')
    axes[1].plot(x, d.rate_x_dps[view], color=orange, label='외측 링 담당 방향')
    axes[1].plot(x, d.rate_z_dps[view], color='#888888', lw=1, label='기체의 세로축 둘레 회전')
    axes[1].set_ylabel('기우는 속도 (도/초)')
    axes[2].plot(x, d.gimbal_inner_deg[view], color=blue, label='내측 링 명령')
    axes[2].plot(x, d.gimbal_outer_deg[view], color=orange, label='외측 링 명령')
    axes[2].axhline(6.98, color=blue, ls=':', lw=1)
    axes[2].set_ylabel('짐벌 명령 각도 (도)')
    axes[2].text(.02, .04, '실제 링 각도는 측정되지 않음', transform=axes[2].transAxes, color='#666666')
    axes[3].plot(x, r.P_y_dps2[view], color=blue, label='즉시 보정 (P)')
    axes[3].plot(x, r.I_y_dps2[view], color=orange, label='누적 보정 (I)')
    axes[3].plot(x, r.filtered_y_dps2[view], color=dark, ls='--', label='필터를 거친 합계')
    axes[3].set_ylabel('내측 방향 보정 요구\n(도/초²)')
    axes[3].text(.02, .04, '음수 = 처음 기울던 방향의 반대로 돌리라는 요구',
                 transform=axes[3].transAxes, color='#666666')
    for ax in axes:
        ax.axhline(0, color='#c4c9cf', lw=.7)
        ax.axvspan(-.05, .05, color='#74aa7e', alpha=.15)
        ax.axvline(stop - 2.6, color='#b43c42', ls='--', lw=1)
        ax.grid(axis='y', color='#eeeeee')
        ax.legend(loc='upper left', fontsize=9, ncol=3)
    axes[2].fill_between(x, -7, 8, where=d.sat_gimbal[view].astype(bool),
                         color='#d7a745', alpha=.13)
    axes[3].axvline(integral_on - 2.6, color=orange, ls=':', lw=1)
    axes[0].text(.02, .86, '녹색 띠: 이륙 추정 시점 ±0.05초', va='top',
                 transform=axes[0].transAxes, fontsize=9)
    axes[-1].set_xlabel('이륙 추정 시점부터 경과 시간 (초)   |   붉은 점선: 최초 정지 출력')
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--run', type=Path, default=ROOT / 'logs/pi/20261006_192053_hover_01c')
    parser.add_argument('--ulog', type=Path, default=ROOT / 'logs/px4/px4_082_20261006_192106.ulg')
    parser.add_argument('--out', type=Path, default=ROOT / 'out/hover_audit')
    args = parser.parse_args()
    # Explicit output files only, never recurse into or rewrite source/input files.
    output = args.out.resolve()
    if not output.is_relative_to(ROOT / 'out'):
        parser.error('--out must resolve inside the repository out directory')
    for parent in [args.out, *args.out.parents]:
        if parent.exists() and (parent.is_symlink() or getattr(parent, 'is_junction', lambda: False)()):
            parser.error('output path must not traverse a link or junction')
    output.mkdir(parents=True, exist_ok=True)
    for name in ['summary.json', 'replay.csv', 'timeline.png']:
        p = output / name
        if p.is_symlink() or getattr(p, 'is_junction', lambda: False)():
            parser.error('output files must not be links')
    settings = args.run / 'settings'
    p = load_vehicle_params(settings / 'vehicle.yaml')
    g = load_gains(path=settings / 'gains.yaml')
    flight = yaml.safe_load((settings / 'flight.yaml').read_text(encoding='utf-8'))
    d = pd.read_csv(args.run / 'controller.csv', comment='#')
    log = ULog(str(args.ulog))
    status, motor = topic(log, 'vehicle_status'), topic(log, 'actuator_motors')
    arm = status['timestamp'][status['arming_state'] == 2][0] * 1e-6
    first = np.flatnonzero((motor['timestamp'] * 1e-6 >= arm) & (motor['control[0]'] > 0))[0]
    motor_start = float(motor['timestamp'][first] * 1e-6)
    sample_start = float(motor['timestamp_sample'][first] * 1e-6)
    ci = np.flatnonzero((d.motor_a > 0) & (d.armed == 1))[0]
    d['t'] = d.stamp_s - d.stamp_s.iloc[ci] + sample_start - motor_start
    mt = motor['timestamp'].astype(float) * 1e-6 - motor_start
    # Bridge neutral is NaN for unused/inhibited motors; zero is not its only stop value.
    off = (mt > 3.0) & (~np.isfinite(motor['control[0]']) | (motor['control[0]'] <= 0))
    stop = float(mt[np.flatnonzero(off)[0]])
    r = replay(d, p, g, flight['flight'])
    active = r.active
    integral_on = float(r.loc[active & ~r.hold, 't'].iloc[0])
    air = (d.t >= 2.6) & (d.t < stop)
    peak = d.loc[air, 'tilt_deg'].idxmax()
    errors = np.column_stack([r.replay_inner_deg - d.gimbal_inner_deg,
                              r.replay_outer_deg - d.gimbal_outer_deg])[active]
    summary = dict(
        method='Raw record audit and recorded-input output replay; no counterfactual flight validation.',
        sources={'csv': str(args.run.relative_to(ROOT) / 'controller.csv'),
                 'ulog': str(args.ulog.relative_to(ROOT)), 'firmware_git': log.msg_info_dict.get('ver_sw')},
        timing_origin={'motor_sent_px4_s': motor_start, 'same_state_px4_s': sample_start,
                       'csv_state_stamp_s': float(d.stamp_s.iloc[ci])},
        events={'motor_start_s': 0, 'arm_s': float(arm - motor_start),
                'integral_enable_s': integral_on, 'liftoff_approx_s': 2.6,
                'command_weight_crossing_s': float(d.loc[d.thrust_N >= p.m * p.g, 't'].iloc[0]),
                'stop_output_s': stop,
                'disarm_s': float(status['timestamp'][(status['timestamp'] * 1e-6 > arm)
                                                     & (status['arming_state'] != 2)][0] * 1e-6 - motor_start)},
        airborne={'peak_tilt_deg': float(d.tilt_deg[peak]), 'peak_tilt_time_s': float(d.t[peak]),
                  'peak_abs_axial_rate_dps': float(d.rate_z_dps[air].abs().max()),
                  'sat_duration_s': float(d.loc[air & d.sat_gimbal.astype(bool), 'dt_s'].sum()),
                  'sat_samples': int(d.loc[air, 'sat_gimbal'].sum()),
                  'sat_window_s': [float(d.loc[air & d.sat_gimbal.astype(bool), 't'].min()),
                                   float(d.loc[air & d.sat_gimbal.astype(bool), 't'].max())]},
        controller_timing_ms={k: stats(d.loc[air, k], 1000) for k in ['dt_s', 'state_age_s', 'compute_s']},
        replay={'command_max_abs_error_deg': float(np.abs(errors).max()),
                'command_rms_error_deg': float(np.sqrt(np.mean(errors ** 2))),
                'saturation_mismatch_count': int((r.replay_sat[active].astype(bool).to_numpy()
                                                 != d.sat_gimbal[active].astype(bool).to_numpy()).sum())})
    for name in ['actuator_motors', 'actuator_servos']:
        a = topic(log, name)
        ta = a['timestamp'].astype(float) * 1e-6 - motor_start
        use = (ta >= 2.6) & (ta < stop)
        summary[name + '_timing_ms'] = dict(
            logged_gaps=stats(np.diff(ta[use]), 1000),
            sample_to_send=stats((a['timestamp'][use].astype(float)
                                  - a['timestamp_sample'][use].astype(float)) * 1e-6, 1000))
    summary['checkpoints'] = []
    for t in [2.45, 2.6, 2.8, 3.0, 3.2, 3.4, 3.6, stop - .01]:
        i = (d.t - t).abs().idxmin()
        row = d.loc[i, ['t', 'tilt_deg', 'pitch_deg', 'yaw_deg', 'rate_x_dps', 'rate_y_dps',
                        'gimbal_outer_deg', 'gimbal_inner_deg', 'thrust_N', 'sat_gimbal']].to_dict()
        row.update(r.loc[i, ['hold', 'freeze', 'P_x_dps2', 'I_x_dps2', 'P_y_dps2', 'I_y_dps2']].to_dict())
        summary['checkpoints'].append(row)
    # Cross-check the coordinate transform against independently logged PX4 rates.
    gyro = topic(log, 'vehicle_angular_velocity')
    body_yaw = yaml.safe_load((settings / 'px4.yaml').read_text(encoding='utf-8'))['mounting']['forward_to_body_x_deg']
    rates = np.column_stack([gyro[f'xyz[{i}]'] for i in range(3)]) @ frame_matrix(math.radians(body_yaw)).T
    tg = gyro['timestamp_sample'].astype(float) * 1e-6 - motor_start
    slopes = []
    for lo, hi in [(2.60, 2.78), (2.62, 2.80), (2.65, 2.85)]:
        use = (d.t >= lo) & (d.t <= hi)
        u = (tg >= lo) & (tg <= hi)
        slope_csv = [float(np.polyfit(d.t[use], d[f'rate_{axis}_dps'][use], 1)[0]) for axis in 'xy']
        slope_ulog = [float(np.polyfit(tg[u], np.degrees(rates[u, j]), 1)[0]) for j in range(2)]
        slopes.append(dict(window=[lo, hi], csv_xy_dps2=slope_csv, ulog_xy_dps2=slope_ulog))
    summary['early_rate_slopes'] = slopes
    summary['integrated_trajectory'] = [inertial_trajectory(log, motor_start, stop, p.g, start, base)
                                         for start in [2.2, 2.3, 2.4]
                                         for base in [(1.0, 1.8), (2.0, 2.3)]]
    summary['trim_regressions'] = regressions(d)
    summary['simplified_gain_arithmetic'] = dict(
        p_only_stiffness_per_s2=g.kp_angle * g.kp_rate,
        p_only_natural_hz=math.sqrt(g.kp_angle * g.kp_rate) / (2 * math.pi),
        ideal_PI_closed_loop_poles=[str(x) for x in np.roots(
            [1, g.kp_rate, g.kp_rate * g.kp_angle + g.ki_rate, g.ki_rate * g.kp_angle])],
        cg_trim_inner_deg=math.degrees(p.cg_trim_x / p.L),
        cg_trim_outer_deg=math.degrees(-p.cg_trim_y / p.L))
    source_paths = [args.run / 'controller.csv', args.run / 'run.txt', args.ulog]
    source_paths += [settings / n for n in ['vehicle.yaml', 'gains.yaml', 'flight.yaml', 'px4.yaml']]
    source_paths += [ROOT / 'src/tvc_control/tvc_control/control' / n for n in
                     ['attitude.py', 'pid.py', 'lowpass.py', 'allocation.py', 'sequence.py', 'flight.py',
                      'controller.py', 'params.py', 'effectiveness.py', 'mathx.py']]
    source_paths += [ROOT / 'src/tvc_control/tvc_control/config.py',
                     ROOT / 'src/tvc_control/tvc_control/ros/px4_convert.py', Path(__file__).resolve()]
    summary['sha256'] = {str(path.relative_to(ROOT)): file_hash(path) for path in source_paths}
    summary['saved_settings_equal_current'] = {n: yaml.safe_load((settings / n).read_text(encoding='utf-8')) ==
        yaml.safe_load((ROOT / 'src/tvc_control/tvc_control/settings' / n).read_text(encoding='utf-8'))
        for n in ['vehicle.yaml', 'gains.yaml', 'flight.yaml', 'px4.yaml']}
    summary['limitations'] = [
        'Lift-off is an approximate 2.6 s reference, not an independent foot-contact measurement.',
        'CSV times are sensor-sample times aligned using first motor command timestamp_sample.',
        'ULog command gaps can include logging drops; they do not measure actual loaded-servo angle.',
        'Integral states are reconstructed with current source and saved settings; deployed source snapshot is absent.',
        'Output replay uses recorded rates/targets; it cannot establish closed-loop stability or gain changes.',
        'Acceleration integration estimates motion at the IMU; unknown lever arm, bias, attitude error and contact remain.',
        'Trajectory sensitivity ranges cover chosen processing choices only, not full measurement uncertainty.',
        'Equilibrium regressions fit the same short record; none is a calibrated physical trim.',
    ]
    (output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False) + '\n',
                                       encoding='utf-8', newline='\n')
    r.to_csv(output / 'replay.csv', index=False, lineterminator='\n')
    make_plot(d, r, stop, integral_on, output / 'timeline.png')
    print(json.dumps({k: summary[k] for k in ['events', 'airborne', 'controller_timing_ms', 'replay',
                                             'early_rate_slopes', 'trim_regressions']}, indent=2))
    print('Wrote', output)


if __name__ == '__main__':
    main()
