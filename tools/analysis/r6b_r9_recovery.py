"""Offline recovery audit. Source the ROS Jazzy workspace with px4_msgs and tvc_msgs,
then run PYTHONNOUSERSITE=1 python3 tools/analysis/r6b_r9_recovery.py (no ROS nodes or hardware).
"""
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.signal import find_peaks
import yaml

from flight_evidence import RUNS, continuous, intervals, recovery
from flight_report import read
from r6b_r9_review import WINDOWS, excursion, world_tilt
from verify_cleanup import local

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/tvc_control'))
from tvc_control.config import load_flight_profile, load_gains, load_vehicle_params
from tvc_control.control.allocation import allocated_body_moment
from tvc_control.control.flight import FlightController, Pilot
from tvc_control.control.mathx import quat_rotate
from tvc_control.control.types import EstimatedState
from tvc_control.ros.px4_convert import servo_value

OUT = local('out/r6b_r9_20261103/recovery')
TOPICS = ('/tvc/state', '/tvc/command', '/fmu/in/actuator_servos',
          '/fmu/out/sensor_combined', '/fmu/out/vehicle_attitude')


def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def stamp_us(t):
    return t.sec * 1000000 + round(t.nanosec / 1000)


def read_bag(folder):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {a.name: get_message(a.type) for a in reader.get_all_topics_and_types()
             if a.name in TOPICS}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))
    rows = {topic: {} for topic in TOPICS}
    while reader.has_next():
        name, raw, _ = reader.read_next()
        m = deserialize_message(raw, types[name])
        if name == '/tvc/state':
            stamp = stamp_us(m.header.stamp)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            w, v = m.twist.twist.angular, m.twist.twist.linear
            quat = (q.w, q.x, q.y, q.z)
            val = EstimatedState(pos_i=(p.x, p.y, p.z), quat=quat, omega_b=(w.x,w.y,w.z),
                                 vel_i=quat_rotate(quat, (v.x,v.y,v.z)), stamp_s=stamp*1e-6)
        elif name == '/tvc/command':
            stamp = stamp_us(m.state_stamp)
            val = [m.gimbal_inner_rad, m.gimbal_outer_rad, m.thrust_n]
        elif name == '/fmu/in/actuator_servos':
            stamp, val = m.timestamp_sample, m.control[:2].copy()
        elif name == '/fmu/out/vehicle_attitude':
            stamp = m.timestamp_sample
            q = np.array(m.q, dtype=float)
            q /= np.linalg.norm(q)
            val = math.degrees(math.acos(np.clip(1 - 2*(q[1]**2+q[2]**2), -1, 1)))
        else:
            stamp, val = m.timestamp, math.degrees(math.hypot(*m.gyro_rad[:2]))
        if stamp in rows[name]:
            raise ValueError(f'Nonunique timestamp on {name}: {stamp}')
        rows[name][stamp] = val
    return rows


def distribution(x):
    x = np.abs(np.asarray(x, dtype=float))
    x = x[np.isfinite(x)]
    if not len(x):
        return {'n': 0}
    return dict(n=len(x), rms=float(np.sqrt(np.mean(x*x))),
                p95=float(np.percentile(x, 95)), max=float(np.max(x)))


def first_return(t, tilt, projected_vector, speed):
    """Same lobe locator on every gated episode. No endpoint is counted as an extremum."""
    peaks, _ = find_peaks(tilt, prominence=2.)
    if not len(peaks):
        return {'status': 'no qualifying first peak before censoring or confirmation'}
    k = peaks[0]
    proj = projected_vector @ (projected_vector[k]/np.linalg.norm(projected_vector[k]))
    crossing = np.flatnonzero(proj[k:] <= 0)
    result = dict(first_peak_s=float(t[k]),first_peak_deg=float(tilt[k]))
    if not len(crossing):
        return dict(result,status='no opposite-side crossing observed')
    c = k + crossing[0]
    result.update(crossing_s=float(t[c]), crossing_speed_dps=float(speed[c]))
    troughs, _ = find_peaks(-proj[c:], prominence=2.)
    if not len(troughs):
        return dict(result,status='opposite-side extremum unresolved')
    j = c + troughs[0]
    return dict(result,status='first opposite-side lobe observed', rebound_s=float(t[j]),
                rebound_ratio=float(-proj[j]/proj[k]), opposite_total_tilt_deg=float(tilt[j]))


def analyze(run, sync):
    folder = local('logs/pi/20261010_'+RUNS[run])
    d = read(folder / 'controller.csv')
    t = d['t_s'] - d['t_s'][d['armed'] == 1][0]
    d['time'] = t
    stamps = np.rint(d['stamp_s'] * 1e6).astype('int64')
    assert np.all(np.diff(stamps) > 0)
    params = load_vehicle_params(str(folder / 'settings/vehicle.yaml'))
    gains = load_gains('candidate', str(folder / 'settings/gains.yaml'))
    flight = yaml.safe_load((folder / 'settings/flight.yaml').read_text())
    px4 = yaml.safe_load((folder / 'settings/px4.yaml').read_text())
    profile = load_flight_profile(flight, vertical='stick')
    if run == 'R6b':
        # The old profile lacks configurable knee fields. The prior curve was
        # archived in the deployment ledger and is observable in RC vs thrust.
        profile.stick_knee, profile.stick_knee_fraction = .5, 1.
    fc = FlightController(params, gains, profile,
                          **{**flight['control'], 'pilot_lean_supported': True})
    fc.warm_up()
    weight = params.m * params.g
    fraction = d['thrust_N']/weight
    rate = np.hypot(d['rate_x_dps'], d['rate_y_dps'])
    error = np.hypot(d['err_x_deg'], d['err_y_deg'])
    eligible = ((d['armed']==1) & (d['phase']==3) & (fraction>=.9) & (fraction<=1.15)
                & (np.abs(d['stick_right'])<=.1) & (np.abs(d['stick_forward'])<=.1)
                & ~np.r_[False,np.diff(t)>.1])
    eligible = continuous(eligible, t, 1.)
    bag = read_bag(folder)
    active = (d['armed']==1) & (d['phase']==3) & (fraction>0)
    checks = {k: [] for k in ['csv_to_bag_rings_deg','bag_cmd_to_fmu_servo_normalized',
        'replay_to_logged_rings_deg','replay_to_logged_thrust_N','estimator_tilt_to_csv_deg',
        'raw_gyro_to_estimated_lateral_speed_dps']}
    keys = ['time_s','P_y_dps2','I_y_dps2','filtered_y_dps2','bounded_model_y_dps2',
            'gyro_speed_dps','px4_tilt_deg']
    trace = {k: np.full(len(t), np.nan) for k in keys}
    trace['time_s'] = t
    replay_n = 0
    prev = None
    for i, stamp in enumerate(stamps):
        state = bag['/tvc/state'].get(stamp)
        if state is None:
            if active[i]:
                raise ValueError(f'Missing active state in {run} at {t[i]}')
            continue
        now = stamp / 1e6
        dt = np.clip(now-prev, .002, .05) if prev is not None else .01
        prev = now
        q = d['throttle'][i]
        pilot = Pilot(throttle=float(q) if np.isfinite(q) else None,
                      right=d['stick_right'][i], forward=d['stick_forward'][i])
        engage = d['armed'][i] == 1 and d['offboard'][i] == 1
        pred, _ = fc.step(state, dt, engage, pilot)
        if not active[i]:
            continue
        replay_n += 1
        angles = np.array([pred.gimbal_inner_rad, pred.gimbal_outer_rad])
        logged = np.array([d['gimbal_inner_deg'][i],d['gimbal_outer_deg'][i]])
        checks['replay_to_logged_rings_deg'].extend(np.degrees(angles)-logged)
        checks['replay_to_logged_thrust_N'].append(pred.thrust_n-d['thrust_N'][i])
        att = fc.controller.attitude
        pid = att.pid_yaw_rate
        trace['P_y_dps2'][i] = np.degrees(gains.kp_rate*(att.last_rate_des[1]-state.omega_b[1]))
        trace['I_y_dps2'][i] = np.degrees(pid.ki*pid.integral)
        trace['filtered_y_dps2'][i] = np.degrees(att.last_alloc.requested_moment[1]/params.Iy)
        moment = allocated_body_moment(np.radians(logged),d['thrust_N'][i],d['tau_p_Nm'][i],params)
        trace['bounded_model_y_dps2'][i] = np.degrees(moment[1]/params.Iy)
        cmd = bag['/tvc/command'].get(stamp)
        if cmd is not None:
            checks['csv_to_bag_rings_deg'].extend(np.degrees(cmd[:2])-logged)
            servos = bag['/fmu/in/actuator_servos'].get(stamp)
            if servos is not None:
                for k, ring in enumerate(('inner','outer')):
                    s = px4['servos'][ring]
                    val = servo_value(cmd[k],params.gimbal_axes[ring],s['pwm_min'],
                                      s['pwm_center'],s['pwm_max'])
                    checks['bag_cmd_to_fmu_servo_normalized'].append(servos[s['servo']-1]-val)
        if stamp in bag['/fmu/out/vehicle_attitude']:
            val = bag['/fmu/out/vehicle_attitude'][stamp]
            trace['px4_tilt_deg'][i] = val
            checks['estimator_tilt_to_csv_deg'].append(val-d['tilt_deg'][i])
        if stamp in bag['/fmu/out/sensor_combined']:
            val = bag['/fmu/out/sensor_combined'][stamp]
            trace['gyro_speed_dps'][i] = val
            checks['raw_gyro_to_estimated_lateral_speed_dps'].append(val-rate[i])
    events = recovery(t,error,rate,fraction,eligible)
    src = local('logs/video/20261011/KakaoTalk_20261011_'+sync['code']+'.mp4')
    assert digest(src) == sync['source_sha256']
    cap = cv2.VideoCapture(str(src))
    if not cap.isOpened():
        raise ValueError(f'Cannot decode {src}')
    video_duration = cap.get(cv2.CAP_PROP_FRAME_COUNT) / cap.get(cv2.CAP_PROP_FPS)
    vectors = world_tilt(d)
    for event in events:
        a, b = np.searchsorted(t,[event['onset_s'], event['observed_until_s']],side='left')
        event['camera_onset_nominal_s'] = event['onset_s']-sync['offset_s']
        event['camera_end_nominal_s'] = event['observed_until_s']-sync['offset_s']
        event['sat_sample_fraction'] = float(d['sat_gimbal'][a:b+1].mean())
        event['max_lateral_speed_dps'] = float(rate[a:b+1].max())
        event['peak_measured_tilt_deg'] = float(d['tilt_deg'][a:b+1].max())
        sl = slice(a,b+1)
        event['first_return'] = first_return(t[sl],d['tilt_deg'][sl],vectors[sl],rate[sl])
        cap.set(cv2.CAP_PROP_POS_MSEC, event['camera_onset_nominal_s']*1000)
        event['camera_onset_frame_decodable'] = bool(cap.read()[0])
    cap.release()
    detail,_ = excursion(d, *WINDOWS[run])
    k = int(np.argmin(np.abs(t-detail['first_projection_crossing']['time_s'])))
    detail['command_path_at_crossing'] = {field: float(v[k]) if np.isfinite(v[k]) else None
                                          for field,v in trace.items()}
    for topic in ('/fmu/out/sensor_combined','/fmu/out/vehicle_attitude'):
        series = bag[topic]
        j = min(series,key=lambda us:abs(us-stamps[k]))
        key = 'nearest_gyro_lateral_speed_dps' if topic.endswith('combined') else 'nearest_px4_tilt_deg'
        detail['command_path_at_crossing'][key] = {'value':series[j],
                    'time_minus_crossing_ms':float((j-stamps[k])/1000)}
    lobe = (t >= detail['first_peak_s']) & (t <= t[k])
    crossings = {}
    for label, signal in [('P_plus_I',trace['P_y_dps2']+trace['I_y_dps2']),
                          ('filtered',trace['filtered_y_dps2']),('bounded',trace['bounded_model_y_dps2'])]:
        positive = np.flatnonzero(lobe & (signal>0))
        crossings[label] = float(t[positive[0]]) if len(positive) else None
    detail['first_positive_body_y_after_first_peak_s'] = crossings
    files = ['controller.csv','run.txt','bag/bag_0.mcap','bag/metadata.yaml',
             *(f'settings/{s}.yaml' for s in ('vehicle','gains','flight','px4'))]
    info = dict(sources={str((folder/f).relative_to(ROOT)):digest(folder/f) for f in files},
                bag_unique_samples={k:len(v) for k,v in bag.items()},
                active_samples=int(active.sum()), replay_samples=replay_n,
                exact_sample_checks={k:distribution(v) for k,v in checks.items()},
                first_armed_state_stamp_us=int(stamps[d['armed']==1][0]),
                video=dict(source=str(src.relative_to(ROOT)),sha256=sync['source_sha256'],
                           estimated_duration_s=video_duration,offset_s=sync['offset_s'],
                           tolerance_s=sync['tolerance_s'],anchors=sync['anchors']),
                gate_intervals_s=[[float(t[a]),float(t[b-1])] for a,b in intervals(eligible)],
                events=events, strict_events=recovery(t,error,rate,fraction,eligible,2.,5.),
                selected_excursion=detail)
    rows = np.column_stack([trace[s] for s in keys]+[rate,error,d['sat_gimbal']])
    with local(OUT/f'{run}_command_path.csv').open('w',newline='') as f:
        w = csv.writer(f,lineterminator='\n')
        w.writerow(keys+['estimated_lateral_speed_dps','target_error_deg','sat_gimbal'])
        w.writerows(rows[active])
    return info, np.where(active,t,np.nan), error, rate


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    sync = json.loads(local('docs/vehicle/data_catalog/video_sync_20261028.json').read_text())
    result = dict(
        gate='Armed fly phase, requested weight fraction 0.9–1.15, both lean sticks within ±0.1, contiguous ≥1 s, split on >0.1 s clock gaps.',
        recovery='Onset target error >5°, return to ≤3° and ≤10°/s for ≥1 s. Right-censor at gate exit or |ΔF|>0.05 weight. Later pushes can be part of one episode.',
        replay='Current checkout, run-local YAML, actual MCAP state and CSV pilot/engagement input per control step. R6b old 0.50/1.00 throttle knee reconstructed from ledger. State clocks joined on exact nearest microsecond. Physical output/force is not observed.',
        first_return='For each gated episode, first total-tilt interior peak of ≥2° prominence, first zero crossing of signed world-tilt projection onto that peak, then first interior opposite-side minimum of ≥2° prominence. No endpoint imputation. Contact timing is not measured.',
        current_replay_sha256={f:digest(local(f)) for f in (
            'tools/analysis/r6b_r9_recovery.py','tools/analysis/r6b_r9_review.py',
            'tools/analysis/flight_evidence.py','src/tvc_control/tvc_control/config.py',
            *(f'src/tvc_control/tvc_control/control/{name}.py' for name in
              ('flight','sequence','controller','attitude','allocation','lowpass','pid','mathx',
               'types','effectiveness','params','altitude','position')),
            'src/tvc_control/tvc_control/ros/px4_convert.py')},
        limitations='Working camera timing tolerance is not a confidence interval. Camera decoding verifies coverage, not hand release or support loading. Both runs previously examined.',
        runs={})
    fig, axes = plt.subplots(2,2,figsize=(12,6),sharex='col')
    for col, run in enumerate(WINDOWS):
        info,t,error,rate = analyze(run,next(x for x in sync['videos'] if x['run']==run))
        result['runs'][run] = info
        for ax, y, label in zip(axes[:,col],(error,rate),('Target error (°)','Lateral speed (°/s)')):
            ax.plot(t,y,lw=.7,color='#254968')
            ax.set_ylabel(label)
            for e in info['events']:
                ax.axvspan(e['onset_s'],e['observed_until_s'],
                           color='#319573' if e['outcome']=='recovered' else '#db913a',alpha=.18)
            ax.set_xlim(0,t[t>0].max())
            ax.grid(alpha=.15)
        axes[0,col].set_title(run)
        axes[1,col].set_xlabel('Seconds after arm')
    fig.suptitle('Common-gate recovery episodes · green = confirmed, amber = censored')
    fig.tight_layout()
    fig.savefig(local(OUT/'all_episodes.png'),dpi=165)
    plt.close(fig)
    local(OUT/'recovery.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n',
                                      encoding='utf-8',newline='\n')
    for run, row in result['runs'].items():
        print(run, row['exact_sample_checks'], row['selected_excursion']['command_path_at_crossing'])


if __name__ == '__main__':
    main()
