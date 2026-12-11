"""Build the complete November 6 flight plots for the existing local atlas.

Raw logs are never modified. Each view contains one armed interval plus three
seconds either side; native-rate CSV exports preserve all samples in that view.
"""
from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import math
from pathlib import Path
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from pyulog import ULog
import yaml

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'out/session_20261106'
KST = dt.timezone(dt.timedelta(hours=9))
sys.path.insert(0, str(ROOT / 'src/tvc_control'))
from tvc_control.control.mathx import euler_to_quat, quat_rotate

RUNS = [
 (125, '20261106_044218_station_fast_plus_20261106_134207', 0, '20261106_134239_manual'),
 (126, '20261106_044218_station_fast_plus_20261106_134207', 1, '20261106_134239_manual'),
 (132, '20261106_094247_station_fast_plus_20261106_184938', 0, '20261106_185145_flight'),
 (133, '20261106_094247_station_fast_plus_20261106_184938', 1, '20261106_185415_flight'),
 (134, '20261106_094247_station_fast_plus_20261106_184938', 2, '20261106_185533_flight'),
 (135, '20261106_102406_station_fast_plus_20261106_192630', 0, '20261106_192722_flight'),
 (136, '20261106_102424_station_fast_plus_20261106_193252', 0, '20261106_193504_flight'),
 (139, '20261106_113825_station_fast_plus_20261106_204601', 0, '20261106_204633_flight'),
]
HISTORICAL = [
 (113, '20261103_143503_flight_session_fast', 0, None),
 (119, '20261103_155744_station_fast_plus_20261104_005741', 0, None),
]
CSV_CACHE = {}


def output_path(name):
    p = OUT / name
    if not p.resolve().is_relative_to(ROOT):
        raise ValueError(p)
    for part in (p, *p.parents):
        if part == ROOT:
            break
        if part.is_symlink() or getattr(part, 'is_junction', lambda: False)():
            raise ValueError('Linked output path')
    p.parent.mkdir(parents=True, exist_ok=True)
    return p


def finite_json(value):
    if isinstance(value, dict):
        return {str(k): finite_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, np.ndarray)):
        return [finite_json(v) for v in value]
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.floating, float)):
        return round(float(value), 6) if math.isfinite(value) else None
    return value


def write_json(name, value):
    output_path(name).write_text(json.dumps(finite_json(value), ensure_ascii=False,
                                          allow_nan=False, separators=(',', ':')) + '\n',
                                 encoding='utf-8', newline='\n')


def armed_intervals(frame):
    mask = frame.armed.to_numpy() == 1
    edges = np.diff(np.r_[False, mask, False].astype(int))
    return list(zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1) - 1))


def interpolate_bounded(t, y, q, max_gap=.5, step=False):
    """No extrapolation or bridging of telemetry gaps; last samples for states."""
    t, y, q = map(lambda v: np.asarray(v, dtype=float), (t, y, q))
    ok = np.isfinite(t) & np.isfinite(y)
    t, y = t[ok], y[ok]
    if len(t) < 2:
        return np.full(q.shape, np.nan)
    order = np.argsort(t, kind='stable'); t, y = t[order], y[order]
    unique = np.r_[np.diff(t) > 0, True]; t, y = t[unique], y[unique]
    right = np.searchsorted(t, q, side='right')
    left = np.clip(right - 1, 0, len(t) - 1)
    upper = np.clip(right, 0, len(t) - 1)
    result = y[left].copy() if step else np.interp(q, t, y)
    invalid = (q < t[0]) | (q > t[-1])
    if step:
        invalid |= q - t[left] > max_gap
    else:
        invalid |= (t[upper] - t[left] > max_gap) & (np.abs(q - t[left]) > 1e-7)
    result[invalid] = np.nan
    return result


def target_tilt(frame):
    """Recover desired thrust axis from logged body tilt-error, not Euler addition."""
    target = []
    for row in frame.itertuples():
        ex, ey = np.radians([row.err_x_deg, row.err_y_deg])
        theta = math.hypot(ex, ey)
        scale = math.sin(theta) / theta if theta > 1e-12 else 1.
        body_axis = (ey * scale, -ex * scale, math.cos(theta))
        q = euler_to_quat(*np.radians([row.pitch_deg, row.yaw_deg, row.roll_deg]))
        vx, vy, vz = quat_rotate(q, body_axis)
        target.append((math.degrees(-math.asin(np.clip(vy, -1., 1.))),
                       math.degrees(math.atan2(vx, vz))))
    result = np.asarray(target)
    # FLY is a sequence phase, not proof that the attitude loop is active.
    # Throttle idle can switch the loop OFF while retaining FLY; its cleared
    # last_error would otherwise make the measured body tilt look like a target.
    inactive = (frame.phase.to_numpy() == 0) | (frame.thrust_N.to_numpy() <= 0.)
    result[inactive] = np.nan
    return result


def ulog_data(path, frame, arm_t):
    names = ['vehicle_status', 'vehicle_gps_position', 'sensor_gps',
             'vehicle_local_position', 'actuator_outputs']
    u = ULog(str(path), message_name_filter_list=names)
    status = u.get_dataset('vehicle_status').data
    ix = np.flatnonzero(status['arming_state'] == 2)
    if not len(ix):
        raise ValueError('No PX4 armed samples')
    arm_us = float(status['timestamp'][ix[0]])
    topics = {d.name: d.data for d in u.data_list if d.name != 'actuator_outputs'}
    outputs = max((d for d in u.data_list if d.name == 'actuator_outputs'),
                  key=lambda d: len(d.data['timestamp'])).data
    # Match simultaneous A/B commands to the corresponding PX4 AUX PWM outputs.
    # The physical output delay is included, so this is an alignment estimate,
    # not a measurement of communication latency.
    qt = np.arange(0, frame.t_s.max() - arm_t, .05)
    pt = frame.t_s.to_numpy() - arm_t
    a = np.interp(qt, pt, frame.motor_a)
    b = np.interp(qt, pt, frame.motor_b)
    authority = np.interp(qt, pt, frame.offboard) > .5
    ut = outputs['timestamp'].astype(float) * 1e-6 - arm_us * 1e-6
    ua = (outputs['output[1]'] - 1000.) / 1000.
    ub = (outputs['output[0]'] - 1000.) / 1000.
    candidates = np.arange(-.8, .8001, .01)
    scores = []
    for shift in candidates:
        aa = interpolate_bounded(ut + shift, ua, qt, .3)
        bb = interpolate_bounded(ut + shift, ub, qt, .3)
        valid = np.isfinite(aa) & np.isfinite(bb) & authority
        scores.append(np.mean((aa[valid] - a[valid])**2 + (bb[valid] - b[valid])**2))
    shift = float(candidates[int(np.argmin(scores))])
    gps = topics.get('vehicle_gps_position', topics.get('sensor_gps'))
    valid_utc = gps['time_utc_usec'] > 1e15
    utc_offset = float(np.median(gps['time_utc_usec'][valid_utc].astype(float) -
                                 gps['timestamp'][valid_utc].astype(float))) * 1e-6
    epoch = arm_us * 1e-6 + utc_offset - shift
    alignment = dict(method='A/B command versus AUX2/AUX1 PWM in Offboard, common bounded shift',
                     px4_time_shift_to_pi_s=shift, motor_rms=math.sqrt(min(scores) / 2),
                     utc_method='median GPS UTC minus GPS publication timestamp',
                     approximate_timing_uncertainty_s=.15, pyulog_corruption=u.file_corruption)
    for data in list(topics.values()) + [outputs]:
        data['_t'] = data['timestamp'].astype(float) * 1e-6 - arm_us * 1e-6 + shift
    return topics, outputs, epoch, alignment


def gs_data(name, epoch, duration):
    if name is None:
        return [], [], dict(malformed_json_lines=0, nul_bytes_in_events=0)
    folder = ROOT / 'logs/ground' / name
    rows, bad = [], 0
    for line in (folder / 'telemetry.jsonl').read_text(encoding='utf-8').splitlines():
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except ValueError:
            bad += 1; continue
        if row.get('src') == 'pi' and 'ctl' in row and -3 <= row['t'] - epoch <= duration + 3:
            rows.append(row)
    text = (folder / 'events.txt').read_text(encoding='utf-8')
    events = []
    day = dt.datetime.fromtimestamp(epoch, KST).date()
    for match in re.finditer(r'(\d{2}:\d{2}:\d{2}\.\d{3})\s+([^\r\n\x00]+)', text):
        when = dt.datetime.fromisoformat(str(day) + 'T' + match[1]).replace(tzinfo=KST).timestamp()
        if -3 <= when - epoch <= duration + 3:
            events.append(dict(t_s=when - epoch, label=match[2], source='GS request/event'))
    return rows, events, dict(malformed_json_lines=bad, nul_bytes_in_events=text.count('\x00'))


def reports_gps_correction(reason):
    return isinstance(reason,str) and reason.startswith(('holding GPS','holding initial GPS reference',
        'following horizontal','holding test','holding stationary','GPS hold attitude priority'))


def decimation_indices(frame, signals, step=25):
    """One shared grid retaining extrema per block and every control-state edge."""
    n = len(frame)
    indices = set(range(0, n, step)); indices.add(n - 1)
    key_peaks = ['tilt_deg', 'rate_z_dps', 'thrust_N', 'height_m', 'position_error_norm_m', 'battery_V']
    for key in key_peaks:
        values = signals.get(key)
        if values is None:
            continue
        for start in range(0, n, step):
            block = values[start:start + step]
            if np.any(np.isfinite(block)):
                indices.add(start + int(np.nanargmin(block)))
                indices.add(start + int(np.nanargmax(block)))
    for key in ['armed', 'position_hold_enabled', 'altitude_hold_active', 'position_test_active']:
        if key in signals:
            indices.update((np.flatnonzero(np.diff(signals[key]) != 0) + 1).tolist())
    return np.array(sorted(indices))


def build_run(log_id, pi_name, interval, gs_name):
    run_id = 'U%d' % log_id
    folder = ROOT / 'logs/pi' / pi_name
    if pi_name not in CSV_CACHE:
        CSV_CACHE[pi_name] = pd.read_csv(folder / 'controller.csv', comment='#')
    native = CSV_CACHE[pi_name]
    first, last = armed_intervals(native)[interval]
    arm_t, stop_t = native.t_s.iloc[first], native.t_s.iloc[last]
    duration = float(stop_t - arm_t)
    frame = native[(native.t_s >= arm_t - 3) & (native.t_s <= stop_t + 3)].copy().reset_index(drop=True)
    t = frame.t_s.to_numpy() - arm_t
    path = next((ROOT / 'logs/px4').glob('px4_%03d_*.ulg' % log_id))
    topics, outputs, epoch, alignment = ulog_data(path, frame, arm_t)
    gps = topics.get('vehicle_gps_position', topics.get('sensor_gps'))
    local = topics['vehicle_local_position']
    gs, events, gs_quality = gs_data(gs_name, epoch, duration)
    cfg = yaml.safe_load((folder / 'settings/flight.yaml').read_text(encoding='utf-8'))
    gains = yaml.safe_load((folder / 'settings/gains.yaml').read_text(encoding='utf-8'))
    run_text = (folder / 'run.txt').read_text(encoding='utf-8')
    selected_gain = re.search(r'^gains:\s*(\S+)', run_text, re.M)[1]
    settings = dict(profile=selected_gain, attitude=gains['profiles'][selected_gain]['attitude'],
                    navigation=cfg.get('navigation'), altitude_hold=cfg.get('altitude_hold'),
                    source=(folder / 'settings').relative_to(ROOT).as_posix(),
                    version=re.search(r'^version:\s*(.*)', run_text, re.M)[1])
    vehicle = yaml.safe_load((folder / 'settings/vehicle.yaml').read_text(encoding='utf-8'))
    weight = vehicle['mass_properties']['mass_kg'] * 9.81
    values, labels, units = {}, {}, {}

    def add(key, y, label, unit):
        values[key] = np.asarray(y, dtype=float); labels[key] = label; units[key] = unit

    definitions = {
      'pitch_deg':('Pitch estimate','deg'), 'yaw_deg':('Yaw estimate','deg'), 'roll_deg':('Roll / axial heading','deg'),
      'tilt_deg':('Body tilt','deg'), 'err_x_deg':('Body-x attitude error','deg'), 'err_y_deg':('Body-y attitude error','deg'),
      'rate_x_dps':('Body-x rate','deg/s'), 'rate_y_dps':('Body-y rate','deg/s'), 'rate_z_dps':('Axial rate','deg/s'),
      'rate_target_x_dps':('Body-x rate target','deg/s'), 'rate_target_y_dps':('Body-y rate target','deg/s'),
      'gimbal_inner_deg':('Inner gimbal COMMAND','deg'), 'gimbal_outer_deg':('Outer gimbal COMMAND','deg'),
      'motor_a':('Upper motor A command','0–1'), 'motor_b':('Lower motor B command','0–1'),
      'thrust_N':('Commanded thrust','N'), 'tau_p_Nm':('Commanded axial torque','N m'),
      'height_m':('Fused relative HEIGHT','m'), 'height_target_m':('Applied height target','m'),
      'altitude_hold_target_m':('Selected ALT target','m'), 'climb_mps':('Climb estimate','m/s'),
      'throttle':('RC throttle','0–1'), 'stick_right':('RC right','−1–1'), 'stick_forward':('RC forward','−1–1'),
      'battery_V':('Battery voltage','V'), 'battery_A':('Battery current','A'),
      'position_error_x_m':('Held-target error x','m'), 'position_error_y_m':('Held-target error y','m'),
      'position_hold_enabled':('GPS HOLD selected','0/1'), 'position_hold_state':('GPS state code','code'),
      'altitude_hold_enabled':('ALT HOLD selected','0/1'), 'altitude_hold_active':('ALT HOLD active','0/1'),
      'position_test_active':('POSITION TEST active','0/1'), 'position_test_leg':('Test leg','index'),
      'sat_gimbal':('Gimbal allocation saturated','0/1'), 'sat_thrust':('Thrust allocation saturated','0/1'),
      'armed':('Armed','0/1'), 'state_age_s':('State age','s'), 'compute_s':('Controller compute time','s'),
    }
    for key, (label, unit) in definitions.items():
        if key in frame:
            add(key, frame[key], label, unit)
    desired = target_tilt(frame)
    add('pitch_target_deg', desired[:,0], 'Reconstructed pitch target', 'deg')
    add('yaw_target_deg', desired[:,1], 'Reconstructed yaw target', 'deg')
    if 'position_error_x_m' in frame:
        add('position_error_norm_m', np.hypot(frame.position_error_x_m, frame.position_error_y_m), 'Held-target XY error norm', 'm')
    for key, native_key, label, unit in [
        ('gps_hacc_m','eph','GNSS reported H.ACC','m'), ('gps_vacc_m','epv','GNSS reported V.ACC','m'),
        ('gps_satellites','satellites_used','GNSS satellites','count'),
        ('gps_alt_msl_m','altitude_msl_m','GNSS altitude MSL (not clearance)','m'),
        ('gps_fix','fix_type','GNSS fix type','code')]:
        add(key, interpolate_bounded(gps['_t'], gps[native_key], t, 1.5, step=key in ('gps_fix','gps_satellites')), label, unit)
    baseline = np.nanmedian(values['gps_alt_msl_m'][(t >= -3) & (t <= 0)])
    if not np.isfinite(baseline): baseline=values['gps_alt_msl_m'][np.flatnonzero(np.isfinite(values['gps_alt_msl_m']))[0]]
    add('gps_alt_change_m', values['gps_alt_msl_m'] - baseline, 'GNSS altitude change from pre-arm (not AGL)', 'm')
    add('horizontal_speed_mps', interpolate_bounded(local['_t'], np.hypot(local['vx'],local['vy']),t), 'Fused horizontal speed','m/s')
    add('local_xy_valid', interpolate_bounded(local['_t'],local['xy_valid'],t,step=True),'PX4 local XY valid','0/1')
    add('pwm_motor_a_us',interpolate_bounded(outputs['_t'],outputs['output[1]'],t,.3),'PX4 AUX2 / upper A PWM','us')
    add('pwm_motor_b_us',interpolate_bounded(outputs['_t'],outputs['output[0]'],t,.3),'PX4 AUX1 / lower B PWM','us')
    if gs:
        gt=np.array([r['t']-epoch for r in gs]); reasons=[r['ctl'].get('position_hold_reason','') for r in gs]
        correction=np.array([float(reports_gps_correction(v)) for v in reasons])
        priority=np.array([float('attitude priority' in v) for v in reasons])
        add('gps_correction_reported',interpolate_bounded(gt,correction,t,.3,step=True),'GPS correction reported by controller','0/1')
        add('attitude_priority_reported',interpolate_bounded(gt,priority,t,.3,step=True),'Attitude priority reported','0/1')
    # Retain controller transitions separately from operator request records.
    states={'position_hold_state':('GPS',('off','calibrating','ready','on','unavailable','suspended')),
            'altitude_hold_state':('ALT',('off','ready','on','unavailable')),
            'position_test_state':('TEST',('idle','running','settling','complete','stopped'))}
    for key,(prefix,names) in states.items():
        if key not in frame:continue
        state=frame[key].fillna(-1).astype(int).to_numpy()
        for i in np.flatnonzero(np.r_[True,np.diff(state)!=0]):
            label=names[state[i]] if 0<=state[i]<len(names) else 'unknown'
            events.append(dict(t_s=t[i],label=f'{prefix} controller state: {label}',source='Pi native state'))
    events.sort(key=lambda e:e['t_s'])
    groups=[
      ('attitude','Attitude and reconstructed targets',['pitch_deg','pitch_target_deg','yaw_deg','yaw_target_deg','tilt_deg']),
      ('rates','Body rates and rate targets',['rate_x_dps','rate_target_x_dps','rate_y_dps','rate_target_y_dps','rate_z_dps']),
      ('error','Attitude tracking error',['err_x_deg','err_y_deg']),
      ('gimbal','Gimbal commands (no angle feedback)',['gimbal_inner_deg','gimbal_outer_deg']),
      ('motor','Motor commands',['motor_a','motor_b']),
      ('thrust','Commanded thrust',['thrust_N']),
      ('height','Relative height / applied target',['height_m','height_target_m','altitude_hold_target_m']),
      ('gps_height','GNSS altitude change and climb',['gps_alt_change_m','climb_mps']),
      ('position','Horizontal error / speed',['position_error_x_m','position_error_y_m','position_error_norm_m','horizontal_speed_mps']),
      ('rc','Transmitter inputs',['throttle','stick_right','stick_forward']),
      ('battery','Battery',['battery_V','battery_A']),
      ('modes','Selection, correction and test states',['position_hold_enabled','gps_correction_reported','attitude_priority_reported','altitude_hold_active','position_test_active']),
      ('gps_quality','Navigation quality',['gps_hacc_m','gps_vacc_m','gps_satellites','local_xy_valid']),
      ('saturation','Allocation limits',['sat_gimbal','sat_thrust']),
      ('heading','Axial heading / spin',['roll_deg','rate_z_dps']),
      ('timing','Controller timing',['state_age_s','compute_s']),
    ]
    groups=[dict(id=i,title=title,signals=[k for k in keys if k in values]) for i,title,keys in groups]
    armed = (t>=0)&(t<=duration)
    selected=values.get('position_hold_enabled',np.zeros(len(t)))==1
    selected_error=values.get('position_error_norm_m',np.full(len(t),np.nan))[armed&selected]
    metrics=dict(armed_duration_s=duration, native_samples=int(armed.sum()),
                 tilt_rms_deg=float(np.sqrt(np.mean(frame.tilt_deg.to_numpy()[armed]**2))),
                 max_tilt_deg=float(frame.tilt_deg.to_numpy()[armed].max()),
                 max_height_m=float(frame.height_m.to_numpy()[armed].max()),
                 min_battery_v=float(frame.battery_V.to_numpy()[armed].min()),
                 gimbal_saturation_pct=float(100*frame.sat_gimbal.to_numpy()[armed].mean()),
                 gps_selected_s=float(np.sum(np.diff(t,prepend=t[0])[armed&selected])),
                 gps_max_error_m=float(np.nanmax(selected_error)) if np.any(np.isfinite(selected_error)) else None,
                 gps_final_error_m=float(selected_error[np.flatnonzero(np.isfinite(selected_error))[-1]]) if np.any(np.isfinite(selected_error)) else None,
                 max_horizontal_speed_mps=float(np.nanmax(values['horizontal_speed_mps'][armed])))
    powered = armed & (frame.thrust_N.to_numpy() > .5 * weight)
    metrics.update(powered_threshold_n=.5 * weight,
                   powered_duration_s=float(np.sum(np.diff(t,prepend=t[0])[powered])),
                   max_powered_tilt_deg=float(frame.tilt_deg.to_numpy()[powered].max()) if powered.any() else None,
                   max_powered_horizontal_speed_mps=float(np.nanmax(values['horizontal_speed_mps'][powered])) if powered.any() else None)
    notes=['Plots are clipped to ARM ±3 s; raw recordings remain unchanged.',
           'HEIGHT is frozen-reference relative altitude, not independently measured clearance.',
           'Gimbal curves are commands; actual ring angle and thrust are unmeasured.',
           'Reconstructed attitude target uses quaternion tilt error, not Euler-angle addition.',
           'PX4/Pi alignment uses motor commands; estimated timing uncertainty ±0.15 s.',
           'Interactive samples retain 25-sample block extrema; CSV/PNG retain native-rate data.']
    notes.append('Summary extrema use armed samples, including shutdown/handling before disarm. Powered metrics separately require commanded thrust >0.5 archived model weight; this does not prove airborne flight.')
    notes.append('GPS state code ON indicates selection; GS-derived correction and attitude-priority traces distinguish reported control activity from merely selected HOLD.')
    if log_id in (125,126,139):notes.append('Pi MCAP source has no closing footer; complete hash-matching source copied. CSV/PX4 are used here.')
    if gs_quality['malformed_json_lines']:notes.append(f"GS contains {gs_quality['malformed_json_lines']} malformed JSON line(s); excluded from derived telemetry only.")
    if gs_quality['nul_bytes_in_events']:notes.append('GS event file contains NUL padding; intact timestamped event text is retained in derived output.')
    if log_id==136:notes.append('GS radio GPS was stale; GNSS plots use onboard PX4 GPS instead.')
    if log_id==139:notes.append('Archived run settings confirm experimental GPS PI 0.05 / 0.10 / 0.01 and fast_plus inner integral cap 3 rad/s².')
    valid=values['local_xy_valid']==1
    x=frame.x_m.to_numpy().copy();y=frame.y_m.to_numpy().copy();x[~valid]=np.nan;y[~valid]=np.nan
    targetx=frame.get('position_target_x_m',frame.get('position_reference_x_m',pd.Series(np.full(len(t),np.nan)))).to_numpy().copy()
    targety=frame.get('position_target_y_m',frame.get('position_reference_y_m',pd.Series(np.full(len(t),np.nan)))).to_numpy().copy()
    targetx[~selected]=np.nan;targety[~selected]=np.nan
    mask=(gps['_t']>=-3)&(gps['_t']<=duration+3)&(gps['fix_type']>=3)
    lat=gps['latitude_deg'][mask];lon=gps['longitude_deg'][mask];gps_t=gps['_t'][mask]
    north=(lat-lat[0])*math.pi/180*6378137 if len(lat) else lat
    east=(lon-lon[0])*math.pi/180*6378137*math.cos(math.radians(lat[0])) if len(lat) else lon
    if len(gps_t):
        gaps=np.r_[False,np.diff(gps_t)>1.5]
        north=north.copy();east=east.copy();north[gaps]=np.nan;east[gaps]=np.nan
    idx=decimation_indices(frame,values)
    signals={k:dict(values=y[idx],label=labels[k],unit=units[k]) for k,y in values.items()}
    start_kst=dt.datetime.fromtimestamp(epoch,KST).isoformat(timespec='milliseconds')
    sources=dict(pi=folder.relative_to(ROOT).as_posix(),px4=path.relative_to(ROOT).as_posix(),
                 gs='logs/ground/'+gs_name if gs_name else None)
    result=dict(id=run_id,label=f'{run_id} · {start_kst[11:19]}',start_kst=start_kst,duration_s=duration,
                time_s=t[idx],signals=signals,groups=groups,events=events,settings=settings,metrics=metrics,
                notes=notes,sources=sources,alignment=alignment,quality=gs_quality,
                trajectory=dict(time_s=t[idx],x_m=x[idx],y_m=y[idx],target_x_m=targetx[idx],target_y_m=targety[idx],
                                gps_time_s=gps_t,north_m=north,east_m=east,lat=lat,lon=lon))
    write_json(run_id+'.json',result)
    export=frame.copy();export.insert(0,'time_from_arm_s',t)
    for key,value in values.items():
        if key not in export:export[key]=value
    export.to_csv(output_path(run_id+'.csv'),index=False,lineterminator='\n')
    plot_overview(run_id,result,t,values)
    plot_gps(run_id,result,t,x,y,targetx,targety,gps_t,north,east,values)
    return dict(id=run_id,label=result['label'],start_kst=start_kst,duration_s=duration,
                data_url='/out/session_20261106/'+run_id+'.json',csv_url='/out/session_20261106/'+run_id+'.csv',
                plots=dict(overview='/out/session_20261106/'+run_id+'_overview.png',gps='/out/session_20261106/'+run_id+'_gps.png'),
                metrics=metrics,notes=notes,events=events,settings=settings,sources=sources,alignment=alignment)


def plot_overview(run_id,data,t,values):
    groups=data['groups']
    row_count=math.ceil(len(groups)/2)
    fig,axs=plt.subplots(row_count,2,figsize=(17,3.15*row_count),sharex=True,layout='constrained')
    colors=plt.rcParams['axes.prop_cycle'].by_key()['color']
    for ax,group in zip(axs.flat,groups):
        for j,key in enumerate(group['signals']):
            label=data['signals'][key]['label']+' ['+data['signals'][key]['unit']+']'
            ax.plot(t,values[key],lw=.8,alpha=.9,label=label,color=colors[j%len(colors)])
        ax.set_title(group['title'],loc='left',fontsize=10,fontweight='bold')
        ax.axvline(0,color='#444',ls='--',lw=.6);ax.axvline(data['duration_s'],color='#444',ls='--',lw=.6)
        ax.grid(alpha=.2)
        if group['signals']:ax.legend(fontsize=6,loc='upper right',ncol=2)
        else:ax.text(.5,.5,'Not recorded in this run',ha='center',transform=ax.transAxes,color='#666')
        ax.set_xlim(t[0],t[-1])
    for ax in axs[-1]:ax.set_xlabel('Seconds from Pi ARM')
    fig.suptitle(f"{data['label']} KST | {data['duration_s']:.2f} s armed | archived {data['settings']['profile']}\n"
                 'Native Pi controller samples; onboard PX4 navigation; commands are not measured actuator angles',fontsize=14)
    fig.savefig(output_path(run_id+'_overview.png'),dpi=140);plt.close(fig)


def plot_gps(run_id,data,t,x,y,tx,ty,gt,north,east,values):
    fig,axs=plt.subplots(3,2,figsize=(14,13),layout='constrained')
    a=axs[0,0];a.plot(x,y,lw=1,label='GNSS-aided local XY');a.plot(tx,ty,'--',label='Selected controller target')
    target_points=np.unique(np.c_[tx,ty][np.isfinite(tx)&np.isfinite(ty)],axis=0)
    if len(target_points):a.scatter(target_points[:,0],target_points[:,1],marker='x',s=90,color='#d55e00',label='HOLD ON / test target',zorder=5)
    for label,xx,yy in [('ARM',x[np.argmin(abs(t))],y[np.argmin(abs(t))]),('end',x[-1],y[-1])]:
        if np.isfinite(xx+yy):a.scatter([xx],[yy],s=30);a.annotate(label,(xx,yy))
    a.set(xlabel='Bridge-start x / forward (m)',ylabel='Bridge-start y / left (m)',title='Fused local trajectory / held target');a.axis('equal');a.legend(fontsize=8)
    a=axs[0,1];a.plot(east,north,lw=1);a.set(xlabel='East displacement (m)',ylabel='North displacement (m)',title='Onboard GNSS from first plotted sample');a.axis('equal')
    for ax,keys,title in [
       (axs[1,0],['position_error_x_m','position_error_y_m','position_error_norm_m'],'Held target error'),
       (axs[1,1],['height_m','height_target_m','gps_alt_change_m'],'Relative altitude comparison (not ground clearance)'),
       (axs[2,0],['position_hold_enabled','gps_correction_reported','attitude_priority_reported','altitude_hold_active','position_test_active'],'Selections and actual controller reports'),
       (axs[2,1],['gps_hacc_m','gps_vacc_m','horizontal_speed_mps'],'GNSS reported accuracy / fused horizontal speed')]:
        for key in keys:
            if key in values:ax.plot(t,values[key],lw=.9,label=data['signals'][key]['label']+' ['+data['signals'][key]['unit']+']')
        ax.set_title(title);ax.set_xlabel('Seconds from Pi ARM')
        if any(key in values for key in keys):ax.legend(fontsize=7)
        else:ax.text(.5,.5,'Not recorded in this run',ha='center',transform=ax.transAxes,color='#666')
    for ax in axs.flat:ax.grid(alpha=.2)
    fig.suptitle(data['label']+' KST | original full flight interval',fontsize=14)
    fig.savefig(output_path(run_id+'_gps.png'),dpi=150);plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--only',type=int,action='append')
    parser.add_argument('--historical',action='store_true')
    args=parser.parse_args()
    runs=[];historical=[]
    publish_progress = not (OUT/'index.json').exists()
    for entry in RUNS:
        if args.only and entry[0] not in args.only:continue
        print('Building U%d'%entry[0],flush=True)
        runs.append(build_run(*entry))
        if not args.only and publish_progress:
            write_json('index.json',dict(date='2026-11-06',status='building',expected_runs=8,
                                         runs=runs,historical_updates=historical))
    if args.historical:
        for entry in HISTORICAL:
            print('Building recovered U%d'%entry[0],flush=True)
            historical.append(build_run(*entry))
    if not args.only:
        index=dict(date='2026-11-06',status='complete',created_kst=dt.datetime.now(KST).isoformat(timespec='seconds'),
                   scope='All eight identified November 6 flights; originals preserved, display idle tails clipped',
                   runs=runs,historical_updates=historical,
                   acquisition='/logs/bench/20261106_full_acquisition/acquisition_verified.json',
                   state_codes=dict(gps=['off','calibrating','ready','on','unavailable','suspended'],altitude=['off','ready','on','unavailable']))
        write_json('index.json',index)
        pd.DataFrame([dict(id=r['id'],start_kst=r['start_kst'],**r['metrics']) for r in runs]).to_csv(output_path('summary.csv'),index=False,lineterminator='\n')
    print('Complete',flush=True)


if __name__=='__main__':main()
