"""Offline counterfactual lateral braking from October 11 return events.

python tools/analysis/r6b_r9_braking.py

All variants switch at the same pre-crossing state and inherit the candidate's
controller memory and physical actuator history. A crest is identified in
hindsight; a 1-degree reversal confirmation is identifiable at its timestamp.
"""
import copy
import csv
import hashlib
import json
import math
import os
from collections import deque
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from lean_response import allocated_body_moment, modelled
from r6b_r9_prediction import (
    PLANT_STEP, TRAIN, UPRIGHT, advance, dataset, fit_model, physical_interval,
    plant_command, prepare, projection, training_part,
)
from r6b_r9_return_models import origin as crossing_origin
from r6b_r9_returns import detect_returns, load_run
from tvc_control.control.mathx import attitude_error, quat_normalize
from tvc_control.control.types import EstimatedState
from tvc_control.physics.rigidbody import dynamics, rk4_step
from verify_cleanup import local

OUT = 'out/r6b_r9_braking_20261103'
VARIANTS = {
    'candidate': (3.,6.,3.5), 'angle_2': (2.,6.,3.5), 'rate_8': (3.,8.,3.5),
    'lpf_5': (3.,6.,5.), 'angle_2_rate_8': (2.,8.,3.5), 'angle_2_lpf_5': (2.,6.,5.),
    'rate_8_lpf_5': (3.,8.,5.), 'fast': (2.,8.,5.),
}
ORIGINS = {'crest':'peak_idx','confirmed_return':'peak_confirm_idx'}
PLANTS = ('physical','empirical')


def initial_state(run,event,index):
    return crossing_origin(run,dict(event,cross_idx=index))


def command_prefix(run,index,delay_s):
    t = run['log']['time']
    a = max(0,int(np.searchsorted(t,t[index]-delay_s))-1)
    return [(t[k],run['nominal'][k].copy()) for k in range(a,index)]


def configure(ctrl,variant):
    """Switch coefficients; keep prior normalized TPT states, integral and allocation."""
    angle,rate,hz = VARIANTS[variant]
    a = ctrl.controller.attitude
    for pid in (a.pid_pitch_angle,a.pid_yaw_angle):
        pid.kp = angle
    for pid in (a.pid_pitch_rate,a.pid_yaw_rate):
        pid.kp = rate
    for filt in (a.lowpass_x,a.lowpass_y):
        filt.cutoff_hz = hz


def disturbed_interval(x,chain,pending,t,elapsed,cmd,delay,p,env):
    if env is None:
        return physical_interval(x,chain,pending,t,elapsed,cmd,delay,p)
    # Identical repository RK4 update with the optional external wrench used
    # only for separately labelled hypothetical disturbance challenges.
    pending.append((t,cmd))
    n = max(1,round(elapsed/PLANT_STEP))
    h = elapsed/n
    for j in range(n):
        sub = t+j*h
        while len(pending)>1 and pending[1][0]<=sub-delay:
            pending.popleft()
        rings,force,moment = chain.update(*pending[0][1],h)
        x = rk4_step(dynamics,sub,x,h,force,rings,p,moment,env,chain.gimbal.accel)
        x[6:10] = quat_normalize(x[6:10])
    return x


def recovery(t,err,rate):
    first = None
    for k,good in enumerate((err<=3.) & (rate<=10.)):
        if good:
            if first is None:
                first = k
            if t[k]-t[first]>=1.-1e-9:
                return float(t[first]),float(t[k])
        else:
            first = None
    return None,None


def summarize(trace):
    t,signed = trace['time'],trace['signed_deg']
    cross = np.flatnonzero((signed<=0.) & (t<=3.+1e-9))
    first = int(cross[0]) if len(cross) else None
    tilt,rate = trace['tilt_deg'],trace['rate_dps']
    dwell_start,dwell_confirm = recovery(t,trace['tracking_error_deg'],rate)
    settled_before_cross = dwell_confirm is not None and dwell_confirm<=3.+1e-9 and (
        first is None or dwell_confirm<=t[first])
    if settled_before_cross:
        first = None
    sat = trace['sat'][:-1]
    dt = np.diff(t)
    end_s = float(t[-1])
    result = dict(cross_s=None,cross_speed_dps=None,cross_projected_rate_dps=None,
                  max_opposite_deg=None,postcross_lower_bound_deg=None,postcross_complete=False,
                  cross_total_tilt_deg=None,sat_until_cross_s=None,
                  reached_tilt_stop=bool(tilt[-1]>=45.),simulated_s=end_s,
                  max_tilt_deg=float(max(tilt)),sat_s=float(dt@sat),
                  max_opposite_fixed_5s_deg=max(0.,-float(min(signed))) if end_s>=5.-1e-9 else None,
                  sat_fraction=float((dt@sat)/end_s) if end_s else None,
                  recovery_dwell_start_s=dwell_start,recovery_confirmed_s=dwell_confirm,
                  recovery_status='confirmed' if dwell_confirm is not None else 'right_censored_at_rollout_end')
    if first is None:
        result['status'] = ('settled_before_cross' if settled_before_cross else
                            'tip_before_cross' if result['reached_tilt_stop'] else 'no_cross_before_3s')
        return result
    if first==0:
        raise ValueError('Counterfactual began after the projection crossing')
    stop = min(float(t[first]+2.),end_s)
    ix = np.flatnonzero((t>=t[first])&(t<=stop+1e-10))
    minimum = min(float(signed[ix].min()),float(np.interp(stop,t,signed)))
    observed = max(0.,-minimum)
    complete = end_s>=t[first]+2.-1e-8
    result.update(cross_s=float(t[first]),cross_speed_dps=float(rate[first]),
                  cross_projected_rate_dps=float((signed[first]-signed[first-1])/dt[first-1]),
                  cross_total_tilt_deg=float(tilt[first]),sat_until_cross_s=float(dt[:first]@sat[:first]),
                  status='crossed_complete' if complete else 'tip_or_horizon_censored',
                  max_opposite_deg=observed if complete else None,
                  postcross_lower_bound_deg=None if complete else observed,postcross_complete=bool(complete))
    return result


def simulate(initial,variant,plant,empirical=None,prefix_commands=None,*,physical_params=None,transport_s=None,env=None):
    """No post-origin log is accessible. Return metrics and arrays sampled at control steps."""
    ctrl = copy.deepcopy(initial.controller)
    configure(ctrl,variant)
    p = initial.params if physical_params is None else physical_params
    delay = initial.delay if transport_s is None else transport_s
    if plant=='physical':
        chain,pending = copy.deepcopy(initial.actuators)
    elif plant=='empirical':
        gain,stiffness,damping,bias = np.array(empirical['coefficients']).T
        plain = modelled(p)
        history = deque(prefix_commands)
    else:
        raise ValueError(plant)
    state = np.r_[[0.,0.,1.],np.zeros(3),initial.q,initial.omega]
    grid = np.linspace(0.,5.,1+round(5./initial.dt))
    dt = float(grid[1])
    columns = ('time','signed_deg','tilt_deg','rate_dps','tracking_error_deg','sat','inner_deg','outer_deg')
    samples = []
    for k,t in enumerate(grid):
        q,w = state[6:10],state[10:13]
        vector = np.degrees(projection(q))
        tilt = np.linalg.norm(vector)
        cmd,_ = ctrl.step(EstimatedState(quat=q,omega_b=w),dt,True,initial.pilot)
        error = np.linalg.norm(ctrl.controller.attitude.last_error[:2])
        samples.append((t,vector@initial.direction,tilt,np.degrees(np.linalg.norm(w[:2])),
                        np.degrees(error),int(cmd.sat_gimbal),np.degrees(cmd.gimbal_inner_rad),
                        np.degrees(cmd.gimbal_outer_rad)))
        if tilt>=45. or k==len(grid)-1:
            break
        if plant=='physical':
            command = plant_command(p,initial.limit,(cmd.motor_a,cmd.motor_b),
                                    (cmd.gimbal_inner_rad,cmd.gimbal_outer_rad))
            state = disturbed_interval(state,chain,pending,initial.t+t,dt,command,delay,p,env)
        else:
            moment = allocated_body_moment((cmd.gimbal_inner_rad,cmd.gimbal_outer_rad),cmd.thrust_n,cmd.tau_p_nm,plain)
            cmd_acc = (moment[0]/p.Ix,moment[1]/p.Iy)
            history.append((initial.t+t,cmd_acc))
            while len(history)>1 and history[1][0]<=initial.t+t-empirical['delay_s']:
                history.popleft()
            body_tilt = -np.array(attitude_error(q,UPRIGHT)[:2])
            acc = gain*history[0][1]-stiffness*body_tilt-damping*w[:2]+bias
            next_w = w.copy()
            next_w[:2] += dt*acc
            state[6:10] = advance(q,.5*(w+next_w),dt)
            state[10:] = next_w
    trace = dict(zip(columns,np.array(samples).T))
    if not np.isfinite(np.asarray(samples)).all():
        raise ValueError('Nonfinite trajectory')
    return summarize(trace),trace


def event_batch(args):
    info,initial,prefix,empirical = args
    rows,focus = [],[]
    for plant in PLANTS:
        for variant in VARIANTS:
            metrics,trace = simulate(initial,variant,plant,empirical,prefix)
            rows.append(dict(info,plant=plant,variant=variant,**metrics))
            # Keep full traces for the two published disturbances, summary rows for all.
            if info['focus']:
                keys = tuple(trace)
                for sample in zip(*(trace[s] for s in keys)):
                    focus.append(dict(run=info['run'],trigger_idx=info['trigger_idx'],origin=info['origin'],
                                      plant=plant,variant=variant,**dict(zip(keys,sample))))
    return rows,focus


def write_table(name,rows):
    with local(OUT+'/'+name).open('w',newline='',encoding='utf-8') as f:
        keys = list(dict.fromkeys(k for row in rows for k in row))
        writer = csv.DictWriter(f,fieldnames=keys,lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def aggregate(rows):
    groups = sorted({(r['run'],r['origin'],r['plant'],r['variant']) for r in rows})
    output=[]
    for run,origin,plant,variant in groups:
        selected = [r for r in rows if r['run']==run and r['origin']==origin and r['plant']==plant and r['variant']==variant]
        candidate = {r['trigger_idx']:r for r in rows if r['run']==run and r['origin']==origin and r['plant']==plant and r['variant']=='candidate'}
        simulated = [r for r in selected if r.get('simulated_s') is not None]
        paired = [(r,candidate[r['trigger_idx']]) for r in simulated if r.get('max_opposite_deg') is not None
                  and candidate[r['trigger_idx']].get('max_opposite_deg') is not None]
        delta = [r['max_opposite_deg']-c['max_opposite_deg'] for r,c in paired]
        speed_delta = [r['cross_speed_dps']-c['cross_speed_dps'] for r,c in paired]
        completed_recovery = [r['recovery_confirmed_s'] for r in simulated if r['recovery_confirmed_s'] is not None]
        sat_changes = [r['sat_s']-candidate[r['trigger_idx']]['sat_s'] for r in simulated]
        fixed = [r['max_opposite_fixed_5s_deg']-candidate[r['trigger_idx']]['max_opposite_fixed_5s_deg']
                 for r in simulated if r['max_opposite_fixed_5s_deg'] is not None and
                 candidate[r['trigger_idx']]['max_opposite_fixed_5s_deg'] is not None]
        output.append(dict(run=run,origin=origin,plant=plant,variant=variant,triggers=len(selected),simulated=len(simulated),
                      crossed=sum(r['cross_s'] is not None for r in simulated),complete_postcross=sum(r['postcross_complete'] for r in simulated),
                      paired_complete=len(paired),mean_delta_opposite_deg=float(np.mean(delta)) if delta else None,
                      median_delta_opposite_deg=float(np.median(delta)) if delta else None,
                      less_rebound_than_candidate=sum(x< -1e-8 for x in delta),more_rebound_than_candidate=sum(x>1e-8 for x in delta),
                      mean_delta_cross_speed_dps=float(np.mean(speed_delta)) if speed_delta else None,
                      fixed_5s_paired_n=len(fixed),
                      mean_delta_fixed_5s_opposite_deg=float(np.mean(fixed)) if fixed else None,
                      mean_sat_s=float(np.mean([r['sat_s'] for r in simulated])) if simulated else None,
                      mean_delta_sat_s=float(np.mean(sat_changes)) if sat_changes else None,
                      recovery_confirmed_n=len(completed_recovery),
                      median_recovery_confirmation_s=float(np.median(completed_recovery)) if completed_recovery else None,
                      tilt_stop_n=sum(r['reached_tilt_stop'] for r in simulated)))
    return output


def baseline_accuracy(rows):
    groups = sorted({(r['run'],r['origin'],r['plant']) for r in rows})
    result = []
    for run,origin,plant in groups:
        selected = [r for r in rows if (r['run'],r['origin'],r['plant'],r['variant'])==
                    (run,origin,plant,'candidate') and r.get('simulated_s') is not None]
        both = [r for r in selected if r['observed_2s_deg'] is not None and r['max_opposite_deg'] is not None]
        error = [r['max_opposite_deg']-r['observed_2s_deg'] for r in both]
        crossed = [r for r in selected if r['cross_s'] is not None and r['observed_cross_after_arm_s'] is not None]
        rate_error = [r['cross_speed_dps']-r['observed_cross_speed_dps'] for r in crossed]
        time_error = [r['after_arm_s']+r['cross_s']-r['observed_cross_after_arm_s'] for r in crossed]
        bounds = [r['observed_lower_bound_deg']-r['max_opposite_deg'] for r in selected
                  if r['observed_lower_bound_deg'] is not None and r['max_opposite_deg'] is not None]
        result.append(dict(run=run,origin=origin,plant=plant,simulated=len(selected),observed_complete=sum(
            r['observed_2s_deg'] is not None for r in selected),scored_complete=len(both),
            amplitude_mae_deg=float(np.mean(np.abs(error))) if error else None,
            amplitude_bias_deg=float(np.mean(error)) if error else None,
            crossings_observed_and_predicted=len(crossed),
            crossing_rate_mae_dps=float(np.mean(np.abs(rate_error))) if rate_error else None,
            crossing_time_mae_s=float(np.mean(np.abs(time_error))) if time_error else None,
            censored_with_prediction=len(bounds),below_observed_bound=sum(x>1e-8 for x in bounds),
            worst_censored_shortfall_deg=max([0.]+bounds) if bounds else None))
    return result


def main():
    local(OUT).mkdir(parents=True,exist_ok=True)
    parts = [training_part(dataset(label),window) for label,window in TRAIN.items()]
    empirical = fit_model(parts)
    metadata = dict(matrix=VARIANTS,fixed_integral_gain=4.8,fixed_derivative_gain=0.,empirical=empirical,
                    empirical_training_windows=TRAIN,run_hashes={},prefix_replay={},
                    method='Pre-crossing coefficient switch from reconstructed candidate history, with no resets. Crest localization uses retrospective information. Confirmation after at least 1 degree of radial return is causal; direction is fixed to the then-known crest. Future stick held at origin and cadence inferred from last second, no future states or repeated pushes. Candidate impulse history is not known. Nominal free-space nonlinear actuator/rigidbody, separate earlier-run fitted lateral plant. Fixed 5 s forward, first signed crossing by 3 s, actual kinematic tilt stop at 45 deg. Recovery confirms tilt target error <=3 deg and lateral rate <=10 deg/s continuously for 1 s. Censored/absent outcomes excluded from paired amplitudes with denominators shown. These are abrupt offline interventions, not full-flight retunes.')
    queued,rows = [],[]
    for run_name in ('R6b','R9'):
        data = dataset(run_name)
        d = load_run(run_name)
        events = detect_returns(d)
        indices = {e[k] for e in events for k in ORIGINS.values() if e[k] is not None}
        metadata['run_hashes'][run_name]=data['hashes']
        metadata['prefix_replay'][run_name] = prepare(data,indices)
        for e in events:
            focus = ((run_name=='R6b' and e['peak_s'] is not None and abs(e['peak_s']-61.5236)<.03) or
                     (run_name=='R9' and e['peak_s'] is not None and abs(e['peak_s']-93.8648)<.03))
            for origin,key in ORIGINS.items():
                index = e[key]
                info = dict(run=run_name,trigger_idx=e['trigger_idx'],origin=origin,origin_idx=index,
                            after_arm_s=float(d['time'][index]) if index is not None else None,
                            observed_status=e['status'],observed_cross_after_arm_s=e['cross_s'],
                            observed_cross_speed_dps=e['cross_speed_dps'],observed_2s_deg=e['max_opposite_deg'],
                            observed_lower_bound_deg=e['opposite_lower_bound_deg'] if not e['window_complete'] else None,
                            focus=focus)
                if index is None or (e['cross_idx'] is not None and index>=e['cross_idx']):
                    for plant in PLANTS:
                        for variant in VARIANTS:
                            rows.append(dict(info,plant=plant,variant=variant,status='unconfirmed_or_not_precrossing'))
                    continue
                state = initial_state(data,e,index)
                if projection(state.q)@state.direction<=0:
                    raise ValueError('Nonpositive initial projection')
                queued.append((info,state,command_prefix(data,index,empirical['delay_s']),empirical))
    focus=[]
    workers=min(8,os.cpu_count() or 1)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        for i,(batch,trace) in enumerate(pool.map(event_batch,queued)):
            rows.extend(batch)
            focus.extend(trace)
            if (i+1)%10==0:
                print(f'Completed {i+1}/{len(queued)} pre-crossing origins',flush=True)
    write_table('events.csv',rows)
    write_table('variant_summary.csv',aggregate(rows))
    write_table('baseline_accuracy.csv',baseline_accuracy(rows))
    write_table('focal_traces.csv',focus)
    scripts = ('r6b_r9_braking.py','r6b_r9_return_models.py','r6b_r9_prediction.py','r6b_r9_returns.py')
    metadata['sources_sha256'] = {s:hashlib.sha256(local('tools/analysis/'+s).read_bytes()).hexdigest() for s in scripts}
    local(OUT+'/parameters.json').write_text(json.dumps(metadata,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    print(local(OUT+'/variant_summary.csv'))


if __name__=='__main__':
    main()

