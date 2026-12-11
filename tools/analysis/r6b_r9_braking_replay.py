"""Replay gain/filter choices on the same recorded state and pilot histories.

Source the ROS Jazzy workspace containing px4_msgs and tvc_msgs, then run
PYTHONNOUSERSITE=1 python3 tools/analysis/r6b_r9_braking_replay.py.
No node is started. Each variant's own integrator freezes on its own saturation.
"""
import csv
from dataclasses import replace
import hashlib
import json

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from flight_evidence import RUNS
from r6b_r9_recovery import read_bag
from r6b_r9_returns import detect_returns, load_run
from tvc_control.config import load_flight_profile, load_gains, load_vehicle_params
from tvc_control.control.flight import FlightController, Pilot
from verify_cleanup import local

OUT = 'out/r6b_r9_braking_20261103/replay'
VARIANTS = {'candidate':(3.,6.,3.5),'angle_2':(2.,6.,3.5),'rate_8':(3.,8.,3.5),
            'lpf_5':(3.,6.,5.),'angle_2_rate_8':(2.,8.,3.5),'angle_2_lpf_5':(2.,6.,5.),
            'rate_8_lpf_5':(3.,8.,5.),'fast':(2.,8.,5.)}


def tilt_vectors(axis):
    h = np.hypot(axis[:,0],axis[:,1])
    scale = np.divide(np.arctan2(h,axis[:,2]),h,out=np.ones_like(h),where=h>0)
    return np.column_stack((-axis[:,1]*scale,axis[:,0]*scale))


def tilt_jacobian(q):
    """Jacobian of logged world tilt with respect to instantaneous body x,y rotation.

    J alpha isolates the angular-acceleration command contribution to world
    tilt curvature. The kinematic (dJ/dt) omega term is not a commanded torque.
    """
    r = Rotation.from_quat(q[:,[1,2,3,0]]).as_matrix()
    eps = 1.e-5
    columns = []
    for d in (-r[:,:,1],r[:,:,0]):
        plus = r[:,:,2]*np.cos(eps) + d*np.sin(eps)
        minus = r[:,:,2]*np.cos(eps) - d*np.sin(eps)
        columns.append((tilt_vectors(plus)-tilt_vectors(minus))/(2*eps))
    return np.stack(columns,axis=2)


def read_histories(run):
    folder=local('logs/pi/20261010_'+RUNS[run])
    d=load_run(run)
    bag=read_bag(folder)
    stamps=np.rint(d['stamp_s']*1e6).astype('int64')
    states=[bag['/tvc/state'].get(us) for us in stamps]
    q=np.array([s.quat if s is not None else (1.,0.,0.,0.) for s in states])
    jac=tilt_jacobian(q)
    check=tilt_vectors(Rotation.from_quat(q[:,[1,2,3,0]]).as_matrix()[:,:,2])
    ok=np.array([s is not None for s in states])
    assert np.max(np.abs(np.degrees(check[ok])-d['vector'][ok]))<1.e-8
    pilots=[Pilot(float(x) if np.isfinite(x) else None,r,p)
            for x,r,p in zip(d['throttle'],d['stick_right'],d['stick_forward'])]
    dt=np.r_[.01,np.clip(np.diff(stamps/1.e6),.002,.05)]
    return folder,d,states,pilots,dt,jac


def get_trace(d,states,pilots,dt,params,profile,gains,control):
    fc=FlightController(params,gains,profile,**control)
    fc.warm_up()
    n=len(dt)
    trace={k:np.full((n,2),np.nan) for k in ('raw','filtered','bounded','angles')}
    trace.update(sat=np.full(n,np.nan),thrust=np.full(n,np.nan))
    active=(d['armed']==1)&(d['phase']==3)&(d['fraction']>0)
    inertia=np.array([params.Ix,params.Iy])
    for i,state in enumerate(states):
        if state is None:
            if active[i]:
                raise ValueError(f'Missing active state at sample {i}')
            continue
        engaged=d['armed'][i]==1 and d['offboard'][i]==1
        cmd,_=fc.step(state,dt[i],engaged,pilots[i])
        if not active[i]:
            continue
        att=fc.controller.attitude
        assert gains.kd_rate==0.
        trace['raw'][i]=np.degrees([pid.kp*(att.last_rate_des[k]-state.omega_b[k])+pid.ki*pid.integral
                                    for k,pid in enumerate((att.pid_pitch_rate,att.pid_yaw_rate))])
        trace['filtered'][i]=np.degrees(att.last_alloc.requested_moment[:2]/inertia)
        trace['bounded'][i]=np.degrees(att.last_alloc.achieved_moment[:2]/inertia)
        trace['angles'][i]=np.degrees([cmd.gimbal_inner_rad,cmd.gimbal_outer_rad])
        trace['sat'][i]=float(cmd.sat_gimbal)
        trace['thrust'][i]=cmd.thrust_n
    return trace


def efforts(trace,d):
    active=np.flatnonzero(np.isfinite(trace['sat']))
    angles=trace['angles']
    jj=active[1:][np.diff(active)==1]
    seconds=d['time'][jj]-d['time'][jj-1]
    slew=np.linalg.norm((angles[jj]-angles[jj-1])/seconds[:,None],axis=1)
    logged=np.column_stack((d['gimbal_inner_deg'],d['gimbal_outer_deg']))
    return dict(active_samples=len(active),ring_pair_rms_deg=float(np.sqrt(np.mean(np.sum(angles[active]**2,axis=1)))),
                command_slew_p95_dps=float(np.percentile(slew,95)),sat_fraction=float(trace['sat'][active].mean()),
                ring_max_abs_diff_from_logged_deg=float(np.max(np.abs(angles[active]-logged[active]))),
                thrust_max_abs_diff_from_logged_N=float(np.max(np.abs(trace['thrust'][active]-d['thrust_N'][active]))))


def last_brake_onset(t,s,start,end):
    """Start of the uninterrupted outward-positive command at crossing, from trigger.

    If already positive at the first sample we can report only a lower bound on
    the lead time. Nonpositive at crossing has no such onset.
    """
    if s[end]<=0:
        return None,False
    before=np.flatnonzero(s[start:end+1]<=0)
    onset=start+before[-1]+1 if len(before) else start
    return float(t[onset]),bool(not len(before))


def event_measurements(run,n,event,d,jac,trace):
    i,p,k=event['trigger_idx'],event['peak_idx'],event['cross_idx']
    row=dict(run=run,event_id=f'{run}-near_weight_neutral-{n:02d}',trigger_s=event['trigger_s'],
             cross_s=event['cross_s'],detection_status=event['status'],near_vertical=event['near_vertical'])
    if k is None:
        return row
    direction=[event['direction_x'],event['direction_y']]
    projection=np.einsum('j,ijk->ik',direction,jac[i:k+1])
    t=d['time'][i:k+1]
    a=p-i
    for key in ('raw','filtered','bounded'):
        s=np.sum(trace[key][i:k+1]*projection,axis=1)
        start,left=last_brake_onset(t,s,0,len(t)-1)
        row[key+'_onset_s']=start
        row[key+'_lead_ms']=None if start is None else 1000.*(t[-1]-start)
        row[key+'_onset_left_censored']=left
        row[key+'_at_trigger_dps2']=float(s[0])
        row[key+'_at_peak_dps2']=float(s[a])
        row[key+'_at_cross_dps2']=float(s[-1])
        if key=='bounded':
            row['positive_bounded_impulse_dps']=float(np.trapz(np.maximum(s[a:],0.),t[a:]))
            row['signed_bounded_impulse_dps']=float(np.trapz(s[a:],t[a:]))
    row['unmet_projection_at_cross_dps2']=row['filtered_at_cross_dps2']-row['bounded_at_cross_dps2']
    row['cross_saturated']=bool(trace['sat'][k])
    row['sat_fraction_peak_to_cross']=float(np.mean(trace['sat'][p:k+1]))
    row['ring_headroom_at_cross_deg']=float(trace['headroom'][k])
    return row


def summary(rows,baseline):
    paired=[(r,b) for r,b in zip(rows,baseline) if r['cross_s'] is not None]
    out={'crossings':len(paired)}
    for key in ('bounded_lead_ms','bounded_at_cross_dps2','unmet_projection_at_cross_dps2',
                'positive_bounded_impulse_dps','sat_fraction_peak_to_cross','ring_headroom_at_cross_deg'):
        vals=[r[key]-b[key] for r,b in paired if r[key] is not None and b[key] is not None]
        out[key+'_paired_delta']=dict(n=len(vals),median=float(np.median(vals)) if vals else None,
                                      greater=sum(v>1.e-8 for v in vals),less=sum(v < -1.e-8 for v in vals))
    out['positive_bounded_at_cross']=sum(r['bounded_at_cross_dps2']>0 for r,b in paired)
    out['saturated_at_cross']=sum(r['cross_saturated'] for r,b in paired)
    out['outward_bounded_at_peak']=sum(r['bounded_at_peak_dps2']>0 for r,b in paired)
    return out


def write_csv(name,rows):
    fields=list(dict.fromkeys(k for r in rows for k in r))
    with local(OUT+'/'+name).open('w',encoding='utf-8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=fields,lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def main():
    local(OUT).mkdir(exist_ok=True,parents=True)
    # At upright with zero heading the world tilt axes are the body x,y axes;
    # a quarter turn about vertical rotates their sensitivities by 90 degrees.
    qs=np.array([[1.,0.,0.,0.],[np.sqrt(.5),0.,0.,np.sqrt(.5)]])
    assert np.allclose(tilt_jacobian(qs),[np.eye(2),[[0.,-1.],[1.,0.]]],atol=1.e-8)
    description=dict(variants={k:list(v) for k,v in VARIANTS.items()},
        definition='angle P, rate P, command lowpass Hz. Same lateral I=4.8, D=0, roll loop, PWM map, ring limits and pilot inputs. Full controller is fed each archived sensor state and pilot input from startup. Its ring commands do not influence the next measured state.',
        projection='Positive along the event crest is an outward command that can brake its inward motion. The instantaneous world-tilt Jacobian projects model angular acceleration from both body axes. It excludes kinematic J-dot times omega and unmeasured force. Pre-crest values use the retrospectively established event direction.',
        onset='Start of last uninterrupted positive projected command at crossing, from trigger. A positive first available sample left-censors the onset. An absent onset means no positive command at crossing. Positive impulse is the integral of positive bounded model command between crest and crossing.',
        evidence='Gimbal saturation/headroom are allocator quantities. Ring speed is requested motion; it is not measured servo speed. Lobes sharing a run or overlapping clocks are not independent trials.',
        inputs={},runs={},source_sha256={name:hashlib.sha256(local(name).read_bytes()).hexdigest()
              for name in ('tools/analysis/r6b_r9_braking_replay.py','tools/analysis/r6b_r9_returns.py',
                           'tools/analysis/r6b_r9_recovery.py',
                           'out/r6b_r9_all_returns_20261103/detection.json')})
    all_rows=[]
    focus_trace=[]
    detector=json.loads(local('out/r6b_r9_all_returns_20261103/detection.json').read_text())
    for run in ('R6b','R9'):
        folder,d,states,pilots,dt,jac=read_histories(run)
        params=load_vehicle_params(str(folder/'settings/vehicle.yaml'))
        flight=yaml.safe_load((folder/'settings/flight.yaml').read_text())
        profile=load_flight_profile(flight,vertical='stick')
        if run=='R6b':
            profile.stick_knee,profile.stick_knee_fraction=.5,1.
        control={**flight['control'],'pilot_lean_supported':True}
        base=load_gains('candidate',str(folder/'settings/gains.yaml'))
        assert (base.kp_angle,base.kp_rate,base.command_lowpass_hz)==VARIANTS['candidate']
        assert (base.ki_rate,base.kd_rate)==(4.8,0.)
        events=detect_returns(d)
        focal_id=detector['runs'][run]['october_selected_crossing']['event_id']
        result={}
        baseline=None
        for name,(angle,rate,hz) in VARIANTS.items():
            gain=replace(base,kp_angle=angle,kp_rate=rate,command_lowpass_hz=hz)
            trace=get_trace(d,states,pilots,dt,params,profile,gain,control)
            effort=efforts(trace,d)
            if name=='candidate':
                assert effort['ring_max_abs_diff_from_logged_deg']<1.e-9
                assert effort['thrust_max_abs_diff_from_logged_N']<1.e-9
                assert np.array_equal(trace['sat'][np.isfinite(trace['sat'])],
                                      d['sat_gimbal'][np.isfinite(trace['sat'])])
            lo,hi=np.degrees(params.delta_min),np.degrees(params.delta_max)
            trace['headroom']=np.min(np.minimum(trace['angles']-lo,hi-trace['angles']),axis=1)
            rows=[{'variant':name,**event_measurements(run,n,e,d,jac,trace)} for n,e in enumerate(events,1)]
            all_rows.extend(rows)
            if name=='candidate':
                baseline=rows
            focal=next(r for r in rows if r['event_id']==focal_id)
            result[name]=dict(whole_run=effort,paired_events=summary(rows,baseline),focused_event=focal)
            event=events[rows.index(focal)]
            i,k=event['trigger_idx'],event['cross_idx']
            for ix in range(i,k+1):
                proj=np.array([event['direction_x'],event['direction_y']])@jac[ix]
                focus_trace.append(dict(run=run,variant=name,time_s=float(d['time'][ix]),
                    raw_dps2=float(proj@trace['raw'][ix]),filtered_dps2=float(proj@trace['filtered'][ix]),
                    bounded_dps2=float(proj@trace['bounded'][ix]),sat=bool(trace['sat'][ix]),
                    headroom_deg=float(trace['headroom'][ix])))
        description['runs'][run]=result
        description['inputs'][run]={name:hashlib.sha256((folder/name).read_bytes()).hexdigest() for name in
                                  ('bag/bag_0.mcap','controller.csv','run.txt','settings/vehicle.yaml',
                                   'settings/flight.yaml','settings/gains.yaml')}
    write_csv('event_replay.csv',all_rows)
    write_csv('focal_command_trace.csv',focus_trace)
    local(OUT+'/replay.json').write_text(json.dumps(description,indent=2,allow_nan=False,
                default=lambda x:x.item())+'\n',encoding='utf-8',newline='\n')
    print('Wrote',len(all_rows),'trigger/variant rows including uncrossed lobes')


if __name__=='__main__':
    main()
