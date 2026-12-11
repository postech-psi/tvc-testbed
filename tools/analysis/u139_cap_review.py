"""Offline thrust-cap counterfactuals with the deployed downstream PWM limit.

No deployed voltage compensation: voltage is used ONLY by the physical plant.
Each branch starts from the same measured post-disturbance state and past-only
controller/actuator memory. Observed-window comparison and assumed continuation
are separate. No hardware or production configuration is changed.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import u139_model_review as base

ROOT=base.ROOT
OUT=ROOT/'out/u139_cap_review'
CAPS=(1.25,1.30,1.35,1.50)
MODELS=('voltage','voltage_bias')
HORIZON=6.


def save(name,value):
    path=OUT/name
    assert path.resolve().is_relative_to(ROOT)
    for part in (path,*path.parents):
        if part==ROOT:break
        if part.is_symlink() or (hasattr(part,'is_junction') and part.is_junction()):
            raise ValueError(part)
    path.write_text(json.dumps(value,indent=2,ensure_ascii=False,allow_nan=False)+'\n',
                    encoding='utf-8',newline='\n')


def applied_command(params,cmd,voltage,motor_limit):
    """Actual bridge clamp, then measured static surface, then plant-only V.

    The controller keeps its unclipped allocation belief, just like deployment.
    No artificial downstream saturation feedback is added to the controller.
    """
    requested=np.array((cmd.motor_a,cmd.motor_b),float)
    applied=np.clip(requested,0.,motor_limit)
    nominal,torque=params.surface.forward_norm(*(2*applied-1))
    force=base.VOLTAGE.thrust(nominal,*(1000+1000*applied),voltage,anchor='grid')
    rings=(cmd.gimbal_inner_rad,cmd.gimbal_outer_rad)
    return (rings,max(0.,float(force)),float(torque)), dict(
        requested=requested,applied=applied,nominal=float(nominal),torque=float(torque),
        clipped=bool(np.any(requested>motor_limit+1e-12)))


def exogenous_inputs(d,a,observed_end,horizon=HORIZON):
    """Whitelist timing/RC/V only; no future actual states, outputs or flags."""
    origin=float(d.arm_s.iloc[a]);end=origin+horizon
    measured=d.iloc[a:][d.arm_s.iloc[a:]<=min(observed_end,end)]
    inputs=[]
    for row in measured.itertuples():
        inputs.append(dict(arm_s=float(row.arm_s),dt_s=float(row.dt_s),
            throttle=float(row.throttle),stick_right=float(row.stick_right),
            stick_forward=float(row.stick_forward),battery_V=float(row.battery_V),
            source='recorded_exogenous'))
    if not inputs:raise ValueError('No initial input')
    held=dict(inputs[-1])
    for t in np.arange(inputs[-1]['arm_s']+.01,end+.000001,.01):
        inputs.append(dict(held,arm_s=float(t),dt_s=.01,source='held_after_observation'))
    # Include exactly the end, without inventing a long final controller step.
    if end-inputs[-1]['arm_s']>1e-6:
        inputs.append(dict(held,arm_s=end,dt_s=end-inputs[-1]['arm_s'],source='held_after_observation'))
    return pd.DataFrame(inputs)


def forecast_cap(initial_state,params,snapshot,delay,inputs,model,bias,cap,motor_limit=.9,step=.002):
    """A changed cap at origin; achieved forces use the unchanged bridge limit."""
    ctrl,chains,pendings=copy.deepcopy(snapshot)
    ctrl.sequence.p.cap_fraction=cap
    ctrl.sequence.cap_n=min(cap*ctrl.weight_n,params.T_max)
    chain,pending=chains['voltage'],pendings['voltage']
    env=(base.ConstantWrench(bias['force_world_N'],bias['moment_body_Nm'])
         if model=='voltage_bias' else None)
    x=np.array(initial_state,float).copy()
    ground=ctrl.sequence.ground_z
    target_height=ctrl._altitude_target
    target_xy=np.asarray(ctrl.position_hold.commanded_xy,float)
    rows=list(inputs.itertuples());trace=[];stop='horizon';over45=0
    for i,row in enumerate(rows):
        t=float(row.arm_s)
        tilt=math.degrees(math.acos(float(np.clip(1-2*(x[7]**2+x[8]**2),-1,1))))
        height=float(x[2]-ground)
        cmd=base.control_step(ctrl,x,row,None,False)
        plant,applied=applied_command(params,cmd,row.battery_V,motor_limit)
        tracking=math.degrees(math.hypot(*ctrl.controller.attitude.last_error[:2]))
        trace.append([t,*x,tilt,height,tracking,math.degrees(math.hypot(*x[10:12])),
            float(np.linalg.norm(x[:2]-target_xy)),float(np.linalg.norm(x[3:5])),
            cmd.thrust_n,plant[1],chain.motor.T,cmd.tau_p_nm,plant[2],chain.motor.tau_p,
            *applied['requested'],*applied['applied'],int(applied['clipped']),
            math.degrees(cmd.gimbal_inner_rad),math.degrees(cmd.gimbal_outer_rad),
            int(cmd.sat_gimbal),int(cmd.sat_thrust),row.battery_V,target_height])
        if height<=0.:
            stop='relative_height_zero_proxy';break
        over45=over45+1 if tilt>=45. else 0
        if over45>=3:
            stop='tilt_45deg_three_samples';break
        if i==len(rows)-1:break
        elapsed=float(rows[i+1].arm_s-t)
        x=base.advance(x,chain,pending,t,elapsed,plant,delay,params,env,step)
        if not np.isfinite(x).all():raise ValueError('Nonfinite branch')
    columns=['arm_s','x','y','z','vx','vy','vz','qw','qx','qy','qz','wx','wy','wz',
        'tilt_deg','height_m','tracking_error_deg','lateral_rate_dps','target_error_m','horizontal_speed_mps',
        'thrust_N','plant_target_force_N','achieved_model_force_N','requested_torque_Nm',
        'postclip_target_torque_Nm','achieved_model_torque_Nm','request_motor_a','request_motor_b',
        'applied_motor_a','applied_motor_b','downstream_clipped','gimbal_inner_deg','gimbal_outer_deg',
        'sat_gimbal','sat_thrust','battery_V','height_target_m']
    return pd.DataFrame(trace,columns=columns),stop


def sustained_start(time,condition,hold=.5,earliest=.5):
    beginning=None
    for t,yes in zip(time,condition):
        if t<earliest or not yes:beginning=None;continue
        if beginning is None:beginning=float(t)
        if t-beginning>=hold-1e-9:return beginning
    return None


def recovery_metrics(trace,stop,observed_end):
    elapsed=trace.arm_s.to_numpy()-trace.arm_s.iloc[0]
    attitude=(trace.tracking_error_deg<2.)&(trace.lateral_rate_dps<10.)
    vertical=(abs(trace.height_m-trace.height_target_m)<.10)&(abs(trace.vz)<.15)
    horizontal=(trace.target_error_m<.35)&(trace.horizontal_speed_mps<.20)
    fell=trace.vz.to_numpy()<-.15
    arrested=None
    if fell.any():
        first_fall=float(elapsed[np.flatnonzero(fell)[0]])
        arrested=sustained_start(elapsed,trace.vz.to_numpy()>=0.,hold=.15,earliest=first_fall)
    quiet_att=sustained_start(elapsed,attitude)
    upright_height=sustained_start(elapsed,attitude&vertical)
    full=sustained_start(elapsed,attitude&vertical&horizontal)
    # A transient qualifying interval is not a recovered final hover. Require
    # the same criteria throughout the final half-second as well.
    tail=elapsed>=elapsed[-1]-.5-1e-9
    terminal_attitude_height=bool((attitude&vertical).to_numpy()[tail].all() and elapsed[-1]>=.5)
    terminal_full=bool((attitude&vertical&horizontal).to_numpy()[tail].all() and elapsed[-1]>=.5)
    success=bool(full is not None and terminal_full and stop=='horizon')
    return dict(stop_reason=stop,duration_s=float(elapsed[-1]),
        observed_duration_s=float(min(trace.arm_s.iloc[-1],observed_end)-trace.arm_s.iloc[0]),
        extension_duration_s=max(0.,float(trace.arm_s.iloc[-1]-observed_end)),
        min_height_m=float(trace.height_m.min()),max_height_m=float(trace.height_m.max()),
        max_tilt_deg=float(trace.tilt_deg.max()),max_tracking_error_deg=float(trace.tracking_error_deg.max()),
        end_height_m=float(trace.height_m.iloc[-1]),end_vz_mps=float(trace.vz.iloc[-1]),
        end_tilt_deg=float(trace.tilt_deg.iloc[-1]),end_lateral_rate_dps=float(trace.lateral_rate_dps.iloc[-1]),
        end_tracking_error_deg=float(trace.tracking_error_deg.iloc[-1]),end_xy_error_m=float(trace.target_error_m.iloc[-1]),
        end_horizontal_speed_mps=float(trace.horizontal_speed_mps.iloc[-1]),
        attitude_settle_start_s=quiet_att,attitude_height_settle_start_s=upright_height,
        full_hold_settle_start_s=full,full_hold_recovered=success,
        terminal_attitude_height_recovered=bool(terminal_attitude_height and stop=='horizon'),
        terminal_full_hold_criteria=terminal_full,descent_arrest_start_s=arrested,
        downstream_clip_fraction=float(trace.downstream_clipped.mean()),
        max_requested_pwm_us=float(1000+1000*trace[['request_motor_a','request_motor_b']].to_numpy().max()),
        max_applied_pwm_us=float(1000+1000*trace[['applied_motor_a','applied_motor_b']].to_numpy().max()),
        max_requested_thrust_N=float(trace.thrust_N.max()),max_achieved_model_force_N=float(trace.achieved_model_force_N.max()),
        max_downstream_torque_change_Nm=float(abs(trace.requested_torque_Nm-trace.postclip_target_torque_Nm).max()))


def plot_nominal(traces,d,definitions):
    colors={1.25:'#555555',1.30:'#268b80',1.35:'#447cbc',1.50:'#ba6936'}
    for event in definitions:
        for model in MODELS:
            chosen=[(k,tr) for k,tr in traces.items() if k[0]==event['id'] and k[2]==model and k[5]]
            if not chosen:continue
            origin=chosen[0][0][1]
            actual=d[d.arm_s.between(origin,event['end'])]
            fig,axes=plt.subplots(4,2,figsize=(12,13),sharex=True)
            pairs=[('height_m','Relative HEIGHT (m)'),('tilt_deg','Body tilt (deg)'),
                ('tracking_error_deg','Attitude target error (deg)'),('vz','Climb speed (m/s)'),
                ('achieved_model_force_N','Modeled achieved force (N)'),('applied_pwm','Applied motor PWM (us)'),
                ('target_error_m','XY error from fixed target (m)'),('horizontal_speed_mps','Horizontal speed (m/s)')]
            for ax,(col,label) in zip(axes.flat,pairs):
                if col in ('height_m','tilt_deg'):
                    ax.plot(actual.arm_s-origin,actual[col],c='black',lw=1.7,label='Measured prefix')
                elif col=='vz':ax.plot(actual.arm_s-origin,actual.climb_mps,c='black',lw=1.7,label='Measured prefix')
                elif col=='tracking_error_deg':ax.plot(actual.arm_s-origin,np.hypot(actual.err_x_deg,actual.err_y_deg),c='black',lw=1.7,label='Measured prefix')
                elif col=='target_error_m':ax.plot(actual.arm_s-origin,np.hypot(actual.position_error_x_m,actual.position_error_y_m),c='black',lw=1.7,label='Measured prefix')
                elif col=='horizontal_speed_mps':ax.plot(actual.arm_s-origin,np.hypot(actual.nav_vx_mps,actual.nav_vy_mps),c='black',lw=1.7,label='Measured prefix')
                for key,tr in chosen:
                    cap,limit=key[3:5]
                    y=(1000+1000*tr[['applied_motor_a','applied_motor_b']].max(axis=1) if col=='applied_pwm' else tr[col])
                    label_line=f'cap {cap:g}, {1000+1000*limit:.0f} us'+(' hypothetical' if limit>.9 else '')
                    ax.plot(tr.arm_s-origin,y,c=colors[cap],ls='--' if limit>.9 else '-',lw=1.25,label=label_line)
                if event['end']-origin<HORIZON:ax.axvspan(event['end']-origin,HORIZON,color='#ddd',alpha=.3)
                ax.set_ylabel(label);ax.grid(alpha=.2)
            axes[0,0].axhline(0,c='#a33',ls=':',lw=.8)
            axes[1,0].axhline(2,c='#aaa',ls=':',lw=.8)
            axes[2,1].axhline(1900,c='#a33',ls=':',lw=.8)
            axes[0,0].legend(fontsize=7)
            for ax in axes[-1]:ax.set_xlabel('Seconds after measured-state initialization')
            fig.suptitle(f"U139 {event['id']}: cap-only sensitivity / plant {model}")
            fig.text(.5,.01,'Controller voltage compensation OFF. Shading = assumed continuation; stop at relative HEIGHT 0 or 45 deg x3. No contact model.',ha='center',fontsize=8)
            fig.tight_layout(rect=(0,.03,1,.96));fig.savefig(OUT/f"{event['id']}_{model}.png",dpi=160);plt.close(fig)


def sensitivity_summary(metrics):
    strong=metrics[metrics.event.eq('push_3_strong')]
    groups=strong.groupby(['model','cap_fraction','motor_limit'])
    summary=groups.agg(origins=('min_height_m','size'),
        min_height_low=('min_height_m','min'),min_height_high=('min_height_m','max'),
        terminal_attitude_height_recovered_count=('terminal_attitude_height_recovered','sum'),
        full_hold_recovered_count=('full_hold_recovered','sum'))
    summary['ground_proxy_stops']=groups.stop_reason.apply(lambda x:int((x=='relative_height_zero_proxy').sum()))
    summary['tilt_stops']=groups.stop_reason.apply(lambda x:int((x=='tilt_45deg_three_samples').sum()))
    summary.to_csv(OUT/'strong_origin_sensitivity.csv',lineterminator='\n')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--nominal-only',action='store_true')
    args=parser.parse_args();OUT.mkdir(parents=True,exist_ok=True)
    old=ROOT/'out/u139_model_review/simulation'
    preserved={name:base.sha(old/name) for name in ('metrics.csv','method.json','validation.json')}
    d,x,p,controller,vehicle=base.dataset()
    definitions=json.loads(base.EVENTS.read_text(encoding='utf-8'))['event_definitions']
    jobs=[]
    for event in definitions:
        starts=[event['nominal_post_peak_start_arm_s']] if args.nominal_only else event['candidate_native_arm_s']
        for t in starts:
            a=int(np.argmin(abs(d.arm_s.to_numpy()-t)))
            nominal=abs(t-event['nominal_post_peak_start_arm_s'])<.005
            jobs.append((event,a,nominal))
    # prepare writes prefix diagnostic files; route those to the new study only.
    original_out=base.OUT
    try:
        base.OUT=OUT
        snapshots,delay,bias,replay=base.prepare(d,x,p,controller,vehicle,{a for _,a,_ in jobs})
    finally:base.OUT=original_out
    metrics=[];measured=[];traces={}
    configurations=[(c,.9) for c in CAPS]+[(1.5,1.)]
    for event,a,nominal in jobs:
        origin=float(d.arm_s.iloc[a])
        inputs=exogenous_inputs(d,a,event['end'])
        inputs.to_csv(OUT/f"{event['id']}_{origin:.4f}_inputs.csv",index=False,lineterminator='\n')
        for model in MODELS:
            for cap,limit in configurations:
                trace,stop=forecast_cap(x[a],p,snapshots[a],delay,inputs,model,bias,cap,limit)
                key=(event['id'],origin,model,cap,limit,nominal)
                traces[key]=trace
                label=dict(event=event['id'],origin_arm_s=origin,model=model,cap_fraction=cap,
                    motor_limit=limit,nominal=nominal,hypothetical_pwm_limit=bool(limit>.9))
                metrics.append(dict(label,**recovery_metrics(trace,stop,event['end'])))
                prefix=trace[trace.arm_s<=event['end']]
                m=base.score(prefix,d.iloc[a:a+len(prefix)],event['id'],model,origin,nominal)
                measured.append(dict(m,cap_fraction=cap,motor_limit=limit,
                    interpretation='Actual-output prediction check only for cap1.25/limit.9; other caps are counterfactual, not validation.'))
                name=f"{event['id']}_{origin:.4f}_{model}_cap{cap:g}_limit{limit:g}.csv"
                trace.to_csv(OUT/name,index=False,lineterminator='\n')
        print('Completed',event['id'],origin,flush=True)
    result=pd.DataFrame(metrics);result.to_csv(OUT/'metrics.csv',index=False,lineterminator='\n')
    sensitivity_summary(result)
    pd.DataFrame(measured).to_csv(OUT/'measured_window_comparison.csv',index=False,lineterminator='\n')
    plot_nominal(traces,d,definitions)
    assert all(base.sha(old/name)==value for name,value in preserved.items())
    save('method.json',dict(
        controller_voltage_compensation=False,production_changed=False,
        original_study_preserved_sha256=preserved,
        configurations=[dict(cap_fraction=c,motor_limit=l,hypothetical_pwm_limit=l>.9) for c,l in configurations],
        sources={str(path.relative_to(ROOT)).replace('\\','/'):base.sha(path) for path in
            (Path(__file__),Path(base.__file__),base.EVENTS,base.RUN/'controller.csv',
             base.RUN/'settings/vehicle.yaml',base.RUN/'settings/flight.yaml',base.RUN/'settings/gains.yaml',
             ROOT/'out/u139_model_review/propulsion/voltage_model.py',ROOT/'out/u139_model_review/propulsion/voltage_grid.json')},
        initialization='Same measured physical state and pre-origin reconstructed controller/actuator memory. Cap changed at origin only, with no reset or compensation update.',
        models=list(MODELS),prefix_replay=replay,quiet_residual=bias,
        horizon_s=HORIZON,extension='Recorded RC and battery voltage only through each observation censor; then hold their last values. Fixed GPS/0.6m ALT target. Ignore later human forces and actual pilot cut. Increased-load voltage sag is NOT predicted.',
        downstream='Clamp allocated motor_a/b at limit, recompute surface thrust AND axial torque, then plant-only bench voltage correction. Controller retains its unclipped thrust/allocation belief exactly as deployed.',
        stop='Stop modeled continuation at relative HEIGHT<=0 proxy or3 consecutive bodytilt>=45deg. Neither predicts actual landing-gear contact or crash dynamics.',
        recovery=dict(attitude='tracking error<2deg AND lateral angular speed<10deg/s for0.5s, earliest0.5s afterorigin',
            attitude_height='attitude plus HEIGHT within0.1m of target and abs(vz)<0.15m/s for0.5s',
            full_hold='attitude+height plus XY error<0.35m and horizontal speed<0.2m/s for0.5s, also continuously over final0.5s; must reach horizon without stop',
            descent_arrest='After vz<−0.15m/s, vz>=0 for0.15s; this ALONE is not recovery'),
        limitations=['Counterfactual continuation is not physical validation; original closed/input-conditioned model errors remain.',
            'Hand-release timing uncertain; use origin sensitivity rather than treating rate peak as proven release.',
            'HEIGHT is baseline-relative EKF altitude, not independent actual foot clearance.',
            '2000us branch is hypothetical model-domain exploration only, not authorization or deployment.',
            'No fourth hand push is established by video64s approach alone; report that ambiguity separately.']))
    print(result[result.nominal][['event','model','cap_fraction','motor_limit','stop_reason','min_height_m',
        'end_height_m','end_vz_mps','end_tracking_error_deg','attitude_height_settle_start_s','full_hold_recovered',
        'downstream_clip_fraction','max_applied_pwm_us']].to_string(index=False),flush=True)


if __name__=='__main__':main()
