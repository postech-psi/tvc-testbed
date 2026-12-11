"""One predeclared effective horizontal damping parameter; frozen held-out replay.

Fit uses only the first small-push episode. Production controller/configuration
and its deferred voltage compensation are untouched. A reusable load object and
frozen JSON represent the offline candidate; acceptance is decided separately.
"""
import argparse
import copy
import json
import math
import pickle
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import u139_model_review as base
from historical_control import load_snapshot_pickle

ROOT=base.ROOT
OUT=ROOT/'out/u139_model_refinement'
PROTOCOL=OUT/'protocol.json'


def write_json(name,value):
    path=OUT/name
    if not path.resolve().is_relative_to(ROOT):raise ValueError(path)
    for part in (path,*path.parents):
        if part==ROOT:break
        if part.is_symlink() or (hasattr(part,'is_junction') and part.is_junction()):raise ValueError(part)
    path.write_text(json.dumps(value,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8',newline='\n')


class VelocityDampedLoad(base.ConstantWrench):
    """Effective dissipative load about a past quiet operating velocity.

    This scalar is not an aerodynamic Cd or an identified wind/CG/servo error.
    The body torque and vertical residual force remain the frozen baseline.
    """
    def __init__(self,force,moment,coefficient,anchor_velocity):
        super().__init__(force,moment)
        self.coefficient=float(coefficient)
        self.anchor_velocity=tuple(float(v) for v in anchor_velocity)
        if not math.isfinite(self.coefficient) or self.coefficient<0:raise ValueError('Nonnegative finite damping required')
        if len(self.anchor_velocity)!=2 or not all(map(math.isfinite,self.anchor_velocity)):raise ValueError('Two finite anchor velocities required')

    def wrench(self,time,pos,vel,rotation,omega):
        if self.coefficient==0.:return self.force,self.moment
        fx=self.force[0]-self.coefficient*(vel[0]-self.anchor_velocity[0])
        fy=self.force[1]-self.coefficient*(vel[1]-self.anchor_velocity[1])
        return (fx,fy,self.force[2]),self.moment

    @classmethod
    def from_json(cls,path):
        d=json.loads(Path(path).read_text(encoding='utf-8'))
        return cls(d['baseline_residual']['force_world_N'],d['baseline_residual']['moment_body_Nm'],
                   d['c_horizontal_Ns_per_m'],d['anchor_velocity_world_xy_mps'])


def plan_trials(protocol,split):
    if split=='train':
        source=[dict(event='push_1',origins_arm_s=protocol['train']['origins_arm_s'],end_arm_s=protocol['train']['end_arm_s'])]
    elif split=='evaluation':source=protocol['evaluation']['events']
    elif split=='negative':
        n=protocol['negative_control']
        source=[dict(event='quiet_negative',origins_arm_s=[n['origin_arm_s']],end_arm_s=n['end_arm_s'])]
    elif split=='diagnostic':
        source=[dict(event='push_1_early',origins_arm_s=[79.9926],end_arm_s=84.75),
                dict(event='push_2_early',origins_arm_s=[86.4099,86.5097,86.6594,86.909],end_arm_s=92.75)]
    else:raise ValueError(split)
    return [dict(split=split,event=e['event'],origin_requested_s=float(t),end_arm_s=float(e['end_arm_s']),mode=mode)
            for e in source for t in e['origins_arm_s']
            for mode in (('closed_loop',) if split=='negative' else ('closed_loop','input_conditioned'))]


def prepare(protocol):
    """Past-only controller/actuator states, shared by every coefficient."""
    d,x,p,controller,vehicle=base.dataset()
    trials=sum((plan_trials(protocol,s) for s in ('train','evaluation','negative','diagnostic')),[])
    origins={int(np.argmin(abs(d.arm_s.to_numpy()-v['origin_requested_s']))) for v in trials}
    old=base.OUT
    try:
        base.OUT=OUT
        snapshots,delay,bias,replay=base.prepare(d,x,p,controller,vehicle,origins)
    finally:base.OUT=old
    a,b=protocol['family']['quiet_window_arm_s']
    quiet=d[d.arm_s.ge(a)&d.arm_s.lt(b)]
    anchor=quiet[['nav_vx_mps','nav_vy_mps']].mean().to_numpy()
    result=dict(d=d,x=x,p=p,snapshots=snapshots,delay=delay,bias=bias,anchor=anchor,replay=replay,
                protocol_sha256=base.sha(PROTOCOL))
    with (OUT/'prepared.pkl').open('wb') as stream:pickle.dump(result,stream,pickle.HIGHEST_PROTOCOL)
    write_json('preparation.json',dict(protocol_sha256=base.sha(PROTOCOL),prefix_replay=replay,
        anchor_velocity_world_xy_mps=anchor.tolist(),baseline_residual=bias,
        source_hashes={str(f.relative_to(ROOT)).replace('\\','/'):base.sha(f) for f in
            (base.RUN/'controller.csv',base.RUN/'settings/vehicle.yaml',base.RUN/'settings/flight.yaml',base.RUN/'settings/gains.yaml',
             base.NAV,base.EVENTS,Path(base.__file__),ROOT/'out/u139_model_review/propulsion/voltage_model.py',
             ROOT/'out/u139_model_review/propulsion/voltage_grid.json')}))
    return result


def forecast(d,x,p,snapshot,delay,a,b,mode,bias,coefficient,anchor_velocity,step=.002):
    """No future state feedback; input-conditioned mode alone reads outputs."""
    ctrl,chains,pendings=copy.deepcopy(snapshot)
    chain,pending=chains['voltage'],pendings['voltage']
    env=VelocityDampedLoad(bias['force_world_N'],bias['moment_body_Nm'],coefficient,anchor_velocity)
    z=x[a].copy();ground=ctrl.sequence.ground_z;trace=[];stop='window_end';over45=0
    rows=list(d.iloc[a:b+1].itertuples())
    for k,row in enumerate(rows):
        t=float(row.arm_s)
        if mode=='closed_loop':
            cmd=base.control_step(ctrl,z,row,None,False)
            motor=(cmd.motor_a,cmd.motor_b);rings=(cmd.gimbal_inner_rad,cmd.gimbal_outer_rad)
            outputs=[cmd.thrust_n,math.degrees(rings[0]),math.degrees(rings[1]),int(cmd.sat_gimbal),int(cmd.sat_thrust)]
        elif mode=='input_conditioned':
            motor=(row.motor_a,row.motor_b);rings=np.radians((row.gimbal_inner_deg,row.gimbal_outer_deg))
            outputs=[row.thrust_N,row.gimbal_inner_deg,row.gimbal_outer_deg,row.sat_gimbal,row.sat_thrust]
        else:raise ValueError(mode)
        e=np.degrees(base.quat_to_euler(z[6:10]))
        tilt=math.degrees(math.acos(float(np.clip(1-2*(z[7]**2+z[8]**2),-1,1))))
        height=float(z[2]-ground)
        trace.append([t,*z,tilt,*e,height,*outputs])
        if height<=0.:stop='relative_height_zero_proxy';break
        over45=over45+1 if tilt>=45. else 0
        if over45>=3:stop='tilt45_three_samples';break
        if k==len(rows)-1:break
        command=base.command(p,motor,rings,row.battery_V,'voltage')
        z=base.advance(z,chain,pending,t,float(rows[k+1].arm_s-t),command,delay,p,env,step)
        if not np.isfinite(z).all():stop='nonfinite';break
    cols=['arm_s','x','y','z','vx','vy','vz','qw','qx','qy','qz','wx','wy','wz','tilt_deg',
          'pitch_deg','yaw_deg','roll_deg','height_m','thrust_N','gimbal_inner_deg','gimbal_outer_deg','sat_gimbal','sat_thrust']
    return pd.DataFrame(trace,columns=cols),stop


def trial(prepared,definition,coefficient,save_trace=True):
    d,x,p=prepared['d'],prepared['x'],prepared['p']
    a=int(np.argmin(abs(d.arm_s.to_numpy()-definition['origin_requested_s'])))
    end=definition['end_arm_s']
    if definition['mode']=='input_conditioned':end=min(end,float(d.arm_s.iloc[a])+1.)
    b=int(np.searchsorted(d.arm_s,end,side='right')-1)
    trace,stop=forecast(d,x,p,prepared['snapshots'][a],prepared['delay'],a,b,definition['mode'],
        prepared['bias'],coefficient,prepared['anchor'])
    actual=d.iloc[a:a+len(trace)]
    metrics=base.score(trace,actual,definition['event'],'refinement',float(d.arm_s.iloc[a]),False,definition['mode'])
    velocity=trace[['vx','vy']].to_numpy()-actual[['nav_vx_mps','nav_vy_mps']].to_numpy()
    metrics.update(definition,coefficient=float(coefficient),stop_reason=stop,
        horizontal_velocity_vector_rmse_mps=float(np.sqrt(np.mean(np.sum(velocity*velocity,axis=1)))),
        observed_max_horizontal_speed_mps=float(np.hypot(actual.nav_vx_mps,actual.nav_vy_mps).max()))
    if save_trace:
        name=f"{definition['split']}_{definition['event']}_{definition['origin_requested_s']:.4f}_{definition['mode']}_c{coefficient:g}.csv"
        trace.to_csv(OUT/name,index=False,lineterminator='\n')
    return metrics,trace


def select_candidate(training_metrics,protocol):
    """Pure train-only selection; rejects missing/duplicate planned branches."""
    data=pd.DataFrame(training_metrics)
    data=data[data.split.eq('train')].copy()
    grid=protocol['family']['grid']
    expected={(float(t),m) for t in protocol['train']['origins_arm_s'] for m in protocol['train']['modes']}
    names={'horizontal_velocity_vector_rmse_mps':'horizontal_velocity_vector_rmse_mps',
           'horizontal_position_vector_rmse_m':'xy_rmse_m','thrust_axis_pointing_rmse_deg':'pointing_rmse_deg',
           'relative_height_rmse_m':'height_rmse_m'}
    rows=[]
    if set(data.coefficient.astype(float))!=set(map(float,grid)):raise ValueError('Candidate grid mismatch')
    for c in grid:
        part=data[data.coefficient.eq(c)]
        keys=list(zip(part.origin_requested_s.astype(float),part['mode']))
        if len(keys)!=len(expected) or set(keys)!=expected:raise ValueError('Missing or duplicate training branch')
        terms=np.column_stack([part[names[name]].to_numpy()/scale for name,scale in
                              protocol['train']['objective']['normalized_terms'].items()])
        eligible=bool(np.isfinite(terms).all() and part.stop_reason.eq('window_end').all())
        raw=float(terms.mean()) if eligible else math.inf
        objective=raw+.02*(c/1.2)**2
        rows.append(dict(coefficient=float(c),raw_score=raw,penalty=.02*(c/1.2)**2,objective=objective,eligible=eligible))
    best=min(r['objective'] for r in rows)
    if not math.isfinite(best):raise ValueError('No eligible training candidate')
    chosen=min(r['coefficient'] for r in rows if r['objective']<=best+1e-9)
    return dict(selected_coefficient=chosen,grid_scores=rows,
                selected_objective=next(r['objective'] for r in rows if r['coefficient']==chosen))


def fit(protocol):
    prepared=prepare(protocol)
    rows=[]
    for c in protocol['family']['grid']:
        for definition in plan_trials(protocol,'train'):
            score,_=trial(prepared,definition,c);rows.append(score)
        print('Training coefficient',c,flush=True)
    data=pd.DataFrame(rows);data.to_csv(OUT/'training_metrics.csv',index=False,lineterminator='\n')
    selected=select_candidate(data,protocol)
    pd.DataFrame(selected['grid_scores']).to_csv(OUT/'training_selection.csv',index=False,lineterminator='\n')
    model=dict(model='effective_horizontal_velocity_damping_v1',
        c_horizontal_Ns_per_m=selected['selected_coefficient'],
        anchor_velocity_world_xy_mps=prepared['anchor'].tolist(),baseline_residual=prepared['bias'],
        selected_using='Only push_1 training branches, predeclared grid/objective; no evaluation metrics used.',
        protocol_sha256=base.sha(PROTOCOL),training_metrics_sha256=base.sha(OUT/'training_metrics.csv'),
        selected_training_objective=selected['selected_objective'],
        baseline_training_objective=selected['grid_scores'][0]['objective'],
        training_observed_max_horizontal_speed_mps=float(data.observed_max_horizontal_speed_mps.max()),
        script_sha256_at_fit=base.sha(__file__),production_voltage_compensation=False,
        validation_status='Not yet evaluated when this model was frozen; see separate acceptance.json afterwards.')
    write_json('frozen_candidate.json',model)
    print('FROZEN',json.dumps(model,ensure_ascii=False),flush=True)


def acceptance(metrics,protocol):
    data=pd.DataFrame(metrics)
    primary=data[data.split.eq('evaluation')&data['mode'].eq('closed_loop')]
    columns=['xy_rmse_m','horizontal_velocity_vector_rmse_mps','pointing_rmse_deg','height_rmse_m','lateral_rate_vector_rmse_dps']
    means=primary.groupby(['event','variant'])[columns].mean()
    aggregate=means.groupby('variant').mean()
    checks=[]
    for col in columns[:2]:
        baseline=float(aggregate.loc['baseline',col]);candidate=float(aggregate.loc['candidate',col])
        checks.append(dict(check='heldout_aggregate_'+col,baseline=baseline,candidate=candidate,
                           limit=.9*baseline,passed=bool(candidate<=.9*baseline)))
    floors=dict(pointing_rmse_deg=.1,height_rmse_m=.005,lateral_rate_vector_rmse_dps=1.)
    for event in primary.event.unique():
        for col,floor in floors.items():
            baseline=float(means.loc[(event,'baseline'),col]);candidate=float(means.loc[(event,'candidate'),col])
            checks.append(dict(check=event+'_'+col,baseline=baseline,candidate=candidate,
                               limit=1.1*baseline+floor,passed=bool(candidate<=1.1*baseline+floor)))
    negative=data[data.split.eq('negative')].set_index('variant')
    for col,floor in dict(xy_rmse_m=.01,horizontal_velocity_vector_rmse_mps=.02,**floors).items():
        baseline=float(negative.loc['baseline',col]);candidate=float(negative.loc['candidate',col])
        checks.append(dict(check='negative_'+col,baseline=baseline,candidate=candidate,
                           limit=1.1*baseline+floor,passed=bool(candidate<=1.1*baseline+floor)))
    paired=data[data.split.isin(['evaluation','negative'])].pivot(index=['split','event','origin_requested_s','mode'],
        columns='variant',values='duration_s')
    for key,row in paired.iterrows():
        checks.append(dict(check='no_earlier_stop_'+str(key),baseline=float(row.baseline),candidate=float(row.candidate),
                           passed=bool(row.candidate>=row.baseline-1e-9)))
    return dict(accepted=all(r['passed'] for r in checks),checks=checks,
        heldout_event_means=means.reset_index().to_dict('records'),
        heldout_equal_event_means=aggregate.reset_index().to_dict('records'),
        interpretation='Retrospective comparison under the frozen same-flight protocol, not blind new-flight validation or proof of actual aerodynamic damping.')


def plots(traces,prepared):
    for split,event,origin,mode in sorted({k[:4] for k in traces}):
        if split=='diagnostic' or mode!='closed_loop':continue
        items=[(k[-1],tr) for k,tr in traces.items() if k[:4]==(split,event,origin,mode)]
        lo=items[0][1].arm_s.iloc[0];hi=max(v.arm_s.iloc[-1] for _,v in items)
        actual=prepared['d'][prepared['d'].arm_s.between(lo,hi)]
        target=actual[['position_target_x_m','position_target_y_m']].iloc[0].to_numpy()
        fig,axes=plt.subplots(2,2,figsize=(11,7),sharex=True)
        for ax,col,label in zip(axes.flat,['tilt_deg','height_m','horizontal_speed','target_error'],
                               ['Body tilt (deg)','Relative HEIGHT (m)','Horizontal speed (m/s)','XY error from target (m)']):
            observed=(np.hypot(actual.nav_vx_mps,actual.nav_vy_mps) if col=='horizontal_speed' else
                      np.hypot(actual.position_error_x_m,actual.position_error_y_m) if col=='target_error' else actual[col])
            ax.plot(actual.arm_s-lo,observed,c='black',lw=1.7,label='Measured')
            for variant,tr in items:
                val=(np.hypot(tr.vx,tr.vy) if col=='horizontal_speed' else
                     np.linalg.norm(tr[['x','y']].to_numpy()-target,axis=1) if col=='target_error' else tr[col])
                ax.plot(tr.arm_s-lo,val,lw=1.3,label=variant,color='#777777' if variant=='baseline' else '#208e80')
            ax.set_ylabel(label);ax.grid(alpha=.2)
        axes[0,0].legend(fontsize=8)
        for ax in axes[-1]:ax.set_xlabel('Seconds after measured-state initialization')
        fig.suptitle(f'{event}: frozen candidate / {split}, ARM {origin:.4f} s')
        fig.tight_layout(rect=(0,0,1,.95));fig.savefig(OUT/f'{split}_{event}_{origin:.4f}.png',dpi=150);plt.close(fig)


def evaluate(protocol,model_path):
    model=json.loads(Path(model_path).read_text(encoding='utf-8'));frozen_hash=base.sha(model_path)
    if model['protocol_sha256']!=base.sha(PROTOCOL):raise ValueError('Protocol changed after fit')
    # Loading this public artifact is the reusable model entry point.
    load=VelocityDampedLoad.from_json(model_path)
    with (OUT/'prepared.pkl').open('rb') as stream:prepared=load_snapshot_pickle(stream, 'u139')
    if prepared['protocol_sha256']!=base.sha(PROTOCOL):raise ValueError('Cached initialization protocol mismatch')
    rows=[];traces={}
    for split in ('evaluation','negative','diagnostic'):
        for definition in plan_trials(protocol,split):
            for name,c in [('baseline',0.),('candidate',load.coefficient)]:
                score,trace=trial(prepared,definition,c)
                score['variant']=name
                score['outside_training_velocity_support']=score['observed_max_horizontal_speed_mps']>model['training_observed_max_horizontal_speed_mps']
                rows.append(score)
                traces[split,definition['event'],definition['origin_requested_s'],definition['mode'],name]=trace
            print('Evaluated',definition['event'],definition['origin_requested_s'],definition['mode'],flush=True)
    data=pd.DataFrame(rows);data.to_csv(OUT/'evaluation_metrics.csv',index=False,lineterminator='\n')
    result=acceptance(data,protocol)
    result.update(frozen_model_sha256=frozen_hash,selected_coefficient=load.coefficient,
                  no_retuning_after_evaluation=True,production_changed=False)
    write_json('acceptance.json',result);plots(traces,prepared)
    assert base.sha(model_path)==frozen_hash
    print('ACCEPTANCE',json.dumps(result,ensure_ascii=False),flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage',choices=('fit','evaluate','replay'),required=True)
    parser.add_argument('--model',type=Path,default=OUT/'frozen_candidate.json')
    args=parser.parse_args();OUT.mkdir(parents=True,exist_ok=True)
    protocol=json.loads(PROTOCOL.read_text(encoding='utf-8'))
    if not protocol['frozen_before_candidate_fit']:raise ValueError('Freeze the protocol before fitting')
    for name,value in protocol['frozen_source_sha256'].items():
        if base.sha(ROOT/name)!=value:raise ValueError('Frozen source changed: '+name)
    if args.stage=='fit':
        if (OUT/'frozen_candidate.json').exists():raise ValueError('Candidate already frozen: refusing repeated fitting')
        fit(protocol)
    else:evaluate(protocol,args.model)


if __name__=='__main__':main()
