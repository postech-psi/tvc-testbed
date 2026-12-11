"""Offline attitude-only identification and cross-event response validation.

Never edits the vehicle, settings, or previous studies. Recorded thrust and
reconstructed desired attitude are explicit conditioning inputs to an inner-loop
assay, not claims about predicted altitude/position or an autonomous flight.
"""
import argparse
import copy
from collections import deque
from dataclasses import dataclass, asdict
import json
import math
from pathlib import Path
import sys

import numpy as np
import pandas as pd
from scipy.optimize import lsq_linear
import matplotlib.pyplot as plt

import u139_model_review as base
import u135_model_review as old

ROOT=base.ROOT
OUT=ROOT/'out/disturbance_attitude_review/model'
PROTOCOL=ROOT/'out/disturbance_attitude_review/validation/protocol.json'
STATE_COLUMNS=old.STATE_COLUMNS
BASE_BIAS=json.loads(base.BIAS_SOURCE.read_text())['bias'] if hasattr(base,'BIAS_SOURCE') else json.loads((base.OUT/'prefix_replay.json').read_text())['bias']


def write_json(name,value):
    p=OUT/name
    if not p.resolve().is_relative_to(OUT.resolve()):
        raise ValueError(p)
    for part in (p,*p.parents):
        if part==ROOT:break
        if part.is_symlink() or (hasattr(part,'is_junction') and part.is_junction()):
            raise ValueError(part)
    p.parent.mkdir(parents=True,exist_ok=True)
    p.write_text(json.dumps(value,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8',newline='\n')


@dataclass(frozen=True)
class AttitudeModel:
    name: str
    lever_scale: float
    moment_body_Nm: tuple

    def __post_init__(self):
        if not .5<=self.lever_scale<=1.5 or len(self.moment_body_Nm)!=3:
            raise ValueError('Invalid frozen attitude model')
        if not np.isfinite(self.moment_body_Nm).all() or np.max(np.abs(self.moment_body_Nm[:2]))>.08000001:
            raise ValueError('Moment outside preregistered bounds')

    @classmethod
    def from_dict(cls,item):
        return cls(item['name'],float(item['lever_scale']),tuple(item['moment_body_Nm']))

    @classmethod
    def from_json(cls,path):
        item=json.loads(Path(path).read_text(encoding='utf-8'))
        return cls.from_dict(item.get('selected_model',item))


def baseline_model():
    return AttitudeModel('baseline',1.,tuple(BASE_BIAS['moment_body_Nm']))


def load_run(run):
    """Return measured state + explicitly separated permissible future inputs."""
    if run=='U135':
        d,x,p,ctrl,vehicle,provenance=old.dataset()
        step=old.control_step
        force=old.transferred_bias()['force_world_N']
        source=old.RUN
    elif run=='U139':
        d,x,p,ctrl,vehicle=base.dataset()
        provenance={}
        step=base.control_step
        force=BASE_BIAS['force_world_N']
        source=base.RUN
    else:
        raise ValueError(run)
    inputs=d[['arm_s','dt_s','thrust_N','battery_V','motor_a','motor_b','gimbal_inner_deg','gimbal_outer_deg',
              'reconstructed_pitch_target_deg','reconstructed_yaw_target_deg']].copy()
    inputs=inputs.rename(columns={'reconstructed_pitch_target_deg':'reference_pitch_deg',
                                 'reconstructed_yaw_target_deg':'reference_yaw_deg'})
    return dict(run=run,d=d,x=x,p=p,controller=ctrl,vehicle=vehicle,step=step,force_world=force,
                inputs=inputs,source=source,provenance=provenance,snapshots={})


def prepare_run(context,origins):
    """Prefix-only controller/actuator warmup; returns the supplied context."""
    d,x,p=context['d'],context['x'],context['p']
    indices={int(np.argmin(np.abs(d.arm_s.to_numpy()-t))) for t in origins}
    ctrl=copy.deepcopy(context['controller'])
    chain=base.make_chain(p,context['vehicle'])
    pending=deque([(-math.inf,((0.,0.),0.,0.))])
    sensor=context['vehicle'].raw['sensors']
    delay=sensor['state_delay_s']+sensor['command_delay_s']
    rows=list(d.itertuples())
    snapshots={};errors=[]
    for i,row in enumerate(rows):
        if i in indices:
            snapshots[i]=(copy.deepcopy(ctrl),copy.deepcopy(chain),copy.deepcopy(pending))
        if i>=max(indices):break
        cmd=context['step'](ctrl,x[i],row,rows[i-1] if i else None,True)
        if row.armed and row.phase==3 and row.thrust_N>0:
            errors.append((row.arm_s,math.degrees(cmd.gimbal_inner_rad)-row.gimbal_inner_deg,
                           math.degrees(cmd.gimbal_outer_rad)-row.gimbal_outer_deg,cmd.thrust_n-row.thrust_N))
        c=base.command(p,(row.motor_a,row.motor_b),np.radians((row.gimbal_inner_deg,row.gimbal_outer_deg)),row.battery_V,'voltage')
        base.advance(None,chain,pending,row.arm_s,rows[i+1].arm_s-row.arm_s,c,delay,p)
    context.update(snapshots=snapshots,delay=delay,prefix_replay=pd.DataFrame(errors,columns=['arm_s','inner_error_deg','outer_error_deg','thrust_error_N']))
    return context


def forecast(context,origin,end,model,mode='feedback',controller_transform=None,reference_mode='recorded',step=base.STEP):
    """Attitude assay. Callback receives copied AttitudeController, returns it.

    Only q/omega feedback closes the loop. Future desired attitude, thrust and
    voltage are prescribed recorded inputs. Input-conditioned mode instead uses
    recorded motor/gimbal commands. Neither mode reads future measured state.
    """
    if mode not in ('feedback','input_conditioned') or reference_mode not in ('recorded','frozen'):
        raise ValueError((mode,reference_mode))
    d,x,p=context['d'],context['x'],context['p']
    a=int(np.argmin(np.abs(d.arm_s.to_numpy()-origin)))
    b=int(np.searchsorted(d.arm_s,end,side='right')-1)
    flight,chain,pending=copy.deepcopy(context['snapshots'][a])
    att=flight.controller.attitude
    if controller_transform is not None:
        att=controller_transform(att)
    plant=copy.deepcopy(p)
    plant.L=p.L*model.lever_scale
    env=base.ConstantWrench(context['force_world'],model.moment_body_Nm)
    z=x[a].copy()
    rows=list(context['inputs'].iloc[a:b+1].itertuples())
    frozen_reference=np.radians((rows[0].reference_pitch_deg,rows[0].reference_yaw_deg))
    trace=[];stop='window_end'
    for k,row in enumerate(rows):
        t=float(row.arm_s)
        reference=(np.radians((row.reference_pitch_deg,row.reference_yaw_deg)) if reference_mode=='recorded' else frozen_reference)
        if not np.isfinite(reference).all():raise ValueError('Undefined prescribed attitude reference')
        if mode=='feedback':
            rings=att.update(tuple(z[6:10]),tuple(z[10:13]),float(reference[0]),float(reference[1]),float(row.thrust_N),
                float(row.dt_s),roll_hold=False,hold_integrators=False,tilt_offset=(0.,0.))
            alloc=att.last_alloc
            motors=(alloc.u_a,alloc.u_b)
            thrust=alloc.T_cmd
            sat=alloc.gimbal_saturated
        else:
            rings=np.radians((row.gimbal_inner_deg,row.gimbal_outer_deg))
            motors=(row.motor_a,row.motor_b)
            thrust=row.thrust_N
            sat=bool(np.any(np.isclose(rings,p.delta_min,atol=1e-6)) or np.any(np.isclose(rings,p.delta_max,atol=1e-6)))
        qtarget=base.euler_to_quat(float(reference[0]),float(reference[1]),0.)
        error=np.degrees(pointing_error(z[6:10][None,:],np.array(qtarget)[None,:]))[0]
        tilt=math.degrees(math.acos(float(np.clip(1-2*(z[7]**2+z[8]**2),-1,1))))
        integral=(att.pid_pitch_rate.ki*att.pid_pitch_rate.integral,att.pid_yaw_rate.ki*att.pid_yaw_rate.integral)
        trace.append([t,*z,tilt,error,*np.degrees(reference),float(thrust),*np.degrees(rings),*motors,int(sat),*integral,
                      int(getattr(att,'_offline_i_guard_active',False)),int(getattr(att,'_offline_i_guard_transitions',0))])
        if tilt>=45.:
            stop='tilt45_domain';break
        if k==len(rows)-1:break
        cmd=base.command(p,motors,rings,row.battery_V,'voltage')
        z=base.advance(z,chain,pending,t,float(rows[k+1].arm_s-t),cmd,context['delay'],plant,env,step)
    columns=['arm_s',*STATE_COLUMNS,'tilt_deg','target_pointing_error_deg','reference_pitch_deg','reference_yaw_deg',
             'thrust_N','gimbal_inner_deg','gimbal_outer_deg','motor_a','motor_b','sat_gimbal','integral_x_accel','integral_y_accel',
             'integral_guard_active','integral_guard_transitions']
    result=pd.DataFrame(trace,columns=columns)
    result.attrs.update(stop_reason=stop,origin_index=a,model=asdict(model),mode=mode,
        qualification='Prescribed thrust/reference inner-loop assay; translation not scored and no ground-contact model.')
    return result


def pointing_error(q,p):
    def axis(v):
        w,x,y,z=v.T
        return np.column_stack((2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)))
    return np.arccos(np.clip(np.sum(axis(q)*axis(p),axis=1),-1,1))


def score(context,trace):
    a=int(trace.attrs.get('origin_index',np.argmin(np.abs(context['d'].arm_s.to_numpy()-trace.arm_s.iloc[0]))))
    actual=context['x'][a:a+len(trace)]
    predicted=trace[STATE_COLUMNS].to_numpy()
    pointing=np.degrees(pointing_error(predicted[:,6:10],actual[:,6:10]))
    rate=np.degrees(predicted[:,10:13]-actual[:,10:13])
    geodesic=np.degrees(2*np.arccos(np.clip(np.abs(np.sum(predicted[:,6:10]*actual[:,6:10],axis=1)),-1,1)))
    return dict(duration_s=float(trace.arm_s.iloc[-1]-trace.arm_s.iloc[0]),samples=len(trace),
        pointing_rmse_deg=float(np.sqrt(np.mean(pointing**2))),
        lateral_rate_rmse_dps=float(np.sqrt(np.mean(np.sum(rate[:,:2]**2,axis=1)))),
        axial_rate_rmse_dps=float(np.sqrt(np.mean(rate[:,2]**2))),
        quaternion_rmse_deg=float(np.sqrt(np.mean(geodesic**2))),
        peak_pointing_error_deg=float(np.max(pointing)),stop_reason=trace.attrs.get('stop_reason','unknown'))


def inertia(p):
    return np.array(((p.Ix,p.Ixy,p.Ixz),(p.Ixy,p.Iy,p.Iyz),(p.Ixz,p.Iyz,p.Iz)))


def physical_moment(p,T,delta,tau,delta_accel):
    nx,ny,nz=base.dynamics.__globals__['thrust_axis'](tuple(delta))
    fx,fy,fz=T*np.array((nx,ny,nz))
    lever=np.array((p.L*fy,-p.L*fx,0.))
    other=np.array((p.dy*fz+tau*nx,-p.dx*fz+tau*ny,p.dx*fy-p.dy*fx+tau*nz))
    j1,j2=p.delta_reaction_inertia
    other[:2]-=np.array((j2*delta_accel[1],j1*delta_accel[0]))
    return lever+other,lever


def training_blocks(context,start,end,block_s=.1,step=base.STEP):
    """Integrated angular momentum; measured angular state only in train labels."""
    d,x,p=context['d'],context['x'],context['p']
    a=int(np.argmin(np.abs(d.arm_s.to_numpy()-start)))
    b=int(np.searchsorted(d.arm_s,end,side='right')-1)
    _,chain,pending=copy.deepcopy(context['snapshots'][a])
    rows=list(context['inputs'].iloc[a:b+1].itertuples())
    tensor=inertia(p)
    blocks=[];start_i=a;sum_m=np.zeros(3);sum_lever=np.zeros(3);sum_gyro=np.zeros(3);duration=0.
    for k,row in enumerate(rows[:-1]):
        elapsed=float(rows[k+1].arm_s-row.arm_s)
        cmd=base.command(p,(row.motor_a,row.motor_b),np.radians((row.gimbal_inner_deg,row.gimbal_outer_deg)),row.battery_V,'voltage')
        pending.append((row.arm_s,cmd))
        n=max(1,round(elapsed/step));h=elapsed/n
        for j in range(n):
            now=row.arm_s+j*h
            while len(pending)>1 and pending[1][0]<=now-context['delay']:pending.popleft()
            rings,T,tau=pending[0][1]
            delta,achieved,reaction=chain.update(rings,T,tau,h)
            moment,lever=physical_moment(p,achieved,delta,reaction,chain.gimbal.accel)
            omega=x[a+k,10:13]+((j+.5)/n)*(x[a+k+1,10:13]-x[a+k,10:13])
            sum_m+=h*(moment+np.array(BASE_BIAS['moment_body_Nm']))
            sum_lever+=h*lever
            sum_gyro+=h*np.cross(omega,tensor@omega)
        duration+=elapsed
        if duration>=block_s-.005 or k==len(rows)-2:
            finish=a+k+1
            if duration>=.05:
                residual=tensor@(x[finish,10:13]-x[start_i,10:13])+sum_gyro-sum_m
                blocks.append(dict(run=context['run'],start_arm_s=float(d.arm_s.iloc[start_i]),end_arm_s=float(d.arm_s.iloc[finish]),
                    duration_s=duration,residual_impulse_Nms=residual.tolist(),lever_impulse_Nms=sum_lever.tolist()))
            start_i=finish;sum_m=np.zeros(3);sum_lever=np.zeros(3);sum_gyro=np.zeros(3);duration=0.
    return blocks


def fit_models(blocks,protocol):
    """Two nested regressions on declared training blocks, with fixed priors."""
    train=protocol['training']
    for block in blocks:
        eligible=[e for e in train if e['run']==block['run'] and
                  block['start_arm_s']>=e['fit_window_arm_s'][0]-.011 and block['end_arm_s']<=e['fit_window_arm_s'][1]+.001]
        if len(eligible)!=1:raise ValueError('Block outside frozen training split')
    baseline=baseline_model()
    models=[baseline];diagnostics={}
    prior=protocol['models']['fit']['prior']
    bias_width=float(prior['bias_width_Nm']);scale_width=float(prior['scale_width'])
    low=float(protocol['models']['fitted_variables']['total_body_moment_x_Nm'][0])
    high=float(protocol['models']['fitted_variables']['total_body_moment_x_Nm'][1])
    for name,with_scale in [('bias_xy',False),('scale_bias_xy',True)]:
        A=[];y=[]
        for event in train:
            group=[b for b in blocks if b['run']==event['run']]
            weight=math.sqrt(1./(len(train)*2*len(group)))
            for b in group:
                lever=np.array(b['lever_impulse_Nms'])/b['duration_s']
                residual=np.array(b['residual_impulse_Nms'])/b['duration_s']
                for axis in (0,1):
                    row=([lever[axis]*scale_width] if with_scale else [])+[bias_width if axis==j else 0. for j in (0,1)]
                    A.append(np.array(row)*weight/.02)
                    y.append(residual[axis]*weight/.02)
        A=np.asarray(A);y=np.asarray(y)
        lower=([-1.] if with_scale else [])+[(low-baseline.moment_body_Nm[i])/bias_width for i in (0,1)]
        upper=([1.] if with_scale else [])+[(high-baseline.moment_body_Nm[i])/bias_width for i in (0,1)]
        reg=math.sqrt(prior['weight'])*np.eye(A.shape[1])
        result=lsq_linear(np.vstack((A,reg)),np.r_[y,np.zeros(A.shape[1])],bounds=(lower,upper),tol=1e-12,max_iter=1000)
        delta=result.x
        scale=1.+scale_width*delta[0] if with_scale else 1.
        b=np.array(baseline.moment_body_Nm)
        b[:2]+=bias_width*delta[-2:]
        model=AttitudeModel(name,float(scale),tuple(b.tolist()))
        models.append(model)
        singular=np.linalg.svd(A,compute_uv=False)
        correlations=np.corrcoef(A.T) if A.shape[1]>1 else np.ones((1,1))
        diagnostics[name]=dict(success=bool(result.success),cost=float(result.cost),optimality=float(result.optimality),
            normalized_parameters=delta.tolist(),bounds_lower=lower,bounds_upper=upper,
            bound_hits=[bool(abs(v-l)<1e-5 or abs(v-u)<1e-5) for v,l,u in zip(delta,lower,upper)],
            singular_values=singular.tolist(),condition_number=float(singular[0]/singular[-1]),
            design_column_correlations=correlations.tolist(),
            weighted_data_residual_norm=float(np.linalg.norm(A@delta-y)),baseline_residual_norm=float(np.linalg.norm(y)),
            note='Identifiability diagnostic is conditional on actuator angles/dynamics. Ridge-regularized effective parameters are not physical measurements.')
    return models,diagnostics


def select_candidate(metrics,protocol):
    """Train-only selection; require both events and both 1s conditional modes."""
    frame=pd.DataFrame(metrics)
    frame=frame[frame['split'].eq('training')]
    scores=[]
    expected={(e['run'],e['event'],m) for e in protocol['training'] for m in ('feedback','input_conditioned')}
    for rank,name in enumerate(('baseline','bias_xy','scale_bias_xy')):
        g=frame[frame.model.eq(name)]
        keys=list(zip(g.run,g.event,g['mode']))
        if len(keys)!=len(expected) or set(keys)!=expected:raise ValueError('Incomplete or duplicate training response metrics')
        finite=bool(np.isfinite(g[['pointing_rmse_deg','lateral_rate_rmse_dps','duration_s']].to_numpy()).all())
        complete=bool(finite and (g.duration_s>=.98).all() and g.stop_reason.eq('window_end').all())
        value=float(np.mean(.5*(g.pointing_rmse_deg/5.+g.lateral_rate_rmse_dps/20.))) if complete else None
        scores.append(dict(model=name,objective=value,complete_1s=complete,complexity_rank=rank))
    usable=[s for s in scores if s['complete_1s']]
    if not usable:return 'baseline',scores
    best=min(s['objective'] for s in usable)
    winner=min((s for s in usable if s['objective']<=best+protocol['models']['selection']['tie_tolerance']),key=lambda s:s['complexity_rank'])
    return winner['model'],scores


def contexts_for(events):
    contexts={}
    for run in sorted({e['run'] for e in events}):
        origins=[e['origin_arm_s'] for e in events if e['run']==run]
        contexts[run]=prepare_run(load_run(run),origins)
    return contexts


def check_sources(protocol):
    for name,digest in protocol['frozen_source_sha256'].items():
        if base.sha(ROOT/name)!=digest:raise ValueError('Frozen source changed: '+name)


def fit():
    if (OUT/'frozen_models.json').exists():raise ValueError('Models already frozen; no refit permitted')
    protocol=json.loads(PROTOCOL.read_text(encoding='utf-8'))
    check_sources(protocol)
    events=[dict(run=e['run'],event=e['event'],origin_arm_s=e['response_origin_arm_s'],
                 end_arm_s=e['response_origin_arm_s']+e['response_horizon_s']) for e in protocol['training']]
    contexts=contexts_for(events)
    blocks=[]
    for e in protocol['training']:
        blocks+=training_blocks(contexts[e['run']],*e['fit_window_arm_s'],block_s=protocol['models']['fit']['block_s'])
    models,diagnostics=fit_models(blocks,protocol)
    write_json('training_momentum_blocks.json',blocks)
    write_json('identification_diagnostics.json',diagnostics)
    metrics=[]
    for e in events:
        context=contexts[e['run']]
        for model in models:
            for mode in ('feedback','input_conditioned'):
                trace=forecast(context,e['origin_arm_s'],e['end_arm_s'],model,mode)
                row=score(context,trace)
                row.update(run=e['run'],event=e['event'],model=model.name,mode=mode,split='training',origin_arm_s=e['origin_arm_s'])
                metrics.append(row)
                trace.to_csv(OUT/('train_%s_%s_%s_%s.csv'%(e['run'],e['event'],model.name,mode)),index=False,lineterminator='\n')
    selected,scores=select_candidate(metrics,protocol)
    pd.DataFrame(metrics).to_csv(OUT/'training_metrics.csv',index=False,lineterminator='\n')
    frozen=dict(protocol_sha256=base.sha(PROTOCOL),script_at_fit_sha256=base.sha(Path(__file__)),models=[asdict(m) for m in models],
        selected_model=asdict(next(m for m in models if m.name==selected)),training_objectives=scores,
        holdout_accessed=False,fit_parameters_use='Only declared conservative training blocks; no holdout state or response used.',
        selection='Complete 1s candidates only; if none, retain baseline. Retrospective, not blind.',
        source_hashes=protocol['frozen_source_sha256'])
    write_json('frozen_models.json',frozen)
    for run,context in contexts.items():
        context['prefix_replay'].to_csv(OUT/(run+'_prefix_replay.csv'),index=False,lineterminator='\n')
    print(json.dumps(dict(models=frozen['models'],selection=selected,training_objectives=scores),indent=2),flush=True)


def evaluation_events(protocol):
    result=[]
    for split in ('primary','early_sensitivity','stress'):
        for e in protocol['heldout'][split]:
            times=e.get('origins_arm_s',[e.get('origin_arm_s')])
            for t in times:
                result.append(dict(run=e['run'],event=e['event'],origin_arm_s=t,
                    end_arm_s=min(e['end_arm_s'],t+protocol['heldout']['max_horizon_s']),split=split))
    return result


def evaluation_summary(frame,selected):
    fields=['pointing_rmse_deg','lateral_rate_rmse_dps','axial_rate_rmse_dps','quaternion_rmse_deg']
    comparison=frame[frame.model.isin(['baseline',selected])]
    gates={}
    for mode in ('feedback','input_conditioned'):
        primary=comparison[comparison.split.eq('primary') & comparison['mode'].eq(mode) & comparison.horizon.eq('full')]
        means=primary.groupby('model')[fields].mean()
        improve=bool(selected!='baseline' and all(means.loc[selected,c]<=.9*means.loc['baseline',c] for c in fields[:2]))
        guard=True;early_guard=True;domain=True
        for split,windows in [('primary',['full']),('early_sensitivity',['0.5s','1s'])]:
            subset=comparison[comparison.split.eq(split)&comparison['mode'].eq(mode)&comparison.horizon.isin(windows)]
            for _,g in subset.groupby(['run','event','origin_arm_s','horizon']):
                b=g[g.model.eq('baseline')].iloc[0]
                s=g[g.model.eq(selected)].iloc[0]
                ok=all(s[c]<=1.1*b[c]+floor for c,floor in zip(fields[:3],[.5,2.,2.]))
                if split=='primary':guard &= ok
                else:early_guard &= ok
                domain &= bool(s.original_duration_s>=b.original_duration_s-.011)
        gates[mode]=dict(primary_means=means.reset_index().to_dict('records'),ten_percent_improvement=improve,
            primary_event_guards=bool(guard),early_consistency_guards=bool(early_guard),no_earlier_domain_stop=bool(domain),
            reporting_gate_pass=bool(improve and guard and early_guard and domain))
    return dict(selected_model=selected,modes=gates,
        supports_limited_conditional_comparison=all(g['reporting_gate_pass'] for g in gates.values()),
        whole_transient_model_validated=False,
        interpretation='Any supported result is an attitude-only conditional comparison. Contact timing, actual servo angles and physical cause remain uncertain; no deployment authorization.')


def evaluate():
    protocol=json.loads(PROTOCOL.read_text(encoding='utf-8'))
    frozen=json.loads((OUT/'frozen_models.json').read_text(encoding='utf-8'))
    if base.sha(PROTOCOL)!=frozen['protocol_sha256']:raise ValueError('Protocol changed after fit')
    check_sources(protocol)
    models=[AttitudeModel.from_dict(m) for m in frozen['models']]
    events=evaluation_events(protocol)
    contexts=contexts_for(events)
    traces={};records=[]
    for e in events:
        context=contexts[e['run']]
        for mode in ('feedback','input_conditioned'):
            end=min(e['end_arm_s'],e['origin_arm_s']+1.) if mode=='input_conditioned' else e['end_arm_s']
            group={m.name:forecast(context,e['origin_arm_s'],end,m,mode) for m in models}
            shared_end=min(f.arm_s.iloc[-1] for f in group.values())
            for model,f in group.items():
                filename='%s_%s_%.4f_%s_%s.csv'%(e['run'],e['event'],e['origin_arm_s'],model,mode)
                f.to_csv(OUT/filename,index=False,lineterminator='\n')
                traces[e['run'],e['event'],e['origin_arm_s'],model,mode]=f
                for horizon,limit in [('full',shared_end),('0.5s',e['origin_arm_s']+.5),('1s',e['origin_arm_s']+1.)]:
                    if horizon!='full' and shared_end<limit-.02:continue
                    view=f[f.arm_s<=min(limit,shared_end)+1e-9].copy()
                    view.attrs=f.attrs.copy()
                    row=score(context,view)
                    row.update(e,model=model,mode=mode,horizon=horizon,original_duration_s=float(f.arm_s.iloc[-1]-f.arm_s.iloc[0]),
                               domain_stop=f.attrs['stop_reason'])
                    records.append(row)
        print('Evaluated',e['run'],e['event'],e['origin_arm_s'],flush=True)
    frame=pd.DataFrame(records)
    frame.to_csv(OUT/'evaluation_metrics.csv',index=False,lineterminator='\n')
    write_json('acceptance.json',evaluation_summary(frame,frozen['selected_model']['name']))
    plot_comparisons(contexts,events,traces)
    write_json('receipt.json',dict(protocol_sha256=base.sha(PROTOCOL),models_sha256=base.sha(OUT/'frozen_models.json'),
        script_sha256=base.sha(Path(__file__)),events=len(events),traces=len(traces),
        physical_parameters='Frozen original inertia/servo/motor/voltage parameters, only named effective torque parameters differ.',
        future_states_used=False,controller_voltage_compensation=False,production_changes=False))
    write_json('artifact_manifest.json',{str(p.relative_to(ROOT)):base.sha(p) for p in OUT.iterdir() if p.is_file() and p.name!='artifact_manifest.json'})


def plot_comparisons(contexts,events,traces):
    colors=dict(baseline='#8a6a37',bias_xy='#427fba',scale_bias_xy='#21886a')
    for e in events:
        if e['split']!='primary':continue
        for mode in ('feedback','input_conditioned'):
            items=[(name,f) for (run,ev,t,name,m),f in traces.items() if (run,ev,t,m)==(e['run'],e['event'],e['origin_arm_s'],mode)]
            context=contexts[e['run']];d=context['d'];origin=e['origin_arm_s']
            end=max(f.arm_s.iloc[-1] for _,f in items)
            actual=d[d.arm_s.between(origin-.001,end+.001)]
            fig,axes=plt.subplots(2,2,figsize=(11,8),sharex=True)
            for ax,(observed,sim,label) in zip(axes.flat,[('tilt_deg','tilt_deg','Body tilt (deg)'),
                ('rate_x_dps','wx','Body-x rate (deg/s)'),('rate_y_dps','wy','Body-y rate (deg/s)'),('rate_z_dps','wz','Axial rate (deg/s)')]):
                ax.plot(actual.arm_s-origin,actual[observed],c='black',lw=1.4,label='Measured')
                for name,f in items:
                    values=np.degrees(f[sim]) if sim.startswith('w') else f[sim]
                    ax.plot(f.arm_s-origin,values,color=colors[name],lw=1.1,label=name)
                ax.set_ylabel(label);ax.grid(alpha=.2)
            axes[0,0].legend(fontsize=8)
            for ax in axes[-1]:ax.set_xlabel('Seconds after measured-state initialization')
            fig.suptitle('%s %s: %s, ARM %.3fs'%(e['run'],e['event'],mode,origin))
            fig.text(.5,.015,'Attitude-only conditional assay; recorded thrust/reference. Parameters fitted only on designated training pushes.',ha='center',fontsize=8)
            fig.tight_layout(rect=(0,.035,1,.96));fig.savefig(OUT/('%s_%s_%s.png'%(e['run'],e['event'],mode)),dpi=150);plt.close(fig)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--stage',choices=('fit','evaluate'),required=True)
    args=ap.parse_args();OUT.mkdir(parents=True,exist_ok=True)
    if args.stage=='fit':fit()
    else:evaluate()


if __name__=='__main__':main()
