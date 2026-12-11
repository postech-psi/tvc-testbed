"""Frozen train/development/final evaluation for the flight-domain follow-up.

Research only. Complete tasks and real hand events are the split units, not
random log rows. Previously inspected real flights remain retrospective tests.
"""
from __future__ import annotations

import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
import copy
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
import pandas as pd

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT))
from studies.attitude_learning.benchmark import model_api,baseline_attitude,dump,sha
from studies.attitude_learning.measured import jobs,observed_allocation,penalized_error
from studies.attitude_learning.compensation_review import flatten_diagnostic,event_summary
from studies.attitude_learning.flight_domain.data import build_domain_record,collect_real_training_tasks

OUT=ROOT/'out/attitude_learning/flight_domain'
DT=.01
_CONTEXTS={}


def context(run='U139'):
    if run not in _CONTEXTS:_CONTEXTS[run]=model_api.load_run(run)
    return _CONTEXTS[run]


def tasks(domain):
    low,high=domain['voltage_range']
    tlo,thi=domain['thrust_over_weight_range'];thi=min(1.25,thi)
    train=[]
    for i in range(18):
        train.append(dict(id=f'train_{i:02d}',split='training',group='training',seed=41000+i,
            voltage=low+(high-low)*[.08,.5,.92][i%3],thrust_ratio=tlo+(thi-tlo)*[.05,.5,.95][(i//3)%3],
            thrust_limits=[tlo,thi],voltage_limits=[low,high],lever_scale=[.9,1.,1.1][i%3],
            servo_delay_s=[.025,.04][i%2],extra_delay_s=.013,motor_tau_scale=1.,
            bias_xy_Nm=[.016*math.cos(i*1.7),.016*math.sin(i*1.7)],
            bias_step_Nm=[.008*math.cos(i),.008*math.sin(i)],noise_dps=.5,ring_ripple_dps=.5,
            push_Nm=.10+.02*(i%3),duration_s=10.,initial_tilt_deg=[0.,0.],initial_rate_dps=[0.,0.]))
    groups={
        'nominal':dict(lever_scale=1.,servo_delay_s=.03,extra_delay_s=.013,motor_tau_scale=1.,noise_dps=.5,ring_ripple_dps=.5),
        'bias_change':dict(lever_scale=1.,servo_delay_s=.03,extra_delay_s=.013,motor_tau_scale=1.,noise_dps=.5,ring_ripple_dps=.5),
        'slow_servo':dict(lever_scale=.95,servo_delay_s=.05,extra_delay_s=.018,motor_tau_scale=1.3,noise_dps=.5,ring_ripple_dps=.5),
        'low_effectiveness':dict(lever_scale=.7,servo_delay_s=.035,extra_delay_s=.013,motor_tau_scale=1.,noise_dps=.5,ring_ripple_dps=.5),
        'gyro_noise':dict(lever_scale=1.,servo_delay_s=.03,extra_delay_s=.013,motor_tau_scale=1.,noise_dps=1.5,ring_ripple_dps=2.),
        'combined_shift':dict(lever_scale=.7,servo_delay_s=.05,extra_delay_s=.018,motor_tau_scale=1.3,noise_dps=1.5,ring_ripple_dps=2.),
    }
    def make(group,j,split,seed):
        phase=seed*.731
        return dict(id=f'{split}_{group}_{j}',split=split,group=group,seed=seed,**groups[group],
            voltage=low+(high-low)*[.2,.8,.4,.65][j%4],thrust_ratio=tlo+(thi-tlo)*[.85,.3,.65,.5][j%4],
            voltage_limits=[low,high],thrust_limits=[tlo,thi],bias_xy_Nm=[.018*math.cos(phase),.018*math.sin(phase)],
            bias_step_Nm=[.018*math.cos(phase+1),.018*math.sin(phase+1)] if group=='bias_change' else [0.,0.],
            push_Nm=.15,duration_s=10.,initial_tilt_deg=[0.,0.],initial_rate_dps=[0.,0.])
    dev=[make(g,j,'development',51000+10*i+j) for i,g in enumerate(
        ('nominal','bias_change','slow_servo','low_effectiveness')) for j in range(2)]
    final=[make(g,j,'final',61000+10*i+j) for i,g in enumerate(groups) for j in range(4)]
    for j,g in enumerate(('nominal','combined_shift')):
        item=make(g,j,'stress',71000+j);item.update(id=f'final_strong_{j}',group='strong',push_Nm=.35)
        final.append(item)
    return train,dev,final


class Wrench:
    def __init__(self,task):self.task=task
    def wrench(self,t,*args):
        task=self.task;angle=task['seed']*.731
        bias=np.array(model_api.BASE_BIAS['moment_body_Nm'],dtype=float)
        bias[:2]+=task['bias_xy_Nm']
        if t>=6.:bias[:2]+=task['bias_step_Nm']
        if 3.<=t<3.18:bias[:2]+=task['push_Nm']*np.array([math.cos(angle),math.sin(angle)])
        return (0.,0.,0.),tuple(bias)


def references(t,task):
    phase=.1*(task['seed']%9)
    return np.radians([1.4*math.sin(2*np.pi*.32*t+phase),1.1*math.sin(2*np.pi*.23*t-phase)])


def run_synthetic(task,candidate,save=None,learning=False):
    from studies.attitude_learning.flight_domain.controllers import make_controller
    c=context();nominal=c['p'];plant=copy.deepcopy(nominal)
    plant.L*=task['lever_scale'];plant.gimbal_deadtime_s=task['servo_delay_s']
    chain=model_api.base.make_chain(plant,c['vehicle']);chain.motor.tau_s*=task['motor_tau_scale']
    att=make_controller(baseline_attitude(c),candidate['kind'],model_path=OUT/'learning/representation.json',config=candidate['config'])
    pending=deque([(-math.inf,((0.,0.),plant.m*plant.g,0.))])
    x=np.zeros(13);x[2]=1.;x[6:10]=model_api.base.euler_to_quat(*np.radians(task['initial_tilt_deg']),0.)
    x[10:12]=np.radians(task['initial_rate_dps'])
    rng=np.random.default_rng(task['seed']);env=Wrench(task)
    rows=[];samples=[];stop='window_end';runtimes=[]
    for k in range(round(task['duration_s']/DT)+1):
        t=k*DT;ref=references(t,task)
        voltage=float(np.clip(task['voltage']-.12*t/task['duration_s'],*task['voltage_limits']))
        ratio=float(np.clip(task['thrust_ratio']+.03*math.sin(.9*t),*task['thrust_limits']))
        thrust=nominal.m*nominal.g*ratio
        omega=x[10:13]+np.radians(rng.normal(0,task['noise_dps'],3))
        omega[:2]+=np.radians(task['ring_ripple_dps'])*np.sin(2*np.pi*np.array([12.3,10.3])*t+.2)
        att.set_context(thrust=thrust,voltage=voltage,dt=DT,reference=tuple(ref))
        started=time.perf_counter()
        rings=att.update(tuple(x[6:10]),tuple(omega),*map(float,ref),thrust,DT,roll_hold=False,hold_integrators=False)
        runtimes.append(time.perf_counter()-started);alloc=att.last_alloc
        target=model_api.base.euler_to_quat(*ref,0.)
        error=np.degrees(model_api.pointing_error(x[6:10][None,:],np.asarray(target)[None,:]))[0]
        tilt=math.degrees(math.acos(float(np.clip(1-2*(x[7]**2+x[8]**2),-1,1))))
        diag=att.diagnostics
        row=dict(t_s=t,error_deg=error,tilt_deg=tilt,wx_dps=np.degrees(x[10]),wy_dps=np.degrees(x[11]),
            wz_dps=np.degrees(x[12]),inner_deg=np.degrees(rings[0]),outer_deg=np.degrees(rings[1]),
            thrust_N=alloc.T_cmd,voltage_V=voltage,sat_gimbal=int(alloc.gimbal_saturated),
            motor_a=alloc.u_a,motor_b=alloc.u_b,reference_pitch_deg=np.degrees(ref[0]),reference_yaw_deg=np.degrees(ref[1]))
        if save:row.update(flatten_diagnostic(diag))
        rows.append(row)
        if learning and diag.get('label_valid'):
            samples.append(dict(t_s=t,X=np.asarray(diag['feature_vector']).tolist(),
                Yraw=np.asarray(diag['raw_residual_label'])[:2].tolist(),dt=DT))
        if not np.isfinite(x).all() or tilt>=45.:
            stop='tilt45_domain';break
        if k==round(task['duration_s']/DT):break
        cmd=model_api.base.command(nominal,(alloc.u_a,alloc.u_b),rings,voltage,'voltage')
        x=model_api.base.advance(x,chain,pending,t,DT,cmd,task['extra_delay_s'],plant,env)
    frame=pd.DataFrame(rows);frame.attrs['stop_reason']=stop
    segment=frame[frame.t_s>=3.];duration=max(0.,float(segment.t_s.iloc[-1])-3.) if len(segment) else 0.
    area=float(np.trapezoid(segment.error_deg,segment.t_s)) if len(segment)>1 else 0.
    metric=dict(task_id=task['id'],split=task['split'],group=task['group'],candidate=candidate['id'],method=candidate['kind'],
        stop_reason=stop,failure=stop!='window_end',duration_s=float(frame.t_s.iloc[-1]),
        penalized_error_deg=(area+45*max(0,task['duration_s']-3-duration))/(task['duration_s']-3),
        peak_tilt_deg=float(frame.tilt_deg.max()),saturation_fraction=float(segment.sat_gimbal.mean()) if len(segment) else 1.,
        update_p99_ms=1000*float(np.quantile(runtimes,.99)))
    if save:
        path=Path(save);path.parent.mkdir(parents=True,exist_ok=True);frame.to_csv(path,index=False,lineterminator='\n')
    return metric,samples


def synthetic_worker(item):
    return run_synthetic(**item)


def pool_map(function,items,workers=4):
    if workers==1:
        for item in items:yield function(item)
    else:
        with ProcessPoolExecutor(max_workers=workers) as executor:
            yield from executor.map(function,items,chunksize=1)


def write_protocol():
    from studies.attitude_learning.flight_domain.controllers import configurations
    domain=build_domain_record();train,dev,final=tasks(domain)
    protected=json.loads((ROOT/'out/attitude_learning/gain_sweep/receipt.json').read_text(encoding='utf-8'))
    record=dict(scope='Offline flight-domain methods study; production unchanged; no hardware.',
        real_data_status='All real runs previously inspected; temporal exclusion prevents new fitting leakage, not a blind flight trial.',
        training_domain=domain,training=train,development=dev,final=final,candidates=configurations(),
        real_final_jobs=jobs(),real_prefix_s=3.,observer_cutoff_hz=5.,dt_s=DT,plant_step_s=.002,
        representation_training=dict(method='DAIML original training loss with task head fit and domain adversary; matched-filter regression and chronological split are explicit TVC adaptations',
            epochs=30,seed=20261107,encoder=[12,50,60,50,5],constant_feature=True,
            adversary_hidden=20,adversary_weight=.01,adam_learning_rate=.0005,
            classifier_update_probability=.5,encoder_spectral_norm_bound=2.,task_head_norm_bound=10.,
            support_samples=32,query_samples=256,ridge=.001,heldout_access=False),
        split='Whole synthetic tasks, distinct seeds. Representation fitting uses training only. Method hyperparameters selected on development only. Final tasks/events cannot change a candidate.',
        real_data_policy='Only first-push and earlier declared data fit representation/domain. Online past3s adaptation before heldout origins is permitted, never future measured state.',
        uncertainty='Declared servo/effectiveness/noise/stress hypotheses, not new hardware identification.',
        selection='For each method: lowest mean penalized pointing error on8 development tasks, with no more development stops than PID; if none eligible choose fewest stops then error and mark unqualified. No final-result search.',
        success_gate=dict(synthetic_relative_reduction=.10,measured_relative_reduction=.10,measured_absolute_reduction_deg=.10,
            max_early_group_deterioration=.10,no_extra_domain_stops=True),
        protected_sha256={**protected['production_sha256'],**protected['source_sha256']})
    path=OUT/'protocol.json'
    if path.exists() and json.loads(path.read_text(encoding='utf-8'))!=record:
        raise RuntimeError('Frozen protocol differs; do not overwrite after results')
    dump(path,record);dump(OUT/'training_domain.json',domain)
    return record


def generate_training(protocol,workers):
    from studies.attitude_learning.flight_domain.controllers import FlightObserver
    from studies.attitude_learning.flight_domain.learning import filter_series
    baseline=next(c for c in protocol['candidates'] if c['kind']=='baseline')
    items=[dict(task=t,candidate=baseline,save=str(OUT/'training'/f"{t['id']}.csv"),learning=True) for t in protocol['training']]
    datasets=[];scores=[]
    for task,(score,samples) in zip(protocol['training'],pool_map(synthetic_worker,items,workers)):
        scores.append(score)
        raw=np.array([s['Yraw'] for s in samples]);dt=np.array([s['dt'] for s in samples])
        if len(samples)<20:raise ValueError('Training run too short; retain failure and inspect design')
        datasets.append(dict(id=task['id'],split='training',X=[s['X'] for s in samples],
            Y=filter_series(raw,dt,cutoff_hz=5.).tolist(),dt=dt.tolist(),source='synthetic_training',
            metadata=dict(task=task,stop_reason=score['stop_reason'],label='Matched-filter sensor residual proxy; not plant truth')))
        print('Training',task['id'],score['stop_reason'],flush=True)
    datasets.extend(collect_real_training_tasks(FlightObserver))
    dump(OUT/'training/tasks.json',datasets);dump(OUT/'training/metrics.json',scores)
    return datasets


def development(protocol,workers):
    if (OUT/'selection.json').exists():raise RuntimeError('Development selection already frozen')
    work=[dict(task=t,candidate=c,save=None,learning=False) for c in protocol['candidates'] for t in protocol['development']]
    rows=[]
    for i,(score,_) in enumerate(pool_map(synthetic_worker,work,workers)):
        rows.append(score)
        if (i+1)%8==0:print('Development',i+1,'/',len(work),flush=True)
    frame=pd.DataFrame(rows);(OUT/'development').mkdir(parents=True,exist_ok=True)
    frame.to_csv(OUT/'development/metrics.csv',index=False,lineterminator='\n')
    summary=frame.groupby(['method','candidate'],as_index=False).agg(score=('penalized_error_deg','mean'),failures=('failure','sum'))
    baseline_failures=int(summary[summary.method=='baseline'].failures.iloc[0])
    selected=[]
    for method,group in summary.groupby('method',sort=False):
        eligible=group[group.failures<=baseline_failures]
        rank=(eligible if len(eligible) else group).sort_values(['failures','score','candidate'] if not len(eligible) else ['score','candidate'])
        chosen=rank.iloc[0];candidate=copy.deepcopy(next(c for c in protocol['candidates'] if c['id']==chosen.candidate))
        candidate.update(development_score=float(chosen.score),development_failures=int(chosen.failures),eligible=bool(len(eligible)))
        selected.append(candidate)
    summary.to_csv(OUT/'development/ranking.csv',index=False,lineterminator='\n')
    selection=dict(candidates=selected,source='Development tasks only; no final synthetic or real outcomes',
        protocol_sha256=sha(OUT/'protocol.json'),representation_sha256=sha(OUT/'learning/representation.json'),
        metrics_sha256=sha(OUT/'development/metrics.csv'))
    dump(OUT/'selection.json',selection)
    return selection


class RealContext:
    def __init__(self,controller,rows):self.controller=controller;self.rows=iter(rows);self.diagnostics=[]
    def __getattr__(self,key):return getattr(self.controller,key)
    def update(self,*args,**kwargs):
        row=next(self.rows);self.controller.set_context(thrust=float(row.thrust_N),voltage=float(row.battery_V),
            dt=float(row.dt_s),reference=tuple(np.radians([row.reference_pitch_deg,row.reference_yaw_deg])))
        result=self.controller.update(*args,**kwargs);self.diagnostics.append(flatten_diagnostic(self.controller.diagnostics))
        return result


def measured_worker(item):
    from studies.attitude_learning.flight_domain.controllers import make_controller
    job,candidate,plant=item['job'],item['candidate'],model_api.AttitudeModel.from_dict(item['plant'])
    c=context(job['run']);index=int(np.argmin(np.abs(c['d'].arm_s.to_numpy()-job['origin'])))
    if index not in c.get('snapshots',{}):model_api.prepare_run(c,[job['origin']])
    start=int(np.searchsorted(c['d'].arm_s,job['origin']-3.));captured=[]
    def transform(att):
        att.integral_limit_rad_s2=(3.,3.)
        for pid in (att.pid_pitch_rate,att.pid_yaw_rate):pid.i_limit=3./abs(pid.ki) if pid.ki else 0.
        wrapper=make_controller(att,candidate['kind'],model_path=OUT/'learning/representation.json',config=candidate['config'])
        previous=observed_allocation(c,c['d'].iloc[max(0,start-1)])
        for i,row in enumerate(c['d'].iloc[start:index].itertuples()):
            state=c['x'][start+i];wrapper.set_context(thrust=float(row.thrust_N),voltage=float(row.battery_V),dt=float(row.dt_s),
                reference=tuple(np.radians([row.reconstructed_pitch_target_deg,row.reconstructed_yaw_target_deg])))
            wrapper.observe(state[6:10],state[10:13],float(row.dt_s),previous_allocation=previous,
                voltage=float(row.battery_V),allow_adaptation=True)
            previous=observed_allocation(c,row)
        wrapper.set_previous_allocation(previous)
        proxy=RealContext(wrapper,c['inputs'].iloc[index:].itertuples());captured.append(proxy);return proxy
    tr=model_api.forecast(c,job['origin'],job['end'],plant,controller_transform=transform,reference_mode='recorded')
    stop=tr.attrs['stop_reason'];diagnostics=pd.DataFrame(captured[0].diagnostics)
    assert len(diagnostics)==len(tr)
    tr=pd.concat([tr.reset_index(drop=True),diagnostics],axis=1)
    row=dict(**job,model=plant.name,method=candidate['kind'],candidate=candidate['id'],version='flight_domain',
        stop_reason=stop,duration_s=float(tr.arm_s.iloc[-1]-tr.arm_s.iloc[0]),
        penalized_mean_error_deg=penalized_error(tr,job['end']-tr.arm_s.iloc[0],stop),
        peak_tilt_deg=float(tr.tilt_deg.max()),saturation_fraction=float(tr.sat_gimbal.mean()))
    old=ROOT/'out/attitude_learning/measured'/f"{job['run']}_{job['event']}_{job['origin']:.4f}_{plant.name}_baseline.csv"
    baseline=pd.read_csv(old);statecols=model_api.STATE_COLUMNS
    assert np.allclose(tr[statecols].iloc[0],baseline[statecols].iloc[0],rtol=0,atol=1e-14)
    row['first_command_difference_deg']=float(np.linalg.norm(tr[['gimbal_inner_deg','gimbal_outer_deg']].iloc[0]-baseline[['gimbal_inner_deg','gimbal_outer_deg']].iloc[0]))
    if candidate['kind']=='baseline':
        assert len(tr)==len(baseline)
        row['baseline_trace_max_difference']=float(np.max(np.abs(tr[baseline.columns].to_numpy()-baseline.to_numpy())))
        assert row['baseline_trace_max_difference']<1e-11
    path=OUT/'measured'/f"{job['run']}_{job['event']}_{job['origin']:.4f}_{plant.name}_{candidate['kind']}.csv"
    path.parent.mkdir(parents=True,exist_ok=True);tr.to_csv(path,index=False,lineterminator='\n')
    return row


def final_evaluation(protocol,selection,workers):
    frozen=sha(OUT/'selection.json');rows=[]
    work=[dict(task=t,candidate=c,save=str(OUT/'synthetic'/f"{t['id']}_{c['kind']}.csv"),learning=False)
          for t in protocol['final'] for c in selection['candidates']]
    for i,(score,_) in enumerate(pool_map(synthetic_worker,work,workers)):
        rows.append(score)
        if (i+1)%len(selection['candidates'])==0:print('Final synthetic',i+1,'/',len(work),flush=True)
    pd.DataFrame(rows).to_csv(OUT/'synthetic/metrics.csv',index=False,lineterminator='\n')
    plants=json.loads((ROOT/'out/disturbance_attitude_review/model/frozen_models.json').read_text())['models']
    realwork=[dict(job=j,plant=p,candidate=c) for j in protocol['real_final_jobs'] for p in plants for c in selection['candidates']]
    real=[]
    for i,result in enumerate(pool_map(measured_worker,realwork,workers)):
        real.append(result)
        if (i+1)%(3*len(selection['candidates']))==0:print('Final measured',i+1,'/',len(realwork),flush=True)
    frame=pd.DataFrame(real);frame.to_csv(OUT/'measured/metrics.csv',index=False,lineterminator='\n')
    event_summary(frame).to_csv(OUT/'measured/group_summary.csv',index=False,lineterminator='\n')
    assert sha(OUT/'selection.json')==frozen
    for path,digest in protocol['protected_sha256'].items():assert sha(ROOT/path)==digest,path
    dump(OUT/'receipt.json',dict(protocol_sha256=sha(OUT/'protocol.json'),selection_sha256=frozen,
        representation_sha256=sha(OUT/'learning/representation.json'),synthetic_final_branches=len(rows),measured_final_branches=len(real),
        selection_unchanged_during_final=True,production_files_unchanged=71,hardware_commands=False,
        source_sha256={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in [Path(__file__),Path(__file__).with_name('controllers.py'),Path(__file__).with_name('learning.py'),Path(__file__).with_name('data.py')]}))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage',choices=['protocol','training','development','final'],required=True)
    parser.add_argument('--workers',type=int,default=4);args=parser.parse_args()
    for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS'):os.environ[key]='1'
    protocol=write_protocol() if args.stage=='protocol' else json.loads((OUT/'protocol.json').read_text(encoding='utf-8'))
    if args.stage=='training':generate_training(protocol,args.workers)
    elif args.stage=='development':development(protocol,args.workers)
    elif args.stage=='final':final_evaluation(protocol,json.loads((OUT/'selection.json').read_text()),args.workers)


if __name__=='__main__':main()
