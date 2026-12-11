"""Frozen excitation/no-excitation comparison of adaptation and constrained MPC."""
from __future__ import annotations

import argparse
import copy
import json
import math
import os
from pathlib import Path

import numpy as np
import pandas as pd

from . import setups
from studies.attitude_learning.benchmark import dump,sha
from studies.attitude_learning.flight_domain.experiment import pool_map

ROOT=setups.ROOT
OUT=setups.OUT/'parameter_mpc'


def read(path):return json.loads(Path(path).read_text(encoding='utf-8'))


def tasks(split):
    values=([(.02,[.05,.03,0.],.85,.03,10.2),(.025,[-.05,.04,0.],1.10,.04,10.4)] if split=='development' else
            [(.015,[.05,.04,0.],.90,.035,10.15),(.03,[-.06,.03,0.],.80,.03,10.35),
             (.02,[0.,-.06,0.],1.15,.05,10.45),(0.,[0.,0.,0.],1.,.03,10.25)])
    result=[]
    for j,(mass,location,gain,delay,voltage) in enumerate(values):
        for excite in (False,True):
            result.append(dict(id=f'{split}_{j}_'+('excited' if excite else 'level'),split=split,case=j,excitation=excite,
                seed=(94000 if split=='development' else 95000)+j,duration_s=20.,motion_start_s=2.,motion_duration_s=8.,
                score_start_s=12.,amplitude_deg=2.4 if excite else 0.,phase=.15*j,payload_kg=mass,payload_position_m=location,
                effectiveness=gain,servo_delay_s=delay,voltage=voltage,voltage_drop=.12,
                thrust_ratio=1.18,thrust_amplitude=.055 if excite else 0.,gyro_noise_dps=.5,attitude_noise_deg=.03,
                adapt_until_s=12.,pulse_start_s=14.,pulse_Nm=.06+.015*(j%2),pulse_angle=.8+j*1.3))
    return result


def candidates():
    result=[dict(id='pid',kind='baseline',config={}),
            dict(id='pid_preview',kind='baseline',config={},preview_ff=True),
            dict(id='eso',kind='dob',config=dict(dob_bandwidth_hz=.5)),
            dict(id='constant',kind='composite_constant',config=dict(process_noise=1.,measurement_noise=.3)),
            *[dict(id=kind,kind=kind,config={}) for kind in ('param_frozen','param_adaptive','param_oracle')]]
    for kind in ('mpc_nominal','mpc_offset'):
        for effort in (.01,.05,.20):
            result.append(dict(id=f'{kind}_r{effort:g}',kind=kind,config=dict(effort_weight=effort)))
    return result


def nominal_reference_ff(task,method):
    """Known-trajectory cascade inverse (angle/rate acceleration preview).

    r_cmd=r+rdot/Kangle+rddot/(Kangle*Krate), with known43ms input delay.
    This simple model feedforward comparator receives no future measured state.
    """
    times=np.arange(round(task['duration_s']/setups.DT)+1)*setups.DT
    lead=.043
    q=np.array([setups.motion(t+lead,task) for t in times])
    original=np.array([setups.motion(t,task) for t in times])
    v=np.gradient(q,setups.DT,axis=0,edge_order=2);a=np.gradient(v,setups.DT,axis=0,edge_order=2)
    kp=method.get('gains',{}).get('angle_p',2.25);kr=method.get('gains',{}).get('rate_p',9.)
    correction=q+v/kp+a/(kp*kr)-original
    scale=min(1.,math.radians(2.)/max(float(np.abs(correction).max()),1e-12))
    return correction*scale


def worker(item):
    task,method=item['task'],item['method']
    correction=nominal_reference_ff(task,method) if method.get('preview_ff') else None
    frame,metric=setups.run_trial(task,method,correction,save=item.get('save'))
    calib=frame[(frame.t_s>=2.)&(frame.t_s<=10.)]
    metric.update(split=task['split'],case=task['case'],excitation=task['excitation'],
        calibration_rms_error_deg=float(np.sqrt(np.mean(calib.pointing_error_deg**2))))
    if 'parameter_estimate' in frame:
        before=frame.iloc[min(round(12./setups.DT),len(frame)-1)]
        metric.update(parameter_estimate=before.parameter_estimate,parameter_information_eigenvalues=before.parameter_information_eigenvalues,
            parameter_updates=before.parameter_updates)
    if 'mpc_solver_failures' in frame:metric['mpc_solver_failures']=int(frame.mpc_solver_failures.max())
    return metric


def protocol():
    old=read(ROOT/'out/attitude_learning/gain_sweep/receipt.json')
    p=dict(scope='Offline attitude-only excitation/parameter/MPC setup comparison, no hardware or deployed code changes',
        development=tasks('development'),final=tasks('final'),candidates=candidates(),
        information='Mass/inertia and planned reference/thrust/voltage supplied to all; true trim/effectiveness only explicit oracle. Command-estimated ring state, no encoder/RPM truth.',
        scoring='RMS original-goal pointing error over12–20s;45deg for uncomputed domain-stop tail. Calibration2–10s reported separately. Paired same case/noise with and without excitation.',
        estimation='RLS adapts until12s, then freezes for novel unseen-pulse assessment; ESO continues causal estimation. Pulse force is never previewed.',
        setup_status='Payload placement, effectiveness and delay changes are declared physical hypotheses, not measured tests of these modified configurations.',
        selection='Per MPC family choose minimum development mean assay RMS with no more domain stops than PID; effort grid only. Other methods fixed.',
        success='Report all cases; substantive benefit requires >=10% average reduction vsPID and vsESO, no extra domain stops. Include exact-known-parameter oracle; no claim generalization from mean alone.',
        protected_sha256={**old['production_sha256'],**old['source_sha256']})
    source_names=['studies/attitude_learning/adaptive_setups/'+name for name in ('setups.py','controllers.py','mpc.py','parameter_mpc_study.py')]
    old_lock=read(ROOT/'out/attitude_learning/flight_domain/refinement/source_lock.json')['sha256']
    p['source_sha256']={**old_lock,**{name:sha(ROOT/name) for name in source_names}}
    path=OUT/'protocol.json'
    if path.exists() and read(path)!=p:raise RuntimeError('Protocol frozen')
    dump(path,p);return p


def check(p):
    for name,digest in {**p['source_sha256'],**p['protected_sha256']}.items():
        if sha(ROOT/name)!=digest:raise RuntimeError('Frozen source changed:'+name)


def development(p,workers):
    check(p)
    if (OUT/'selection.json').exists():raise RuntimeError('Development selection frozen')
    work=[dict(task=t,method=c,save=str(OUT/'development/traces'/f"{t['id']}_{c['id']}.csv")) for c in p['candidates'] for t in p['development']]
    rows=[]
    for i,row in enumerate(pool_map(worker,work,workers)):
        rows.append(row)
        if (i+1)%4==0:print('Parameter/MPC development',i+1,'/',len(work),flush=True)
    frame=pd.DataFrame(rows);frame.to_csv(OUT/'development/metrics.csv',index=False,lineterminator='\n')
    rank=frame.assign(failure=frame.stop_reason.ne('window_end')).groupby(['kind','method'],as_index=False).agg(score=('rms_error_deg','mean'),failures=('failure','sum'))
    selected=[];baseline_failures=int(rank[rank.method=='pid'].failures.iloc[0])
    for family,group in rank.groupby('kind'):
        if not family.startswith('mpc_'):
            selected.extend(copy.deepcopy(c) for c in p['candidates'] if c['kind']==family);continue
        eligible=group[group.failures<=baseline_failures]
        best=(eligible if len(eligible) else group).sort_values(['failures','score','method']).iloc[0]
        c=copy.deepcopy(next(c for c in p['candidates'] if c['id']==best.method))
        c.update(development_score=float(best.score),eligible=bool(len(eligible)));selected.append(c)
    check(p)
    dump(OUT/'selection.json',dict(candidates=selected,protocol_sha256=sha(OUT/'protocol.json'),metrics_sha256=sha(OUT/'development/metrics.csv')))
    rank.to_csv(OUT/'development/ranking.csv',index=False,lineterminator='\n')


def final(p,workers):
    check(p);selection=read(OUT/'selection.json');frozen=sha(OUT/'selection.json')
    assert sha(OUT/'protocol.json')==selection['protocol_sha256']
    assert sha(OUT/'development/metrics.csv')==selection['metrics_sha256']
    if (OUT/'receipt.json').exists():raise RuntimeError('Final already complete')
    work=[dict(task=t,method=c,save=str(OUT/'final/traces'/f"{t['id']}_{c['id']}.csv")) for t in p['final'] for c in selection['candidates']]
    rows=[]
    for i,row in enumerate(pool_map(worker,work,workers)):
        rows.append(row)
        if (i+1)%len(selection['candidates'])==0:print('Parameter/MPC final',i+1,'/',len(work),flush=True)
    frame=pd.DataFrame(rows);frame.to_csv(OUT/'final/metrics.csv',index=False,lineterminator='\n')
    check(p);assert sha(OUT/'selection.json')==frozen
    dump(OUT/'receipt.json',dict(protocol_sha256=sha(OUT/'protocol.json'),selection_sha256=frozen,final_branches=len(rows),
        production_files_unchanged=71,source_guards_passed=True,hardware_commands=False))


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--stage',choices=['protocol','development','final'],required=True)
    parser.add_argument('--workers',type=int,default=2);args=parser.parse_args()
    for name in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS'):os.environ[name]='1'
    p=protocol() if args.stage=='protocol' else read(OUT/'protocol.json')
    if args.stage=='development':development(p,args.workers)
    if args.stage=='final':final(p,args.workers)


if __name__=='__main__':main()
