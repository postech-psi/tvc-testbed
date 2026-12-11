"""Run A, then B, then C with explicit immutable stage receipts."""
from __future__ import annotations
import argparse
from concurrent.futures import ProcessPoolExecutor,as_completed
import copy
from datetime import datetime,timezone
import itertools
import json
from pathlib import Path
import pandas as pd
from . import engine as e

HERE=Path(__file__).resolve().parent


def source_hashes():
    names=[HERE/n for n in ['__init__.py','engine.py','stages.py','horizontal_ff.py','vertical_ff.py','tasks.py','timing.py']]
    names += [e.ROOT/'studies/attitude_learning/paper_reproduction'/n for n in ['runner.py','bootstrap.py','common.py']]
    names += [e.ROOT/'out/disturbance_attitude_review/model/frozen_models.json']
    names += [e.ROOT/'out/u135_review/navigation/evidence.json']
    return {p.relative_to(e.ROOT).as_posix():e.sha(p) for p in names}


def check_sources(hashes):
    changed=[name for name,digest in hashes.items() if e.sha(e.ROOT/name)!=digest]
    if changed:raise RuntimeError('Source modified during stage: '+','.join(changed))


def branch(job,method,limits,model,group):
    name='__'.join([job['id'],method['id'],limits['id'],model['name']])
    return dict(id=name,job=job,method=method,limits=limits,model=model,trace=f'{group}/traces/{name}.csv')


def worker(item):
    _,metric=e.run(item['job'],item['method'],item['limits'],item['model'],e.OUT/item['trace'])
    return dict(metric,branch_id=item['id'])


def execute(branches,group,workers=2):
    folder=e.OUT/group;folder.mkdir(parents=True,exist_ok=True)
    lock=source_hashes();protocol=dict(created_utc=datetime.now(timezone.utc).isoformat(),source_hashes=lock,branches=branches)
    path=folder/'protocol.json'
    if path.exists():
        old=json.loads(path.read_text())
        if old['source_hashes']!=lock or old['branches']!=branches:raise RuntimeError('Different existing experiment: '+group)
        protocol=old
    else:e.dump(path,protocol)
    digest=e.sha(path);records=[];pending=[]
    for item in branches:
        metricfile=folder/'metrics'/f"{item['id']}.json"
        if metricfile.exists():
            record=json.loads(metricfile.read_text())
            if record['protocol_sha256']!=digest:raise RuntimeError('Mixed results')
            records.append(record)
        else:pending.append(item)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        futures={pool.submit(worker,b):b for b in pending}
        for future in as_completed(futures):
            record=future.result();record['protocol_sha256']=digest;records.append(record)
            e.dump(folder/'metrics'/f"{record['branch_id']}.json",record)
            if len(records)%6==0 or len(records)==len(branches):print(group,len(records),'/',len(branches),record['method'],round(record['objective'],3),record['stop_reason'],flush=True)
    check_sources(lock);frame=pd.DataFrame(records).sort_values('branch_id')
    frame.to_csv(folder/'metrics.csv',index=False,lineterminator='\n')
    e.dump(folder/'completed.json',dict(utc=datetime.now(timezone.utc).isoformat(),branches=len(frame),source_guard=True,protocol_sha256=digest))
    return frame


def stage_a(workers):
    baseline=dict(id='pid_current',kind='pid',gains=e.DEFAULT_GAINS)
    if not (e.OUT/'production_before.json').exists():e.dump(e.OUT/'production_before.json',e.production_guard())
    candidates=[dict(id=f'pid_A{ap:g}_P{rp:g}_I{ki:g}',kind='pid',gains=dict(angle_p=ap,rate_p=rp,rate_i=ki))
        for ap,rp,ki in itertools.product([2.,2.25,2.5],[8.,9.,10.],[3.6,4.8,6.])]
    e.dump(e.OUT/'A/declaration.json',dict(limits=e.LIMITS,grid=candidates,development=e.DEV,evaluation=e.TEST,
        model_interpretation='Three old, correlated unvalidated model hypotheses; no new physical identification',
        selection='Minimum mean development vertical-tilt RMS plus100 per domain exit; measured U135 attitude/rate at standardized translation with constructed fresh outerXY/height loops, not U135 hover reconstruction',
        expanded='Inner negative15degrees, cap1.50 and motor1.0 are software/plant assumptions, not authorized/verified physical ranges',
        strong='Last0.5494s comparable observed window; 6s continuation unobserved and separately scored',
        scope='A-E offline sequential campaign. Real control unchanged; no hardware commands.'))
    train=execute([branch(job,m,e.LIMITS[-1],e.MODELS[0],'A/development') for job in e.DEV for m in candidates],'A/development',workers)
    train['selection_cost']=train.tilt_rms_deg+100.*train.domain_exit
    ranking=train.groupby('method').selection_cost.mean().sort_values()
    selected=next(c for c in candidates if c['id']==ranking.index[0]);selected=dict(selected,id='pid_local_selected')
    e.dump(e.OUT/'A/selection.json',dict(method=selected,rank=ranking.to_dict(),development_metrics_sha256=e.sha(e.OUT/'A/development/metrics.csv'),u139_used_for_gain_selection=False))
    cases=[branch(j,baseline,l,m,'A/validation') for j in e.TEST for l in e.LIMITS for m in e.MODELS]
    cases += [branch(j,selected,e.LIMITS[-1],m,'A/validation') for j in e.TEST for m in e.MODELS]
    frame=execute(cases,'A/validation',workers)
    primary=frame[frame.role.eq('primary')]
    table=primary.groupby(['limits','method'])[['objective','xy_rms_m','height_rms_m','tilt_rms_deg','domain_exit','saturation_fraction']].mean()
    table.to_csv(e.OUT/'A/summary.csv',lineterminator='\n');print(table.round(4).to_string(),flush=True)


def stage_b(workers):
    selection=json.loads((e.OUT/'A/selection.json').read_text());gains=selection['method']['gains']
    methods=[dict(id='pid_selected',kind='pid',gains=gains),
        dict(id='eso_05',kind='reactive',controller='dob',config=dict(dob_bandwidth_hz=.5),gains=gains),
        dict(id='indi_075',kind='reactive',controller='actuator_indi',config=dict(indi_gain_scale=.75),gains=gains),
        dict(id='adaptive_physical',kind='reactive',controller='composite_physical',config=dict(process_noise=.1,measurement_noise=1.),gains=gains),
        dict(id='adaptive_constant',kind='reactive',controller='composite_constant',config=dict(process_noise=1.,measurement_noise=1.),gains=gains)]
    e.dump(e.OUT/'B/declaration.json',dict(A_selection_sha256=e.sha(e.OUT/'A/selection.json'),methods=methods,
        selection='Existing controller settings fixed before these outcomes; no B gain selection',
        information='Causal command/gyro observer; known voltage mapping, estimated actuator dynamics, no true wrench/lever or ring truth',
        limits=e.LIMITS[-1]))
    frame=execute([branch(j,method,e.LIMITS[-1],model,'B/validation') for j in e.TEST for model in e.MODELS for method in methods],'B/validation',workers)
    table=frame[frame.role.eq('primary')].groupby('method')[['objective','xy_rms_m','height_rms_m','tilt_rms_deg','domain_exit']].mean()
    table.to_csv(e.OUT/'B/summary.csv',lineterminator='\n');print(table.round(4).to_string(),flush=True)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('stage',choices=['A','B']);parser.add_argument('--workers',type=int,default=2);args=parser.parse_args()
    if args.stage=='A':stage_a(args.workers)
    else:stage_b(args.workers)


if __name__=='__main__':main()
