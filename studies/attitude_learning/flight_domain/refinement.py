"""Development-only integration corrections, then one frozen final evaluation.

The original experiment and its negative cold-start results remain immutable.
Workers scope an explicit research factory override to reuse identical plant
stepping/scoring. No vehicle package or deployed controller is modified.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import copy
import json
import os
from pathlib import Path

import pandas as pd

from . import experiment
from . import controllers
from .effective_allocation import make_controller

ROOT=experiment.ROOT
PARENT=experiment.OUT
OUT=PARENT/'refinement'
REPRESENTATION=PARENT/'learning/representation_100.json'
dump,sha=experiment.dump,experiment.sha


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def verify_hashes(record):
    for name,digest in record.items():
        if sha(ROOT/name)!=digest:
            raise RuntimeError(f'Frozen input changed: {name}')


@contextmanager
def research_factory(warmup_s):
    old_factory,old_out=controllers.make_controller,experiment.OUT
    def factory(attitude,kind='baseline',model_path=None,config=None):
        return make_controller(attitude,kind,model_path=REPRESENTATION,config=config,
            warmup_s=warmup_s,reaction_feedforward=False,
            reference_feedforward=True,allocation_effectiveness=True)
    controllers.make_controller=factory
    experiment.OUT=OUT
    try:yield
    finally:
        controllers.make_controller=old_factory
        experiment.OUT=old_out


def synthetic_worker(item):
    with research_factory(.5):return experiment.run_synthetic(**item)


def measured_worker(item):
    # Every measured forecast already warms the observer with three seconds of
    # recorded past state/commands; do not overwrite its flight PID memory.
    with research_factory(0.):return experiment.measured_worker(item)


def protocol():
    initial=read(PARENT/'protocol.json')
    verify_hashes(read(PARENT/'source_lock.json')['sha256'])
    record=copy.deepcopy(initial)
    record.update(parent_protocol_sha256=sha(PARENT/'protocol.json'),
        parent_selection_sha256=sha(PARENT/'selection.json'),
        refinement_reason='Development-only diagnostics identified cold actuator inversion, inappropriate direct ring-reaction cancellation and nominal/estimated angular effectiveness mismatch.',
        integration=dict(common_synthetic_pid_prefix_s=.5,measured_prefix_s=3.,
            reaction_feedforward=False,reference_derivative_feedforward=True,
            angular_allocation='Private lever coefficient L*estimated_delivered_T/requested_T; original plant/observer L and motor thrust prescription unchanged',
            controller_factory='effective_allocation.make_controller; process-local scoped adapter'),
        representation_path=str(REPRESENTATION.relative_to(ROOT)).replace('\\','/'),
        representation_sha256=sha(REPRESENTATION),
        development_evidence=dict(mechanism='development_mechanism:54 branches on two nominal development tasks',
            allocation='development_allocation:4 branches on same two development tasks; not final tests'),
        no_final_outcomes_used=True)
    record['representation_training']['epochs']=100
    record['representation_training']['extension']='Fixed100 epochs using training only; first30 reproduce original artifact; no final query or final score accessed.'
    path=OUT/'protocol.json'
    if path.exists() and read(path)!=record:raise RuntimeError('Refinement protocol already frozen')
    dump(path,record)
    sources=dict(read(PARENT/'source_lock.json')['sha256'])
    for path in (Path(__file__),Path(__file__).with_name('actuator_integration.py'),
                 Path(__file__).with_name('effective_allocation.py'),REPRESENTATION,
                 PARENT/'learning/training_recipe_100.json',PARENT/'learning/receipt_100.json',OUT/'protocol.json'):
        sources[str(path.relative_to(ROOT)).replace('\\','/')]=sha(path)
    lock=OUT/'source_lock.json'
    if lock.exists() and read(lock)['sha256']!=sources:raise RuntimeError('Refinement source lock changed')
    dump(lock,dict(status='Frozen before corrected development and all final results',sha256=sources))
    return record


def check_frozen(selection=None):
    verify_hashes(read(OUT/'source_lock.json')['sha256'])
    p=read(OUT/'protocol.json');verify_hashes(p['protected_sha256'])
    if sha(REPRESENTATION)!=p['representation_sha256']:raise RuntimeError('Representation changed')
    if selection is not None:
        if sha(OUT/'protocol.json')!=selection['protocol_sha256']:raise RuntimeError('Selection protocol mismatch')
        if sha(REPRESENTATION)!=selection['representation_sha256']:raise RuntimeError('Selection representation mismatch')
        if sha(OUT/'development/metrics.csv')!=selection['metrics_sha256']:raise RuntimeError('Selection development mismatch')


def development(p,workers):
    check_frozen()
    if (OUT/'selection.json').exists():raise RuntimeError('Corrected development already frozen')
    work=[dict(task=t,candidate=c) for c in p['candidates'] for t in p['development']]
    rows=[]
    for i,(score,_) in enumerate(experiment.pool_map(synthetic_worker,work,workers)):
        rows.append(score)
        if (i+1)%8==0:print('Corrected development',i+1,'/',len(work),flush=True)
    frame=pd.DataFrame(rows);(OUT/'development').mkdir(parents=True,exist_ok=True)
    frame.to_csv(OUT/'development/metrics.csv',index=False,lineterminator='\n')
    ranking=frame.groupby(['method','candidate'],as_index=False).agg(
        score=('penalized_error_deg','mean'),failures=('failure','sum'))
    baseline_failures=int(ranking[ranking.method=='baseline'].failures.iloc[0])
    selected=[]
    for method,group in ranking.groupby('method',sort=False):
        eligible=group[group.failures<=baseline_failures]
        rank=(eligible if len(eligible) else group).sort_values(
            ['score','candidate'] if len(eligible) else ['failures','score','candidate'])
        chosen=rank.iloc[0]
        c=copy.deepcopy(next(c for c in p['candidates'] if c['id']==chosen.candidate))
        c.update(development_score=float(chosen.score),development_failures=int(chosen.failures),eligible=bool(len(eligible)))
        selected.append(c)
    ranking.to_csv(OUT/'development/ranking.csv',index=False,lineterminator='\n')
    check_frozen()
    selection=dict(candidates=selected,source='Corrected integration, development only; no final outcomes',
        protocol_sha256=sha(OUT/'protocol.json'),representation_sha256=sha(REPRESENTATION),
        metrics_sha256=sha(OUT/'development/metrics.csv'),source_lock_sha256=sha(OUT/'source_lock.json'))
    dump(OUT/'selection.json',selection)
    return selection


def final(p,selection,workers):
    check_frozen(selection)
    if (OUT/'receipt.json').exists() or (OUT/'synthetic/metrics.csv').exists():
        raise RuntimeError('Final evaluation already exists; do not rescore a changed candidate')
    frozen=sha(OUT/'selection.json');lock=sha(OUT/'source_lock.json')
    work=[dict(task=t,candidate=c,save=str(OUT/'synthetic'/f"{t['id']}_{c['kind']}.csv"))
          for t in p['final'] for c in selection['candidates']]
    rows=[]
    for i,(score,_) in enumerate(experiment.pool_map(synthetic_worker,work,workers)):
        rows.append(score)
        if (i+1)%len(selection['candidates'])==0:print('Final synthetic',i+1,'/',len(work),flush=True)
    pd.DataFrame(rows).to_csv(OUT/'synthetic/metrics.csv',index=False,lineterminator='\n')
    plants=read(ROOT/'out/disturbance_attitude_review/model/frozen_models.json')['models']
    work=[dict(job=j,plant=p,candidate=c) for j in p['real_final_jobs'] for p in plants for c in selection['candidates']]
    rows_real=[]
    for i,row in enumerate(experiment.pool_map(measured_worker,work,workers)):
        rows_real.append(row)
        if (i+1)%(3*len(selection['candidates']))==0:print('Final measured',i+1,'/',len(work),flush=True)
    frame=pd.DataFrame(rows_real)
    frame.to_csv(OUT/'measured/metrics.csv',index=False,lineterminator='\n')
    experiment.event_summary(frame).to_csv(OUT/'measured/group_summary.csv',index=False,lineterminator='\n')
    check_frozen(selection)
    assert sha(OUT/'selection.json')==frozen and sha(OUT/'source_lock.json')==lock
    baseline=frame[frame.method=='baseline']
    dump(OUT/'receipt.json',dict(protocol_sha256=sha(OUT/'protocol.json'),selection_sha256=frozen,
        representation_sha256=sha(REPRESENTATION),source_lock_sha256=lock,
        synthetic_final_branches=len(rows),measured_final_branches=len(rows_real),
        selection_unchanged_during_final=True,source_guards_at_start_and_end=True,
        baseline_trace_max_difference=float(baseline.baseline_trace_max_difference.max()),
        production_files_unchanged=71,hardware_commands=False,
        source_sha256=read(OUT/'source_lock.json')['sha256']))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage',choices=['protocol','development','final'],required=True)
    parser.add_argument('--workers',type=int,default=4);args=parser.parse_args()
    for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[key]='1'
    p=protocol() if args.stage=='protocol' else read(OUT/'protocol.json')
    if args.stage=='development':development(p,args.workers)
    elif args.stage=='final':final(p,read(OUT/'selection.json'),args.workers)


if __name__=='__main__':main()
