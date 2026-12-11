"""Matched-gain constant-feature comparison declared before final inspection.

The selected learned controller is the anchor. Reuse its complete Q/R/etc.
configuration and replace only its residual basis with a constant. No fitting
or candidate search is performed here. The primary selection stays unchanged.
"""
import argparse
import copy
import os
from pathlib import Path

import pandas as pd

from . import refinement as r

OUT=r.PARENT/'matched_basis'


def declare():
    r.check_frozen(r.read(r.OUT/'selection.json'))
    if (r.OUT/'receipt.json').exists():raise RuntimeError('Declaration must precede completed final evaluation')
    selection=r.read(r.OUT/'selection.json')
    learned=next(c for c in selection['candidates'] if c['kind']=='composite_learned')
    constant=copy.deepcopy(learned)
    constant.update(kind='composite_constant',id='constant_at_learned_configuration')
    record=dict(reason='Isolate the contribution of learned features using the learned method selected on development as anchor.',
        candidate=constant,reference=learned,selection_sha256=r.sha(r.OUT/'selection.json'),
        protocol_sha256=r.sha(r.OUT/'protocol.json'),source_lock_sha256=r.sha(r.OUT/'source_lock.json'),
        source_sha256=r.sha(Path(__file__)),final_outcomes_inspected=False,
        primary_final_receipt_exists=False,scope='Additional pre-result basis ablation after development; not another selected primary method.')
    if (OUT/'protocol.json').exists():raise RuntimeError('Declaration already frozen')
    r.dump(OUT/'protocol.json',record)


def synthetic_worker(item):
    with r.research_factory(.5):return r.experiment.run_synthetic(**item)


def measured_worker(item):
    with r.research_factory(0.):
        r.experiment.OUT=OUT
        return r.experiment.measured_worker(item)


def run(workers):
    if not (r.OUT/'receipt.json').exists():raise RuntimeError('Complete primary evaluation first')
    declaration=r.read(OUT/'protocol.json');selection=r.read(r.OUT/'selection.json')
    r.check_frozen(selection)
    assert r.sha(r.OUT/'selection.json')==declaration['selection_sha256']
    assert r.sha(Path(__file__))==declaration['source_sha256']
    if (OUT/'receipt.json').exists():raise RuntimeError('Matched-basis result already frozen')
    p=r.read(r.OUT/'protocol.json');c=declaration['candidate'];rows=[]
    work=[dict(task=t,candidate=c,save=str(OUT/'synthetic'/f"{t['id']}_composite_constant.csv")) for t in p['final']]
    for score,_ in r.experiment.pool_map(synthetic_worker,work,workers):rows.append(score)
    pd.DataFrame(rows).to_csv(OUT/'synthetic/metrics.csv',index=False,lineterminator='\n')
    plants=r.read(r.ROOT/'out/disturbance_attitude_review/model/frozen_models.json')['models']
    work=[dict(job=j,plant=p,candidate=c) for j in p['real_final_jobs'] for p in plants]
    real=list(r.experiment.pool_map(measured_worker,work,workers));frame=pd.DataFrame(real)
    frame.to_csv(OUT/'measured/metrics.csv',index=False,lineterminator='\n')
    r.experiment.event_summary(frame).to_csv(OUT/'measured/group_summary.csv',index=False,lineterminator='\n')
    r.check_frozen(selection)
    assert r.sha(r.OUT/'selection.json')==declaration['selection_sha256']
    assert r.sha(Path(__file__))==declaration['source_sha256']
    r.dump(OUT/'receipt.json',dict(protocol_sha256=r.sha(OUT/'protocol.json'),synthetic_branches=len(rows),measured_branches=len(real),
        source_sha256=r.sha(Path(__file__)),selection_sha256=declaration['selection_sha256'],
        primary_results_unchanged=True,hardware_commands=False))
    print('Matched-basis comparison complete:26 synthetic+27 measured branches',flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage',choices=['declare','run'],required=True)
    parser.add_argument('--workers',type=int,default=4);args=parser.parse_args()
    for name in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS'):os.environ[name]='1'
    if args.stage=='declare':declare()
    else:run(args.workers)


if __name__=='__main__':main()
