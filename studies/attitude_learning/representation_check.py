"""Frozen learned-feature versus matched-linear/random-feature heldout check.

This checks prediction of the causal SENSOR RESIDUAL PROXY, not true disturbance
torque. Only a fresh per-task linear head sees the chronological support. The
encoder, normalizer, ridge and candidate family were fixed on training tasks;
query labels are never used to change them or to promote a controller.
"""
from __future__ import annotations

import copy
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from studies.attitude_learning.benchmark import OUT, dump, model_api, run_task, sha
from studies.attitude_learning.learning import LearnedRepresentation


def score_task(task, features, labels, representation):
    """Support-fit heads and fixed query scores; never fit an encoder here."""
    x,y=np.asarray(features,dtype=float),np.asarray(labels,dtype=float)
    if x.ndim!=2 or x.shape[1]!=12 or y.shape!=(len(x),2) or len(x)<10:
        raise ValueError('Insufficient chronological samples')
    if not np.isfinite(x).all() or not np.isfinite(y).all():
        raise ValueError('Nonfinite proxy-label sample')
    cut=int(.6*len(x))
    learned=LearnedRepresentation(representation)
    random_document=copy.deepcopy(representation)
    random_document['encoder']=representation['initial_encoder']
    random_document['encoder_bias']=representation['initial_encoder_bias']
    random_features=LearnedRepresentation(random_document)
    methods={'normalized_linear':learned.linear_features,
             'initial_random_features':random_features,
             'learned_features':learned}
    result={}
    for name,feature_map in methods.items():
        phi=np.array([feature_map(row) for row in x])
        support=phi[:cut]
        head=np.linalg.solve(support.T @ support+representation['ridge']*np.eye(phi.shape[1]),
                             support.T @ y[:cut])
        error=phi[cut:] @ head-y[cut:]
        result[name]=dict(query_mse_rad2_s4=float(np.mean(error**2)),
                          query_axis_mse_rad2_s4=np.mean(error**2,axis=0).tolist(),
                          feature_dimension=phi.shape[1])
    return dict(task_id=task['id'],group=task['group'],support_rows=[0,cut],query_rows=[cut,len(x)],
                sample_count=len(x),methods=result)


def main():
    source=OUT/'learning'/'representation.json'
    destination=OUT/'learning'/'heldout_prediction.json'
    if destination.exists():
        raise FileExistsError('Refuse to replace completed heldout prediction check')
    representation=json.loads(source.read_text(encoding='utf-8'))
    protocol=json.loads((OUT/'protocol.json').read_text(encoding='utf-8'))
    train_ids={t['id'] for t in representation['training_tasks']}
    tasks=[t for t in protocol['heldout'] if t['split']=='heldout']
    if len(tasks)!=24 or train_ids & {t['id'] for t in tasks}:
        raise ValueError('Unexpected task split')
    frozen_hash=sha(source)
    context=model_api.load_run('U139')
    start=time.perf_counter();rows=[]
    for task in tasks:
        trace,data=run_task(context,task,'baseline')
        data=[r for r in data if r['t_s']>=.5]
        row=score_task(task,[r['X'] for r in data],[r['Y'] for r in data],representation)
        cut=row['query_rows'][0]
        row.update(baseline_stop_reason=trace.attrs['stop_reason'],
                   observed_end_s=float(trace.t_s.iloc[-1]),
                   support_time_s=[data[0]['t_s'],data[cut-1]['t_s']],
                   query_time_s=[data[cut]['t_s'],data[-1]['t_s']])
        rows.append(row)
        print('Frozen representation check',task['id'],flush=True)
    if sha(source)!=frozen_hash:
        raise RuntimeError('Representation changed during heldout scoring')
    names=list(rows[0]['methods'])
    means={name:float(np.mean([r['methods'][name]['query_mse_rad2_s4'] for r in rows])) for name in names}
    learned=means['learned_features']
    result=dict(scope='Heldout synthetic sensor-residual proxy prediction, not true torque or flight validation',
        split='24 ordinary heldout tasks; strong stress tasks excluded as declared before scoring',
        adaptation='Per-task first60% support fits a ridge4 linear head; last40% query scores a frozen head',
        normalizer='Frozen training-support normalizer for all three feature families',
        encoder_refit=False,query_used_for_head_fit=False,controller_reselection=False,
        representation_sha256=frozen_hash,benchmark_protocol_sha256=sha(OUT/'protocol.json'),
        source_sha256=sha(__file__),elapsed_s=time.perf_counter()-start,
        tasks=rows,equal_task_mean_query_mse_rad2_s4=means,
        learned_relative_reduction_vs_linear=1.-learned/means['normalized_linear'],
        learned_relative_reduction_vs_random=1.-learned/means['initial_random_features'],
        learned_better_task_count={name:sum(r['methods']['learned_features']['query_mse_rad2_s4']<
                                          r['methods'][name]['query_mse_rad2_s4'] for r in rows)
                                   for name in names if name!='learned_features'},
        complete_baseline_tasks=sum(r['baseline_stop_reason']=='window_end' for r in rows),
        tasks_count=len(rows),production_changes=False)
    dump(destination,result)
    print(json.dumps(means,indent=2),flush=True)


if __name__=='__main__':
    main()
