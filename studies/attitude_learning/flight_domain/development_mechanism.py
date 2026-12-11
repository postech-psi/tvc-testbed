"""Development-only mechanism experiments; frozen original code stays intact.

No final task or real holdout is accessed. The two already-declared nominal
development tasks test a 2x2 feedforward ablation and a common PID startup
prefix. Ring reaction stays in both observer and plant in every branch.
"""
from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
import sys

import numpy as np
import pandas as pd

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT))
from studies.attitude_learning.flight_domain import experiment,controllers
from studies.attitude_learning.flight_domain.experiment import OUT,dump,sha,pool_map

FOLDER=OUT/'development_mechanism'
VARIANTS=('full','no_reaction_ff','no_refdot_ff','no_reaction_no_refdot')


from studies.attitude_learning.flight_domain.actuator_integration import RecordingObserver,FeedforwardAblation,BaselinePrefix


def worker(item):
    task,candidate,variant,warm_s=item['task'],item['candidate'],item['variant'],item['warm_s']
    original=controllers.make_controller
    def factory(attitude,kind='baseline',model_path=None,config=None):
        inner=FeedforwardAblation(attitude,kind,model_path,config,variant=variant)
        return BaselinePrefix(inner,warm_s)
    controllers.make_controller=factory
    try:
        name=f"{task['id']}_{candidate['kind']}_{variant}_warm{warm_s:g}.csv"
        metric,_=experiment.run_synthetic(task,candidate,save=FOLDER/'traces'/name)
        metric.update(variant=variant,warm_s=warm_s,trace=name)
        return metric
    finally:controllers.make_controller=original


def run(workers=4):
    protocol=json.loads((OUT/'protocol.json').read_text(encoding='utf-8'))
    selected=json.loads((OUT/'selection.json').read_text(encoding='utf-8'))['candidates']
    tasks=[task for task in protocol['development'] if task['group']=='nominal']
    assert len(tasks)==2
    methods=('nominal_dynamics','dob','composite_constant','composite_physical','composite_linear','composite_learned')
    cases=[]
    for candidate in selected:
        variants=VARIANTS if candidate['kind'] in methods else ('full',)
        warmups=(0.,.5) if candidate['kind']=='actuator_indi' else (.5,)
        for task in tasks:
            for variant in variants:
                for warm_s in warmups:
                    cases.append(dict(task=task,candidate=candidate,variant=variant,warm_s=warm_s))
    sources=[Path(__file__),Path(__file__).with_name('actuator_integration.py'),Path(controllers.__file__),Path(experiment.__file__),OUT/'protocol.json',
             OUT/'selection.json',OUT/'learning/representation.json',OUT/'development/metrics.csv']
    frozen={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in sources}
    record=dict(scope='Development-only mechanism study after original development outcomes; no final evaluation.',
        cases=cases,branches=len(cases),source_sha256=frozen,
        startup='Common 0.5 s baseline prefix for all FF ablations; INDI also has explicit cold-start diagnostic branches.',
        treatment='Remove only estimated ring-reaction FEEDFORWARD and/or rate-reference-derivative FEEDFORWARD. Observer and plant keep ring reaction.',
        selection='Existing development-selected Q/R and INDI gain are fixed; no refit, final task or real holdout access.')
    path=FOLDER/'protocol.json'
    if path.exists() and json.loads(path.read_text(encoding='utf-8'))!=record:
        raise RuntimeError('Mechanism protocol already frozen differently')
    dump(path,record)
    rows=[]
    for i,result in enumerate(pool_map(worker,cases,workers)):
        rows.append(result)
        if (i+1)%6==0:print('Development mechanism',i+1,'/',len(cases),flush=True)
    frame=pd.DataFrame(rows);frame.to_csv(FOLDER/'metrics.csv',index=False,lineterminator='\n')
    summary=frame.groupby(['method','variant','warm_s'],as_index=False).agg(
        score=('penalized_error_deg','mean'),failures=('failure','sum'),
        saturation=('saturation_fraction','mean'),minimum_duration=('duration_s','min'))
    summary.to_csv(FOLDER/'summary.csv',index=False,lineterminator='\n')
    for path,digest in frozen.items():assert sha(ROOT/path)==digest,path
    dump(FOLDER/'receipt.json',dict(branches=len(rows),source_sha256=frozen,
        final_tasks_accessed=False,real_holdouts_accessed=False,original_sources_unchanged=True,
        metrics_sha256=sha(FOLDER/'metrics.csv'),summary=json.loads(summary.to_json(orient='records'))))
    return frame


def plots():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    frame=pd.read_csv(FOLDER/'metrics.csv');summary=pd.read_csv(FOLDER/'summary.csv')
    methods=['nominal_dynamics','dob','composite_constant','composite_physical','composite_linear','composite_learned']
    colors=('#727b86','#2c78bd','#d5723f','#258d82')
    fig,axes=plt.subplots(1,2,figsize=(19,7));x=np.arange(len(methods))
    baseline=float(summary[summary.method=='baseline'].score.iloc[0])
    for index,variant in enumerate(VARIANTS):
        data=summary[(summary.variant==variant)&(summary.warm_s==.5)].set_index('method').reindex(methods)
        axes[0].bar(x+(index-1.5)*.2,data.score,width=.19,color=colors[index],label=variant)
    axes[0].axhline(baseline,color='#111111',ls='--',label=f'PID {baseline:.2f} deg')
    axes[0].set_xticks(x,methods,rotation=35,ha='right');axes[0].set_ylabel('Development penalized error (deg)');axes[0].legend(fontsize=8)
    indi=summary[summary.method=='actuator_indi'].sort_values('warm_s')
    axes[1].bar(np.arange(len(indi)),indi.score,color=['#bf7954','#2c78bd'])
    axes[1].set_xticks(np.arange(len(indi)),['Cold engagement','Common 0.5 s PID prefix']);axes[1].set_ylabel('Development penalized error (deg)')
    for i,row in enumerate(indi.itertuples()):axes[1].text(i,row.score+.3,f'{row.failures}/2 exits',ha='center')
    axes[1].axhline(baseline,color='#111111',ls='--')
    for ax in axes:ax.grid(axis='y',alpha=.2)
    fig.suptitle('Development mechanism check: feedforward terms and INDI initialization',fontsize=16)
    fig.text(.5,.012,'Two fixed nominal development tasks only. Q/R/gains unchanged. Ring reaction remains in observer and plant. These results did not access final tasks.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.06,1,.94));fig.savefig(FOLDER/'mechanism_summary.png',dpi=160,bbox_inches='tight');plt.close(fig)
    tasks=frame.task_id.unique();fig,axes=plt.subplots(3,2,figsize=(15,11))
    for col,task in enumerate(tasks):
        for row in frame[(frame.task_id==task)&(frame.method=='actuator_indi')].itertuples():
            tr=pd.read_csv(FOLDER/'traces'/row.trace);label='Cold' if row.warm_s==0 else '0.5 s PID prefix'
            axes[0,col].plot(tr.t_s,tr.error_deg,label=label)
            axes[1,col].plot(tr.t_s,tr.inner_deg,label=label)
            key='diag_ring_transfer_offset_0'
            if key in tr:axes[2,col].plot(tr.t_s,np.abs(tr[key]),label=label)
        axes[0,col].set_title(task);axes[2,col].set_yscale('log')
        for row,label in enumerate(('Pointing error (deg)','Inner command (deg)','Absolute initial transfer offset (rad)')):
            axes[row,col].set_ylabel(label);axes[row,col].set_xlabel('Time (s)');axes[row,col].grid(alpha=.2);axes[row,col].legend(fontsize=8)
    fig.suptitle('INDI cold-start defect: filtered thrust is initially unavailable',fontsize=15)
    fig.text(.5,.01,'A large offset hides the initial undefined-effectiveness inversion for one sample; as the estimate fills, the offset persists and saturates rings. Common PID startup warms valid actuator history.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.055,1,.94));fig.savefig(FOLDER/'indi_startup.png',dpi=160,bbox_inches='tight');plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(16,9))
    for col,task in enumerate(tasks):
        for row,method in enumerate(('nominal_dynamics','composite_learned')):
            for variant,color in zip(VARIANTS,colors):
                item=frame[(frame.task_id==task)&(frame.method==method)&(frame.variant==variant)].iloc[0]
                tr=pd.read_csv(FOLDER/'traces'/item.trace)
                axes[row,col].plot(tr.t_s,tr.error_deg,color=color,label=variant)
            baseitem=frame[(frame.task_id==task)&(frame.method=='baseline')].iloc[0]
            base=pd.read_csv(FOLDER/'traces'/baseitem.trace)
            axes[row,col].plot(base.t_s,base.error_deg,color='#111111',label='PID')
            axes[row,col].set_title(f'{task}: {method}');axes[row,col].set_xlabel('Time (s)');axes[row,col].set_ylabel('Pointing error (deg)')
            axes[row,col].grid(alpha=.2);axes[row,col].legend(fontsize=8)
    fig.suptitle('Two-factor feedforward ablation, with identical startup',fontsize=15)
    fig.tight_layout(rect=(0,0,1,.95));fig.savefig(FOLDER/'feedforward_responses.png',dpi=160,bbox_inches='tight');plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--workers',type=int,default=4);parser.add_argument('--plots-only',action='store_true');args=parser.parse_args()
    if not args.plots_only:run(args.workers)
    plots()
