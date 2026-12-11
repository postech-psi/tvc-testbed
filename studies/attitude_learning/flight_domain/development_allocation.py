"""Four development-only branches checking delivered-thrust angular allocation."""
import json
from pathlib import Path
import sys
import pandas as pd

ROOT=Path(__file__).resolve().parents[3]
sys.path[:0]=[str(ROOT),str(ROOT/'src/tvc_control')]
from studies.attitude_learning.flight_domain import controllers,experiment,effective_allocation
from studies.attitude_learning.flight_domain.experiment import OUT,dump,sha,pool_map

FOLDER=OUT/'development_mechanism/allocation'


def worker(item):
    task,candidate=item['task'],item['candidate'];original=controllers.make_controller
    controllers.make_controller=effective_allocation.make_controller
    try:
        metric,_=experiment.run_synthetic(task,candidate,save=FOLDER/'traces'/f"{task['id']}_{candidate['kind']}.csv")
        metric['estimated_thrust_allocation']=True
        return metric
    finally:controllers.make_controller=original


def main():
    source_protocol=json.loads((OUT/'protocol.json').read_text(encoding='utf-8'))
    selected=json.loads((OUT/'selection.json').read_text(encoding='utf-8'))['candidates']
    tasks=[task for task in source_protocol['development'] if task['group']=='nominal']
    candidates=[c for c in selected if c['kind'] in ('composite_physical','composite_learned')]
    work=[dict(task=t,candidate=c) for t in tasks for c in candidates]
    sources=[Path(__file__),Path(effective_allocation.__file__),Path(effective_allocation.__file__).with_name('actuator_integration.py'),
             Path(controllers.__file__),OUT/'selection.json',OUT/'learning/representation.json',
             OUT/'development_mechanism/receipt.json',OUT/'development_mechanism/metrics.csv']
    hashes={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in sources}
    protocol=dict(scope='Development-only angular allocation mechanism, no final outcomes.',cases=work,
        change='Private angular allocator uses L_eff=L*estimated_delivered_T/T_cmd. Requested total thrust and motor surface stay fixed.',
        fixed='0.5s common PID prefix; no ring-reaction feedforward; reference-derivative feedforward ON; original selected Q/R and 30epoch representation.',
        source_sha256=hashes)
    path=FOLDER/'protocol.json'
    if path.exists() and json.loads(path.read_text(encoding='utf-8'))!=protocol:raise RuntimeError('Allocation diagnostic already frozen')
    dump(path,protocol)
    rows=list(pool_map(worker,work,4))
    old=pd.read_csv(OUT/'development_mechanism/metrics.csv')
    old=old[old.method.isin([c['kind'] for c in candidates])&old.variant.eq('no_reaction_ff')&old.warm_s.eq(.5)].copy()
    old['estimated_thrust_allocation']=False
    frame=pd.concat([old,pd.DataFrame(rows)],ignore_index=True)
    frame.to_csv(FOLDER/'metrics.csv',index=False,lineterminator='\n')
    summary=frame.groupby(['method','estimated_thrust_allocation'],as_index=False).agg(score=('penalized_error_deg','mean'),failures=('failure','sum'))
    summary.to_csv(FOLDER/'summary.csv',index=False,lineterminator='\n')
    for name,digest in hashes.items():assert sha(ROOT/name)==digest,name
    dump(FOLDER/'receipt.json',dict(new_branches=4,archived_comparators=4,final_tasks_accessed=False,
         unchanged_sources=hashes,summary=json.loads(summary.to_json(orient='records'))))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(9,5))
    methods=['composite_physical','composite_learned']
    for flag,shift,color in ((False,-.18,'#727b86'),(True,.18,'#2c78bd')):
        values=summary[summary.estimated_thrust_allocation.eq(flag)].set_index('method').reindex(methods).score
        ax.bar([i+shift for i in range(2)],values,width=.34,color=color,label='Estimated delivered thrust' if flag else 'Nominal thrust allocation')
    ax.set_xticks(range(2),methods);ax.set_ylabel('Development penalized error (deg)');ax.grid(axis='y',alpha=.2);ax.legend()
    fig.suptitle('Angular effectiveness only: fixed requested thrust, unchanged motor map')
    fig.text(.5,.01,'Two nominal development tasks; same selected Q/R and common startup. Ring reaction remains in observer and plant, not in feedforward.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.04,1,.94));fig.savefig(FOLDER/'allocation_comparison.png',dpi=160,bbox_inches='tight');plt.close(fig)
    print(summary.to_string(index=False),flush=True)


if __name__=='__main__':main()
