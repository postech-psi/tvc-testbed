"""Post-hoc mechanism checks, never controller selection or validation tuning.

The primary 45 branches retain their selected source hashes. These explicitly
labelled interventions ask whether hidden actuator dynamics or the causal
contact-containing observer prefix explain a failed transfer. No new weights.
"""
import argparse
import copy
import json
from concurrent.futures import ProcessPoolExecutor,as_completed
import numpy as np
import pandas as pd
from . import runner as r
from .common import OUT,dump,sha


def worker(item):
    original=r.base.advance
    intervention=item['intervention']
    if intervention=='instant_actuation':
        def advance(x,chain,pending,t,elapsed,cmd,delay,p,env=None,step=.002):
            if x is None:return original(x,chain,pending,t,elapsed,cmd,delay,p,env,step)
            delta,thrust,torque=cmd
            n=max(1,round(elapsed/step));h=elapsed/n
            for k in range(n):
                x=r.base.rk4_step(r.base.dynamics,t+k*h,x,h,thrust,delta,p,torque,env,None)
                x[6:10]=r.base.quat_normalize(x[6:10])
            return x
        r.base.advance=advance
    elif intervention.startswith('extra_delay_'):
        extra=float(item['extra_delay_s'])
        def advance(x,chain,pending,t,elapsed,cmd,delay,p,env=None,step=.002):
            return original(x,chain,pending,t,elapsed,cmd,delay+(extra if x is not None else 0.),p,env,step)
        r.base.advance=advance
    try:
        _,metric=r.run_case(item['job'],item['method'],r.MODELS[0],OUT/'diagnostics/traces'/f"{item['id']}.csv")
        return dict(metric,intervention=intervention,branch_id=item['id'])
    finally:r.base.advance=original


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--workers',type=int,default=2);args=parser.parse_args()
    selection=json.loads((OUT/'selection.json').read_text())
    methods=[dict(id='pid_archived_U139',kind='pid')]+selection['selected']
    branches=[]
    for job in [j for j in r.TEST if j['role']=='primary']:
        for method in methods:
            variants=['instant_actuation'] if method['kind']=='pid' else ['instant_actuation','observer_off']
            if method['kind']=='linsen':variants+=['extra_delay_20ms']
            if method['kind']=='spannagl':variants+=['extra_delay_40ms','extra_delay_80ms']
            for variant in variants:
                candidate=copy.deepcopy(method)
                if variant=='observer_off':
                    candidate.setdefault('config',{})['observer' if method['kind']=='linsen' else 'offset_enabled']=False
                name='__'.join([job['id'],method['id'],variant])
                branches.append(dict(id=name,job=job,method=candidate,intervention=variant,
                    extra_delay_s=float(variant.split('_')[-1].replace('ms',''))/1000. if variant.startswith('extra_delay_') else 0.))
    manifest=dict(status='Post-hoc mechanism diagnosis, defined after partial primary outcomes; no retuning or new heldout claim',
        source_hashes=r.sources(),selection_sha256=sha(OUT/'selection.json'),branches=branches,
        instant='After origin only: remove all physical actuator lag, delay and ring reaction; retain nonlinear body, voltage correction, constant wrench. Same measured state, same causal real prefix. Not feasible hardware or controller improvement.',
        observer_off='Freeze learned residual contribution at zero; common inner PID I unchanged. Spannagl still estimates hidden thrust. No special knowledge of hand release.',
        delay='Additional command transport latency after origin; held commands and all physical actuator dynamics retained. No solver blocking/scheduler simulation; not measured Pi runtime.')
    dump(OUT/'diagnostics/manifest.json',manifest)
    records=[]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futures={pool.submit(worker,b):b for b in branches}
        for future in as_completed(futures):
            metric=future.result();records.append(metric);dump(OUT/'diagnostics/metrics'/f"{metric['branch_id']}.json",metric)
            print(f"diagnostics {len(records)}/{len(branches)} {metric['branch_id']} {metric['objective']:.3f}",flush=True)
    for name,digest in manifest['source_hashes'].items():
        if sha(r.ROOT/name)!=digest:raise RuntimeError('Diagnostic source changed: '+name)
    pd.DataFrame(records).sort_values('branch_id').to_csv(OUT/'diagnostics/metrics.csv',index=False,lineterminator='\n')


if __name__=='__main__':main()
