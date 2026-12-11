"""Fixed-protocol convex ILC comparison; no deployment or hardware calls."""
from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path
import sys

import numpy as np
import pandas as pd

from studies.attitude_learning.adaptive_setups import ilc_study as old
from studies.attitude_learning.adaptive_setups import setups
from studies.attitude_learning.adaptive_setups.ilc import NormOptimalILC, regularization_scale, project_coefficients, stack_axes, unstack_axes
from .robust_ilc import ConstrainedILC

ROOT=old.ROOT
OUT=ROOT/'out/attitude_learning/research_selection/robust_ilc'
ESO=old.ESO
PID=dict(id='pid_a4_r8',kind='baseline',gains=dict(angle_p=4.,rate_p=8.))


def read(path):return json.loads(Path(path).read_text(encoding='utf-8'))


def common():
    return dict(duration_s=12.,motion_start_s=2.,motion_duration_s=8.,score_start_s=2.,
        thrust_ratio=1.18,thrust_amplitude=.025,voltage=10.3,voltage_drop=.1,gyro_noise_dps=.5,
        attitude_noise_deg=.03,amplitude_deg=2.8,phase=.3,payload_kg=0.,payload_position_m=[0.,0.,0.],
        pulse_Nm=.06,pulse_start_s=5.2,pulse_angle=.4)


def prepare():
    if (OUT/'protocol.json').exists():raise FileExistsError('Preserve frozen protocol')
    base=common()
    models=[dict(base,id=f'model_{j}',seed=0,effectiveness=k,servo_delay_s=d,pulse_Nm=0.,
        gyro_noise_dps=0.,attitude_noise_deg=0.) for j,(k,d) in enumerate(((1.,.03),(.9,.025),(1.1,.05)))]
    dev=[dict(base,id=f'dev_{j}',seed=261110+j*1000,effectiveness=k,servo_delay_s=d,
        support_pattern=['repeat','alternating'][j]) for j,(k,d) in enumerate(((.95,.032),(1.05,.042)))]
    final=[dict(base,id=f'final_{j}_{pattern}',seed=361110+j*1000+(0 if pattern=='repeat' else 100),
        effectiveness=k,servo_delay_s=d,support_pattern=pattern,pulse_Nm=.08,pulse_start_s=5.6)
        for j,(k,d) in enumerate(((.9,.028),(1.1,.037),(1.,.047))) for pattern in ('repeat','alternating')]
    candidates=[dict(id='projected',kind='projected',beta=.3),dict(id='exact_qp',kind='exact_qp',beta=.3),
        dict(id='scenario_qp_b0.3',kind='scenario_qp',beta=.3),dict(id='scenario_qp_b3',kind='scenario_qp',beta=3.)]
    prior=read(ROOT/'out/attitude_learning/adaptive_setups/parameter_mpc/transitive_final_lock.json')['source_sha256']
    for name,digest in prior.items():
        if old.sha(ROOT/name)!=digest:raise AssertionError('Earlier protected source changed: '+name)
    own=[Path(__file__),Path(__file__).with_name('robust_ilc.py')]
    sources={**prior,**{p.relative_to(ROOT).as_posix():old.sha(p) for p in own}}
    setup=dict(scope='Prospective synthetic attitude-only method comparison, not new physical validation or hover qualification.',
        source_sha256=sources,models=models,development=dev,final=final,candidates=candidates,
        nominal_ff='Shared ESO nominal model with same8basis and2deg bound; tunedPID gets its own sameprocedure FF.',
        uncertainty='Three declared command-driven nonlinear model sensitivities; no guarantee outside finite grid. No query plant truth used.',
        exact_qp='Mean squared e-S_j delta plus .01*scale||w||²+beta*scale||delta||²;hard2deg reference bound and each model predicted ring-command bound;eta=.35 convex relaxation.',
        command_constraint_caveat='Predicted finite-difference ring COMMANDS only; not measured ring state/rate, nonlinear true command feasibility or safety proof.',
        selection='Choose scenario beta .3 or3 on two development mean query scores only. Projected/exact fixed at priorbeta.3.',
        learning='Four prior completed measured-error trials, then frozen query; same known waveform every physical case. No future pulse input.',
        support_pattern='repeat: fixed pulse; alternating: pulse angle plus alternating +/-pi/2. Algorithms do not receive pulse parameters.',
        query='Three distinct declared patterns: samebase pulse, opposite, and deterministic random time/direction. Two fresh noise seeds each; no query learning.',
        count='68 model branches+40 development+72 finalsupport+180 finalqueries=360',
        statistical_unit='Three final physical configurations crossed with two support patterns; noise repeats are not independent physical tests.')
    old.dump(OUT/'protocol.json',setup);return setup


def guard(p):
    for name,digest in p['source_sha256'].items():
        if old.sha(ROOT/name)!=digest:raise AssertionError('Frozen source changed: '+name)


def nominal_model(task,method,workers):
    folder=OUT/'models'/task['id']/method['id'];cache=folder/'model.npz'
    if cache.exists():
        if old.sha(cache)!=read(folder/'receipt.json')['model_sha256']:raise AssertionError('Model cache changed')
        with np.load(cache) as f:return {k:f[k].copy() for k in f.files}
    _,basis=old.basis_for(task);eps=np.radians(.3)
    jobs=[old.job(task,method,None,0,folder/'zero.csv',False)]
    for k in range(8):
        for sign,label in ((1,'plus'),(-1,'minus')):
            jobs.append(old.job(task,method,unstack_axes(sign*eps*basis[:,k]),0,folder/f'column{k}_{label}.csv',False))
    results=old.batch(jobs,workers)
    if any(m['stop_reason']!='window_end' or len(f)*2!=len(basis) for f,m in results):raise RuntimeError('Model branch incomplete')
    output=lambda f:stack_axes(f[['measured_x_rad','measured_y_rad']].to_numpy())
    command=lambda f:stack_axes(np.radians(f[['inner_deg','outer_deg']].to_numpy()))
    sensitivity=np.column_stack([(output(results[1+2*k][0])-output(results[2+2*k][0]))/(2*eps) for k in range(8)])
    command_sensitivity=np.column_stack([(command(results[1+2*k][0])-command(results[2+2*k][0]))/(2*eps) for k in range(8)])
    goal=stack_axes(results[0][0][['goal_x_rad','goal_y_rad']].to_numpy())
    zero=output(results[0][0]);scale=regularization_scale(sensitivity)
    weights=project_coefficients(np.linalg.solve(sensitivity.T@sensitivity+.01*scale*np.eye(8),sensitivity.T@(goal-zero)),basis)
    data=dict(S=sensitivity,basis=basis,w0=weights,goal=goal,zero=zero,C=command_sensitivity,u0=command(results[0][0]))
    np.savez_compressed(cache,**data)
    old.dump(folder/'receipt.json',dict(branches=17,task=task,method=method,model_sha256=old.sha(cache),
        traces={q.name:old.sha(q) for q in folder.glob('*.csv')},
        method_note='Declared hypothetical physical model, no noise/pulse; not query truth. Same matched closed-loop model both output and command sensitivity.'))
    return data


def models(p,workers):
    data=[nominal_model(t,ESO,workers) for t in p['models']]
    pid=nominal_model(p['models'][0],PID,workers)
    return data,pid


def learner(candidate,data):
    first=data[0];scale=regularization_scale(first['S'])
    kw=dict(lambda_=.01*scale,beta=candidate['beta']*scale,eta=.35,initial_coefficients=first['w0'])
    if candidate['kind']=='projected':return NormOptimalILC(first['S'],first['basis'],**kw)
    selected=data if candidate['kind']=='scenario_qp' else data[:1]
    n=len(first['basis'])//2;p=setups.context()['p']
    limits=(np.repeat(p.delta_min,n),np.repeat(p.delta_max,n))
    return ConstrainedILC([d['S'] for d in selected],first['basis'],command_models=[(d['u0'],d['C']) for d in selected],command_limits=limits,**kw)


def support(task,candidate,data,folder):
    controller=learner(candidate,data);rows=[]
    for k in range(4):
        current=dict(task)
        if task['support_pattern']=='alternating':current['pulse_angle']+=(-1)**k*math.pi/2
        used=controller.coefficients
        frame,metric=setups.run_trial(current,ESO,controller.offsets(),noise_seed=task['seed']+k,save=folder/f'support{k}.csv')
        rows.append(dict(metric,candidate=candidate['id'],support_index=k))
        if metric['stop_reason']!='window_end':break
        e=stack_axes(frame[['goal_x_rad','goal_y_rad']].to_numpy()-frame[['measured_x_rad','measured_y_rad']].to_numpy())
        controller.update(e,trial_id=k,completed=True,coefficients_used=used)
    frozen=controller.freeze()
    old.dump(folder/'learning.json',dict(candidate=candidate,history=controller.history,weights=frozen.tolist(),support_count=len(rows)))
    return controller.offsets(),rows


def development(p,workers):
    guard(p)
    if (OUT/'selection.json').exists():raise FileExistsError('Selection already frozen')
    data,_=models(p,workers);scores=[];supports=[]
    for task in p['development']:
        for candidate in p['candidates']:
            folder=OUT/'development'/task['id']/candidate['id']
            correction,records=support(task,candidate,data,folder);supports.extend(records)
            f,m=setups.run_trial(task,ESO,correction,noise_seed=task['seed']+50,save=folder/'query.csv')
            scores.append(dict(m,candidate=candidate['id']));print('ILC development',task['id'],candidate['id'],round(m['rms_error_deg'],4),flush=True)
    frame=pd.DataFrame(scores);frame.to_csv(OUT/'development_metrics.csv',index=False,lineterminator='\n')
    pd.DataFrame(supports).to_csv(OUT/'development_support.csv',index=False,lineterminator='\n')
    rank=frame.groupby('candidate').rms_error_deg.mean()
    selected=min([c for c in p['candidates'] if c['kind']=='scenario_qp'],key=lambda c:(rank[c['id']],c['id']))
    guard(p);old.dump(OUT/'selection.json',dict(selected=selected,ranking=rank.to_dict(),protocol_sha256=old.sha(OUT/'protocol.json'),metrics_sha256=old.sha(OUT/'development_metrics.csv')))


def final(p,workers):
    guard(p);selection=read(OUT/'selection.json');selected_hash=old.sha(OUT/'selection.json')
    if (OUT/'receipt.json').exists():raise FileExistsError('Final already complete')
    assert selection['protocol_sha256']==old.sha(OUT/'protocol.json') and selection['metrics_sha256']==old.sha(OUT/'development_metrics.csv')
    data,pid=models(p,workers);candidates=p['candidates'][:2]+[selection['selected']]
    rows=[];support_rows=[];rng=np.random.default_rng(20261110)
    # All future perturbations are predetermined before support/query simulation.
    changes={t['id']:[dict(start=float(rng.uniform(4.,7.)),angle=float(rng.uniform(-math.pi,math.pi))) for _ in range(2)] for t in p['final']}
    old.dump(OUT/'final_query_conditions.json',changes)
    for task in p['final']:
        corrections=dict(eso_ff=(ESO,unstack_axes(data[0]['basis']@data[0]['w0'])),pid_ff=(PID,unstack_axes(pid['basis']@pid['w0'])))
        for candidate in candidates:
            folder=OUT/'final'/task['id']/candidate['id']
            correction,records=support(task,candidate,data,folder);support_rows.extend(records)
            corrections[candidate['id']]=(ESO,correction)
        jobs=[];labels=[]
        for phase in ('repeatable','opposite','random'):
            for query in range(2):
                condition=dict(task)
                if phase=='opposite':condition['pulse_angle']+=math.pi
                if phase=='random':condition.update(pulse_start_s=changes[task['id']][query]['start'],pulse_angle=changes[task['id']][query]['angle'])
                seed=task['seed']+200+query+100*('repeatable','opposite','random').index(phase)
                for label,(method,correction) in corrections.items():
                    jobs.append(old.job(condition,method,correction,seed,OUT/'final'/task['id']/f'{phase}_q{query}_{label}.csv'))
                    labels.append((label,phase,task['support_pattern']))
        for (frame,metric),(label,phase,pattern) in zip(old.batch(jobs,workers),labels):
            rows.append(dict(old.enrich(frame,metric,label,phase),support_pattern=pattern))
        print('ILC final',task['id'],'30 queries complete',flush=True)
    pd.DataFrame(rows).to_csv(OUT/'metrics.csv',index=False,lineterminator='\n')
    pd.DataFrame(support_rows).to_csv(OUT/'support_metrics.csv',index=False,lineterminator='\n')
    guard(p);assert old.sha(OUT/'selection.json')==selected_hash
    old.dump(OUT/'receipt.json',dict(protocol_sha256=old.sha(OUT/'protocol.json'),selection_sha256=selected_hash,
        source_unchanged=True,model_branches=68,development_branches=40,final_support_branches=len(support_rows),final_query_branches=len(rows),
        total_branches=108+len(support_rows)+len(rows),
        files_sha256={q.relative_to(OUT).as_posix():old.sha(q) for q in OUT.glob('**/*') if q.is_file() and q.suffix in ('.csv','.npz','.json')},hardware_commands=False))


def main():
    p=argparse.ArgumentParser();p.add_argument('--stage',choices=['prepare','development','final'],required=True);p.add_argument('--workers',type=int,default=2);args=p.parse_args()
    if not 1<=args.workers<=2:raise ValueError('Reserve at most two workers')
    protocol=prepare() if args.stage=='prepare' else read(OUT/'protocol.json')
    if args.stage=='development':development(protocol,args.workers)
    if args.stage=='final':final(protocol,args.workers)


if __name__=='__main__':main()
