"""Declared posthoc delay-only mechanism diagnostic, not another final test.

Preserves every primary protocol/selection/metric/trace. After inspecting the
primary result, repeat case 3 with only actual servo deadtime 50 -> 30 ms.
No controller setting or parameter estimator is changed.
"""
from __future__ import annotations

import argparse
import copy
import json
import os
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import pandas as pd

from . import parameter_mpc_study as study
from .parameter_mpc_plots import label,color,read,digest,dump,write
from studies.attitude_learning.flight_domain.experiment import pool_map

OUT=study.OUT/'posthoc_delay'


def freeze():
    primary=read(study.OUT/'protocol.json');selection=read(study.OUT/'selection.json')
    if not (study.OUT/'receipt.json').exists():raise RuntimeError('Primary final receipt required')
    tasks=[copy.deepcopy(t) for t in primary['final'] if t['case']==2]
    assert len(tasks)==2 and all(t['servo_delay_s']==.05 for t in tasks)
    for task in tasks:task['servo_delay_s']=.03
    methods=[copy.deepcopy(c) for c in selection['candidates'] if c['id'] in ('pid','eso','param_adaptive') or c['kind']=='mpc_offset']
    assert len(methods)==4
    paths=[study.OUT/n for n in ('protocol.json','selection.json','receipt.json','final/metrics.csv')]
    paths += sorted((study.OUT/'final/traces').glob('*.csv'))
    p=dict(posthoc=True,reason='Primary case 3 had 50 ms actual servo delay versus the nominal 30 ms observer/model.',
        intervention='Change only plant servo_delay_s from .05 to .03. Same seed, payload, gain, reference, voltage, thrust and fixed controller settings.',
        limitation='Model-internal causal delay sensitivity, not a measured diagnosis or independent final validation.',
        tasks=tasks,methods=methods,branches=8,
        primary_input_sha256={str(path.relative_to(study.ROOT)):digest(path) for path in paths},
        source_sha256={**primary['source_sha256'],**primary['protected_sha256'],
                      str(Path(__file__).resolve().relative_to(study.ROOT)):digest(__file__)})
    OUT.mkdir(parents=True,exist_ok=True)
    if (OUT/'protocol.json').exists() and read(OUT/'protocol.json')!=p:raise RuntimeError('Posthoc protocol already frozen')
    dump(OUT/'protocol.json',p)
    return p


def check(p):
    for name,expected in {**p['source_sha256'],**p['primary_input_sha256']}.items():
        if digest(study.ROOT/name)!=expected:raise RuntimeError(f'Frozen input changed: {name}')


def summarize(p,metrics):
    original=pd.read_csv(study.OUT/'final/metrics.csv')
    paired=[]
    for row in metrics.to_dict('records'):
        before=original[original.task.eq(row['task'])&original.method.eq(row['method'])].iloc[0]
        paired.append(dict(task=row['task'],method=row['method'],excitation=bool(row['excitation']),
            original_delay_s=.05,modified_delay_s=.03,original_rms_deg=float(before.rms_error_deg),
            modified_rms_deg=float(row['rms_error_deg']),
            reduction_percent=float(100*(1-row['rms_error_deg']/before.rms_error_deg)),
            original_stop=str(before.stop_reason),modified_stop=row['stop_reason'],
            original_solver_failures=int(before.mpc_solver_failures) if row['kind']=='mpc_offset' else None,
            modified_solver_failures=int(row['mpc_solver_failures']) if row['kind']=='mpc_offset' else None))
    dump(OUT/'summary.json',dict(posthoc=True,intervention=p['intervention'],limitation=p['limitation'],paired=paired))
    fig,axes=plt.subplots(1,4,figsize=(14,4.5),squeeze=False)
    for ax,method in zip(axes.ravel(),p['methods']):
        for row in paired:
            if row['method']!=method['id']:continue
            ax.plot((0,1),(row['original_rms_deg'],row['modified_rms_deg']),marker='o',
                color=color(row['method']),ls='-' if row['excitation'] else '--',
                label='Motion + thrust' if row['excitation'] else 'Level')
        ax.set_xticks((0,1),('50 ms\nprimary','30 ms\nposthoc'));ax.set_title(label(method['id']),fontsize=10)
        ax.set_ylabel('12–20 s RMS error [deg]');ax.grid(alpha=.2)
    axes[0,0].legend(fontsize=8)
    fig.suptitle('Posthoc case 3 diagnostic: only actual servo deadtime changes\nSame fixed controllers/noise and ordinary information boundary; model sensitivity, not a hardware diagnosis')
    fig.tight_layout(rect=(0,0,1,.88));(OUT/'plots').mkdir(exist_ok=True)
    fig.savefig(OUT/'plots/delay_comparison.png',dpi=180,bbox_inches='tight');plt.close(fig)
    lines=['# Posthoc delay-only diagnostic','',
        '**This diagnostic was specified after the primary 72 results were inspected. It is not an independent final validation or a new tuning round.**','',
        p['intervention'],'',p['limitation'],'',
        '| Method | Setup | 50 ms RMS [deg] | 30 ms RMS [deg] | Reduction | QP failures before → after |',
        '|---|---|---:|---:|---:|---:|']
    for r in paired:
        failures='—' if r['original_solver_failures'] is None else f"{r['original_solver_failures']} → {r['modified_solver_failures']}"
        lines.append(f"| {label(r['method'])} | {'Motion + thrust' if r['excitation'] else 'Level'} | {r['original_rms_deg']:.3f} | {r['modified_rms_deg']:.3f} | {r['reduction_percent']:+.1f}% | {failures} |")
    lines+=['','[Delay-only comparison figure](plots/delay_comparison.png)','',
        'The primary metrics, selection and traces were verified unchanged before and after these eight trials. No estimator or controller parameter was adjusted from this diagnostic.','']
    write(OUT/'RESULT.md','\n'.join(lines))
    dump(OUT/'plot_manifest.json',dict(figures=[dict(file='posthoc_delay/plots/delay_comparison.png',
        title='Posthoc servo-delay sensitivity',note='Only actual servo deadtime changes from 50 to 30 ms; same controllers and noise. Model-internal sensitivity, not new final validation or measured diagnosis.')]))
    return paired


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--workers',type=int,default=2);args=parser.parse_args()
    for name in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS'):os.environ[name]='1'
    p=freeze();check(p)
    if (OUT/'receipt.json').exists():raise RuntimeError('Posthoc run already complete')
    work=[dict(task=t,method=m,save=str(OUT/'traces'/f"{t['id']}_{m['id']}.csv")) for t in p['tasks'] for m in p['methods']]
    rows=[]
    for i,row in enumerate(pool_map(study.worker,work,args.workers)):
        rows.append(row);print(f'Posthoc delay {i+1}/8',flush=True)
    check(p);metrics=pd.DataFrame(rows);metrics.to_csv(OUT/'metrics.csv',index=False,lineterminator='\n')
    paired=summarize(p,metrics)
    check(p)
    outputs=[OUT/'metrics.csv',OUT/'summary.json',OUT/'RESULT.md',OUT/'plot_manifest.json',OUT/'plots/delay_comparison.png',
             *sorted((OUT/'traces').glob('*.csv'))]
    dump(OUT/'receipt.json',dict(posthoc=True,branches=len(rows),protocol_sha256=digest(OUT/'protocol.json'),
        primary_unchanged=True,outputs={str(path.relative_to(OUT)):digest(path) for path in outputs}))
    print(json.dumps(paired,ensure_ascii=False))


if __name__=='__main__':main()
