"""Offline joint-bandwidth selection from fixed actual-flight test replays.

The 10^4 grid combines separable observer estimates, not 10^4 closed-loop flights.
Primary criterion: smallest worst test-kind/horizon median paired error ratio.
Tie-break: geometric mean of the 36 cell ratios, then lower summed bandwidth.
Reference is PI+ESO [lateral, axial, XY, Z] = [.5, .5, 1, .3] Hz.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor,as_completed
import csv
import hashlib
from itertools import product
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'tools/analysis'),str(ROOT/'src/tvc_control')]
import eso_force_validation as coupled
from eso_log_bandwidth import write_json

INPUT=ROOT/'out/eso_bandwidth_real_20261209/summary.json'
OUT=ROOT/'out/eso_combination_20261209'
GROUPS=('angular_xy','angular_z','horizontal','vertical')
KINDS=('height_step','horizontal_path','land')
HORIZONS=(.1,.25,.5)
REFERENCE=(.5,.5,1.,.3)
LQR_REFERENCE=(1.,1.,2.,.3)


def record_table(rows):
    """Each test has equal weight inside its ARM; do not pool sample counts."""
    buckets={}
    for r in rows:
        key=(r['arm'],r['group'],r['kind'],r['horizon_s'],r['hz'])
        buckets.setdefault(key,[]).append(r['conditional_increment_rms']**2)
    return {key:math.sqrt(np.mean(values))for key,values in buckets.items()}


def cells(table,bands,excluded=()):
    result=np.empty((4,len(bands),9));counts=[]
    for g,group in enumerate(GROUPS):
        for c,(kind,horizon)in enumerate(product(KINDS,HORIZONS)):
            arms=sorted({key[0]for key in table if key[1:4]==(group,kind,horizon)and key[0]not in excluded})
            if not arms:raise ValueError((group,kind,horizon,'no training ARM'))
            counts.append(dict(group=group,kind=kind,horizon_s=horizon,arms=len(arms)))
            for f,band in enumerate(bands):
                ratio=[table[a,group,kind,horizon,float(band)]/table[a,group,kind,horizon,REFERENCE[g]]for a in arms]
                result[g,f,c]=np.median(ratio)
    return result,counts


def rank_grid(ratios,bands):
    indices=np.asarray(list(product(range(len(bands)),repeat=4)))
    worst_by_group=ratios.max(axis=2);mean_log_by_group=np.log(ratios).mean(axis=2)
    worst=worst_by_group[np.arange(4),indices].max(axis=1)
    geometric=np.exp(mean_log_by_group[np.arange(4),indices].mean(axis=1))
    frequencies=np.asarray(bands)[indices]
    # Round only for deterministic tie handling of numerical identity at reference.
    robust_order=np.lexsort((frequencies.sum(axis=1),np.round(geometric,12),np.round(worst,12)))
    mean_order=np.lexsort((frequencies.sum(axis=1),np.round(worst,12),np.round(geometric,12)))
    def item(i):return dict(bandwidths_hz=frequencies[i].tolist(),worst_cell_ratio=float(worst[i]),geometric_cell_ratio=float(geometric[i]))
    budgets=[]
    for budget in (0.,.01,.02,.05,.1,.25):
        permitted=mean_order[worst[mean_order]<=1.+budget+1e-12]
        if len(permitted):budgets.append(dict(max_median_regression_budget=budget,**item(permitted[0])))
    return dict(robust=item(robust_order[0]),mean_only=item(mean_order[0]),budgets=budgets,
        grid=[item(i)for i in robust_order])


def screen():
    summary=json.loads(INPUT.read_bytes());bands=summary['frequencies_hz']
    rows=summary['test_episodes']['per_episode'];table=record_table(rows)
    ratios,counts=cells(table,bands);ranking=rank_grid(ratios,bands)
    stability=[];arms=sorted({r['arm']for r in rows})
    folds=[('leave_one_ARM',arm,[arm])for arm in arms]
    folds += [('leave_one_date',date,[a for a in arms if a.startswith(date)])for date in sorted({a[:8]for a in arms})]
    for kind,label,excluded in folds:
        trained,_=cells(table,bands,excluded);chosen=rank_grid(trained,bands)['robust']
        heldout=[]
        for g,group in enumerate(GROUPS):
            band=chosen['bandwidths_hz'][g]
            for test,horizon in product(KINDS,HORIZONS):
                values=[table[a,group,test,horizon,band]/table[a,group,test,horizon,REFERENCE[g]]for a in excluded
                    if(a,group,test,horizon,band)in table]
                if values:heldout.append(dict(group=group,kind=test,horizon_s=horizon,arms=len(values),median_ratio=float(np.median(values))))
        stability.append(dict(fold=kind,left_out=label,selected=chosen,heldout_cells=heldout))
    selected=ranking['robust']['bandwidths_hz'];selected_cells=[]
    for g,group in enumerate(GROUPS):
        f=bands.index(selected[g])
        for c,(kind,horizon)in enumerate(product(KINDS,HORIZONS)):
            selected_cells.append(dict(group=group,kind=kind,horizon_s=horizon,bandwidth_hz=selected[g],
                ratio_to_reference=float(ratios[g,f,c]),arms=counts[g*9+c]['arms']))
    result=dict(scope=__doc__,source_summary_sha256=hashlib.sha256(INPUT.read_bytes()).hexdigest(),
        groups=GROUPS,reference_hz=REFERENCE,lqr_configured_hz=LQR_REFERENCE,frequencies_hz=bands,
        combinations=len(ranking['grid']),test_episodes=len({r['episode']for r in rows}),test_arms=len(arms),
        selection={key:value for key,value in ranking.items()if key!='grid'},cell_counts=counts,
        selected_cells=selected_cells,stability=stability,cell_ratios=ratios,
        caveat='All available data are used for selection. Leave-one-record/date reruns are internal sensitivity, not a new prospective holdout. Worst means worst CELL MEDIAN, not worst individual flight or a safety guarantee.')
    write_json(OUT/'selection.json',result)
    with(OUT/'all_10000_combinations.csv').open('w',newline='')as stream:
        fields=['rank','lateral_hz','axial_hz','horizontal_hz','vertical_hz','worst_cell_ratio','geometric_cell_ratio']
        writer=csv.DictWriter(stream,fieldnames=fields,lineterminator='\n');writer.writeheader()
        for number,row in enumerate(ranking['grid'],1):writer.writerow(dict(zip(fields,[number,*row['bandwidths_hz'],row['worst_cell_ratio'],row['geometric_cell_ratio']])))
    return result


def simulate_case(case):
    label,method,scenario,bands,noise=case
    duration=40. if scenario=='forward_path'else 30.
    result,data=coupled.run(scenario,method,duration,velocity_noise=noise,eso_bandwidths=bands)
    result.update(policy=label,planned_s=duration)
    name='__'.join((scenario,method,label,'noise_'+str(noise)))
    np.savez_compressed(OUT/'coupled'/f'{name}.npz',trace=data)
    return result


def simulations(selection,workers):
    folder=OUT/'coupled';folder.mkdir(parents=True,exist_ok=True)
    chosen=selection['selection']['robust']['bandwidths_hz'];mean=selection['selection']['mean_only']['bandwidths_hz']
    cases=[]
    for method,reference in (('eso_xy_on',REFERENCE),('lqr_xy_on',LQR_REFERENCE)):
        for label,bands in (('configured',reference),('robust',chosen),('mean_only',mean)):
            cases += [(label,method,scenario,bands,0.)for scenario in coupled.SCENARIOS]
        for label,bands in (('configured',reference),('robust',chosen)):
            cases += [(label,method,scenario,bands,.01)for scenario in ('wind_and_delay','forward_path')]
    results=[]
    with ProcessPoolExecutor(max_workers=workers)as pool:
        futures=[pool.submit(simulate_case,case)for case in cases]
        for future in as_completed(futures):
            row=future.result();results.append(row)
            print('COUPLED',len(results),'/',len(cases),row['scenario'],row['method'],row['policy'],row['end_reason'],flush=True)
            write_json(folder/'metrics.json',dict(scope=coupled.__doc__,columns='time x y z vx vy vz tilt pitch_target yaw_target comp_x comp_y comp_z sat_gimbal sat_thrust ref_x ref_y ref_z axial_rate_dps ring_inner_deg ring_outer_deg'.split(),results=results))
    return results


def plots(selection):
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import labmeeting_flights_20261209 as style
    style.style();style.OUT=OUT/'figures';style.OUT.mkdir(parents=True,exist_ok=True)
    ratios=np.asarray(selection['cell_ratios']);bands=selection['frequencies_hz']
    fig,axes=plt.subplots(2,2,figsize=(7.2,4.8))
    for g,(ax,group,title)in enumerate(zip(axes.flat,GROUPS,('Lateral angular','Axial angular','Horizontal','Vertical'))):
        ax.plot(bands,100*np.exp(np.log(ratios[g]).mean(axis=1)),'-o',ms=2,color='#2F7DC4',label='Geometric mean')
        ax.plot(bands,100*ratios[g].max(axis=1),'-o',ms=2,color='#B0124A',label='Worst cell median')
        selected=selection['selection']['robust']['bandwidths_hz'][g]
        ax.axhline(100,color=style.CONTEXT,ls='--',lw=.6);ax.axvline(selected,color='black',ls=':',lw=.75)
        ax.set(xscale='log',xlabel='Observer bandwidth (Hz)',ylabel='Error / PI+ESO reference (%)')
        ax.set_xticks((.3,.5,1,2,3,5),labels=('.3','.5','1','2','3','5'))
        from matplotlib.ticker import NullFormatter
        ax.xaxis.set_minor_formatter(NullFormatter());style.panel(ax,'ABCD'[g],title)
        ax.legend(fontsize=6,loc='upper left')
    style.save(fig,'fig01_joint_selection_tradeoff','Team, 2026. Actual Nov 28–Dec 5 input-defined test replay: 52 tests in 16 ARM records. Each axis has 9 cells (height/path/LAND × 0.10/0.25/0.50 s). Equal test RMS weight within ARM, then median paired ratios. Dotted line: robust 10,000-combination selection, 0.5/1/1/0.3 Hz. Worst is the worst cell median, not the worst flight. Fixed recorded trajectories; no changed-bandwidth flight result.',bottom=.25)
    write_json(OUT/'figure_captions.json',style.CAPTIONS)


def provenance():
    paths=[Path(__file__),ROOT/'tools/analysis/eso_force_validation.py',INPUT,
           ROOT/'src/tvc_control/tvc_control/settings/flight.yaml',ROOT/'src/tvc_control/tvc_control/settings/vehicle.yaml',ROOT/'src/tvc_control/tvc_control/settings/gains.yaml']
    paths+=sorted((ROOT/'src/tvc_control/tvc_control/control').glob('*.py'))
    paths+=sorted((ROOT/'src/tvc_control/tvc_control/physics').glob('*.py'))
    rows=[]
    for path in paths:
        if path.is_symlink()or not path.resolve().is_relative_to(ROOT):raise ValueError(path)
        rows.append(dict(path=str(path.relative_to(ROOT)),sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    write_json(OUT/'provenance.json',rows)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--simulate',action='store_true');parser.add_argument('--workers',type=int,default=2)
    args=parser.parse_args()
    if OUT.is_symlink()or not OUT.resolve().is_relative_to(ROOT):raise ValueError(OUT)
    OUT.mkdir(parents=True,exist_ok=True)
    selection=screen();plots(selection);provenance()
    print('SELECTED',json.dumps(selection['selection']),flush=True)
    if args.simulate:simulations(selection,args.workers)


if __name__=='__main__':main()
