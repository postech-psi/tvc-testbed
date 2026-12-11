"""Frozen real-prefix prediction audit after development selection is closed.

Fit one diagnostic ridge head on each chronological3s real prefix, freeze it,
then predict the later measured residual proxy. Features and labels retain the
same causal filter history across the boundary. No query label fits a weight,
normalizer, model, encoder or hyperparameter. This is not control validation.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import numpy as np
import pandas as pd

from studies.attitude_learning.benchmark import ROOT,dump,sha,model_api
from studies.attitude_learning.measured import jobs,observed_allocation
from studies.attitude_learning.learning import FEATURE_NAMES,physical_features
from studies.attitude_learning.flight_domain.learning import (
    LearnedRepresentation,filter_series)
from studies.attitude_learning.flight_domain.controllers import FlightObserver

BASE=ROOT/'out/attitude_learning/flight_domain'
FOLDER=BASE/'prediction'
METHODS=('zero','constant','physical','linear','learned')
VERSIONS=('unprojected','head_projected','head_and_output_bounded')


def support_ranges(tasks):
    """Exactly the support rows used to fit the frozen feature normalizer."""
    support=[]
    for task in tasks:
        if task.get('split') not in ('train','training'):raise ValueError('Nontraining task in coverage support')
        x=np.asarray(task['X'],dtype=float);support.append(x[:int(.6*len(x))])
    common=np.concatenate(support)
    return common.min(axis=0),common.max(axis=0),common.mean(axis=0),np.maximum(common.std(axis=0),.05)


def coverage(x,low,high,scale):
    outside=(x<low)|(x>high)
    excursion=np.maximum(np.maximum(low-x,x-high),0.)/scale
    return dict(rows=len(x),outside_any_fraction=float(outside.any(axis=1).mean()),
        per_feature_outside_fraction=outside.mean(axis=0).tolist(),
        max_excursion_training_std=excursion.max(axis=0).tolist())


def fit_head(phi_filtered,labels,prefix_mask,ridge=.001):
    support=phi_filtered[prefix_mask];y=labels[prefix_mask]
    normal=support.T@support+ridge*np.eye(support.shape[1])
    return np.linalg.solve(normal,support.T@y),float(np.linalg.cond(normal))


def prediction_versions(phi_raw,dt,weights,head_limit=10.,output_limit=6.,cutoff_hz=5.):
    """Bound instantaneous predictions before H; never clip filtered output."""
    phi_filtered=filter_series(phi_raw,dt,cutoff_hz)
    norm=float(np.linalg.norm(weights));projected=weights*min(1.,head_limit/max(norm,1e-12))
    raw_prediction=phi_raw@projected
    raw_norm=np.linalg.norm(raw_prediction,axis=1)
    bounded=raw_prediction*np.minimum(1.,output_limit/np.maximum(raw_norm,1e-12))[:,None]
    return dict(unprojected=phi_filtered@weights,head_projected=phi_filtered@projected,
        head_and_output_bounded=filter_series(bounded,dt,cutoff_hz)),dict(
            unprojected_head_norm=norm,head_projected=norm>head_limit,
            instantaneous_output_clipped_fraction=float((raw_norm>output_limit).mean()),
            instantaneous_projected_prediction_max_norm=float(raw_norm.max()),
            projected_weights=projected.tolist())


def collect(context,job):
    d=context['d'];origin=int(np.argmin(np.abs(d.arm_s.to_numpy()-job['origin'])))
    start=int(np.searchsorted(d.arm_s,job['origin']-3.))
    end=int(np.searchsorted(d.arm_s,job['end'],side='right'))
    observer=FlightObserver(context['p']);previous=observed_allocation(context,d.iloc[max(start-1,0)])
    rows=[]
    for index in range(start,end):
        row=d.iloc[index];state=context['x'][index]
        diag=observer.observe(tuple(state[6:10]),tuple(state[10:13]),float(row.dt_s),previous,
            thrust=float(row.thrust_N),voltage=float(row.battery_V))
        if diag['label_valid']:
            rows.append(dict(arm_s=float(row.arm_s),dt=float(row.dt_s),prefix=index<origin,
                X=np.asarray(diag['feature_vector']),Y=np.asarray(diag['residual_label']),
                raw=np.asarray(diag['raw_residual_label'])))
        previous=observed_allocation(context,row)
    return rows


def mse(prediction,label,dt,mask):
    return float(np.average(np.mean((prediction[mask]-label[mask])**2,axis=1),weights=dt[mask]))


def verify_selection_binding(selection,protocol,representation,expected=None):
    """Require an explicit closed selection bound to these exact artifacts."""
    selection,protocol,representation=map(Path,(selection,protocol,representation))
    if not selection.exists():
        raise RuntimeError('Close development selection.json before accessing heldout prediction labels')
    decision=json.loads(selection.read_text(encoding='utf-8'))
    binding=dict(selection_sha256=sha(selection),protocol_sha256=sha(protocol),representation_sha256=sha(representation))
    for key in ('protocol_sha256','representation_sha256'):
        if decision.get(key)!=binding[key]:raise ValueError(f'Selection is not bound to requested {key}')
    if expected is not None and binding!=expected:raise AssertionError('Selection/protocol/representation changed during audit')
    return binding


def run(selection=None,representation_path=None,protocol_path=None,output=None):
    # This guard is intentional: building the audit code must not expose final
    # labels while the development configuration selection is still open.
    selection=(Path(selection) if selection is not None else BASE/'selection.json').resolve()
    model_path=(Path(representation_path) if representation_path is not None else BASE/'learning/representation.json').resolve()
    protocol_path=(Path(protocol_path) if protocol_path is not None else selection.parent/'protocol.json').resolve()
    folder=(Path(output) if output is not None else selection.parent/'prediction').resolve()
    binding=verify_selection_binding(selection,protocol_path,model_path)
    tasks_path=BASE/'training/tasks.json'
    frozen={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in
        (selection,model_path,tasks_path,protocol_path,Path(__file__),
         ROOT/'studies/attitude_learning/flight_domain/controllers.py',
         ROOT/'studies/attitude_learning/flight_domain/learning.py')}
    tasks=json.loads(tasks_path.read_text(encoding='utf-8'));representation=LearnedRepresentation.from_json(model_path)
    low,high,mean,scale=support_ranges(tasks)
    if not np.allclose(mean,representation.mean,rtol=0,atol=1e-12) or not np.allclose(scale,representation.scale,rtol=0,atol=1e-12):
        raise AssertionError('Coverage support and frozen normalizer differ')
    protocol=dict(status='Retrospective prediction diagnostic after development closed; no future labels fit any parameter.',
        jobs=jobs(),methods=list(METHODS),versions=list(VERSIONS),prefix_s=3.,
        ridge=.001,head_limit=10.,prediction_limit_rad_s2=6.,cutoff_hz=5.,
        fit='Diagnostic prefix-only ridge head, then frozen during entire query. This is not the controller composite-adaptation head.',
        filters='H(expanded rawfeatures) and H(rawresidual), same zero-initButterworth5Hz and shared history from prefix into query. No boundary reset.',
        bounds='Report raw ridge, headnorm10 projection, and headnorm10 plus instantaneouspredictionnorm6 before matchedfilter.',
        label='Filtered gyro derivative minus nominal command-model acceleration including CG/reaction/benchvoltage. Not measured external torque or physical actuator error.',
        coverage='Training-task chronological support min/max only; marginal feature coverage is not joint/dynamic coverage.',
        averaging='Time-weighted MSE within a query; origins averaged within physical event before group aggregation.',
        selection_binding=binding,selection_path=str(selection.relative_to(ROOT)),
        representation_path=str(model_path.relative_to(ROOT)),evaluation_protocol_path=str(protocol_path.relative_to(ROOT)),
        frozen_sha256=frozen,training_support_min=low.tolist(),training_support_max=high.tolist(),feature_names=list(FEATURE_NAMES))
    if (folder/'protocol.json').exists() and json.loads((folder/'protocol.json').read_text(encoding='utf-8'))!=protocol:
        raise RuntimeError('Refuse to overwrite a different frozen prediction audit')
    dump(folder/'protocol.json',protocol)
    contexts={run:model_api.load_run(run) for run in ('U135','U139')}
    metrics=[];coverages=[];head_records=[]
    for job in jobs():
        rows=collect(contexts[job['run']],job)
        x=np.array([r['X'] for r in rows]);y=np.array([r['Y'] for r in rows]);raw=np.array([r['raw'] for r in rows])
        dt=np.array([r['dt'] for r in rows]);prefix=np.array([r['prefix'] for r in rows]);query=~prefix
        if prefix.sum()<10 or query.sum()<2:raise AssertionError('Incomplete declared prefix/query')
        # Raw-label filtering has exactly the observer's valid-sample history.
        if not np.allclose(filter_series(raw,dt),y,atol=2e-10,rtol=1e-10):raise AssertionError('Label-filter history mismatch')
        sample=pd.DataFrame(dict(arm_s=[r['arm_s'] for r in rows],dt_s=dt,prefix=prefix,
            filtered_residual_x=y[:,0],filtered_residual_y=y[:,1],raw_residual_x=raw[:,0],raw_residual_y=raw[:,1]))
        for i,name in enumerate(FEATURE_NAMES):sample[name]=x[:,i]
        for region,mask in [('prefix',prefix),('query',query)]:
            cov=coverage(x[mask],low,high,scale)
            for i,name in enumerate(FEATURE_NAMES):
                coverages.append(dict(**job,region=region,feature=name,
                    rows=cov['rows'],outside_any_fraction=cov['outside_any_fraction'],
                    outside_fraction=cov['per_feature_outside_fraction'][i],
                    max_excursion_training_std=cov['max_excursion_training_std'][i]))
        for method in METHODS:
            if method in ('zero','constant'):phi=np.ones((len(x),1))
            elif method=='physical':phi=np.array([physical_features(v) for v in x])
            elif method=='linear':phi=np.array([representation.linear_features(v) for v in x])
            else:phi=np.array([representation(v) for v in x])
            phi_filtered=filter_series(phi,dt)
            weights,condition=(np.zeros((1,2)),1.) if method=='zero' else fit_head(phi_filtered,y,prefix)
            predictions,diagnostic=prediction_versions(phi,dt,weights)
            head_records.append(dict(**job,method=method,condition=condition,weights=weights.tolist(),**diagnostic))
            for version,prediction in predictions.items():
                prefix_mse=mse(prediction,y,dt,prefix);query_mse=mse(prediction,y,dt,query)
                metrics.append(dict(**job,method=method,version=version,prefix_rows=int(prefix.sum()),query_rows=int(query.sum()),
                    prefix_mse_rad2_s4=prefix_mse,query_mse_rad2_s4=query_mse,query_rmse_rad_s2=float(np.sqrt(query_mse)),
                    head_norm=diagnostic['unprojected_head_norm'],support_condition=condition,
                    head_projected=diagnostic['head_projected'],
                    output_clipped_fraction_all=diagnostic['instantaneous_output_clipped_fraction']))
                sample[f'{method}_{version}_x']=prediction[:,0];sample[f'{method}_{version}_y']=prediction[:,1]
        label=f"{job['run']}_{job['event']}_{job['origin']:.4f}"
        sample.to_csv(folder/f'{label}.csv',index=False,lineterminator='\n')
        print('Frozen prefix prediction',label,flush=True)
    frame=pd.DataFrame(metrics);covframe=pd.DataFrame(coverages)
    frame.to_csv(folder/'metrics.csv',index=False,lineterminator='\n')
    covframe.to_csv(folder/'coverage.csv',index=False,lineterminator='\n')
    events=frame.groupby(['group','run','event','method','version'],as_index=False).agg(query_mse_rad2_s4=('query_mse_rad2_s4','mean'))
    groups=events.groupby(['group','method','version'],as_index=False).query_mse_rad2_s4.mean()
    groups.to_csv(folder/'group_summary.csv',index=False,lineterminator='\n')
    dump(folder/'heads.json',head_records)
    for path,digest in frozen.items():
        if sha(ROOT/path)!=digest:raise AssertionError('Frozen artifact changed during prediction audit')
    sources={}
    for context in contexts.values():
        source=context['source'];source=source/'controller.csv' if source.is_dir() else source
        sources[str(source.relative_to(ROOT)).replace('\\','/')]=sha(source)
    verify_selection_binding(selection,protocol_path,model_path,expected=binding)
    dump(folder/'receipt.json',dict(protocol_sha256=sha(folder/'protocol.json'),queries=9,prediction_rows=len(frame),
        fitting_uses_prefix_only=True,encoder_updated=False,selection_updated=False,raw_sources_sha256=sources,
        selection_binding=binding,frozen_files_unchanged=len(frozen),outputs_sha256={name:sha(folder/name) for name in ('metrics.csv','coverage.csv','group_summary.csv','heads.json')}))
    plots(folder)


def plots(folder=FOLDER):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    folder=Path(folder)
    groups=pd.read_csv(folder/'group_summary.csv');coverage_frame=pd.read_csv(folder/'coverage.csv')
    colors=('#b9c0c9','#b38750','#257c9b');version_labels=('Unprojected head','Head norm10','Head10 + output6')
    fig,axes=plt.subplots(1,3,figsize=(16,5.8));x=np.arange(len(METHODS))
    for ax,group in zip(axes,('primary','early_sensitivity','stress')):
        subset=groups[groups.group==group]
        for version,offset,color,label in zip(VERSIONS,(-.25,0,.25),colors,version_labels):
            vals=subset[subset.version==version].set_index('method').reindex(METHODS).query_mse_rad2_s4
            ax.bar(x+offset,vals,width=.24,color=color,label=label)
        ax.set_xticks(x,METHODS,rotation=35,ha='right');ax.set_title(group.replace('_',' '))
        ax.set_ylabel('Frozen-query residual proxy MSE (rad²/s⁴)');ax.set_yscale('log');ax.grid(axis='y',alpha=.2);ax.legend(fontsize=8)
    fig.suptitle('Does a prefix-fitted representation predict the next actual response?',fontsize=15)
    fig.text(.5,.012,'Same3s prefix, shared filter history, no query updates. Constant/zero controls retained. Bounds applied before filtering; this diagnostic does not establish closed-loop control benefit.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.05,1,.95));fig.savefig(folder/'query_prediction.png',dpi=160,bbox_inches='tight');plt.close(fig)
    query=coverage_frame[coverage_frame.region=='query'].copy()
    query['case']=query.run+' '+query.event+' @'+query.origin.map(lambda v:f'{v:.3f}')
    table=query.pivot(index='case',columns='feature',values='outside_fraction').reindex(columns=FEATURE_NAMES)
    fig,ax=plt.subplots(figsize=(15,7));im=ax.imshow(100*table.to_numpy(),vmin=0,vmax=100,cmap='YlOrRd',aspect='auto')
    short=['wx','wy','wz','T_hat/mg','inner_hat','outer_hat','inner_rate_hat','outer_rate_hat','V/11.1−1','Tcmd/mg','up_body_x','up_body_y']
    ax.set_xticks(range(len(short)),short,rotation=40,ha='right');ax.set_yticks(range(len(table)),table.index)
    for i in range(len(table)):
        for j in range(len(short)):ax.text(j,i,f'{100*table.iloc[i,j]:.0f}',ha='center',va='center',fontsize=8)
    ax.set_title('Actual query feature samples outside new training-support min/max (%)')
    fig.colorbar(im,ax=ax,label='Outside training-support marginal range (%)')
    fig.text(.5,.012,'Support rows only; real query data never refits normalization. Marginal coverage does not establish joint-state, dynamic or disturbance coverage.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.05,1,1));fig.savefig(folder/'feature_coverage.png',dpi=160,bbox_inches='tight');plt.close(fig)
    dump(folder/'plots_receipt.json',dict(source_sha256=sha(__file__),
        plot_sha256={name:sha(folder/name) for name in ('query_prediction.png','feature_coverage.png')}))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--selection',type=Path,default=BASE/'selection.json')
    parser.add_argument('--representation',type=Path,default=BASE/'learning/representation.json')
    parser.add_argument('--protocol',type=Path,default=None)
    parser.add_argument('--output',type=Path,default=None)
    args=parser.parse_args()
    run(args.selection,args.representation,args.protocol,args.output)


if __name__=='__main__':main()
