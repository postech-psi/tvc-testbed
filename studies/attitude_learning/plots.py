"""Read-only summaries for the fixed offline attitude-learning benchmark.

No models, candidates, controller parameters or benchmark scores are modified.
Windows laptop timing is descriptive, not a Raspberry Pi real-time test.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[2]
DATA=ROOT/'out/attitude_learning'
OUT=DATA/'plots'
METHODS=['baseline','adaptive_tracking','adaptive_physical','adaptive_linear','sensorless_indi','learned_residual','learned_indi']
LABELS=['Current PID','Adaptive tracking','Adaptive physical','Adaptive linear','Sensorless INDI','Learned residual','Learned INDI']
COLORS=['#2878b5','#7878ab','#ce8618','#8b673c','#268c64','#a64c9b','#db4d3c']
OVERLAY_METHODS=['baseline','sensorless_indi','learned_residual','learned_indi']
GROUPS=['nominal','bias_change','slow_actuator','low_effectiveness','gyro_noise','combined_shift','strong']
SOURCES=[]


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def read_csv(path):
    p=Path(path);SOURCES.append(p);return pd.read_csv(p)


def read_json(path):
    p=Path(path);SOURCES.append(p);return json.loads(p.read_text(encoding='utf-8'))


def records(frame):return json.loads(frame.to_json(orient='records'))


def save(fig,name,footnote):
    fig.text(.5,.012,footnote,ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.045,1,.965))
    fig.savefig(OUT/name,dpi=160,bbox_inches='tight');plt.close(fig)


def synthetic():
    f=read_csv(DATA/'synthetic/metrics.csv')
    # Metrics are already one row per whole task; no noisy timestep pseudo-replication.
    f['failed']=f.stop_reason.ne('window_end')
    grouped=f.groupby(['group','method']).agg(tasks=('task_id','size'),
        penalized_error_deg=('penalized_mean_error_deg','mean'),raw_error_deg=('mean_error_deg','mean'),
        failures=('failed','sum'),saturation_fraction=('saturation_fraction','mean'),
        peak_rate_dps=('peak_lateral_rate_dps','mean'),
        median_task_p50_ms=('controller_update_p50_ms','median'),worst_task_p99_ms=('controller_update_p99_ms','max')).reset_index()
    grouped.to_csv(OUT/'synthetic_group_summary.csv',index=False,lineterminator='\n')
    absolute=grouped.pivot(index='group',columns='method',values='penalized_error_deg').reindex(index=GROUPS,columns=METHODS)
    delta=absolute.subtract(absolute.baseline,axis=0)
    failures=grouped.pivot(index='group',columns='method',values='failures').reindex(index=GROUPS,columns=METHODS)
    counts=grouped.pivot(index='group',columns='method',values='tasks').reindex(index=GROUPS,columns=METHODS)
    fig,axs=plt.subplots(1,2,figsize=(14,7))
    finite_delta=np.abs(delta.to_numpy()[np.isfinite(delta.to_numpy())]);bound=max(.01,float(finite_delta.max()))
    for ax,values,title,cmap,low,high in [(axs[0],absolute,'Penalized pointing error (deg)','YlOrRd',0,None),
            (axs[1],delta,'Change from PID (deg; negative=lower)','RdBu_r',-bound,bound)]:
        im=ax.imshow(values,cmap=cmap,vmin=low,vmax=high,aspect='auto')
        ax.set_xticks(range(len(METHODS)),LABELS,rotation=25,ha='right');ax.set_yticks(range(len(GROUPS)),[g.replace('_',' ') for g in GROUPS]);ax.set_title(title)
        for y,g in enumerate(GROUPS):
            for x,method in enumerate(METHODS):
                val=values.loc[g,method]
                if np.isfinite(val):
                    msg=f'{val:.2f}\n{int(failures.loc[g,method])}/{int(counts.loc[g,method])} fail'
                    ax.text(x,y,msg,ha='center',va='center',fontsize=8,color='black',bbox=dict(facecolor='white',edgecolor='none',alpha=.55,pad=.8))
        fig.colorbar(im,ax=ax,shrink=.8)
    fig.suptitle('Synthetic heldout tasks: every method, including failures',fontsize=14)
    save(fig,'synthetic_group_heatmap.png','Every cell averages independent task-level scores. Unobserved time after a45deg domain stop is charged at45deg; this is a penalty, not a predicted trajectory.')
    # Keep strong stress separate from ordinary heldout cases when aggregating.
    ordinary=f[f['split']=='heldout']
    avg=ordinary.groupby(['group','method']).penalized_mean_error_deg.mean().groupby('method').mean().reindex(METHODS)
    sat=ordinary.groupby(['group','method']).saturation_fraction.mean().groupby('method').mean().reindex(METHODS)
    p50=f.groupby('method').controller_update_p50_ms.median().reindex(METHODS)
    p99=f.groupby('method').controller_update_p99_ms.max().reindex(METHODS)
    fc=ordinary.groupby('method').failed.sum().reindex(METHODS)
    totals=ordinary.groupby('method').size().reindex(METHODS)
    fig,axs=plt.subplots(1,3,figsize=(14,5.4));positions=np.arange(len(METHODS))
    axs[0].barh(positions,avg,color=COLORS)
    for i,v in enumerate(avg):axs[0].text(v,i,f' {v:.2f}; {int(fc.iloc[i])}/{int(totals.iloc[i])} fail',va='center',fontsize=8)
    axs[0].set_xlim(0,max(avg)*1.42+.05);axs[0].set_xlabel('Penalized pointing error (deg)');axs[0].set_title('Six heldout domains, equal weight')
    axs[1].barh(positions,100*sat,color=COLORS);axs[1].set_xlabel('Gimbal saturation (% of scored samples)');axs[1].set_title('Saturation remains visible')
    axs[2].barh(positions-.17,p50,height=.32,color=COLORS,alpha=.45,label='Median task p50')
    axs[2].barh(positions+.17,p99,height=.32,color=COLORS,label='Worst task p99')
    axs[2].set_xlabel('Controller update time (ms)');axs[2].set_title('Windows laptop timing');axs[2].legend(fontsize=8)
    for ax in axs:ax.set_yticks(positions,LABELS);ax.invert_yaxis();ax.grid(axis='x',alpha=.2)
    fig.suptitle('Error, actuator use and computation cost',fontsize=14)
    save(fig,'synthetic_tradeoffs.png','The strong stress group is excluded from the first two aggregate bars and retained in the heatmap. Timing is not Raspberry Pi performance or a real-time guarantee.')
    return dict(branches=len(f),groups=records(grouped),failures_by_method=records(f.groupby('method').failed.agg(['sum','count']).reset_index()),
        aggregation='Equal task weight within each domain; ordinary aggregate equally weights6domains. Strong stress is separate.',
        penalty='After domain termination, remaining scored horizon charged45deg. Raw short-horizon errors are also retained inCSV.',
        runtime='Windows laptop measured controller updates: median of taskp50 and maximum taskp99, not Pi validation.')


def measured():
    f=read_csv(DATA/'measured/metrics.csv');pairs=read_csv(DATA/'measured/pairs.csv')
    f['failed']=f.stop_reason.ne('window_end')
    # Multiple origins of a hand event are correlated: average within event first.
    events=f.groupby(['group','run','event','model','method']).agg(penalized_error_deg=('penalized_mean_error_deg','mean'),
        mean_error_deg=('mean_error_deg','mean'),saturation_fraction=('saturation_fraction','mean'),
        any_domain_stop=('failed','max'),origins=('origin','size')).reset_index()
    baseline_events=events[events.method=='baseline'][['group','run','event','model','penalized_error_deg','mean_error_deg']].rename(
        columns={'penalized_error_deg':'baseline_penalized_error_deg','mean_error_deg':'baseline_mean_error_deg'})
    events=events.merge(baseline_events,on=['group','run','event','model'],validate='many_to_one')
    events['penalized_event_ratio']=events.penalized_error_deg/events.baseline_penalized_error_deg
    events['penalized_change_deg']=events.penalized_error_deg-events.baseline_penalized_error_deg
    events['raw_event_ratio']=events.mean_error_deg/events.baseline_mean_error_deg
    events['raw_change_deg']=events.mean_error_deg-events.baseline_mean_error_deg
    grouped=events.groupby(['group','model','method']).agg(events=('event','size'),
        penalized_error_deg=('penalized_error_deg','mean'),mean_error_deg=('mean_error_deg','mean'),
        baseline_penalized_error_deg=('baseline_penalized_error_deg','mean'),baseline_mean_error_deg=('baseline_mean_error_deg','mean'),
        mean_penalized_event_ratio=('penalized_event_ratio','mean'),worst_penalized_event_ratio=('penalized_event_ratio','max'),
        worst_penalized_event_increase_deg=('penalized_change_deg','max'),mean_raw_event_ratio=('raw_event_ratio','mean'),
        worst_raw_event_ratio=('raw_event_ratio','max'),worst_raw_event_increase_deg=('raw_change_deg','max'),
        saturation_fraction=('saturation_fraction','mean'),events_with_domain_stop=('any_domain_stop','sum')).reset_index()
    grouped['penalized_ratio_of_means']=grouped.penalized_error_deg/grouped.baseline_penalized_error_deg
    grouped['raw_ratio_of_means']=grouped.mean_error_deg/grouped.baseline_mean_error_deg
    eventpairs=pairs.groupby(['group','run','event','model','method']).mean_error_ratio.mean().reset_index()
    pairgroups=eventpairs.groupby(['group','model','method']).agg(mean_common_horizon_event_ratio=('mean_error_ratio','mean'),
        worst_common_horizon_event_ratio=('mean_error_ratio','max')).reset_index()
    grouped=grouped.merge(pairgroups,on=['group','model','method'],how='left')
    grouped.loc[grouped.method=='baseline',['mean_common_horizon_event_ratio','worst_common_horizon_event_ratio']]=1.
    grouped.to_csv(OUT/'measured_group_summary.csv',index=False,lineterminator='\n')
    events.to_csv(OUT/'measured_event_summary.csv',index=False,lineterminator='\n')
    # The same physical state does not make a hot-switched controller bumpless:
    # its preserved PID integral and new compensation can both act on bias.
    initial=[]
    for (run,event,origin,plant),group in f.groupby(['run','event','origin','model']):
        first={}
        for method in group.method:
            path=DATA/'measured'/f'{run}_{event}_{origin:.4f}_{plant}_{method}.csv'
            SOURCES.append(path)
            row=pd.read_csv(path,nrows=1).iloc[0]
            first[method]=row
        b=first['baseline'][['gimbal_inner_deg','gimbal_outer_deg']].to_numpy(dtype=float)
        for method,row in first.items():
            command=row[['gimbal_inner_deg','gimbal_outer_deg']].to_numpy(dtype=float)
            difference=command-b
            initial.append(dict(run=run,event=event,origin=float(origin),model=plant,method=method,
                inner_delta_deg=float(difference[0]),outer_delta_deg=float(difference[1]),
                norm_delta_deg=float(np.linalg.norm(difference)),max_abs_delta_deg=float(np.max(np.abs(difference))),
                baseline_inner_deg=float(b[0]),baseline_outer_deg=float(b[1]),
                candidate_inner_deg=float(command[0]),candidate_outer_deg=float(command[1]),
                candidate_saturated=bool(row.sat_gimbal),baseline_saturated=bool(first['baseline'].sat_gimbal)))
    initial=pd.DataFrame(initial)
    initial.to_csv(OUT/'measured_initial_command_changes.csv',index=False,lineterminator='\n')
    sys.path.insert(0,str(ROOT/'tools/analysis'))
    import disturbance_attitude_model as m
    cases=[('U135','push_2',96.173),('U139','push_2',86.5097)]
    contexts={run:m.load_run(run) for run,_,_ in cases}
    traces={}
    actual={}
    for run,event,origin in cases:
        record=f[(f.run==run)&(f.event==event)&np.isclose(f.origin,origin)].iloc[0];c=contexts[run]
        mask=(c['d'].arm_s>=origin-.0001)&(c['d'].arm_s<=record.end);d=c['d'][mask];x=c['x'][mask.to_numpy()];inp=c['inputs'][mask]
        targets=np.array([m.base.euler_to_quat(*np.radians([p,y]),0.) for p,y in zip(inp.reference_pitch_deg,inp.reference_yaw_deg)])
        actual[(run,origin)]=dict(t=d.arm_s.to_numpy()-origin,
            tilt=np.degrees(np.arccos(np.clip(1-2*(x[:,7]**2+x[:,8]**2),-1,1))),
            rate=np.degrees(np.hypot(x[:,10],x[:,11])),inner=d.gimbal_inner_deg.to_numpy(),outer=d.gimbal_outer_deg.to_numpy(),
            error=np.degrees(m.pointing_error(x[:,6:10],targets)))
        SOURCES.append(Path(c['source'])/'controller.csv' if Path(c['source']).is_dir() else Path(c['source']))
        for plant in f.model.unique():
            for method in METHODS:
                path=DATA/'measured'/f'{run}_{event}_{origin:.4f}_{plant}_{method}.csv'
                traces[(run,origin,plant,method)]=read_csv(path)
    fig,axs=plt.subplots(4,2,figsize=(12,11),sharex='col')
    for col,(run,event,origin) in enumerate(cases):
        obs=actual[(run,origin)]
        for ax,key in zip(axs[:,col],('tilt','rate','inner','outer')):ax.plot(obs['t'],obs[key],color='black',lw=2,label='Measured')
        for method in OVERLAY_METHODS:
            index=METHODS.index(method);label=LABELS[index];color=COLORS[index]
            tr=traces[(run,origin,'baseline',method)]
            vals=[tr.tilt_deg,np.degrees(np.hypot(tr.wx,tr.wy)),tr.gimbal_inner_deg,tr.gimbal_outer_deg]
            for ax,y in zip(axs[:,col],vals):ax.plot(tr.arm_s-origin,y,color=color,lw=1.25,ls='--' if method=='baseline' else '-',label=label)
        axs[0,col].set_title(f'{run} push2 | M0 | ARM {origin:.4f}s + t')
        for ax,label in zip(axs[:,col],('Body tilt (deg)','Lateral rate (deg/s)','Inner COMMAND (deg)','Outer COMMAND (deg)')):ax.set_ylabel(label);ax.grid(alpha=.2)
        axs[-1,col].set_xlabel('Seconds after measured origin')
    axs[0,0].legend(fontsize=7,ncol=2);fig.suptitle('Measured responses versus selected conditional controllers',fontsize=14)
    save(fig,'measured_m0_response.png','M0 is the original model plus fixed U139 moment bias. Four preselected methods are shown; all seven are in summary tables.\nFuture measured attitude is not fed back. Prescribed thrust/reference are shared; ring commands are not measured ring motion.')
    families=['baseline','bias_xy','scale_bias_xy']
    fig,axs=plt.subplots(3,2,figsize=(12,10),sharex='col')
    for row,plant in enumerate(families):
        for col,(run,event,origin) in enumerate(cases):
            ax=axs[row,col];obs=actual[(run,origin)];ax.plot(obs['t'],obs['error'],c='black',lw=2,label='Measured / reference proxy')
            for method in OVERLAY_METHODS:
                index=METHODS.index(method);label=LABELS[index];color=COLORS[index]
                tr=traces[(run,origin,plant,method)];ax.plot(tr.arm_s-origin,tr.target_pointing_error_deg,c=color,lw=1.3,ls='--' if method=='baseline' else '-',label=label)
            ax.set_title(f'{run} push2 | {plant}');ax.set_ylabel('Target pointing error (deg)');ax.grid(alpha=.2)
            if row==2:ax.set_xlabel('Seconds after measured origin')
    axs[0,0].legend(fontsize=7,ncol=2);fig.suptitle('Model sensitivity: improvements and reversals remain visible',fontsize=14)
    save(fig,'measured_model_sensitivity.png','The fitted model failed independent-event validation. These three families are hypotheses, not a calibrated probability distribution. A terminated curve is a failure, not successful convergence.')
    return dict(branches=len(f),event_groups=records(grouped),
        failures_by_model_method=records(f.groupby(['model','method']).failed.agg(['sum','count']).reset_index()),
        paired_earlier_failures=records(pairs.groupby(['model','method']).earlier_failure.agg(['sum','count']).reset_index()),
        aggregation='Average correlated origins within each event first, then equal event weight within group/model. Do not pool different physical model hypotheses into one best-method claim.',
        ratio_interpretation='Ratio of aggregate mean errors and mean of per-event ratios are separate columns; they can disagree when event error scales differ. Worst events are retained. Raw short-horizon error is not a substitute for penalized full-horizon score or domain-failure status. Common-horizon event ratios use the separate paired CSV.',
        overlay_methods=OVERLAY_METHODS,table_methods=METHODS,
        runtime='Controller-update timing is not recorded for measured branches; timing comparisons use synthetic benchmark measurements only.',
        initial_command_changes=records(initial.groupby(['model','method']).agg(cases=('origin','size'),
            mean_norm_delta_deg=('norm_delta_deg','mean'),maximum_norm_delta_deg=('norm_delta_deg','max'),
            maximum_abs_component_delta_deg=('max_abs_delta_deg','max')).reset_index()),
        initialization='Instant controller switch at measured origin. Historical PID/filter/I memory is retained and observer uses past prefix. Added residual compensation can overlap learned PID bias, so bumpless transfer is not guaranteed. Synthetic tasks instead start all methods cold.',
        model_warning='Fitted model failed independent acceptance; prescribed reference/thrust and uncertain hand-release times limit causal controller rankings.')


def learning():
    path=DATA/'learning/representation.json'
    if not path.exists():return dict(available=False,reason='No representation artifact yet; no learning curve invented.')
    data=read_json(path);history=data.get('meta_history',[])
    if not history:return dict(available=False,reason='Representation artifact has no meta_history.')
    h=pd.DataFrame(history)
    if not {'iteration','query_mse_rad2_s4','best_query_mse_rad2_s4'}.issubset(h.columns):
        return dict(available=False,reason='Unknown training-curve schema',columns=h.columns.tolist())
    diagnostic_path=DATA/'learning/heldout_prediction.json'
    diagnostic=read_json(diagnostic_path) if diagnostic_path.exists() else None
    fig,axes=plt.subplots(1,2 if diagnostic else 1,figsize=(13,5.6) if diagnostic else (10,5.5),squeeze=False)
    ax=axes[0,0]
    ax.plot(h.iteration,h.query_mse_rad2_s4,color='#2878b5',label='Training-task query loss')
    ax.plot(h.iteration,h.best_query_mse_rad2_s4,color='#ce8618',ls='--',label='Best training-task query loss')
    ax.set_xlabel('Meta-training iteration');ax.set_ylabel('Query MSE (rad²/s⁴)');ax.grid(alpha=.2);ax.legend()
    ax.set_title('Optimized training-task query loss')
    if diagnostic:
        names=['normalized_linear','initial_random_features','learned_features']
        means=[diagnostic['equal_task_mean_query_mse_rad2_s4'][name] for name in names]
        right=axes[0,1];right.bar(['Linear','Initial random','Learned'],means,color=['#7878ab','#ce8618','#a64c9b'])
        for i,value in enumerate(means):right.text(i,value+.015,f'{value:.3f}',ha='center')
        right.set_ylim(0,max(means)*1.17);right.set_ylabel('Query MSE (rad²/s⁴)');right.grid(axis='y',alpha=.2)
        right.set_title(f"Heldout proxy prediction: {diagnostic['tasks_count']} tasks\n{diagnostic['complete_baseline_tasks']} complete; {diagnostic['tasks_count']-diagnostic['complete_baseline_tasks']} baseline-censored")
    fig.suptitle('Representation learning objective and a separate prediction diagnostic',fontsize=13)
    save(fig,'training_query_curve.png','Per-task support first 60% fits the ridge head; query last 40% scores it. Left query loss is optimized during training.\nRight uses a frozen encoder on heldout tasks, but predicts a sensor residual proxy, not true torque or closed-loop flight performance.')
    result=dict(available=True,iterations=len(h),initial_query_mse=float(data.get('initial_query_mse_rad2_s4',h.query_mse_rad2_s4.iloc[0])),
        final_query_mse=float(data.get('final_query_mse_rad2_s4',h.query_mse_rad2_s4.iloc[-1])),best_query_mse=float(h.best_query_mse_rad2_s4.iloc[-1]),
        qualification='Meta-training objective on training tasks, not heldout performance.',source=str(path.relative_to(ROOT)).replace('\\','/'))
    if diagnostic:
        result['heldout_proxy_prediction']={k:diagnostic[k] for k in ('scope','split','adaptation','equal_task_mean_query_mse_rad2_s4',
            'learned_relative_reduction_vs_linear','learned_relative_reduction_vs_random','complete_baseline_tasks','tasks_count')}
        result['heldout_proxy_prediction']['source']=str(diagnostic_path.relative_to(ROOT)).replace('\\','/')
    return result


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    required=[DATA/'synthetic/metrics.csv',DATA/'measured/metrics.csv',DATA/'measured/pairs.csv']
    missing=[str(p.relative_to(ROOT)) for p in required if not p.exists()]
    if missing:raise SystemExit('Waiting for benchmark data: '+', '.join(missing))
    summary=dict(synthetic=synthetic(),measured=measured(),learning=learning(),
        exclusions='No position/height outcome is scored. These plots perform no fitting, parameter selection or production change.',
        timing='Runtime measured on Windows laptop; Raspberry Pi runtime/real-time behavior unverified.')
    unique=sorted(set(SOURCES+[Path(__file__)]),key=str)
    summary['source_sha256']={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in unique if p.is_file()}
    summary['output_sha256']={p.name:sha(p) for p in sorted(OUT.glob('*.png'))}
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    print('Wrote',len(summary['output_sha256']),'figures to',OUT,flush=True)


def innovation_ablation():
    """Additional post-hoc figure only; never rewrites the original five plots."""
    folder=DATA/'innovation_ablation'
    paths=[DATA/'synthetic/metrics.csv',DATA/'measured/metrics.csv',folder/'synthetic_metrics.csv',folder/'measured_metrics.csv',folder/'protocol.json']
    missing=[str(p.relative_to(ROOT)) for p in paths if not p.exists()]
    if missing:raise SystemExit('Waiting for post-hoc ablation data: '+', '.join(missing))
    original_summary_path=OUT/'summary.json'
    original_summary=read_json(original_summary_path)
    preserved={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in [original_summary_path,*[OUT/n for n in original_summary['output_sha256']]]}
    names=['baseline','sensorless_indi','learned_indi','linear_indi']
    labels=['Current PID','Sensorless INDI','Learned + INDI','Linear + INDI']
    colors=['#2878b5','#268c64','#db4d3c','#8b673c']
    synthetic_original=read_csv(paths[0]);measured_original=read_csv(paths[1])
    synthetic_new=read_csv(paths[2]);measured_new=read_csv(paths[3]);definition=read_json(paths[4])
    sf=pd.concat([synthetic_original[synthetic_original.method.isin(names)],synthetic_new],ignore_index=True)
    mf=pd.concat([measured_original[measured_original.method.isin(names)],measured_new],ignore_index=True)
    assert len(sf)==26*4 and len(mf)==9*3*4
    sf['failed']=sf.stop_reason.ne('window_end');mf['failed']=mf.stop_reason.ne('window_end')
    synthetic_summary=sf.groupby(['split','method']).agg(tasks=('task_id','size'),failures=('failed','sum'),
        penalized_error_deg=('penalized_mean_error_deg','mean'),raw_error_deg=('mean_error_deg','mean'),
        saturation_fraction=('saturation_fraction','mean'),worst_task_error_deg=('penalized_mean_error_deg','max')).reset_index()
    domains=sf.groupby(['group','method']).agg(tasks=('task_id','size'),failures=('failed','sum'),
        penalized_error_deg=('penalized_mean_error_deg','mean'),saturation_fraction=('saturation_fraction','mean')).reset_index()
    events=mf.groupby(['group','run','event','model','method']).agg(
        penalized_error_deg=('penalized_mean_error_deg','mean'),raw_error_deg=('mean_error_deg','mean'),
        saturation_fraction=('saturation_fraction','mean'),any_domain_stop=('failed','max'),origins=('origin','size')).reset_index()
    ms=events.groupby(['group','model','method']).agg(events=('event','size'),events_with_stop=('any_domain_stop','sum'),
        penalized_error_deg=('penalized_error_deg','mean'),raw_error_deg=('raw_error_deg','mean'),
        saturation_fraction=('saturation_fraction','mean'),worst_event_error_deg=('penalized_error_deg','max')).reset_index()
    def baseline_ratios(frame,keys):
        b=frame[frame.method=='baseline'][keys+['penalized_error_deg']].rename(columns={'penalized_error_deg':'baseline_penalized_error_deg'})
        result=frame.merge(b,on=keys,validate='many_to_one')
        result['penalized_change_deg']=result.penalized_error_deg-result.baseline_penalized_error_deg
        result['penalized_ratio_of_means']=result.penalized_error_deg/result.baseline_penalized_error_deg
        return result
    synthetic_summary=baseline_ratios(synthetic_summary,['split']);ms=baseline_ratios(ms,['group','model'])
    synthetic_summary.to_csv(folder/'synthetic_comparison.csv',index=False,lineterminator='\n')
    ms.to_csv(folder/'measured_comparison.csv',index=False,lineterminator='\n')
    fig,axs=plt.subplots(1,3,figsize=(15,6))
    def panel(ax,frame,column,order,title,counts,failures):
        xpos=np.arange(len(order));width=.19
        for k,(name,label,color) in enumerate(zip(names,labels,colors)):
            rows=frame[frame.method==name].set_index(column).reindex(order)
            bars=ax.bar(xpos+(k-1.5)*width,rows.penalized_error_deg,width=width,color=color,label=label)
            for bar,(_,row) in zip(bars,rows.iterrows()):
                ax.text(bar.get_x()+bar.get_width()/2,bar.get_height()+.04,
                    f"{int(row[failures])}/{int(row[counts])}",ha='center',va='bottom',rotation=90,fontsize=7)
        ax.set_xticks(xpos,['Ordinary\n24 tasks','Strong\n2 tasks'] if column=='split' else ['M0','M1 bias','M2 scale+bias'])
        ax.set_title(title);ax.set_ylabel('Penalized pointing error (deg)');ax.grid(axis='y',alpha=.2)
        ax.set_ylim(0,float(frame.penalized_error_deg.max())*1.19+.3)
    panel(axs[0],synthetic_summary,'split',['heldout','stress'],'Synthetic tasks | labels=failures/tasks','tasks','failures')
    panel(axs[1],ms[ms.group=='primary'],'model',['baseline','bias_xy','scale_bias_xy'],'Measured primary | labels=failed events/events','events','events_with_stop')
    panel(axs[2],ms[ms.group=='early_sensitivity'],'model',['baseline','bias_xy','scale_bias_xy'],'Measured early | correlated origins averaged','events','events_with_stop')
    handles,legendlabels=axs[0].get_legend_handles_labels()
    fig.legend(handles,legendlabels,loc='upper center',bbox_to_anchor=(.5,.935),ncol=4,fontsize=9)
    fig.suptitle('POST HOC structural ablation | no encoder or gain refit',fontsize=15,y=.995)
    fig.text(.5,.016,'Linear + INDI preserves the learned hybrid architecture, head adaptation and2Hz innovation; only the nonlinear learned feature map is replaced.\nOriginal seven-method outputs stay frozen. Measured cases switch controllers with retained PID memory; synthetic tasks start cold. Models are not flight-validated.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.065,1,.89));figure=folder/'structural_ablation_comparison.png';fig.savefig(figure,dpi=160,bbox_inches='tight');plt.close(fig)
    after={name:sha(ROOT/name) for name in preserved};assert preserved==after
    snapshot=folder/'plots_before_ablation.py'
    if snapshot.exists():assert sha(snapshot)==original_summary['source_sha256']['studies/attitude_learning/plots.py']
    summary=dict(status='POST HOC structural ablation; not preregistered validation. No encoder/gain refit or parameter search.',
        definition=definition,methods=names,new_branches=dict(synthetic=len(synthetic_new),measured=len(measured_new)),
        synthetic=records(synthetic_summary),synthetic_domains=records(domains),measured=records(ms),
        aggregation='Synthetic task-level equal means, ordinary and strong separate. Measured correlated origins averaged inside event before equal event weighting; model families remain separate.',
        failures='Penalized full-horizon score and failures are both shown. Raw short-horizon scores are not used to call early termination an improvement.',
        limitations='Post-hoc structural comparison can identify this prototype dependence, not establish a generic learned/linear superiority. Hot-switch compensation and inherited PID bias can overlap. Model acceptance failed; no deployment claim.',
        original_plot_artifacts_preserved_sha256=preserved,
        original_plot_execution_source_snapshot_sha256=sha(snapshot) if snapshot.exists() else None,
        source_sha256={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in [*paths,Path(__file__)]},
        output_sha256={p.name:sha(p) for p in [figure,folder/'synthetic_comparison.csv',folder/'measured_comparison.csv']})
    (folder/'comparison_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    print('Post-hoc comparison written; original five figures and summary unchanged.',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--innovation-ablation',action='store_true',help='Only the additional post-hoc structural comparison')
    args=parser.parse_args()
    if args.innovation_ablation:innovation_ablation()
    else:main()
