"""Frozen100-combination attitude gain study using recorded disturbance origins.

Only this study's output directory is written. Vehicle software is imported but
never changed; no ROS, hardware commands, settings edits, or deployment occur.
"""
from __future__ import annotations

import argparse
import copy
from dataclasses import replace
import hashlib
import itertools
import json
from pathlib import Path
import sys
import time

import numpy as np
import pandas as pd

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'out/attitude_learning/gain_sweep'
CONFIG=Path(__file__).with_name('sweep_config.json')
sys.path.insert(0,str(ROOT/'tools/analysis'))
import disturbance_attitude_control as control
import disturbance_attitude_model as model


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_json(name,value):
    p=OUT/name
    if not p.resolve().is_relative_to(OUT.resolve()):raise ValueError(p)
    for parent in (p,*p.parents):
        if parent==ROOT:break
        if parent.is_symlink() or (hasattr(parent,'is_junction') and parent.is_junction()):raise ValueError(parent)
    p.parent.mkdir(parents=True,exist_ok=True)
    p.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')


def profile_id(angle_p,rate_p,rate_i):
    def tag(v):return f'{v:g}'.replace('.','p')
    return f'ap{tag(angle_p)}_rp{tag(rate_p)}_ri{tag(rate_i)}'


def configure_gain(attitude,angle_p,rate_p,rate_i,integral_cap=3.0):
    """Switch copied current/verified historical attitude instance bumplessly.

    Positive Ki preserves learned acceleration contribution. Ki0 is explicitly a
    bias-removal intervention, not an equivalent warmstarted no-I controller.
    """
    before=[float(pid.ki*pid.integral) for pid in (attitude.pid_pitch_rate,attitude.pid_yaw_rate)]
    historical_limits=list(attitude.integral_limit_rad_s2)
    # Reuses the source-hash check for the historical Python-package alias and
    # retains every dynamic state, including existing signed anti-windup memory.
    attitude=control.configure_attitude(attitude,'current_fast_plus_reference')
    attitude.gains=replace(attitude.gains,kp_angle=float(angle_p),kp_rate=float(rate_p),
        ki_rate=float(rate_i),i_accel_limit=float(integral_cap))
    attitude.integral_limit_rad_s2=(float(integral_cap),)*2
    for pid in (attitude.pid_pitch_angle,attitude.pid_yaw_angle):pid.kp=float(angle_p)
    for pid,contribution in zip((attitude.pid_pitch_rate,attitude.pid_yaw_rate),before):
        pid.kp=float(rate_p);pid.ki=float(rate_i)
        pid.i_limit=float(integral_cap)/abs(pid.ki) if pid.ki else 0.
        pid.integral=float(np.clip(contribution,-integral_cap,integral_cap))/pid.ki if pid.ki else 0.
    after=[float(pid.ki*pid.integral) for pid in (attitude.pid_pitch_rate,attitude.pid_yaw_rate)]
    attitude._gain_sweep_switch=dict(integral_before=before,integral_after=after,
        integral_change=[b-a for a,b in zip(before,after)],historical_caps=historical_limits,
        target_cap=integral_cap,zero_i_bias_removal=bool(rate_i==0),
        filter_and_allocator_memory='preserved')
    return attitude


def profiles(config):
    return [dict(candidate=profile_id(ap,rp,ri),angle_p=ap,rate_p=rp,rate_i=ri,
        zero_i_bias_removal=bool(ri==0)) for ap,rp,ri in itertools.product(
        config['grid']['angle_p'],config['grid']['rate_p'],config['grid']['rate_i'])]


def source_paths(config):
    return [Path(__file__),CONFIG,Path(control.__file__),Path(model.__file__),
        ROOT/config['jobs_source'],ROOT/config['models_source'],ROOT/config['model_validation_source'],
        ROOT/'out/u135_review/events/initial_conditions.json',ROOT/'out/u139_model_review/events/initial_conditions.json',
        ROOT/'logs/pi/20261106_102406_station_fast_plus_20261106_192630/controller.csv',
        ROOT/'logs/pi/20261106_113825_station_fast_plus_20261106_204601/controller.csv']


def freeze_protocol(config):
    protocol=dict(config=config,sources={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in source_paths(config)})
    p=OUT/'frozen_protocol.json'
    if p.exists() and json.loads(p.read_text())!=protocol:
        raise RuntimeError('Frozen study protocol/source changed; no silent reuse or heldout retuning allowed')
    write_json('frozen_protocol.json',protocol)


def run_case(context,job,plant,profile,stage):
    switches=[]
    def transform(att):
        if profile['candidate']=='historical_flown':
            switches.append(dict(historical_caps=list(att.integral_limit_rad_s2),unchanged=True))
            return att
        att=configure_gain(att,profile['angle_p'],profile['rate_p'],profile['rate_i'])
        switches.append(copy.deepcopy(att._gain_sweep_switch))
        return att
    tr=model.forecast(context,job['origin'],job['end'],plant,controller_transform=transform)
    label=dict(**job,**profile,model=plant.name,stage=stage)
    stats=control.metrics(tr)
    name=f"{stage}/{job['job_id']}_{plant.name}_{profile['candidate']}"
    (OUT/stage).mkdir(exist_ok=True)
    tr.to_csv(OUT/f'{name}.csv',index=False,lineterminator='\n')
    write_json(f'{name}.json',dict(**label,**stats,initial_switch=switches[0]))
    return dict(**label,**stats,trace_path=f'{name}.csv')


def baseline_id(config):
    b=config['baseline'];return profile_id(b['angle_p'],b['rate_p'],b['rate_i'])


def pair_metrics(rows,config):
    f=pd.DataFrame(rows);base=baseline_id(config)
    pairs=[]
    for _,r in f.iterrows():
        if r.candidate in (base,'historical_flown'):continue
        b=f[(f.job_id==r.job_id)&(f.model==r.model)&(f.candidate==base)].iloc[0]
        end=min(r.duration_s,b.duration_s)
        cm,bm=r.to_dict(),b.to_dict()
        if abs(r.duration_s-b.duration_s)>1e-8:
            a=pd.read_csv(OUT/r.trace_path);z=pd.read_csv(OUT/b.trace_path)
            cut=min(a.arm_s.iloc[-1],z.arm_s.iloc[-1])
            cm=control.metrics(a[a.arm_s<=cut]);bm=control.metrics(z[z.arm_s<=cut])
        pairs.append(dict(**{k:r[k] for k in ('job_id','run','event','category','origin','model','candidate','stage')},
            candidate_duration_s=r.duration_s,baseline_duration_s=b.duration_s,common_duration_s=end,
            candidate_stop_reason=r.stop_reason,baseline_stop_reason=b.stop_reason,
            extra_or_earlier_stop=bool(r.stop_reason!='window_end' and (b.stop_reason=='window_end' or r.duration_s+config['material_improvement']['earlier_domain_stop_tolerance_s']<b.duration_s)),
            mean_error_ratio=cm['mean_pointing_error_deg']/max(bm['mean_pointing_error_deg'],1e-9),
            candidate_mean_error_deg=cm['mean_pointing_error_deg'],baseline_mean_error_deg=bm['mean_pointing_error_deg'],
            error_change_deg=cm['mean_pointing_error_deg']-bm['mean_pointing_error_deg'],
            peak_rate_ratio=cm['peak_lateral_rate_dps']/max(bm['peak_lateral_rate_dps'],1e-9),
            peak_rate_change_dps=cm['peak_lateral_rate_dps']-bm['peak_lateral_rate_dps'],
            rebound_change_deg=cm['opposite_side_projected_error_deg']-bm['opposite_side_projected_error_deg'],
            saturation_change_s=cm['gimbal_saturation_s']-bm['gimbal_saturation_s'],
            late_rate_rms_change_dps=cm['late_lateral_rate_rms_dps']-bm['late_lateral_rate_rms_dps']))
    return pd.DataFrame(pairs)


def select_training(rows,config):
    f=pd.DataFrame(rows);pairs=pair_metrics(rows,config);base=baseline_id(config);rank=[]
    for profile in profiles(config):
        name=profile['candidate'];r=f[f.candidate==name]
        if name==base:
            meanratio=peakratio=1.;earlyratio=1.;absolute=0.
        else:
            p=pairs[pairs.candidate==name]
            meanratio=float(p.groupby(['run','event']).mean_error_ratio.mean().mean())
            peakratio=float(p.groupby(['run','event']).peak_rate_ratio.mean().mean())
            earlyratio=float(p[p.category=='training_early'].mean_error_ratio.max())
            absolute=float(-p.groupby(['run','event']).error_change_deg.mean().mean())
        complete=bool(r.stop_reason.eq('window_end').all())
        b=config['baseline']
        distance=sum(((profile[k]-b[k])/b[k])**2 for k in ('angle_p','rate_p','rate_i'))
        eligible=bool(profile['rate_i']>0 and complete and earlyratio<=config['selection']['early_case_max_error_ratio'] and name!=base)
        rank.append(dict(**profile,normalized_error=meanratio,peak_rate_ratio=peakratio,early_worst_ratio=earlyratio,
            mean_error_reduction_deg=absolute,complete_training_windows=complete,eligible=eligible,gain_departure=distance))
    rank=pd.DataFrame(rank).sort_values(['normalized_error','peak_rate_ratio','gain_departure','candidate'])
    rank.to_csv(OUT/'training_rank.csv',index=False,lineterminator='\n')
    selected=rank[rank.eligible].head(config['selection']['maximum_shortlist']).candidate.tolist()
    receipt=dict(baseline=base,shortlist=selected,training_only=True,zero_i_excluded=True,
        training_rows=len(f),training_metrics_sha256=sha(OUT/'training_metrics.csv'),
        config_sha256=sha(CONFIG),ranking_sha256=sha(OUT/'training_rank.csv'),
        selection_rule=config['selection'],heldout_not_run_before_freeze=True)
    dest=OUT/'selection.json'
    if dest.exists() and json.loads(dest.read_text())!=receipt:raise RuntimeError('Refusing to change frozen training-only shortlist')
    write_json('selection.json',receipt)
    return receipt,pairs


def assess_heldout(rows,selection,config):
    pairs=pair_metrics(rows,config);rules=config['material_improvement'];records=[]
    for name in selection['shortlist']:
        for plant in config['heldout']['models']:
            p=pairs[(pairs.candidate==name)&(pairs.model==plant)]
            primary=p[p.category=='heldout_primary']
            candidate=float(primary.groupby(['run','event']).candidate_mean_error_deg.mean().mean())
            baseline=float(primary.groupby(['run','event']).baseline_mean_error_deg.mean().mean())
            relative=1.-candidate/baseline;absolute=baseline-candidate
            early=p[p.category=='heldout_early_sensitivity']
            early_worst=float(early.mean_error_ratio.max())
            stops=int(p.extra_or_earlier_stop.sum())
            eligible=bool(relative>=rules['primary_mean_relative_reduction_at_least'] and absolute>=rules['primary_mean_absolute_reduction_deg_at_least']
                and early_worst<=rules['every_early_origin_error_ratio_at_most'] and stops<=rules['extra_domain_stops_allowed'])
            records.append(dict(candidate=name,model=plant,primary_baseline_error_deg=baseline,primary_candidate_error_deg=candidate,
                primary_relative_reduction=relative,primary_absolute_reduction_deg=absolute,early_worst_error_ratio=early_worst,
                extra_or_earlier_stops=stops,model_material_gate_pass=eligible,
                primary_mean_rate_ratio=float(primary.peak_rate_ratio.mean()),
                early_worst_rebound_increase_deg=float(early.rebound_change_deg.max())))
    f=pd.DataFrame(records)
    robust={name:bool(g.model_material_gate_pass.all()) for name,g in f.groupby('candidate')}
    return f,pairs,robust


def plot_results(config,selection,contexts,rows):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rank=pd.read_csv(OUT/'training_rank.csv');base=baseline_id(config)
    fig,axs=plt.subplots(2,2,figsize=(11,8),sharex=True,sharey=True)
    for ax,ki in zip(axs.flat,config['grid']['rate_i']):
        g=rank[rank.rate_i==ki].pivot(index='angle_p',columns='rate_p',values='normalized_error')
        im=ax.imshow((g.to_numpy()-1)*100,origin='lower',cmap='RdYlBu_r',vmin=-40,vmax=70,aspect='auto')
        ax.set_xticks(range(len(g.columns)),[f'{v:g}' for v in g.columns]);ax.set_yticks(range(len(g.index)),[f'{v:g}' for v in g.index])
        ax.set_title(f'Rate I {ki:g}'+(' | bias removed; ineligible' if ki==0 else ''))
        ax.set_xlabel('Rate P');ax.set_ylabel('Angle P')
        for y,ap in enumerate(g.index):
            for x,rp in enumerate(g.columns):
                name=profile_id(ap,rp,ki)
                ax.text(x,y,f'{100*(g.loc[ap,rp]-1):+.0f}%',ha='center',va='center',fontsize=8,
                    fontweight='bold' if name in selection['shortlist'] else 'normal')
                if name in selection['shortlist']:ax.scatter(x,y,s=600,marker='s',facecolors='none',edgecolors='black',linewidths=1.3)
    fig.colorbar(im,ax=axs.ravel().tolist(),label='Mean per-case error ratio change (%)',shrink=.75)
    fig.suptitle('Training only:100 gain combinations | outlined=frozen shortlist')
    fig.savefig(OUT/'training_heatmaps.png',dpi=160,bbox_inches='tight');plt.close(fig)
    fig,ax=plt.subplots(figsize=(9,6))
    for ki in config['grid']['rate_i']:
        g=rank[rank.rate_i==ki]
        ax.scatter(g.normalized_error,g.peak_rate_ratio,label=f'I={ki:g}'+(' bias removal' if ki==0 else ''),marker='x' if ki==0 else 'o',alpha=.7)
    for _,r in rank[rank.candidate.isin(selection['shortlist'])].iterrows():
        ax.annotate(r.candidate,(r.normalized_error,r.peak_rate_ratio),fontsize=7,xytext=(5,5),textcoords='offset points')
    ax.scatter([1],[1],marker='*',s=180,c='black',label='Current baseline');ax.axvline(1,c='gray',lw=.7);ax.axhline(1,c='gray',lw=.7)
    ax.set_xlabel('Training mean normalized pointing error');ax.set_ylabel('Training mean peak lateral-rate ratio');ax.grid(alpha=.2);ax.legend(fontsize=8)
    ax.set_title('Error/rate tradeoff; this training plot is not heldout proof')
    fig.tight_layout();fig.savefig(OUT/'training_pareto.png',dpi=160);plt.close(fig)
    if not rows:return
    f=pd.DataFrame(rows);best=selection['shortlist'][0]
    cases=[('U135','push_2',96.173),('U139','push_2',86.5097)]
    fig,axs=plt.subplots(4,2,figsize=(12,11),sharex='col')
    colors={'baseline':'#2573b8','bias_xy':'#ba7418','scale_bias_xy':'#ac3c7b'}
    for col,(run,event,origin) in enumerate(cases):
        job=f[(f.run==run)&(f.event==event)&np.isclose(f.origin,origin)].iloc[0];c=contexts[run]
        mask=(c['d'].arm_s>=origin-.0001)&(c['d'].arm_s<=job.end);d=c['d'][mask];x=c['x'][mask.to_numpy()]
        vals=[np.degrees(np.arccos(np.clip(1-2*(x[:,7]**2+x[:,8]**2),-1,1))),np.degrees(np.hypot(x[:,10],x[:,11])),d.gimbal_inner_deg,d.gimbal_outer_deg]
        for ax,y in zip(axs[:,col],vals):ax.plot(d.arm_s-origin,y,c='black',lw=2,label='Measured')
        for plant,color in colors.items():
            for name,style in ((base,'--'),(best,'-')):
                record=f[(f.job_id==job.job_id)&(f.model==plant)&(f.candidate==name)].iloc[0]
                tr=pd.read_csv(OUT/record.trace_path)
                vals=[tr.tilt_deg,np.degrees(np.hypot(tr.wx,tr.wy)),tr.gimbal_inner_deg,tr.gimbal_outer_deg]
                for ax,y in zip(axs[:,col],vals):ax.plot(tr.arm_s-origin,y,color=color,ls=style,lw=1,label=f'{plant} '+('baseline' if name==base else 'train best'))
        axs[0,col].set_title(f'{run} push2 | origin {origin:.4f}s')
        for ax,label in zip(axs[:,col],('Body tilt (deg)','Lateral rate (deg/s)','Inner COMMAND (deg)','Outer COMMAND (deg)')):ax.set_ylabel(label);ax.grid(alpha=.2)
        axs[-1,col].set_xlabel('Seconds after measured origin')
    axs[0,0].legend(fontsize=6.8,ncol=2);fig.suptitle(f'Actual responses vs current baseline / train-ranked {best}')
    fig.text(.5,.01,'Recorded thrust/reference; no future actual attitude feedback. Model disagreement is uncertainty, not a validated confidence band.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.03,1,.97));fig.savefig(OUT/'heldout_actual_response.png',dpi=160);plt.close(fig)


def main():
    start=time.perf_counter();config=json.loads(CONFIG.read_text());OUT.mkdir(parents=True,exist_ok=True)
    freeze_protocol(config)
    protected=json.loads((ROOT/'out/u139_cap_review/production_unchanged_snapshot.json').read_text())
    before={name:sha(ROOT/name) for name in protected}
    sources_before={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in source_paths(config)}
    jobs=json.loads((ROOT/config['jobs_source']).read_text())['jobs'];grid=profiles(config)
    train=[j for j in jobs if j['category'] in config['training']['categories']]
    heldout=[j for j in jobs if j['category'] in config['heldout']['categories']]
    contexts={run:model.load_run(run) for run in ('U135','U139')}
    for run,c in contexts.items():model.prepare_run(c,[j['origin'] for j in jobs if j['run']==run])
    warm_done=time.perf_counter()
    plant=model.baseline_model();training=[]
    for job in train:
        for k,profile in enumerate(grid):
            training.append(run_case(contexts[job['run']],job,plant,profile,'training'))
            if (k+1)%25==0:print('Training',job['job_id'],k+1,'/100',flush=True)
        if job['run']=='U135':training.append(run_case(contexts['U135'],job,plant,dict(candidate='historical_flown',angle_p=2.25,rate_p=9.,rate_i=4.8,zero_i_bias_removal=False),'training'))
    pd.DataFrame(training).to_csv(OUT/'training_metrics.csv',index=False,lineterminator='\n')
    selection,trainpairs=select_training(training,config)
    trainpairs.to_csv(OUT/'training_pairs.csv',index=False,lineterminator='\n')
    train_done=time.perf_counter()
    print('FROZEN TRAIN-ONLY SHORTLIST',selection['shortlist'],flush=True)
    lookup={g['candidate']:g for g in grid};chosen=[lookup[selection['baseline']],*[lookup[n] for n in selection['shortlist']]]
    models=[model.AttitudeModel.from_dict(m) for m in json.loads((ROOT/config['models_source']).read_text())['models']]
    results=[]
    for job in heldout:
        for plant in models:
            for profile in chosen:results.append(run_case(contexts[job['run']],job,plant,profile,'heldout'))
            if job['run']=='U135':results.append(run_case(contexts['U135'],job,plant,dict(candidate='historical_flown',angle_p=2.25,rate_p=9.,rate_i=4.8,zero_i_bias_removal=False),'heldout'))
        print('Heldout',job['job_id'],'complete',flush=True)
    pd.DataFrame(results).to_csv(OUT/'heldout_metrics.csv',index=False,lineterminator='\n')
    assessment,hpairs,robust=assess_heldout(results,selection,config)
    assessment.to_csv(OUT/'material_assessment.csv',index=False,lineterminator='\n');hpairs.to_csv(OUT/'heldout_pairs.csv',index=False,lineterminator='\n')
    held_done=time.perf_counter();plot_results(config,selection,contexts,results)
    after={name:sha(ROOT/name) for name in protected};assert before==after
    sources_after={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in source_paths(config)};assert sources_before==sources_after
    receipt=dict(training_branches=len(training),heldout_branches=len(results),total_branches=len(training)+len(results),
        shortlist=selection['shortlist'],robust_material_gate_pass=robust,
        recommendation='No production change. '+('No candidate clears the frozen cross-model material threshold; retain current fast_plus.' if not any(robust.values()) else 'Threshold-passing candidates remain model-conditional; independent model validation failed, so deployment is not supported.'),
        model_acceptance=json.loads((ROOT/config['model_validation_source']).read_text()),
        runtime_seconds=dict(warmup=warm_done-start,training=train_done-warm_done,heldout=held_done-train_done,total=time.perf_counter()-start),
        production_sha256=after,source_sha256=sources_after,
        output_sha256={p.name:sha(p) for p in [OUT/'frozen_protocol.json',OUT/'selection.json',OUT/'training_metrics.csv',OUT/'training_rank.csv',OUT/'heldout_metrics.csv',OUT/'heldout_pairs.csv',OUT/'material_assessment.csv',OUT/'training_heatmaps.png',OUT/'training_pareto.png',OUT/'heldout_actual_response.png']})
    write_json('receipt.json',receipt)
    print(assessment.to_string(index=False),flush=True);print(receipt['recommendation'],flush=True);print('Total seconds',receipt['runtime_seconds']['total'],flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.parse_args();main()
