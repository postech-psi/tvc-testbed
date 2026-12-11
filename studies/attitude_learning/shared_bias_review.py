"""Post-hoc mechanism check: retain ongoing PID integral in one shared bias.

The preceding frozen-I study is preserved. Its response deterioration motivated
this structural correction, so this is explicitly retrospective, not a new
blind validation. No model, gain, encoder or event is selected from its outcome.
"""
from __future__ import annotations

import argparse
import json
import numpy as np
import pandas as pd
from studies.attitude_learning.compensation_review import (
    ROOT, OUT, FOLDER as V2, METHODS as V2_METHODS, MODEL_NAMES, MODEL_LABELS,
    LABELS, STATE_COLUMNS, jobs, old_path, trace_name, RecordedContext,
    observed_allocation, metrics, event_summary, first_command_delta,
    model_api, dump, sha, records)

FOLDER=V2/'shared_bias'
METHODS=tuple(m for m in V2_METHODS if m!='adaptive_tracking')
VERSIONS=('v1_additive','v2_frozen_i','v3_shared_bias')


def branch(context,job,plant,method,representation):
    from studies.attitude_learning.shared_bias import make_controller
    index=int(np.argmin(np.abs(context['d'].arm_s.to_numpy()-job['origin'])))
    start=int(np.searchsorted(context['d'].arm_s,job['origin']-3.))
    captured=[]

    def transform(attitude):
        attitude.integral_limit_rad_s2=(3.,3.)
        for pid in (attitude.pid_pitch_rate,attitude.pid_yaw_rate):
            pid.i_limit=3./abs(pid.ki) if pid.ki else 0.
        wrapper=make_controller(attitude,method,model_path=representation if
            method.startswith('learned') or method in ('adaptive_linear','linear_indi') else None)
        previous=observed_allocation(context,context['d'].iloc[max(start-1,0)])
        for i,row in enumerate(context['d'].iloc[start:index].itertuples()):
            state=context['x'][start+i]
            wrapper.set_context(thrust=float(row.thrust_N),voltage=float(row.battery_V),dt=float(row.dt_s),
                reference=tuple(np.radians([row.reconstructed_pitch_target_deg,row.reconstructed_yaw_target_deg])))
            wrapper.observe(tuple(state[6:10]),tuple(state[10:13]),float(row.dt_s),
                previous_allocation=previous,voltage=float(row.battery_V),allow_adaptation=True)
            previous=observed_allocation(context,row)
        wrapper.set_previous_allocation(previous)
        proxy=RecordedContext(wrapper,list(context['inputs'].iloc[index:].itertuples()))
        captured.append(proxy)
        return proxy

    tr=model_api.forecast(context,job['origin'],job['end'],plant,
        controller_transform=transform,mode='feedback',reference_mode='recorded')
    attrs=tr.attrs.copy();diagnostics=pd.DataFrame(captured[0].diagnostics)
    if len(diagnostics)!=len(tr):raise AssertionError('Diagnostic/controller sample mismatch')
    tr=pd.concat([tr.reset_index(drop=True),diagnostics],axis=1);tr.attrs.update(attrs)
    return tr


def read_version_trace(job,model,method,version):
    if version=='v1_additive':path=old_path(job,model,method)
    elif version=='v2_frozen_i':path=V2/'traces'/trace_name(job,model,method)
    elif version=='v3_shared_bias':path=FOLDER/'traces'/trace_name(job,model,method)
    else:raise ValueError(version)
    return pd.read_csv(path)


def build_protocol():
    v2=json.loads((V2/'protocol.json').read_text(encoding='utf-8'))
    # Every V2 trace is protected, including the excluded tracking method.
    protected={**v2['protected_sha256'],**v2['archived_trace_sha256']}
    protected.update({str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in
        [V2/'protocol.json',V2/'receipt.json',V2/'metrics.csv',
         *[V2/'traces'/trace_name(j,m,k) for j in jobs() for m in MODEL_NAMES for k in V2_METHODS]]})
    sources=[ROOT/'studies/attitude_learning/shared_bias.py',ROOT/'studies/attitude_learning/shared_bias_review.py',
        ROOT/'studies/attitude_learning/compensation.py',ROOT/'studies/attitude_learning/controllers.py',
        ROOT/'studies/attitude_learning/learning.py',ROOT/'studies/attitude_learning/compensation_review.py']
    source_hashes={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in sources}
    return dict(status='Post-hoc mechanism study after viewing V2 responses; not blind confirmation.',
        motivation='V2 fixed duplicate ownership and engagement but removed ongoing Ki error integration. Test restoring the original Ki action in one shared bias state.',
        equation='b_next = projected_and_antiwindup(b + Ki*rate_error*dt - C*(residual_now-residual_previous)); original legacy I state frozen and removed from applied moment.',
        invariant='With constant residual and matching initial memory the full controller trajectory must reproduce PID, not merely first command.',
        methods=list(METHODS),excluded_method='adaptive_tracking: its rate-error adaptation would duplicate restored Ki action; not counted as an independent method.',
        jobs=jobs(),models=list(MODEL_NAMES),corrected_branches=189,versions=list(VERSIONS),
        baseline=v2['baseline'],prefix_s=3.,bias_limit_rad_s2=3.,no_new_gain_or_encoder_fit=True,
        selection='No outcome-based method, gain, parameter or event selection. Same fixed nine origins and three hypotheses.',
        aggregation=v2['aggregation'],inputs=v2['inputs'],interpretation=v2['interpretation'],limitations=v2['limitations'],
        protected_sha256=protected,source_sha256=source_hashes)


def run():
    protocol=build_protocol()
    for path,digest in protocol['protected_sha256'].items():
        if sha(ROOT/path)!=digest:raise AssertionError(f'Changed protected input: {path}')
    if (FOLDER/'protocol.json').exists() and json.loads((FOLDER/'protocol.json').read_text(encoding='utf-8'))!=protocol:
        raise RuntimeError('Refuse to overwrite a different frozen post-hoc protocol')
    dump(FOLDER/'protocol.json',protocol)
    (FOLDER/'traces').mkdir(parents=True,exist_ok=True)
    contexts={run:model_api.load_run(run) for run in ('U135','U139')}
    for run,c in contexts.items():model_api.prepare_run(c,[j['origin'] for j in jobs() if j['run']==run])
    models=[model_api.AttitudeModel.from_dict(m) for m in json.loads(
        (ROOT/'out/disturbance_attitude_review/model/frozen_models.json').read_text(encoding='utf-8'))['models']]
    v2metrics=pd.read_csv(V2/'metrics.csv');rows=[];jumps=[];checks=[]
    for job in jobs():
        for plant in models:
            baseline=read_version_trace(job,plant.name,'baseline','v1_additive')
            for method in METHODS:
                tr=branch(contexts[job['run']],job,plant,method,OUT/'learning/representation.json')
                if not np.allclose(tr[STATE_COLUMNS].iloc[0],baseline[STATE_COLUMNS].iloc[0],rtol=0,atol=1e-14):
                    raise AssertionError('Changed measured initial state')
                if method=='baseline':
                    if len(tr)!=len(baseline):raise AssertionError('PID trace length changed')
                    error=float(np.max(np.abs(tr[baseline.columns].to_numpy()-baseline.to_numpy())))
                    checks.append(dict(**job,model=plant.name,max_trace_difference=error))
                    if error>1e-11:raise AssertionError(f'PID baseline changed: {error}')
                tr.to_csv(FOLDER/'traces'/trace_name(job,plant.name,method),index=False,lineterminator='\n')
                archived=v2metrics[(v2metrics.run==job['run'])&(v2metrics.event==job['event'])&
                    np.isclose(v2metrics.origin,job['origin'])&(v2metrics.model==plant.name)&(v2metrics.method==method)]
                for version in VERSIONS:
                    if version=='v3_shared_bias':trace,stop=tr,tr.attrs['stop_reason']
                    else:
                        trace=read_version_trace(job,plant.name,method,version)
                        match=archived[archived.version==('v1' if version=='v1_additive' else 'corrected')]
                        if len(match)!=1:raise AssertionError('Ambiguous archived branch')
                        stop=match.iloc[0].stop_reason
                    rows.append(metrics(trace,job,plant.name,method,version,stop))
                    jumps.append(dict(**job,model=plant.name,method=method,version=version,
                        first_command_delta_deg=first_command_delta(trace,baseline)))
        print(f"Shared-bias assay: {job['run']} {job['event']} origin{job['origin']:.4f}",flush=True)
    frame=pd.DataFrame(rows);grouped=event_summary(frame)
    frame.to_csv(FOLDER/'metrics.csv',index=False,lineterminator='\n')
    grouped.to_csv(FOLDER/'group_summary.csv',index=False,lineterminator='\n')
    pd.DataFrame(jumps).to_csv(FOLDER/'command_jumps.csv',index=False,lineterminator='\n')
    for path,digest in {**protocol['protected_sha256'],**protocol['source_sha256']}.items():
        if sha(ROOT/path)!=digest:raise AssertionError(f'File changed during study: {path}')
    dump(FOLDER/'receipt.json',dict(protocol_sha256=sha(FOLDER/'protocol.json'),
        new_branches=189,archived_comparator_branches=378,baseline_checks=checks,
        protected_files_unchanged=len(protocol['protected_sha256']),source_files_unchanged=len(protocol['source_sha256']),
        production_files_unchanged=71,group_summary=records(grouped),
        output_sha256={name:sha(FOLDER/name) for name in ('metrics.csv','group_summary.csv','command_jumps.csv')}))
    return frame


def plots():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    grouped=pd.read_csv(FOLDER/'group_summary.csv')
    jumps=pd.read_csv(FOLDER/'command_jumps.csv')
    colors={'v1_additive':'#bec1c8','v2_frozen_i':'#c68c64','v3_shared_bias':'#257ca5'}
    version_labels={'v1_additive':'V1: additive','v2_frozen_i':'V2: frozen I','v3_shared_bias':'V3: shared bias + Ki'}
    names=[]
    def save(fig,name,note):
        fig.text(.5,.012,note,ha='center',fontsize=8);fig.tight_layout(rect=(0,.045,1,.96))
        fig.savefig(FOLDER/name,dpi=160,bbox_inches='tight');plt.close(fig);names.append(name)
    fig,axes=plt.subplots(2,3,figsize=(19,10));x=np.arange(len(METHODS))
    for i,group in enumerate(('primary','early_sensitivity')):
        for k,model in enumerate(MODEL_NAMES):
            ax=axes[i,k];sub=grouped[(grouped.group==group)&(grouped.model==model)]
            for v,offset in zip(VERSIONS,(-.25,0.,.25)):
                vals=sub[sub.version==v].set_index('method').reindex(METHODS).penalized_error_deg
                ax.bar(x+offset,vals,width=.24,color=colors[v],label=version_labels[v])
            baseline=float(sub[(sub.version=='v3_shared_bias')&(sub.method=='baseline')].penalized_error_deg.iloc[0])
            ax.axhline(baseline,color='#111111',ls='--',lw=1.2,label=f'PID {baseline:.2f}deg')
            ax.set_xticks(x,[LABELS[m] for m in METHODS],rotation=55,ha='right',fontsize=8)
            ax.set_title(f"{'Late release' if i==0 else 'Early release'} | {MODEL_LABELS[model]}")
            ax.set_ylabel('Mean pointing error (deg)');ax.grid(axis='y',alpha=.2);ax.legend(fontsize=7)
    fig.suptitle('Post-hoc mechanism check: restore ongoing Ki inside one shared bias',fontsize=15)
    save(fig,'shared_bias_comparison.png','Same measured origins, frozen plant hypotheses and learned representation; no gain fit. Equal physical-event weight. V3 was formulated after viewing V2, not blind validation.')
    fig,axes=plt.subplots(3,3,figsize=(17,11))
    overlay=[('v1_additive','baseline','#111111','-'),('v2_frozen_i','learned_residual','#bb936d',':'),
        ('v3_shared_bias','adaptive_physical','#bc8724','-'),('v3_shared_bias','sensorless_indi','#4f7ec2','-'),
        ('v3_shared_bias','learned_residual','#b34c94','-'),('v3_shared_bias','learned_indi','#258972','-')]
    for ax,job in zip(axes.flat,jobs()):
        for version,method,color,style in overlay:
            tr=read_version_trace(job,'baseline',method,version)
            label=('PID' if method=='baseline' else ('V2 ' if version=='v2_frozen_i' else 'V3 ')+LABELS[method])
            ax.plot(tr.arm_s-job['origin'],tr.target_pointing_error_deg,color=color,linestyle=style,label=label,lw=1.4)
        ax.set_title(f"{job['run']} {job['event']} t0={job['origin']:.4f}s\n{job['group']}",fontsize=10)
        ax.set_xlabel('Time from measured origin (s)');ax.set_ylabel('Pointing error (deg)');ax.grid(alpha=.2)
    handles,labels=axes[0,0].get_legend_handles_labels()
    fig.legend(handles,labels,loc='upper center',bbox_to_anchor=(.5,1.015),ncol=3,fontsize=9)
    save(fig,'shared_bias_responses.png','All9origins under M0. Same measured initial state and historical memory; future reference/thrust/voltage prescribed. These curves are simulated alternate-controller responses.')
    fig,axes=plt.subplots(1,2,figsize=(14,5.5))
    maximum=jumps.groupby(['method','version']).first_command_delta_deg.max().unstack().reindex(METHODS)
    for version,offset in zip(VERSIONS,(-.25,0.,.25)):
        axes[0].barh(x+offset,maximum[version],height=.24,color=colors[version],label=version_labels[version])
    axes[0].set_yticks(x,[LABELS[m] for m in METHODS]);axes[0].invert_yaxis();axes[0].legend(fontsize=8)
    axes[0].set_xlabel('Worst same-state first ring-command difference from PID (deg)');axes[0].grid(axis='x',alpha=.2)
    stress=grouped[(grouped.group=='stress')&(grouped.version=='v3_shared_bias')]
    for model in MODEL_NAMES:
        vals=stress[stress.model==model].set_index('method').reindex(METHODS).penalized_error_deg
        axes[1].plot(x,vals,marker='o',label=MODEL_LABELS[model])
    axes[1].set_xticks(x,[LABELS[m] for m in METHODS],rotation=55,ha='right',fontsize=8)
    axes[1].set_ylabel('Strong-push penalized mean error (deg)');axes[1].legend(fontsize=8);axes[1].grid(alpha=.2)
    fig.suptitle('Bumpless transfer retained; strong push stays a separate stress case')
    save(fig,'shared_bias_engagement_stress.png','A zero first-command difference checks transfer only. Missing trajectory after45deg domain termination is penalized, not assumed recovered. No ground-contact prediction.')
    dump(FOLDER/'plots_receipt.json',dict(source_sha256=sha(__file__),plots_sha256={name:sha(FOLDER/name) for name in names}))
    print('Shared-bias post-hoc comparison:3plots complete',flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--plots-only',action='store_true');args=parser.parse_args()
    if not args.plots_only:run()
    plots()


if __name__=='__main__':main()
