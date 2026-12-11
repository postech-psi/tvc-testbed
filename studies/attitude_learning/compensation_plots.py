"""Read-only plots for the compensation ownership follow-up."""
from __future__ import annotations

import json
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from studies.attitude_learning.compensation_review import (
    ROOT, FOLDER, METHODS, LABELS, MODEL_NAMES, MODEL_LABELS,
    jobs, trace_name, old_path, dump, sha, records, model_api)


def save(fig,name,note):
    fig.text(.5,.012,note,ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.045,1,.96))
    fig.savefig(FOLDER/name,dpi=160,bbox_inches='tight')
    plt.close(fig)


def new_trace(job,model,method):
    return pd.read_csv(FOLDER/'traces'/trace_name(job,model,method))


def summary_plots(groups,jumps):
    fig,axes=plt.subplots(2,3,figsize=(19,10),sharex=True)
    x=np.arange(len(METHODS))
    for row,group in enumerate(('primary','early_sensitivity')):
        for col,model in enumerate(MODEL_NAMES):
            ax=axes[row,col]
            sub=groups[(groups.group==group)&(groups.model==model)]
            for version,offset,color,label in [('v1',-.18,'#b7bbc1','V1: additive'),
                    ('corrected',.18,'#207d9c','Corrected: single bias')]:
                ordered=sub[sub.version==version].set_index('method').reindex(METHODS)
                ax.bar(x+offset,ordered.penalized_error_deg,width=.35,color=color,label=label)
            baseline=float(sub[(sub.version=='corrected')&(sub.method=='baseline')].penalized_error_deg.iloc[0])
            ax.axhline(baseline,color='#111111',linewidth=1.2,linestyle='--',label=f'PID {baseline:.2f} deg')
            ax.set_title(f"{'Late release' if row==0 else 'Early release sensitivity'} | {MODEL_LABELS[model]}")
            ax.set_xticks(x,[LABELS[m] for m in METHODS],rotation=55,ha='right',fontsize=8)
            ax.set_ylabel('Mean pointing error (deg)');ax.grid(axis='y',alpha=.2)
            ax.legend(fontsize=8)
    fig.suptitle('Same measured starting states: bias ownership / engagement correction',fontsize=16)
    save(fig,'error_before_after.png','Equal weight per physical event; correlated origins averaged first. M2 is an unaccepted lower-effectiveness hypothesis. Strong push shown separately.')
    summary=jumps.groupby(['method','version']).first_command_delta_deg.max().unstack('version').reindex(METHODS)
    fig,axes=plt.subplots(1,2,figsize=(14,5.5))
    axes[0].barh(x-.18,summary.v1,height=.35,color='#b7bbc1',label='V1')
    axes[0].barh(x+.18,summary.corrected,height=.35,color='#207d9c',label='Corrected')
    axes[0].set_yticks(x,[LABELS[m] for m in METHODS]);axes[0].invert_yaxis()
    axes[0].set_xlabel('Largest first-sample ring-command difference from PID (deg)')
    axes[0].set_title('Engagement at identical state');axes[0].legend();axes[0].grid(axis='x',alpha=.2)
    for i,value in enumerate(summary.v1):axes[0].text(value+.03,i-.18,f'{value:.3f}',va='center',fontsize=8)
    axes[0].set_xlim(0,float(summary.v1.max())*1.2+.01)
    stress=groups[groups.group=='stress']
    for k,model in enumerate(MODEL_NAMES):
        a=stress[(stress.model==model)&(stress.version=='corrected')].set_index('method').reindex(METHODS)
        axes[1].plot(x,a.penalized_error_deg,marker='o',label=MODEL_LABELS[model])
    axes[1].set_xticks(x,[LABELS[m] for m in METHODS],rotation=55,ha='right',fontsize=8)
    axes[1].set_ylabel('Penalized strong-push pointing error (deg)')
    axes[1].set_title('Strong push: never average away model stops');axes[1].legend(fontsize=8);axes[1].grid(alpha=.2)
    save(fig,'engagement_and_stress.png','Command difference is versus the same-state PID output, not the previous flight sample. Domain-stop remainder is penalized at45deg; this does not simulate ground impact.')
    summary.to_csv(FOLDER/'maximum_command_jump.csv',lineterminator='\n')


def response_plot():
    contexts={run:model_api.load_run(run) for run in ('U135','U139')}
    fig,axes=plt.subplots(3,3,figsize=(17,11))
    overlay=['baseline','adaptive_tracking','adaptive_physical','learned_residual','learned_indi']
    colors=['#111111','#4285bc','#c88923','#b9488e','#239576']
    for ax,job in zip(axes.flat,jobs()):
        for method,color in zip(overlay,colors):
            tr=new_trace(job,'baseline',method)
            ax.plot(tr.arm_s-job['origin'],tr.target_pointing_error_deg,label=LABELS[method],color=color,lw=1.5)
        old=pd.read_csv(old_path(job,'baseline','learned_residual'))
        ax.plot(old.arm_s-job['origin'],old.target_pointing_error_deg,color='#b9488e',linestyle=':',lw=1.,label='Learned-basis V1')
        context=contexts[job['run']]
        d=context['d'];mask=(d.arm_s>=job['origin'])&(d.arm_s<=job['end'])
        q=context['x'][mask,6:10]
        target=np.array([model_api.base.euler_to_quat(*np.radians((r.reference_pitch_deg,r.reference_yaw_deg)),0.)
                         for r in context['inputs'][mask].itertuples()])
        error=np.degrees(model_api.pointing_error(q,target))
        ax.plot(d.arm_s[mask]-job['origin'],error,color='#777777',linestyle='--',alpha=.65,label='Recorded flight')
        ax.set_title(f"{job['run']} {job['event']} | t0={job['origin']:.4f}s\n{job['group']}",fontsize=10)
        ax.set_xlabel('Time from measured origin (s)');ax.set_ylabel('Pointing error (deg)');ax.grid(alpha=.2)
    handles,labels=axes[0,0].get_legend_handles_labels()
    fig.legend(handles,labels,loc='upper center',ncol=4,fontsize=9,bbox_to_anchor=(.5,1.015))
    save(fig,'measured_origin_responses.png','All9origins under M0; prescribed recorded thrust/reference/voltage. Actual later hand/contact forces are unknown, so measured trajectory is context, not an alternate-controller outcome.')


def engagement_detail(jumps):
    # Select the documented worst V1 jump, not the best corrected response.
    worst=jumps[(jumps.version=='v1')&(jumps.method!='baseline')].sort_values('first_command_delta_deg').iloc[-1]
    job={key:worst[key] for key in ('run','event','group','origin','end')}
    method,model=worst.method,worst.model
    corrected=new_trace(job,model,method)
    baseline=pd.read_csv(old_path(job,model,'baseline'))
    original=pd.read_csv(old_path(job,model,method))
    fig,axes=plt.subplots(2,2,figsize=(14,9))
    for axis,column in enumerate(('gimbal_inner_deg','gimbal_outer_deg')):
        ax=axes[0,axis]
        for trace,color,style,label in [(baseline,'#111111','--','PID'),(original,'#b7bbc1','-','V1'),
                (corrected,'#207d9c','-','Corrected')]:
            subset=trace[trace.arm_s<=job['origin']+.6]
            ax.plot(subset.arm_s-job['origin'],subset[column],color=color,linestyle=style,label=label)
            ax.scatter([0],[trace[column].iloc[0]],color=color,s=24)
        ax.set_title(column.replace('_',' '));ax.set_xlabel('Time after switch (s)');ax.set_ylabel('Command (deg)');ax.legend();ax.grid(alpha=.2)
        ax=axes[1,axis]
        for name,color,style,label in [('total_bias_acceleration','#207d9c','-','Single total bias'),
            ('old_integral_acceleration','#111111','--','Captured / frozen PID I'),
            ('estimated_residual_feedback_acceleration','#bd7930',':','Estimated residual (controller coords)')]:
            col=f'diag_{name}_{axis}'
            if col in corrected:
                ax.plot(corrected.arm_s-job['origin'],corrected[col],color=color,linestyle=style,label=label)
        ax.set_title(f'Lateral axis{axis+1}: only total bias enters filter')
        ax.set_xlabel('Time after switch (s)');ax.set_ylabel('Angular acceleration (rad/s²)');ax.legend(fontsize=8);ax.grid(alpha=.2)
    fig.suptitle(f"Worst archived engagement jump: {job['run']} {job['event']} t0={job['origin']:.4f}s | {LABELS[method]} | {MODEL_LABELS[model]}",fontsize=13)
    save(fig,'engagement_detail.png','First sample exactly reproduces baseline. Subsequent bias replaces oldI before the existing5Hz filter; the retained anchor preserves nominal trim already learned byI.')
    return dict(job=job,model=model,method=method,archived_jump_deg=float(worst.first_command_delta_deg))


def generate():
    groups=pd.read_csv(FOLDER/'group_summary.csv')
    jumps=pd.read_csv(FOLDER/'command_jumps.csv')
    summary_plots(groups,jumps)
    response_plot()
    selected=engagement_detail(jumps)
    dump(FOLDER/'plots_receipt.json',dict(worst_engagement_detail=selected,
        data_sha256={name:sha(FOLDER/name) for name in ('metrics.csv','group_summary.csv','command_jumps.csv')},
        source_sha256=sha(__file__),plots_sha256={name:sha(FOLDER/name) for name in (
            'error_before_after.png','engagement_and_stress.png','measured_origin_responses.png','engagement_detail.png')}))
    print('Compensation comparison:4plots complete',flush=True)


if __name__=='__main__':generate()
