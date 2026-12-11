"""Read-only final summaries and figures for the frozen parameter/MPC study.

Only writes new figures, summary.json, RESULT.md and plot_receipt.json. Existing
protocol, source code, selection, metrics and trajectory CSVs are never changed.
Run only after the final receipt exists.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

ROOT=Path(__file__).resolve().parents[3]
DEFAULT_OUT=ROOT/'out/attitude_learning/adaptive_setups/parameter_mpc'
ORDER=('pid','pid_preview','eso','constant','param_frozen','param_adaptive','param_oracle','mpc_nominal','mpc_offset')
LABELS=dict(pid='PID',pid_preview='PID + planned feedforward',eso='ESO',constant='Constant composite',
    param_frozen='Fixed physical parameters',param_adaptive='Identified parameters',
    param_oracle='Known parameters (oracle)',mpc_nominal='MPC nominal',mpc_offset='MPC + ESO')
COLORS=dict(zip(ORDER,('#262626','#999999','#0072b2','#cc79a7','#8c564b','#e69f00','#666666','#009e73','#d55e00')))
FIGURES=[
    dict(file='plots/all_method_scores.png',title='All methods and all physical cases',note='Post-freeze RMS and ratios to same-task PID; conditional offline simulations.'),
    dict(file='plots/paired_setups.png',title='Level versus motion-plus-thrust setups',note='Thrust modulation continues after calibration, so this is not an isolated excitation-history effect.'),
    dict(file='plots/identification_at_freeze.png',title='Parameter estimates at the 12 s freeze',note='Oracle values are evaluation-only; information eigenvalues are not calibrated confidence intervals.'),
    dict(file='plots/compact_final_0_excited.png',title='Case 1: compact response comparison',note='Predetermined case; original goal, response and ring commands. No pulse preview.'),
    dict(file='plots/responses_final_0_excited.png',title='Case 1: all selected methods',note='All selected controller families, including the explicitly labeled parameter oracle.'),
    dict(file='plots/responses_final_2_excited.png',title='Case 3: all selected methods',note='Predetermined case with changed actuator delay; no final-data tuning.'),
    dict(file='plots/mpc_failures_and_timing.png',title='MPC failures and offline computation',note='Fallback counts remain visible. Laptop timing does not demonstrate Raspberry Pi feasibility.'),
]


def read(path):return json.loads(Path(path).read_text(encoding='utf-8'))
def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,text):Path(path).write_text(text,encoding='utf-8',newline='\n')
def dump(path,data):write(path,json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def method_key(method):return next((k for k in ORDER if method==k or method.startswith(k+'_r')),method)
def label(method):return LABELS.get(method_key(method),method)
def color(method):return COLORS.get(method_key(method),'#333333')
def linestyle(method):return '--' if method_key(method) in ('param_oracle','pid_preview') else '-'
def array(value):
    if isinstance(value,str):return np.asarray(json.loads(value),dtype=float)
    return np.asarray(value,dtype=float)


def checked_inputs(out):
    receipt_path=out/'receipt.json'
    if not receipt_path.exists():raise RuntimeError('Final receipt is required; do not inspect an unfinished final run')
    receipt=read(receipt_path);protocol=read(out/'protocol.json');selection=read(out/'selection.json')
    for key,name in (('protocol_sha256','protocol.json'),('selection_sha256','selection.json')):
        if receipt[key]!=digest(out/name):raise RuntimeError(f'Receipt mismatch: {name}')
    if selection['metrics_sha256']!=digest(out/'development/metrics.csv'):raise RuntimeError('Development selection mismatch')
    for name,expected in {**protocol['source_sha256'],**protocol['protected_sha256']}.items():
        if digest(ROOT/name)!=expected:raise RuntimeError(f'Frozen source mismatch: {name}')
    metrics=pd.read_csv(out/'final/metrics.csv')
    expected={(t['id'],c['id']) for t in protocol['final'] for c in selection['candidates']}
    actual=set(zip(metrics.task,metrics.method))
    if actual!=expected or len(metrics)!=len(expected) or len(metrics)!=receipt['final_branches']:
        raise RuntimeError('Final task-method grid is incomplete or duplicated')
    traces={}
    for task,method in sorted(expected):
        path=out/'final/traces'/f'{task}_{method}.csv'
        if not path.exists():raise RuntimeError(f'Missing trace: {path.name}')
        traces[task,method]=pd.read_csv(path)
    methods=sorted(metrics.method.unique(),key=lambda m:ORDER.index(method_key(m)))
    return protocol,selection,receipt,metrics,traces,methods


def grouped_summary(metrics,methods):
    result=[]
    for condition in ('all','level','excited'):
        group=metrics if condition=='all' else metrics[metrics.excitation.eq(condition=='excited')]
        baselines={method:group[group.method.eq(method)].set_index('task').rms_error_deg for method in ('pid','eso')}
        for method in methods:
            rows=group[group.method.eq(method)].set_index('task')
            values=rows.rms_error_deg
            item=dict(condition=condition,method=method,label=label(method),cases=len(rows),
                assay_rms_mean_deg=float(values.mean()),calibration_rms_mean_deg=float(rows.calibration_rms_error_deg.mean()),
                worst_assay_rms_deg=float(values.max()),domain_stops=int(rows.stop_reason.ne('window_end').sum()),
                saturation_fraction_mean=float(rows.saturation_fraction.mean()),
                update_p99_ms_mean=float(rows.update_p99_ms.mean()),update_p99_ms_max=float(rows.update_p99_ms.max()))
            for baseline,series in baselines.items():
                aligned=series.reindex(values.index)
                item[f'improvement_vs_{baseline}_percent']=float(100*(1-values.mean()/aligned.mean()))
                item[f'paired_improvement_vs_{baseline}_mean_percent']=float((100*(1-values/aligned)).mean())
                item[f'cases_better_than_{baseline}']=int((values<aligned).sum())
            result.append(item)
    return result


def identification_summary(protocol,traces,methods):
    result=[]
    for task in protocol['final']:
        task_id=task['id'];oracle=traces[task_id,'param_oracle']
        truth=array(oracle.parameter_estimate.iloc[0])
        for method in ('param_frozen','param_adaptive','param_oracle'):
            frame=traces[task_id,method]
            row=frame.iloc[int(np.argmin(np.abs(frame.t_s-12.)))]
            estimate=array(row.parameter_estimate);info=array(row.parameter_information_eigenvalues)
            result.append(dict(task=task_id,case=task['case'],excitation=task['excitation'],method=method,
                available_time_s=float(row.t_s),reached_freeze=bool(row.t_s>=12.-1e-9),
                estimate_gain_cx_m_cy_m=estimate.tolist(),oracle_gain_cx_m_cy_m=truth.tolist(),
                gain_error=float(estimate[0]-truth[0]),trim_error_mm=((estimate[1:]-truth[1:])*1000).tolist(),
                information_eigenvalues=info.tolist(),parameter_updates=int(row.parameter_updates)))
    return result


def solver_summary(metrics,traces,methods):
    result=[]
    for method in methods:
        if not method_key(method).startswith('mpc_'):continue
        for condition in ('level','excited'):
            rows=metrics[metrics.method.eq(method)&metrics.excitation.eq(condition=='excited')]
            times=[];statuses={};failures=0;attempts=0;successes=0;case_details=[]
            for task in rows.task:
                frame=traces[task,method]
                increments=frame.mpc_solver_failures.diff().fillna(frame.mpc_solver_failures.iloc[0])
                mask=frame.mpc_solve_ms.gt(0)|increments.gt(0)
                attempted=frame[mask];failed=increments[mask].gt(0).to_numpy()
                timed=attempted[attempted.mpc_solve_ms.gt(0)]
                times.extend(timed.mpc_solve_ms.tolist())
                for status,count in attempted.mpc_solve_status.value_counts().items():
                    statuses[status]=statuses.get(status,0)+int(count)
                fail_count=int(frame.mpc_solver_failures.max());failures+=fail_count
                attempts+=len(attempted);successes+=int((~failed).sum())
                longest=current=0
                for value in failed:
                    current=current+1 if value else 0;longest=max(longest,current)
                case_details.append(dict(task=task,attempts=len(attempted),failures=fail_count,
                    successes=int((~failed).sum()),failure_percent=100*fail_count/len(attempted) if len(attempted) else None,
                    longest_consecutive_failures=longest,no_success=bool(len(attempted) and np.all(failed))))
            values=np.asarray(times)
            result.append(dict(method=method,condition=condition,reported_solver_failures=failures,
                attempts=attempts,successes=successes,failure_percent=100*failures/attempts if attempts else None,
                timed_attempts=len(values),status_counts_on_attempts=statuses,cases=case_details,
                solve_ms_p50=float(np.quantile(values,.50)) if len(values) else None,
                solve_ms_p95=float(np.quantile(values,.95)) if len(values) else None,
                solve_ms_p99=float(np.quantile(values,.99)) if len(values) else None,
                update_ms_p99_max=float(rows.update_p99_ms.max())))
    return result


def save(fig,path):
    fig.savefig(path,dpi=180,bbox_inches='tight',facecolor='white');plt.close(fig)


def paired_plot(metrics,methods,plot_dir):
    cases=sorted(metrics.case.unique());fig,axes=plt.subplots(2,len(cases),figsize=(15,7.5),squeeze=False)
    for column,case in enumerate(cases):
        for row,field in enumerate(('rms_error_deg','calibration_rms_error_deg')):
            ax=axes[row,column]
            for method in methods:
                sub=metrics[metrics.case.eq(case)&metrics.method.eq(method)].sort_values('excitation')
                ax.plot((0,1),sub[field],color=color(method),ls=linestyle(method),marker='o',markersize=4,
                    linewidth=1.7 if method in ('pid','eso') else 1.1,label=label(method))
            ax.set_xticks((0,1),('Level','Motion + thrust'));ax.grid(alpha=.2)
            ax.set_title(f'Case {case+1}'+(' | post-freeze pulse assay' if row==0 else ' | calibration tracking'),fontsize=10)
            ax.set_ylabel('12–20 s RMS error [deg]' if row==0 else '2–10 s RMS error [deg]')
    handles,names=axes[0,0].get_legend_handles_labels()
    fig.legend(handles,names,loc='lower center',ncol=3,fontsize=9,bbox_to_anchor=(.5,-.035))
    fig.suptitle('Paired setup comparison: ongoing thrust modulation also differs after calibration',fontsize=13)
    fig.tight_layout(rect=(0,.07,1,.95));save(fig,plot_dir/'paired_setups.png')


def score_heatmap(metrics,methods,plot_dir):
    tasks=sorted(metrics.task.unique(),key=lambda t:(int(t.split('_')[1]),t.endswith('excited')))
    values=metrics.pivot(index='method',columns='task',values='rms_error_deg').reindex(index=methods,columns=tasks)
    ratio=values.div(values.loc['pid'],axis=1)
    fig,axes=plt.subplots(1,2,figsize=(15,6.2),sharey=True)
    for ax,data,title,limits in ((axes[0],values,'Post-freeze RMS [deg]',None),
            (axes[1],ratio,'Ratio to same-case PID (1 = equal)',(.5,1.5))):
        image=ax.imshow(data.to_numpy(),aspect='auto',cmap='viridis' if limits is None else 'RdYlBu_r',
                        vmin=None if limits is None else limits[0],vmax=None if limits is None else limits[1])
        for i in range(len(methods)):
            for j in range(len(tasks)):
                ax.text(j,i,f'{data.iloc[i,j]:.2f}',ha='center',va='center',fontsize=8,
                        color='white' if limits is None and data.iloc[i,j]<.6*float(data.max().max()) else 'black')
        ax.set_title(title);ax.set_xticks(range(len(tasks)),[f'C{int(t.split("_")[1])+1} '+('M+T' if t.endswith('excited') else 'level') for t in tasks],rotation=45,ha='right')
        ax.set_yticks(range(len(methods)),[label(m) for m in methods]);fig.colorbar(image,ax=ax,fraction=.04,pad=.03,
            extend='neither' if limits is None else 'both')
    fig.suptitle('All selected methods; each column uses identical plant/noise for every controller')
    fig.tight_layout();save(fig,plot_dir/'all_method_scores.png')


def identification_plot(identification,plot_dir):
    rows=[r for r in identification if r['method']=='param_adaptive']
    x=np.arange(len(rows));fig,axes=plt.subplots(2,2,figsize=(13,8))
    for j,ax in enumerate(axes.ravel()[:3]):
        scale=1 if j==0 else 1000
        truth=np.array([r['oracle_gain_cx_m_cy_m'][j] for r in rows])*scale
        estimates=np.array([r['estimate_gain_cx_m_cy_m'][j] for r in rows])*scale
        ax.plot(x,truth,'ks',label='Known plant parameter (evaluation only)',markersize=5)
        for k,row in enumerate(rows):
            ax.plot((k,k),(truth[k],estimates[k]),color='#aaaaaa',linewidth=1)
            ax.plot(k,estimates[k],marker='o' if row['excitation'] else '^',color='#e69f00',markersize=6)
        ax.set_title(('Effective lever gain','Thrust-proportional trim cx [mm]','Thrust-proportional trim cy [mm]')[j])
        ax.grid(alpha=.2);ax.set_xticks(x,[f'C{r["case"]+1}\n'+('M+T' if r['excitation'] else 'level') for r in rows])
        if j==0:ax.legend(fontsize=8)
    info=np.array([max(r['information_eigenvalues'][0],1e-15) for r in rows])
    axes[1,1].bar(x,info,color=['#e69f00' if r['excitation'] else '#aaaaaa' for r in rows])
    axes[1,1].set_yscale('log');axes[1,1].set_title('Smallest normalized regression-information eigenvalue')
    axes[1,1].set_xticks(x,[f'C{r["case"]+1}\n'+('M+T' if r['excitation'] else 'level') for r in rows]);axes[1,1].grid(axis='y',alpha=.2)
    fig.suptitle('Parameter identification at 12 s; effective coefficients, not direct physical measurements')
    fig.tight_layout();save(fig,plot_dir/'identification_at_freeze.png')


def trajectory_plot(task,traces,methods,plot_dir,compact=False):
    subset=[m for m in methods if method_key(m) in ('pid','eso','param_adaptive','mpc_offset')] if compact else methods
    reference=traces[task,'pid'];fig,axes=plt.subplots(3,2,figsize=(14,10))
    for axis,(field,goal) in enumerate((('true_x_rad','goal_x_rad'),('true_y_rad','goal_y_rad'))):
        axes[0,axis].plot(reference.t_s,np.degrees(reference[goal]),color='black',lw=2.4,ls=':',label='Original goal')
        for method in subset:
            frame=traces[task,method]
            axes[0,axis].plot(frame.t_s,np.degrees(frame[field]),color=color(method),ls=linestyle(method),lw=1.2,label=label(method))
        axes[0,axis].set_ylabel(('Pitch','Yaw')[axis]+' [deg]')
    for method in subset:
        frame=traces[task,method]
        for axis in range(2):
            axes[1,axis].plot(frame.t_s,frame.pointing_error_deg,color=color(method),ls=linestyle(method),lw=1.2)
        for axis,field in enumerate(('inner_deg','outer_deg')):
            axes[2,axis].plot(frame.t_s,frame[field],color=color(method),ls=linestyle(method),lw=1.2)
    axes[1,0].set_ylabel('Pointing error [deg]');axes[1,1].set_ylabel('Pointing error [deg]')
    axes[1,1].set_xlim(12,18);axes[1,1].set_title('Post-freeze pulse response (same plotted traces)')
    axes[2,0].set_ylabel('Inner command [deg]');axes[2,1].set_ylabel('Outer command [deg]')
    for ax in axes.ravel():
        ax.axvline(12,color='#555555',lw=.8,ls=':');ax.axvspan(14,14.15,color='#d55e00',alpha=.1);ax.grid(alpha=.2)
    axes[2,0].set_xlabel('Time [s]');axes[2,1].set_xlabel('Time [s]')
    handles,names=axes[0,0].get_legend_handles_labels()
    fig.legend(handles,names,loc='lower center',ncol=3 if not compact else 5,fontsize=9,bbox_to_anchor=(.5,-.005))
    fig.suptitle(f'{task}: original goal, simulated response and actual commanded rings\n'+
        'Predetermined representative case; shaded interval = unannounced torque pulse; vertical line = RLS freeze')
    fig.tight_layout(rect=(0,.08,1,.94));save(fig,plot_dir/(('compact_' if compact else 'responses_')+task+'.png'))


def solver_plot(metrics,solver,methods,plot_dir):
    mpc=[m for m in methods if method_key(m).startswith('mpc_')]
    fig,axes=plt.subplots(1,3,figsize=(15,5))
    for i,method in enumerate(mpc):
        rows=metrics[metrics.method.eq(method)].sort_values(['case','excitation']);x=np.arange(len(rows))
        axes[0].bar(x+(i-.5)*.35,rows.mpc_solver_failures,width=.35,color=color(method),label=label(method))
        axes[2].plot(x,rows.update_p99_ms,marker='o',color=color(method),label=label(method))
    axes[0].set_title('Cumulative solver failures');axes[0].set_ylabel('Failed solves per 20 s run')
    labels=[f'C{r.case+1}\n'+('M+T' if r.excitation else 'level') for r in rows.itertuples()]
    for ax in (axes[0],axes[2]):ax.set_xticks(x,labels);ax.grid(axis='y',alpha=.2)
    axes[2].set_title('Full controller update p99');axes[2].set_ylabel('Laptop time [ms]')
    for j,row in enumerate(solver):
        axes[1].plot((j,j),(row['solve_ms_p50'],row['solve_ms_p99']),color=color(row['method']),lw=2)
        axes[1].plot(j,row['solve_ms_p50'],'o',color=color(row['method']))
        axes[1].plot(j,row['solve_ms_p99'],'s',color=color(row['method']))
    axes[1].set_xticks(range(len(solver)),[label(r['method'])+'\n'+r['condition'] for r in solver],rotation=20,ha='right')
    axes[1].set_ylabel('Laptop solve time [ms]');axes[1].set_title('Timed solves: median ● to p99 ■');axes[1].grid(axis='y',alpha=.2)
    axes[0].legend(fontsize=9);fig.suptitle('Visible QP fallback and offline cost; these are not Raspberry Pi timing measurements')
    fig.tight_layout();save(fig,plot_dir/'mpc_failures_and_timing.png')


def table(rows,columns):
    lines=['| '+' | '.join(title for _,title,_ in columns)+' |','|'+'|'.join('---' for _ in columns)+'|']
    for row in rows:lines.append('| '+' | '.join(formatter(row[key]) for key,_,formatter in columns)+' |')
    return '\n'.join(lines)


def report(summary,selection):
    fmt=lambda x:f'{x:.3f}';pct=lambda x:f'{x:+.1f}%'
    lines=['# Parameter identification and actuator-aware MPC: frozen final results','',
        '**Offline, conditional attitude simulation only. No production controller, hardware setting or flight run was changed.**','',
        'The post-freeze assay uses a novel unannounced torque pulse. Every controller within a task receives the same plant, noise and exogenous reference/thrust/voltage schedule. True gain and trim enter only the explicitly labeled parameter oracle. The ordinary estimators and MPC receive measured attitude/gyro and their own command history.','',
        '**Paired-setup limitation:** the excited condition combines 2–10 s attitude motion with thrust modulation that continues during the 12–20 s assay. Therefore level-versus-excited differences are not an isolated causal effect of calibration history. Same-task comparisons against PID and ESO remain matched.','',
        f"Final branches: **{summary['final_branches']}**, across {summary['final_tasks']} tasks and {summary['methods']} methods. The 12–20 s RMS metric penalizes any uncomputed domain-stop tail at 45°. Calibration tracking from 2–10 s is reported separately.",'',
        '## All-task comparison','',
        'Improvement percentages below are reductions in the mean RMS across equally weighted tasks, relative to the same tasks for each comparator. Positive is better. These are conditional simulation comparisons, not confidence intervals.','']
    columns=[('label','Method',str),('assay_rms_mean_deg','Assay RMS [deg]',fmt),
        ('improvement_vs_pid_percent','vs PID',pct),('improvement_vs_eso_percent','vs ESO',pct),
        ('calibration_rms_mean_deg','Calibration RMS [deg]',fmt),('domain_stops','Domain stops',str)]
    lines+=[table([r for r in summary['aggregate'] if r['condition']=='all'],columns),'',
        'The reported success criterion requires at least 10% mean improvement versus both PID and ESO, with no additional domain stops. Passing this criterion on four declared physical cases would still not establish general flight robustness.','']
    for condition in ('level','excited'):
        lines += [f'### {condition.capitalize()} setup','',table([r for r in summary['aggregate'] if r['condition']==condition],columns),'']
    lines += ['## What the parameter estimator identified','',
        'The three coefficients are effective lever gain κ and thrust-proportional trim cx/cy. Torque labels and their expanded regressors use identical causal filters. Information eigenvalues diagnose excitation under this assumed model; they are not calibrated confidence bounds. Errors against the oracle may include command-observer/servo mismatch, so recovered coefficients must not be called direct CG or lever measurements.','']
    identification=[]
    for r in summary['identification']:
        if r['method']!='param_adaptive':continue
        identification.append(dict(task=r['task'],time=r['available_time_s'],gain_error=r['gain_error'],
            cx_error=r['trim_error_mm'][0],cy_error=r['trim_error_mm'][1],eigen=r['information_eigenvalues'][0]))
    lines += [table(identification,[('task','Case',str),('time','Estimate time [s]',lambda x:f'{x:.2f}'),
        ('gain_error','Gain error',fmt),('cx_error','cx error [mm]',fmt),('cy_error','cy error [mm]',fmt),
        ('eigen','Smallest information eigenvalue',lambda x:f'{x:.3g}')]),'',
        '## What MPC actually implements','',
        'This is a local linear attitude MPC with command-estimated second-order servo states, rate limits, ring reaction, asymmetric ring travel, full-inertia geometric effectiveness and an exact fractional 43 ms nominal delay. Prediction runs on a 10 ms grid with 20 ms move blocks over 0.6 s. The known reference schedule is previewed; the external pulse and future measured states are not. Estimated thrust is frozen over each prediction horizon.','',
        'The equilibrium trim target prevents the raw input penalty from deliberately preferring zero command over the modeled static trim. MPC + ESO adds a causal disturbance estimate; this is not a general proof of offset-free tracking. The terminal cost is a heuristic 10× final-stage weight, not a terminal set or a recursive-feasibility guarantee.','',
        'The first-command continuity constraint is inside the QP and relaxes over 0.2 s. The actual applied command equals the constrained first move. A delayed near-limit transient can make hard predicted ring/rate constraints infeasible before new inputs can act. Failure is logged and the previous bounded command is retained; this fallback is not guaranteed constrained recovery.','',
        '### Development-selected MPC configurations','']
    for c in selection['candidates']:
        if c['kind'].startswith('mpc_'):lines.append(f"- {label(c['id'])}: effort_weight={c['config']['effort_weight']:g}; development mean RMS {c['development_score']:.3f}°; eligible={c['eligible']}.")
    lines+=['','### Solver outcomes and computational cost','',table(summary['solver'],[
        ('method','Method',label),('condition','Setup',str),('reported_solver_failures','Failed solves',str),
        ('attempts','Attempts',str),('failure_percent','Failure rate',lambda x:f'{x:.1f}%'),
        ('solve_ms_p50','Median solve [ms]',fmt),('solve_ms_p99','p99 solve [ms]',fmt),
        ('update_ms_p99_max','Worst-case run update p99 [ms]',fmt)]),'',
        'Timing is measured on the laptop during offline simulations. Solver timing includes model construction/condensation and solving. It does not establish Raspberry Pi real-time feasibility; concurrent workers and host load affect these values. Each attempt is counted once when solve time is positive or the cumulative failure counter increases. Repeated status text on the intermediate 100 Hz sample is excluded. Failures are taken from the cumulative counter, including exceptions without a timing result. Per-case success counts and longest failure sequences are retained in summary.json.','',
        '## Figures','',
        '- [All methods, all cases](plots/all_method_scores.png)',
        '- [Paired level / motion-plus-thrust setups](plots/paired_setups.png)',
        '- [Identification at the 12 s freeze](plots/identification_at_freeze.png)',
        '- [Representative case 1, compact response](plots/compact_final_0_excited.png)',
        '- [Representative case 1, all methods](plots/responses_final_0_excited.png)',
        '- [Representative case 3, all methods](plots/responses_final_2_excited.png)',
        '- [Solver failures and laptop timing](plots/mpc_failures_and_timing.png)','',
        'Representative cases 1 and 3 were chosen by index before final results were read. No final outcome was used to retune the estimator, MPC weights, simulations or selected cases.','']
    return '\n'.join(lines)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--out',type=Path,default=DEFAULT_OUT)
    args=parser.parse_args();out=args.out.resolve();plot_dir=out/'plots'
    protocol,selection,receipt,metrics,traces,methods=checked_inputs(out)
    plot_dir.mkdir(parents=True,exist_ok=True)
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False})
    summary=dict(scope='Conditional offline attitude-only simulation; no hardware changes',final_branches=len(metrics),
        final_tasks=len(protocol['final']),methods=len(methods),
        paired_setup_limitation='Thrust modulation continues in the excited condition after RLS freezes; not isolated calibration history.',
        aggregate=grouped_summary(metrics,methods),identification=identification_summary(protocol,traces,methods),
        solver=solver_summary(metrics,traces,methods))
    paired_plot(metrics,methods,plot_dir);score_heatmap(metrics,methods,plot_dir)
    identification_plot(summary['identification'],plot_dir)
    for case in (0,2):trajectory_plot(f'final_{case}_excited',traces,methods,plot_dir)
    trajectory_plot('final_0_excited',traces,methods,plot_dir,compact=True)
    solver_plot(metrics,summary['solver'],methods,plot_dir)
    dump(out/'summary.json',summary);write(out/'RESULT.md',report(summary,selection))
    dump(out/'plot_manifest.json',dict(figures=FIGURES))
    inputs=[out/'protocol.json',out/'selection.json',out/'receipt.json',out/'final/metrics.csv',out/'development/metrics.csv']
    inputs += [out/'final/traces'/f'{t}_{m}.csv' for t,m in sorted(traces)]
    outputs=[out/'summary.json',out/'RESULT.md',out/'plot_manifest.json',*[out/f['file'] for f in FIGURES]]
    dump(out/'plot_receipt.json',dict(source_sha256=digest(__file__),
        inputs={str(p.relative_to(out)):digest(p) for p in inputs},
        outputs={str(p.relative_to(out)):digest(p) for p in outputs},frozen_sources_verified=True))
    print(json.dumps(dict(output=str(out),figures=len(FIGURES),branches=len(metrics)),ensure_ascii=False))


if __name__=='__main__':main()
