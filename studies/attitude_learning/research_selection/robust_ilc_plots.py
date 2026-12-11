"""Read-only arithmetic/provenance audit and plots for the frozen ILC study."""
from __future__ import annotations

import json
import math
import hashlib
from datetime import datetime, timezone
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

ROOT=Path(__file__).resolve().parents[3]
OUT=ROOT/'out/attitude_learning/research_selection/robust_ilc'


def read(path):return json.loads(Path(path).read_text(encoding='utf-8'))


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def dump(path,value):Path(path).write_text(json.dumps(value,indent=2)+'\n',encoding='utf-8',newline='\n')


def current_source_audit(protocol):
    """Observe concurrent edits without importing, restoring or executing them."""
    traces=[*OUT.glob('models/**/*.csv'),*OUT.glob('development/**/*.csv'),*OUT.glob('final/**/*.csv')]
    latest=max(traces,key=lambda q:q.stat().st_mtime)
    end=latest.stat().st_mtime
    changed=[]
    for name,expected in protocol['source_sha256'].items():
        path=ROOT/name;actual=sha(path)
        if actual!=expected:
            changed.append(dict(path=name,expected_sha256=expected,current_sha256=actual,
                mtime_utc=datetime.fromtimestamp(path.stat().st_mtime,timezone.utc).isoformat(),
                filesystem_mtime_after_all_branch_csvs=bool(path.stat().st_mtime>end)))
    value=dict(checked_utc=datetime.now(timezone.utc).isoformat(),changed=changed,
        last_numerical_trace=latest.relative_to(OUT).as_posix(),
        last_numerical_trace_mtime_utc=datetime.fromtimestamp(end,timezone.utc).isoformat(),
        receipt_mtime_utc=datetime.fromtimestamp((OUT/'receipt.json').stat().st_mtime,timezone.utc).isoformat(),
        explanation='The frozen runner completed and recorded source_unchanged. A sequential file-hash scan is not an atomic snapshot: concurrent edits can occur after a file is checked. Output-only postprocessing imports no production modules and preserves all current changes. Filesystem times support ordering, not a cryptographic record of process-loaded contents.')
    dump(OUT/'concurrent_edits_annex.json',value)
    return value


def source_annex():
    """Verify two reused modules against their older, pre-existing final lock."""
    prior_path=ROOT/'out/attitude_learning/adaptive_setups/ilc/transitive_final_lock.json'
    prior=read(prior_path)['source_sha256']
    names=['studies/attitude_learning/adaptive_setups/ilc.py',
           'studies/attitude_learning/adaptive_setups/ilc_study.py']
    values={name:prior[name] for name in names}
    for name,digest in values.items():
        if sha(ROOT/name)!=digest:raise AssertionError('Earlier ILC source changed: '+name)
    path=OUT/'source_annex.json'
    value=dict(reason='Initial new protocol inherited parameter-MPC lock and omitted these two reused ILC modules. They match the existing 2026-11-07 ILC final lock. Annex created during final execution, before reading query outcomes. No numerical source changed.',
        prior_lock=str(prior_path.relative_to(ROOT)).replace('\\','/'),prior_lock_sha256=sha(prior_path),source_sha256=values)
    if path.exists():
        if read(path)!=value:raise AssertionError('Source annex changed')
    else:dump(path,value)
    return value


def main():
    p=read(OUT/'protocol.json'); receipt=read(OUT/'receipt.json'); current=current_source_audit(p)
    annex=source_annex()
    assert receipt['protocol_sha256']==sha(OUT/'protocol.json')
    assert receipt['selection_sha256']==sha(OUT/'selection.json')
    for relative,digest in receipt['files_sha256'].items():
        if sha(OUT/relative)!=digest:raise AssertionError('Changed result: '+relative)
    frame=pd.read_csv(OUT/'metrics.csv'); support=pd.read_csv(OUT/'support_metrics.csv')
    branch_counts=dict(model=len(list((OUT/'models').glob('**/*.csv'))),
        development=len(list((OUT/'development').glob('**/*.csv'))),
        support=len(list((OUT/'final').glob('**/support*.csv'))),
        query=len(list((OUT/'final').glob('*/*_q*.csv'))))
    assert branch_counts==dict(model=receipt['model_branches'],development=receipt['development_branches'],
        support=receipt['final_support_branches'],query=receipt['final_query_branches'])
    assert sum(branch_counts.values())==receipt['total_branches']
    scenario=read(OUT/'selection.json')['selected']['id']
    order=['pid_ff','eso_ff','projected','exact_qp',scenario]
    names=['Tuned PID + FF','ESO + FF','Projected ILC','Exact QP ILC','Scenario QP ILC']
    colors=['#73787d','#147d92','#df8549','#7763ba','#159262']
    label=dict(zip(order,names)); color=dict(zip(order,colors))
    phases=['repeatable','opposite','random']; patterns=['repeat','alternating']
    tasks={t['id']:t for t in p['final']}
    residuals=[]; correction_difference=[]; zero_dc=[]; paths={}
    for r in frame.to_dict('records'):
        task=tasks[r['task']]
        q=int(r['noise_seed']-task['seed']-200-100*phases.index(r['phase']))
        path=OUT/'final'/r['task']/f"{r['phase']}_q{q}_{r['comparison']}.csv"
        paths[(r['task'],r['phase'],q,r['comparison'])]=path
        f=pd.read_csv(path); z=f[f.t_s>=task['score_start_s']]
        area=np.trapezoid(z.pointing_error_deg.to_numpy()**2,z.t_s.to_numpy())
        score=math.sqrt((area+45**2*max(0,task['duration_s']-float(z.t_s.iloc[-1])))/(task['duration_s']-task['score_start_s']))
        residuals.append(abs(score-r['rms_error_deg']))
        correction=f[['correction_x_rad','correction_y_rad']].to_numpy()
        zero_dc.append(float(np.max(np.abs(np.trapezoid(correction,f.t_s.to_numpy(),axis=0)))))
        reference_path=OUT/'final'/r['task']/f"repeatable_q0_{r['comparison']}.csv"
        expected=pd.read_csv(reference_path)[['correction_x_rad','correction_y_rad']].to_numpy()
        correction_difference.append(float(np.max(np.abs(correction-expected))))
    assert max(residuals)<1e-9 and max(correction_difference)<1e-12 and max(zero_dc)<1e-10
    cells=frame.groupby(['task','support_pattern','phase','comparison'],sort=False).rms_error_deg.mean().unstack('comparison')[order]
    cells.to_csv(OUT/'condition_means.csv',lineterminator='\n')
    grouped=cells.groupby(['support_pattern','phase']).mean().reindex(pd.MultiIndex.from_product([patterns,phases],names=['support_pattern','phase']))
    grouped.to_csv(OUT/'group_means.csv',lineterminator='\n')
    gains=100*(1-cells.div(cells.eso_ff,axis=0))
    gains.to_csv(OUT/'improvement_vs_eso_ff_percent.csv',lineterminator='\n')
    fig,axes=plt.subplots(2,3,figsize=(15,8),sharey=True)
    for i,pattern in enumerate(patterns):
        for j,phase in enumerate(phases):
            ax=axes[i,j]; sub=cells.xs((pattern,phase),level=('support_pattern','phase'))
            xpos=np.arange(3)
            for k,method in enumerate(order):ax.bar(xpos+(k-2)*.15,sub[method],width=.14,color=color[method],label=label[method])
            ax.set_xticks(xpos,['28 ms / 0.9','37 ms / 1.1','47 ms / 1.0'])
            ax.set_title(f'{pattern} support / {phase} query'); ax.grid(axis='y',alpha=.2)
            ax.set_xlabel('Declared delay / effectiveness')
    axes[0,0].set_ylabel('Original-reference pointing RMS (deg)'); axes[1,0].set_ylabel('Original-reference pointing RMS (deg)')
    handles,labels=axes[0,0].get_legend_handles_labels();fig.legend(handles,labels,loc='lower center',ncol=5,fontsize=9)
    fig.suptitle('Frozen 4-trial ILC: three physical hypotheses; each bar averages two noise queries')
    fig.tight_layout(rect=(0,.05,1,.96));fig.savefig(OUT/'comparison.png',dpi=170);plt.close(fig)

    fig,ax=plt.subplots(figsize=(10,8)); methods=order[2:]
    img=ax.imshow(gains[methods].to_numpy(),aspect='auto',cmap='RdYlGn',vmin=-20,vmax=20)
    ax.set_xticks(range(3),[label[m] for m in methods]);ax.set_yticks(range(len(gains)),[' / '.join(map(str,x)) for x in gains.index],fontsize=8)
    for i,row in enumerate(gains[methods].to_numpy()):
        for j,value in enumerate(row):ax.text(j,i,f'{value:+.2f}%',ha='center',va='center',fontsize=8)
    ax.set_title('Incremental improvement over the same ESO + nominal FF\npositive is better; noise is averaged within each condition')
    fig.colorbar(img,ax=ax,label='RMS reduction (%)');fig.tight_layout();fig.savefig(OUT/'transfer.png',dpi=170);plt.close(fig)

    fig,axes=plt.subplots(2,3,figsize=(15,7),sharex=True)
    for i,pattern in enumerate(patterns):
        for j in range(3):
            task=f'final_{j}_{pattern}';ax=axes[i,j]
            for method in methods:
                past=support[(support.task==task)&(support.candidate==method)].sort_values('support_index')
                future=float(cells.loc[(task,pattern,'repeatable'),method])
                ax.plot(range(1,6),list(past.rms_error_deg)+[future],'-o',color=color[method],label=label[method])
            ax.axhline(cells.loc[(task,pattern,'repeatable'),'eso_ff'],color=color['eso_ff'],linestyle='--',label=label['eso_ff'])
            ax.set_title(task);ax.grid(alpha=.2);ax.set_xticks(range(1,6),['S1','S2','S3','S4','Q mean'])
            if j==0:ax.set_ylabel('Pointing RMS (deg)')
    handles,labels=axes[0,0].get_legend_handles_labels();fig.legend(handles,labels,loc='lower center',ncol=4)
    fig.suptitle('Cost of four prior trials; alternating support pulses differ from repeated query')
    fig.tight_layout(rect=(0,.06,1,.95));fig.savefig(OUT/'learning_curves.png',dpi=170);plt.close(fig)

    fig,axes=plt.subplots(2,2,figsize=(13,7),sharex=True)
    for j,phase in enumerate(['repeatable','opposite']):
        for method in order:
            f=pd.read_csv(paths[('final_2_repeat',phase,0,method)])
            axes[0,j].plot(f.t_s,f.pointing_error_deg,color=color[method],label=label[method],lw=1.2)
            axes[1,j].plot(f.t_s,f.inner_deg,color=color[method],lw=1.2)
        axes[0,j].set_title(f'47 ms / effectiveness1.0 / {phase} pulse')
        axes[0,j].set_ylabel('Pointing error (deg)');axes[1,j].set_ylabel('Inner command (deg)');axes[1,j].set_xlabel('Time (s)')
        for ax in axes[:,j]:ax.axvspan(5.6,5.75,color='black',alpha=.08);ax.grid(alpha=.2)
    handles,labels=axes[0,0].get_legend_handles_labels();fig.legend(handles,labels,loc='lower center',ncol=5,fontsize=8)
    fig.suptitle('Illustration fixed before results: slowest final model, repeated-support query0')
    fig.tight_layout(rect=(0,.06,1,.95));fig.savefig(OUT/'response.png',dpi=170);plt.close(fig)

    histories=[]
    for path in sorted((OUT/'final').glob('*/*/learning.json')):
        for h in read(path)['history']:
            if 'solver_status' in h:histories.append(dict(h,path=path.relative_to(OUT).as_posix()))
    accepted=sum(h['accepted'] for h in histories)
    exact_delta=float(np.max(np.abs(cells.projected-cells.exact_qp)))
    status=dict(qp_updates=len(histories),qp_updates_accepted=accepted,
        qp_statuses=pd.Series([h['solver_status'] for h in histories]).value_counts().to_dict(),
        maximum_predicted_constraint_violation=max(h['constraint_violation'] for h in histories),
        maximum_model_objective_increase=max(h['objective_applied']-h['objective_before'] for h in histories),
        max_score_recomputation_error_deg=max(residuals),max_query_correction_change_rad=max(correction_difference),max_zero_dc_integral_rad_s=max(zero_dc),
        projected_vs_exact_max_score_difference_deg=exact_delta,
        maximum_reference_correction_deg=float(frame.max_reference_correction_deg.max()),
        final_stops=int((frame.stop_reason!='window_end').sum()),support_stops=int((support.stop_reason!='window_end').sum()),
        max_displacement_m=float(frame.max_horizontal_displacement_m.max()),min_height_m=float(frame.min_height_m.min()),max_height_m=float(frame.final_height_m.max()),
        solve_time_median_ms=float(np.median([h['solve_time_ms'] for h in histories])),
        solve_time_max_ms=float(max(h['solve_time_ms'] for h in histories)),
        test_statistics='No p values: 3 prospective synthetic configurations, crossed support patterns, noise repeats not physical replication.',
        source_annex_sha256=sha(OUT/'source_annex.json'),
        concurrent_edits_annex_sha256=sha(OUT/'concurrent_edits_annex.json'),
        source_unchanged_now=not bool(current['changed']),
        independently_counted_branches=branch_counts,
        passed=True,receipt_sha256=sha(OUT/'receipt.json'))
    dump(OUT/'analysis_audit.json',status)
    lines=['# Constrained ILC comparison','', '2026-11-10. Frozen prospective synthetic attitude-only study. No flight-code edits or hardware commands.','',
        f"Completed {receipt['total_branches']} branches: {receipt['model_branches']} model, {receipt['development_branches']} development, {receipt['final_support_branches']} support, {receipt['final_query_branches']} query.",'',
        'The finite-model QP reduces the harm from reversing a learned pulse slightly, while also reducing its repeated-pulse benefit. It does not beat tuned PID plus feedforward on the aggregate final conditions. Adding exact constraints does not change the single-model ILC result here. This study does not justify promoting ILC to general hand-push recovery.','',
        '## Results','', '| Support | Query | Tuned PID+FF | ESO+FF | Projected ILC | Exact QP | Scenario QP |','|---|---|---:|---:|---:|---:|---:|']
    for (pattern,phase),row in grouped.iterrows():lines.append('| '+pattern+' | '+phase+' | '+' | '.join(f'{row[m]:.6f}' for m in order)+' |')
    lines += ['', 'All entries are original-reference pointing RMS degrees. Each physical-condition mean is formed over two paired noise queries before aggregation. Three physical hypotheses are not eighteen independent flight tests.','',
        '## Incremental learning and transfer','', '| Support | Query | Projected vs ESO+FF | Exact vs ESO+FF | Scenario vs ESO+FF |','|---|---|---:|---:|---:|']
    for index,row in grouped.iterrows():
        value=100*(1-row/row.eso_ff)
        lines.append('| '+' | '.join(index)+' | '+' | '.join(f'{value[m]:+.3f}%' for m in methods)+' |')
    lines += ['', 'These are relative changes of group-mean RMS; positive is better. Absolute and per-condition values remain in CSV. Learning is compared against the same ESO and nominal feedforward, so its incremental effect is not confused with a feedback-controller change.','',
        f"Exact and projected query RMS differ by at most {exact_delta:.3g} degrees. A small value means the additional constraints/solver did not change these cases; it is not evidence that constrained optimization has no value in other regimes.",'',
        '## Integrity, constraints and cost','',
        f"All {len(histories)} final QP updates: {accepted} accepted. Maximum predicted linear-constraint violation {status['maximum_predicted_constraint_violation']:.3g} rad. Actual reference correction reaches {status['maximum_reference_correction_deg']:.4f} degrees. Stopped final/support branches: {status['final_stops']}/{status['support_stops']}.",'',
        f"Independent CSV RMS recomputation discrepancy: {max(residuals):.3g} degrees. Query corrections are unchanged to {max(correction_difference):.3g} rad; zero-DC integral is within {max(zero_dc):.3g} rad s. All recorded output hashes were checked. Current source differences are preserved and listed below; source-unchanged-now is {not bool(current['changed'])}.",'',
        f"Between-trial QP solver time on this laptop: median {status['solve_time_median_ms']:.2f} ms, maximum {status['solve_time_max_ms']:.2f} ms. These are not Pi real-time benchmarks. Four support flights plus nominal-sensitivity/model work are part of the method's cost.",'',
        'The three-model objective is finite-scenario mean loss, not a worst-case bound or a robust-stability theorem. The 2-degree reference bound is hard on the basis grid; ring command constraints are finite-difference predictions fixed about a zero-correction, no-pulse model trial, not refreshed about each disturbed support. Ring state, rate, thrust and nonlinear query feasibility are not certified. Original plant/allocation limits remain common. The ILC update never receives future pulse parameters.','',
        'Independent code review confirmed objective and support/query boundaries. It noted that OSQP acceptance allows 2e-7 rad constraint residual whereas the inherited nonlinear runner requires reference correction within 2 degrees plus 1e-10 rad. The frozen implementation was not edited; an active-bound reusable integration would need consistent tolerances. QP-only active-constraint tests do not establish active-bound nonlinear-flight performance.','',
        'Provenance qualification: the initial new protocol inherited the parameter-MPC source lock but omitted two reused ILC modules. During final execution, before reading outcomes, both were checked against their pre-existing 2026-11-07 ILC lock and bound in source_annex.json. They are unchanged. The post-run audit verifies this annex as well as the initial lock; no numerical source was edited.','',
        '## Concurrent workspace edits','',
        f"Last completed numerical branch CSV: `{current['last_numerical_trace']}` at {current['last_numerical_trace_mtime_utc']}. Receipt written {current['receipt_mtime_utc']}. The original end hash scan passed, but it was sequential, not an atomic filesystem snapshot. Subsequent read-only checking detected concurrent production edits. This report does not claim the current workspace still equals the frozen run.",'',
        *[f"- `{r['path']}`: mtime {r['mtime_utc']}; later than every numerical branch CSV: {r['filesystem_mtime_after_all_branch_csvs']}; current SHA256 `{r['current_sha256']}`." for r in current['changed']],
        '', 'Filesystem timestamps support this ordering but do not cryptographically prove all process-loaded contents. The original receipt is preserved, the changes are not reverted, and this standalone postprocessor imports no vehicle or simulation modules. Details: concurrent_edits_annex.json.','',
        '## Physical relevance','',
        f"This assay has no altitude or position regulation: maximum horizontal displacement {status['max_displacement_m']:.2f} m; minimum height {status['min_height_m']:.2f} m; maximum final height {status['max_height_m']:.2f} m. It is not a feasible full-hover demonstration. Prospective model conditions are not new measured flights, and nominal command sensitivities are not identified from U139.",'',
        'Unexpected opposite/random pulses cannot be anticipated from a fixed repeated-task correction. The repeated-pulse row is a specialized learning opportunity, not a claim about emergency recovery. Use the companion real-initial-condition/full-loop assessment before selecting physical tests.','',
        '![All conditions](comparison.png)','', '![Transfer changes](transfer.png)','', '![Support and query](learning_curves.png)','', '![Fixed illustrative response](response.png)']
    (OUT/'REPORT.md').write_text('\n'.join(lines)+'\n',encoding='utf-8',newline='\n')
    print(json.dumps(status,indent=2))
    print(grouped.to_string())


if __name__=='__main__':main()
