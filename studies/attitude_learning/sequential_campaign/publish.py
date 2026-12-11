"""Completed-output figures/report; no controller or plant imports."""
from pathlib import Path
import hashlib
import html
import json
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
OUT=ROOT/'out/attitude_learning/sequential_campaign_20261114'
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'figure.facecolor':'white','axes.titleweight':'bold'})
COLORS=['#34465b','#008a8a','#da7a32','#8055a0','#4684b7','#b54559','#67903c']


def write(path,text):Path(path).write_text(text,encoding='utf-8',newline='\n')


def markdown_table(frame):
    headers=list(frame.columns);rows=['| '+' | '.join(headers)+' |','|'+'|'.join(['---']*len(headers))+'|']
    for row in frame.itertuples(index=False,name=None):
        rows.append('| '+' | '.join(f'{v:.4f}' if isinstance(v,float) else str(v) for v in row)+' |')
    return '\n'.join(rows)+'\n'


def main():
    images=[];texts=[];counts={};frames={}
    for phase,path in [('A','A/validation/metrics.csv'),('B','B/validation/metrics.csv'),('C','C/validation/metrics.csv'),('D','D/metrics.csv'),('E','E/metrics.csv')]:
        file=OUT/path
        if file.exists():frames[phase]=pd.read_csv(file);counts[phase]=len(frames[phase])
    if 'A' in frames:
        a=frames['A'];selection=json.loads((OUT/'A/selection.json').read_text());gains=selection['method']['gains']
        train=pd.read_csv(OUT/'A/development/metrics.csv')
        rows=a[a.role.eq('primary')].groupby(['limits','method'])[['xy_rms_m','height_rms_m','tilt_rms_deg','domain_exit']].mean().reset_index()
        texts+=['## A — Authority and local PID\n',f"Measured U135 attitude/rate initializes two standardized3s full-loop recovery tasks. The development grid is angleP2/2.25/2.5 × rateP8/9/10 × rateI3.6/4.8/6 (27combinations,54branches). The copied Experimental PID, signed antiwindup and filter states are retained. A minimum mean development vertical-tilt RMS plus100per exit selects **{gains}** before the126U139 branches. Constructed development XY/height outer loops start fresh; no claim of reproducing U135 position hold.\n",
            'Six authority assumptions isolate historical limits, PWM1.0, thrust1.50weight, both, innernegative15°, and all three. All downstream allocation, scalar cap, calibrated inverse, individual-motor clipping and physical gimbal stops use the same selected limits. Wider travel assumes the old calibrated slope and dynamics remain valid there; this was not measured or deployed.\n',markdown_table(rows)]
        primary=a[a.role.eq('primary')];base=primary[primary.method.eq('pid_current')&primary.limits.eq('historical')]
        selected=primary[primary.method.eq('pid_local_selected')]
        texts += [f"Mean late-origin XY RMS {base.xy_rms_m.mean():.4f}→{selected.xy_rms_m.mean():.4f}m; vertical tilt RMS {base.tilt_rms_deg.mean():.4f}→{selected.tilt_rms_deg.mean():.4f}°. No late-origin branch reaches the old limits, so enlarging authority alone changes none of these late responses. Release-origin sensitivity and the strong event are separate. This local gain choice is a research comparator, not a production gain update.\n"]
        stress=a[a.role.eq('unobserved_continuation')]
        text=stress.groupby(['limits','method']).agg(exits=('domain_exit','sum'),branches=('domain_exit','size'),mean_min_clearance_m=('min_clearance_m','mean'),mean_final_xy_m=('final_xy_m','mean')).reset_index()
        texts += ['The strong event has only0.5494s comparable evidence; its6s extension is **unobserved**. Larger authority reduces model-domain exits but does not demonstrate return to the original position. Compare exits and actual trace endpoints together; early stopped traces must not look better merely because XY did not have time to grow.\n',markdown_table(text)]
        fig,axs=plt.subplots(2,3,figsize=(13,8))
        for i,ki in enumerate([3.6,4.8,6.]):
            subset=train[train.method.str.endswith(f'_I{ki:g}')].copy()
            subset['angle']=subset.method.str.extract(r'_A([0-9.]+)').astype(float);subset['rate']=subset.method.str.extract(r'_P([0-9.]+)').astype(float)
            table=subset.groupby(['angle','rate']).tilt_rms_deg.mean().unstack()
            im=axs[0,i].imshow(table,origin='lower',cmap='viridis_r',aspect='auto')
            axs[0,i].set_xticks(range(3),table.columns);axs[0,i].set_yticks(range(3),table.index);axs[0,i].set_title(f'Development: rate I {ki:g}');axs[0,i].set_xlabel('Rate P');axs[0,i].set_ylabel('Angle P')
            for y in range(3):
                for x in range(3):axs[0,i].text(x,y,f'{table.iloc[y,x]:.2f}',ha='center',va='center',color='white')
            fig.colorbar(im,ax=axs[0,i],label='Tilt RMS [deg]',shrink=.8)
        for limits,color in zip(['historical','inner_15','thrust_pwm','expanded'],COLORS):
            match=stress[stress.method.eq('pid_current')&stress.limits.eq(limits)&stress.model.eq('baseline')].iloc[0]
            trace=pd.read_csv(OUT/'A/validation/traces'/f'{match.branch_id}.csv')
            for ax,col in zip(axs[1],['xy_error_m','height_m','tilt_deg']):ax.plot(trace.t_s,trace[col],label=limits,color=color)
        for ax,label in zip(axs[1],['XY error [m]','Height [m]','Vertical tilt [deg]']):ax.set_ylabel(label);ax.set_xlabel('Time after strong measured origin [s]');ax.grid(alpha=.2);ax.axvline(.5494,ls=':',color='#888888')
        axs[1,0].legend(fontsize=8);fig.suptitle('A: local gain development and hypothetical authority expansion\nBottom: baseline plant; vertical dotted line ends comparable measured window')
        fig.tight_layout();fig.savefig(OUT/'A.png',dpi=155);plt.close(fig);images.append(('A.png','A: authority, local gains and strong continuation'))
    for phase in ['B','C']:
        if phase not in frames:continue
        data=frames[phase];primary=data[data.role.eq('primary')]
        table=primary.groupby('method').agg(XY_RMS_m=('xy_rms_m','mean'),height_RMS_m=('height_rms_m','mean'),tilt_RMS_deg=('tilt_rms_deg','mean'),domain_exits=('domain_exit','sum'),p99_update_ms=('update_p99_ms','mean'),solver_failures=('solver_failures','sum')).reset_index()
        texts += [f'## {phase} — '+('Reactive observers and adaptation\n' if phase=='B' else 'Predictive controllers\n'),markdown_table(table)]
        if phase=='B':texts+=['All five methods share selected A gains and expanded authority. Fixed existing ESO0.5Hz, INDI0.75 and constant/physical composite settings are reused without selecting on these U139 outcomes. The observer sees past quaternion/rates/issued commands and a nominal actuator chain; the real hidden state and plant model identity are unavailable. For prefix reconstruction it holds origin voltage fixed, an approximation despite the recorded prefix voltage variation. No learned neural representation is newly trained in this stage.\n']
        else:texts+=['Original Linsen direct NMPC and Spannagl outer NMPC remain explicitly adapted equation-level ports. New actuator-aware RTI uses a19state model, exact archived nonlinear ring step, ring reaction, motor lag, separate13/43ms delays, voltage-grid correction and past-command hidden-state estimate. A60variable Gauss–Newton QP with four nonlinear backtracking checks runs every40ms over0.6s. This is one SQP step, not a converged nonlinear optimum or a robust continuous-time certificate. Development chooses only the declared quaternion lookahead or wrench-observer option before U139. Original Spannagl uses a symmetric conservative force pyramid and therefore does not fully exploit the new asymmetric negative-angle authority.\n']
        methods=table.method.tolist();fig,axs=plt.subplots(1,3,figsize=(14,4.8))
        for ax,column,label in zip(axs,['xy_rms_m','height_rms_m','tilt_rms_deg'],['XY RMS [m]','Height RMS [m]','Vertical tilt RMS [deg]']):
            values=primary.groupby('method')[column].mean().reindex(methods)
            ax.bar(range(len(methods)),values,color=COLORS[:len(methods)])
            ax.set_xticks(range(len(methods)),methods,rotation=35,ha='right',fontsize=8);ax.set_ylabel(label);ax.grid(axis='y',alpha=.2)
        fig.suptitle(f'{phase}: two late measured origins × three correlated plant hypotheses\nCommon gains/expanded authority; failed tail penalized; ideal future state feedback')
        fig.tight_layout();fig.savefig(OUT/f'{phase}.png',dpi=155);plt.close(fig);images.append((f'{phase}.png',f'{phase}: closed-loop physical scores'))
        pivot=primary.pivot(index=['job','model'],columns='method',values='objective');pivot.to_csv(OUT/f'{phase}_case_costs.csv',lineterminator='\n')
    if 'D' in frames:
        d=frames['D'];query=d[d.role.eq('D_query')]
        texts+=['## D — Full-loop repeated2m movement and ILC\n','The task holds for2s, moves2m out in8s, returns in8s, and holds2s. PID, the same nominal acceleration feedforward, and FF+eight-coefficient norm-optimal ILC share original reference, gains and limits. Seventeen nominal central-difference simulations build sensitivity; four past support trials per model precede frozen same/lower-voltage/longer-delay queries. No query updates weights. These are deterministic synthetic repeated trials with measured quiet-prefix initialization, not repeated physical flights or independent noise realizations. The acceleration bound is checked on the learning design grid; no actuator-state guarantee follows.\n']
        if len(query):
            table=query.groupby('method').agg(XY_RMS_m=('xy_rms_m','mean'),height_RMS_m=('height_rms_m','mean'),tilt_RMS_deg=('tilt_rms_deg','mean'),domain_exits=('domain_exit','sum')).reset_index();texts.append(markdown_table(table))
            fig,axs=plt.subplots(1,2,figsize=(12,4.8))
            for method,color in zip(query.method.unique(),COLORS):
                part=query[query.method.eq(method)];conditions=['same','voltage_shift','delay_shift'];values=[part[part.condition.str.endswith(c)].xy_rms_m.mean() for c in conditions]
                axs[0].plot(range(3),values,'.-',label=method,color=color)
            axs[0].set_xticks(range(3),['Same','Lower voltage','Longer delay']);axs[0].set_ylabel('XY RMS [m]');axs[0].legend(fontsize=8);axs[0].grid(alpha=.2)
            supports=d[d.role.eq('D_support')]
            for condition,color in zip(supports.condition.unique(),COLORS):
                part=supports[supports.condition.eq(condition)].copy();part['trial']=part.branch_id.str.extract(r'support(\d+)').astype(int)
                axs[1].plot(part.trial+1,part.xy_rms_m,'.-',label=condition,color=color)
            axs[1].set_xlabel('Completed support trial');axs[1].set_ylabel('XY RMS [m]');axs[1].legend(fontsize=7);axs[1].grid(alpha=.2)
            fig.suptitle('D: additional learning over a matched feedforward baseline\nWhole-trial support/query split; original path stays unchanged')
            fig.tight_layout();fig.savefig(OUT/'D.png',dpi=155);plt.close(fig);images.append(('D.png','D: repeated movement learning and transfer'))
        else:texts.append('The nominal model trial did not complete; no fabricated sensitivity or learning gain is reported. See incomplete.json.\n')
    if 'E' in frames:
        data=frames['E'];table=data.groupby(['scenario','planner']).agg(XY_RMS_m=('xy_rms_m','mean'),height_RMS_m=('height_rms_m','mean'),terminal_goal_error_m=('terminal_original_goal_error_m','mean'),domain_exits=('domain_exit','sum')).reset_index()
        texts+=['## E — Guidance followed by the coupled physical vehicle\n','Smooth minimum-jerk, Linsen free-time NLP and Spannagl free-time NLP references share an8s-or-longer movement budget plus2s dwells, and the same PID+nominal-acceleration feedforward. Guidance is quintic-Hermite interpolated and time-stretched; fine-grid point-mass speed/force/tilt diagnostics are retained separately from6DOF tracking. Targets are2m horizontal transfer and2.0→0.2m descent with0.5m lateral displacement. Descent ends above the ground; touchdown/contact is not modeled. This stage does not implement SCvx or certify a landing.\n',markdown_table(table)]
        fig,axs=plt.subplots(2,2,figsize=(12,8))
        for row,scenario in enumerate(['transfer2m','descent']):
            for planner,color in zip(['smooth','linsen','spannagl'],COLORS):
                record=data[data.scenario.eq(scenario)&data.planner.eq(planner)&data.model.eq('baseline')].iloc[0]
                trace=pd.read_csv(OUT/'E/traces'/f'{record.branch_id}.csv')
                axs[row,0].plot(trace.x,trace.z,color=color,label=planner)
                axs[row,1].plot(trace.t_s,np.sqrt(trace.xy_error_m**2+trace.height_error_m**2),color=color,label=planner)
            axs[row,0].set_title(scenario);axs[row,0].set_xlabel('x [m]');axs[row,0].set_ylabel('Height [m]');axs[row,0].grid(alpha=.2)
            axs[row,1].set_xlabel('Time [s]');axs[row,1].set_ylabel('3D reference error [m]');axs[row,1].grid(alpha=.2)
        axs[0,0].legend();fig.suptitle('E: planned references tracked by the same full-body PID loop\nBaseline plant hypothesis; planner success alone does not imply accurate tracking')
        fig.tight_layout();fig.savefig(OUT/'E.png',dpi=155);plt.close(fig);images.append(('E.png','E: full-body guidance tracking'))
    followups={}
    for label in ['D_solver_check','D_trajectory_ff','E_trajectory_ff','E_feasible_descent']:
        path=OUT/label/'metrics.csv'
        if path.exists():followups[label]=pd.read_csv(path)
    if followups:
        texts+=['## Stronger matched baselines and numerical corrections — post-hoc\n',
            'The original D learner encountered5 OSQP iteration caps out of12updates. Re-solving the same convex QPs with Clarabel as a failure fallback changes no objective, constraint, regularization, relaxation or split. All12updates then complete. This is a numerical correction with preserved original outcomes, not a newly blind evaluation.\n',
            'The primary E connection added vertical acceleration FF after the runtime thrust slew clip. This was an implementation error, not planner failure: the next step reused the modified command as its bound and ratcheted force. Those18old branches are invalidated. The accepted E uses vertical acceleration at the same sum as feedback acceleration before clipping; zeroFF matches the archived controller exactly.\n',
            'The stronger D/E reference follower additionally consumes the already-known reference velocity before horizontal/vertical speed limits. Original XYZ goals remain the performance reference. These structural follow-ups were defined after primary outcomes and must not be counted as independent heldout tests.\n']
        drows=[]
        for label in ['D','D_solver_check','D_trajectory_ff']:
            frame=frames.get('D') if label=='D' else followups.get(label)
            if frame is None:continue
            q=frame[frame.role.eq('D_query')]
            for method,row in q.groupby('method')[['xy_rms_m','height_rms_m','tilt_rms_deg']].mean().iterrows():
                drows.append(dict(comparison=label,method=method,XY_RMS_m=row.xy_rms_m,height_RMS_m=row.height_rms_m,tilt_RMS_deg=row.tilt_rms_deg))
        texts.append(markdown_table(pd.DataFrame(drows)))
        if 'D_trajectory_ff' in followups:
            q=followups['D_trajectory_ff'];q=q[q.role.eq('D_query')];means=q.groupby('method').xy_rms_m.mean()
            texts += [f"Using known velocity/acceleration FF reduces mean XY RMS {means['pid']:.5f}→{means['pid_nominal_ff']:.5f}m ({100*(1-means['pid_nominal_ff']/means['pid']):.2f}%). ILC then reduces it to{means['pid_ff_ilc']:.5f}m: **{100*(1-means['pid_ff_ilc']/means['pid_nominal_ff']):.2f}% additional**, about{1000*(means['pid_nominal_ff']-means['pid_ff_ilc']):.2f}mm. The larger portion is usable planned-reference information, not learned dynamics. Independent measurement resolution and run-to-run scatter would be essential to verify the remaining small learning gain physically.\n"]
        erows=[]
        for label in ['E','E_trajectory_ff','E_feasible_descent']:
            frame=frames.get('E') if label=='E' else followups.get(label)
            if frame is None:continue
            for (scenario,planner),row in frame.groupby(['scenario','planner'])[['xy_rms_m','height_rms_m','terminal_original_goal_error_m','domain_exit']].mean().iterrows():
                erows.append(dict(comparison=label,scenario=scenario,planner=planner,XY_RMS_m=row.xy_rms_m,height_RMS_m=row.height_rms_m,terminal_error_m=row.terminal_original_goal_error_m,exit_fraction=row.domain_exit))
        texts.append(markdown_table(pd.DataFrame(erows)))
        texts+=['An8s minimum-jerk descent over1.8m has peak vertical speed1.875×1.8/8=0.421875m/s, exceeding the retained0.20m/s descent setpoint limit. The separate18s budget follows the analytical minimum16.875s and is declared without tuning gains/weights against its new response. It keeps the same planned-reference FF and adds no claim of touchdown or original free-time optimality after time stretching.\n']
        if 'D_trajectory_ff' in followups and 'E_trajectory_ff' in followups:
            fig,axs=plt.subplots(1,3,figsize=(14,4.8))
            q=followups['D_trajectory_ff'];q=q[q.role.eq('D_query')]
            methods=['pid','pid_nominal_ff','pid_ff_ilc'];means=q.groupby('method').xy_rms_m.mean().reindex(methods)
            axs[0].bar(range(3),means,color=COLORS[:3]);axs[0].set_xticks(range(3),['PID','PID+v/a FF','+ILC'],rotation=20);axs[0].set_ylabel('XY RMS [m]');axs[0].set_title('Repeated2m out/back')
            ev=followups['E_trajectory_ff'];values=ev[ev.scenario.eq('transfer2m')].groupby('planner').terminal_original_goal_error_m.mean().reindex(['smooth','linsen','spannagl'])
            axs[1].bar(range(3),values,color=COLORS[:3]);axs[1].set_xticks(range(3),['Smooth','Linsen','Spannagl'],rotation=20);axs[1].set_ylabel('Final original-goal error [m]');axs[1].set_title('2m transfer, same v/a FF')
            if 'E_feasible_descent' in followups:
                models=['smooth','linsen','spannagl'];x=np.arange(3)
                for j,(name,frame) in enumerate([('8s',ev[ev.scenario.eq('descent')]),('18s',followups['E_feasible_descent'])]):
                    values=frame.groupby('planner').height_rms_m.mean().reindex(models)
                    axs[2].bar(x+(j-.5)*.3,values,width=.3,label=name,color=COLORS[j])
                axs[2].set_xticks(x,['Smooth','Linsen','Spannagl'],rotation=20);axs[2].set_ylabel('Height RMS [m]');axs[2].legend();axs[2].set_title('Descent duration and existing speed cap')
            for ax in axs:ax.grid(axis='y',alpha=.2)
            fig.suptitle('Post-hoc stronger baselines: exploit known reference information first\nSame original goals and gains; incremental learning is shown separately')
            fig.tight_layout();fig.savefig(OUT/'matched_baselines.png',dpi=155);plt.close(fig);images.append(('matched_baselines.png','Known reference information and additional learning'))
    decision='''The most useful immediate result is the planned-reference feedforward baseline: the known velocity/acceleration reduces repeated2m XY RMS from0.56344 to0.19019m (66.2%). Against that stronger baseline, ILC adds4.33%, to0.18195m, rather than receiving credit for all of the improvement. Small local PID changes and ESO/INDI/actuator-aware linear MPC produce modest additional gains in their measured-origin assays. Wider authority helps the strong hypothetical continuation survive in more models, but does not recover position within6s.

Spannagl improves modeled XY return while spending more attitude/height margin; neither direct Linsen NMPC nor the new nonlinear actuator-aware SQP is a robust replacement across the retained model hypotheses. At the retained descent speed limit, an analytically feasible18s smooth descent performs essentially as well as the optimized guidance paths. The results favor strong baseline tracking, measured actuator identification and focused observer/predictive experiments before a claim that a more complex optimizer or learner is necessary.

These are **research candidates**, not deployed gain/controller selections. A uses late/release U139 origins and a particular local grid; it does not establish a global optimum or supersede the old broad sweep's earlier-origin warnings. C costs use weighted priorities, not a mathematical lexicographic attitude guarantee. Linsen/Spannagl originals already demonstrate onboard optimization, so solver choice alone is not a paper contribution. A credible paper route is measured hidden-actuator uncertainty and recovery/constraint margin, tested against the stronger known-reference baseline with prospective data.

'''
    report='''# Sequential A–E campaign, 2026-11-14

This is a new, sequential offline experiment. Real vehicle control, output configuration, deployment and hardware state are unchanged. Existing historical data have been inspected repeatedly; these results are retrospective counterfactuals and conditional model sensitivity, not blind prospective flight validation. Models and origins are correlated, not independent physical repetitions.

All measured-origin forecasts use the same calibrated voltage plant correction, known inertia/geometry, old quiet-flight residual force/moment, past-command actuator queues, motor lag, ring dynamics/reaction and three already-frozen effective-moment hypotheses. No hypothesis is relabelled as an independently validated new plant. U135 development includes a fixed transferred residual in its constructed world frame. Full future state feedback is ideal and origin voltage is frozen; noise robustness and greater-current battery sag remain unverified. Exact stage source locks and snapshots distinguish predictor assumptions from plant truth.

Scores use the common original XYZ goal, vertical tilt, saturation, computation and domain exits. A ground-clearance proxy or45° crossing ends a branch and its missing tail receives declared penalties. This is a research domain boundary, not an added flight stop. Clearance is estimated-ground/rigid-leg geometry, not a measured range. Numerical millimeter height errors are not real sensor accuracy.

'''+decision+'\n'+ '\n'.join(texts)+'''
## Sequence, mistakes and scope

A finished before B, B before C, C before D, D before E. Preparation/audit code was written concurrently; numerical stage receipts show execution order. The first A development used prescribed thrust, and every constructed case reached its ground proxy; those54branches and interrupted partial authority evaluation are invalidated under `invalid_constant_thrust_development/`. Fresh constructed XY/height outer loops replaced that unsuitable development setup; the same27gain grid was rerun. No gain coefficient was chosen from the interrupted evaluation. Historical data were already exposed, so no new blindness claim is made.

The earlier paper study's developmental plain PID was replaced here by the actual Experimental PI class with its signed antiwindup. Private controller memories advance on the common first sample; observer origin samples are consumed once. Mathematical tests do not validate real hardware performance.

These are representative implementations for each research track, not completion of every method in the literature map. New neural/meta representation training, full DeePC/SPC comparison, robust SLS/tube guarantees, SCvx, HIL/Pi timing and physical flights remain separate work. Negative simulation outcomes remain candidates for informative measured comparison after implementation/timing checks; no alternative is deployed by this campaign.

After numerical completion, the obsolete uncorrected E dispatcher was removed and the raw inner adapter now rejects vertical FF after thrust clipping, routing future callers through the correct altitude adapter. This does not change any accepted numerical branch's arithmetic. Exact pre-cleanup stage source bytes were verified and preserved; final research source hashes can differ from those historical numeric snapshots. See pre_cleanup_source_verification.json and final_receipt.json. Thirty-four final tests pass, including the same-QP fallback and the specific vertical/reference-velocity integration regressions.
'''
    write(HERE/'REPORT.md',report)
    cards=''.join(f'<section><h2>{html.escape(title)}</h2><a href="{name}"><img src="{name}" alt="{html.escape(title)}"></a></section>' for name,title in images)
    page=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>TVC A–E | 2026-11-14</title><style>body{{background:#eff3f6;color:#25364a;font:16px/1.7 system-ui;margin:0}}main{{max-width:1200px;margin:40px auto;padding:0 20px}}h1{{font-size:36px}}section{{background:white;padding:20px;border-radius:12px;margin:24px 0;border:1px solid #d3dce4}}img{{max-width:100%;height:auto}}a{{color:#007b83}}.lead{{font-size:20px}}</style><main><h1>Sequential A → E</h1><p class="lead">実測 보정 기체 모델 · 출력 범위 · 국소 PID · 외란 제어 · 예측 제어 · 반복 학습 · 유도 추종</p><p>완료된 주 비교 분기: {html.escape(str(counts))}. A/C 개발64분기는 별도입니다. 사후 수치·강화 기준 비교: {html.escape(str({k:len(v) for k,v in followups.items()}))}. 분기 수는 독립 비행 횟수가 아닙니다.</p><p><a href="/studies/attitude_learning/sequential_campaign/REPORT.md">과정·방법·전체 결과</a> · <a href="/studies/attitude_learning/sequential_campaign/README.md">재현 방법</a> · <a href="production_guard.json">실제 소스 보존</a></p><p>조건부 시뮬레이션이며 확대 범위·이후 궤적은 가정입니다. 실기 비행·배포·ARM은 수행하지 않았습니다.</p>{cards}</main></html>'''
    page=page.replace('実測','실측')
    write(OUT/'index.html',page)
    artifacts=[HERE/'REPORT.md',OUT/'index.html']+[OUT/name for name,_ in images]
    receipt=dict(date='2026-11-14',counts=counts,followup_counts={k:len(v) for k,v in followups.items()},plots=len(images),files_sha256={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in artifacts})
    write(OUT/'publication.json',json.dumps(receipt,indent=2)+'\n');print('Published',counts,len(images),'figures')


if __name__=='__main__':main()
