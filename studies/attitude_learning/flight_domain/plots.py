"""Read-only plots/gallery for the frozen flight-domain controller study.

Never runs a controller, changes a selection, refits a model, or truncates failed
trajectories into successful trials. Recorded flight is context, not a flight
of the alternate controller. All response curves retain native sample times.
"""
from __future__ import annotations

import html
import json
from pathlib import Path
import sys

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT))
from studies.attitude_learning.flight_domain.experiment import OUT,model_api,jobs,dump,sha
from studies.attitude_learning.flight_domain.controllers import KINDS

RESULT=OUT/'refinement'
PLOTS=OUT/'plots'
LABELS=dict(baseline='PID baseline',nominal_dynamics='Nominal dynamics',dob='Rate ESO / DOB',
    actuator_indi='Actuator-space INDI',composite_constant='Composite: constant',
    composite_physical='Composite: physical',composite_linear='Composite: linear',
    composite_learned='Composite: learned')
COLORS=dict(zip(KINDS,('#1b2026','#727b86','#b17b12','#2c78bd','#258d82','#d5723f','#bd4d5b','#8b5bb7')))
STYLES=dict(zip(KINDS,('-','--','-','-','-.',':','--','-')))
MODELS=('baseline','bias_xy','scale_bias_xy')
MODEL_LABELS=dict(zip(MODELS,('M0: original plant','M1: bias hypothesis','M2: lower effectiveness')))
GROUPS=('nominal','bias_change','slow_servo','low_effectiveness','gyro_noise','combined_shift','strong')
CARDS=[]


def trace_path(job,model,method):
    return RESULT/'measured'/f"{job['run']}_{job['event']}_{job['origin']:.4f}_{model}_{method}.csv"


def save(fig,name,title,note):
    fig.text(.5,.012,note,ha='center',fontsize=8.4)
    fig.tight_layout(rect=(0,.065,1,.94))
    path=PLOTS/name;fig.savefig(path,dpi=160,bbox_inches='tight');plt.close(fig)
    CARDS.append(dict(file='plots/'+name,title=title,note=note))


def development_plot(folder=RESULT,name='development_ranking.png',stage='Corrected integration'):
    frame=pd.read_csv(folder/'development/ranking.csv')
    selection=json.loads((folder/'selection.json').read_text(encoding='utf-8'))
    selected={x['id'] for x in selection['candidates']}
    frame['order']=frame.method.map({name:i for i,name in enumerate(KINDS)})
    frame=frame.sort_values(['order','score','candidate']).reset_index(drop=True)
    fig,ax=plt.subplots(figsize=(14,13));y=np.arange(len(frame))
    ax.barh(y,frame.score,color=[COLORS[m] for m in frame.method],alpha=.85)
    ax.set_yticks(y,[f"{'* ' if row.candidate in selected else ''}{row.candidate}" for row in frame.itertuples()],fontsize=9)
    pad=max(float(frame.score.max())*.012,.015)
    for i,row in enumerate(frame.itertuples()):
        ax.text(row.score+pad,i,f'{row.score:.2f} deg | {row.failures}/8 stops',va='center',fontsize=8)
    ax.set_xlim(0,float(frame.score.max())*1.32+.1);ax.invert_yaxis();ax.grid(axis='x',alpha=.2)
    ax.set_xlabel('Development mean penalized pointing error (deg)')
    fig.suptitle(f'{stage}: all 32 declared development configurations',fontsize=16)
    save(fig,name,'개발 구간: '+stage,
        '* Selected using the eight development tasks only; no final task or measured holdout selected a configuration.\n'
        'Unsimulated time after a 45 deg domain stop receives a 45 deg penalty. Stops are model-domain exits, not observed crashes.')


def heatmap(ax,data,title,cmap,formatter,vmin=0,vmax=None):
    image=ax.imshow(data.to_numpy(),aspect='auto',cmap=cmap,vmin=vmin,vmax=vmax)
    ax.set_xticks(np.arange(len(data.columns)),[x.replace('_','\n') for x in data.columns],fontsize=9)
    ax.set_yticks(np.arange(len(data.index)),[LABELS[x] for x in data.index],fontsize=10)
    ax.set_title(title,fontsize=13)
    for i in range(len(data)):
        for j in range(len(data.columns)):
            value=data.iloc[i,j]
            ax.text(j,i,formatter(value,data.columns[j]),ha='center',va='center',fontsize=9,
                color='white' if value>(image.norm.vmin+image.norm.vmax)*.58 else '#111111')
    return image


def synthetic_plot():
    frame=pd.read_csv(RESULT/'synthetic/metrics.csv')
    means=frame.groupby(['method','group']).penalized_error_deg.mean().unstack().reindex(index=KINDS,columns=GROUPS)
    failures=frame.groupby(['method','group']).failure.sum().unstack().reindex(index=KINDS,columns=GROUPS)
    fig,axes=plt.subplots(1,2,figsize=(20,7.5))
    first=heatmap(axes[0],means,'Final mean error; lower is better','YlOrRd',lambda v,g:f'{v:.2f}')
    second=heatmap(axes[1],failures,'Final 45 deg domain exits','OrRd',lambda v,g:f'{int(v)}/{2 if g=="strong" else 4}',vmax=4)
    fig.colorbar(first,ax=axes[0],shrink=.65,label='Penalized error (deg)')
    fig.colorbar(second,ax=axes[1],shrink=.65,label='Number of domain exits')
    fig.suptitle('Frozen final synthetic tasks: 24 ordinary cases + 2 strong-push cases',fontsize=16)
    save(fig,'synthetic_final.png','최종 합성 시뮬레이션: 오차와 종료',
        'Eight selected methods, identical task seeds/disturbances. Strong pushes are separate stress cases.\n'
        'These are model-family tests, not real-flight validation; final outcomes did not change gains or the learned representation.')


def measured_plot():
    frame=pd.read_csv(RESULT/'measured/group_summary.csv')
    fig,axes=plt.subplots(2,3,figsize=(20,11));x=np.arange(len(KINDS))
    for row,group in enumerate(('primary','early_sensitivity')):
        for col,model in enumerate(MODELS):
            ax=axes[row,col]
            subset=frame[(frame.group==group)&(frame.model==model)].set_index('method').reindex(KINDS)
            ax.bar(x,subset.penalized_error_deg,color=[COLORS[m] for m in KINDS])
            baseline=float(subset.loc['baseline','penalized_error_deg'])
            ax.axhline(baseline,color='#111111',ls='--',lw=1,label=f'PID {baseline:.2f} deg')
            ax.set_xticks(x,[LABELS[m] for m in KINDS],rotation=55,ha='right',fontsize=8)
            ax.set_title(f'{"Late release" if row==0 else "Early release"} | {MODEL_LABELS[model]}',fontsize=11)
            ax.set_ylabel('Mean penalized pointing error (deg)');ax.grid(axis='y',alpha=.2);ax.legend(fontsize=8)
    fig.suptitle('Measured initial conditions: all eight methods and all three plant hypotheses',fontsize=16)
    save(fig,'measured_model_summary.png','실측 초기조건: 방법·모델별 비교',
        'Average origins within each physical hand event, then give events equal weight. Primary and early origins remain separate.\n'
        'M0/M1/M2 are frozen hypotheses, not confidence limits. M2 previously failed whole-transient model validation.')


def measured_reference(context,job):
    d=context['d'];first=int(np.argmin(np.abs(d.arm_s.to_numpy()-job['origin'])))
    last=int(np.searchsorted(d.arm_s,job['end'],side='right')-1)
    rows=context['inputs'].iloc[first:last+1];state=context['x'][first:last+1]
    target=np.asarray([model_api.base.euler_to_quat(*np.radians((r.reference_pitch_deg,r.reference_yaw_deg)),0.)
                       for r in rows.itertuples()])
    return pd.DataFrame(dict(arm_s=rows.arm_s.to_numpy(),
        target_pointing_error_deg=np.degrees(model_api.pointing_error(state[:,6:10],target)),
        lateral_rate_dps=np.degrees(np.linalg.norm(state[:,10:12],axis=1)),
        gimbal_inner_deg=rows.gimbal_inner_deg.to_numpy(),gimbal_outer_deg=rows.gimbal_outer_deg.to_numpy()))


def actual_plot(contexts):
    primary=[job for job in jobs() if job['group']=='primary']
    fig,axes=plt.subplots(4,3,figsize=(20,16),sharex='col');alignment=[];export=[]
    columns=('target_pointing_error_deg','lateral_rate_dps','gimbal_inner_deg','gimbal_outer_deg')
    ylabels=('Pointing error (deg)','Lateral rate norm (deg/s)','Inner ring command (deg)','Outer ring command (deg)')
    for col,job in enumerate(primary):
        measured=measured_reference(contexts[job['run']],job)
        export.append(measured.assign(run=job['run'],event=job['event'],origin=job['origin']))
        for method in KINDS:
            tr=pd.read_csv(trace_path(job,'baseline',method))
            # A failed prediction can end earlier. Compare its existing prefix,
            # never pad it with recovered motion or interpolate sample timing.
            observed=measured.iloc[:len(tr)]
            if not np.allclose(tr.arm_s,observed.arm_s,rtol=0,atol=1e-12):
                raise AssertionError('Forecast and actual native timestamps differ')
            tr['lateral_rate_dps']=np.degrees(np.linalg.norm(tr[['wx','wy']].to_numpy(),axis=1))
            alignment.append(dict(run=job['run'],event=job['event'],method=method,samples=len(tr),
                initial_pointing_difference_deg=float(abs(tr.target_pointing_error_deg.iloc[0]-measured.target_pointing_error_deg.iloc[0])),
                max_timestamp_difference_s=float(np.max(np.abs(tr.arm_s-observed.arm_s)))))
            for row,key in enumerate(columns):
                axes[row,col].plot(tr.arm_s-job['origin'],tr[key],label=LABELS[method],
                    color=COLORS[method],ls=STYLES[method],lw=1.25,alpha=.9)
        for row,(key,label) in enumerate(zip(columns,ylabels)):
            axes[row,col].plot(measured.arm_s-job['origin'],measured[key],color='#111111',ls=(0,(5,2)),
                lw=2.3,label='Recorded flight',zorder=10)
            axes[row,col].set_ylabel(label);axes[row,col].grid(alpha=.2)
            if row==3:axes[row,col].set_xlabel('Time from measured initial condition (s)')
        axes[0,col].set_title(f"{job['run']} {job['event']}\nARM t0={job['origin']:.4f}s | M0",fontsize=11)
    handles,labels=axes[0,0].get_legend_handles_labels()
    fig.legend(handles,labels,ncol=5,loc='upper center',bbox_to_anchor=(.5,.985),fontsize=9)
    fig.suptitle('Recorded flight and simulated alternatives from the same measured state',fontsize=16,y=1.015)
    save(fig,'actual_overlay.png','실측 비행과 시뮬레이션 중첩',
        'The recorded trace is context, not a trial of the alternate controller; later hand/contact forces are unknown. Native sample times, no interpolation.\n'
        'Ring traces are commands, not measured servo angles. Current PID uses Icap3; historical U135 used Icap2. Same prescribed future reference/thrust/voltage.')
    pd.concat(export,ignore_index=True).to_csv(PLOTS/'actual_overlay_samples.csv',index=False,lineterminator='\n')
    dump(PLOTS/'actual_alignment.json',alignment)


def compact_primary_plot(contexts):
    """Declared readable subset; complete eight-method panels remain available."""
    primary=[job for job in jobs() if job['group']=='primary']
    methods=('baseline','dob','actuator_indi','composite_constant','composite_learned')
    fig,axes=plt.subplots(1,3,figsize=(18,5.6))
    for ax,job in zip(axes,primary):
        for method in methods:
            tr=pd.read_csv(trace_path(job,'baseline',method))
            ax.plot(tr.arm_s-job['origin'],tr.target_pointing_error_deg,color=COLORS[method],
                ls=STYLES[method],lw=1.9 if method=='baseline' else 1.6,label=LABELS[method])
        actual=measured_reference(contexts[job['run']],job)
        ax.plot(actual.arm_s-job['origin'],actual.target_pointing_error_deg,color='#111111',
                ls=(0,(4,2)),lw=2.2,label='Recorded flight')
        ax.set_title(f"{job['run']} | {job['event']}\nt0={job['origin']:.4f}s",fontsize=12)
        ax.set_xlabel('Time from measured release state (s)');ax.set_ylabel('Pointing error (deg)');ax.grid(alpha=.2)
    handles,labels=axes[0].get_legend_handles_labels()
    fig.legend(handles,labels,ncol=3,loc='upper center',bbox_to_anchor=(.5,1.055),fontsize=10)
    fig.suptitle('Measured release response: recorded flight and simulated alternatives (M0)',fontsize=16,y=1.13)
    save(fig,'primary_responses.png','주 평가 3구간: 실측과 주요 제어기 응답',
        'Same measured initial state and historical memory; recorded future reference/thrust/voltage are prescribed. Later hand forces are unknown.\n'
        'The alternatives are simulated, not flown. Historical U135 used Icap2; current PID simulation uses Icap3. All eight methods appear in the full panels.')


def matched_basis_plot():
    folder=OUT/'matched_basis'
    if not (folder/'receipt.json').exists():return
    main_syn=pd.read_csv(RESULT/'synthetic/metrics.csv')
    match_syn=pd.read_csv(folder/'synthetic/metrics.csv')
    main_real=pd.read_csv(RESULT/'measured/group_summary.csv')
    match_real=pd.read_csv(folder/'measured/group_summary.csv')
    labels=('PID','Constant basis\nmatched gains','Learned basis')
    colors=(COLORS['baseline'],COLORS['composite_constant'],COLORS['composite_learned'])
    fig,axes=plt.subplots(1,4,figsize=(19,5.5))
    ordinary=main_syn[main_syn.group!='strong'];matched_ordinary=match_syn[match_syn.group!='strong']
    values=[ordinary[ordinary.method=='baseline'].penalized_error_deg.mean(),
            matched_ordinary.penalized_error_deg.mean(),
            ordinary[ordinary.method=='composite_learned'].penalized_error_deg.mean()]
    axes[0].bar(range(3),values,color=colors);axes[0].set_title('Final ordinary synthetic tasks')
    for axis,model in zip(axes[1:],MODELS):
        original=main_real[(main_real.group=='primary')&(main_real.model==model)].set_index('method')
        matched=match_real[(match_real.group=='primary')&(match_real.model==model)]
        values=[original.loc['baseline','penalized_error_deg'],matched.penalized_error_deg.iloc[0],
                original.loc['composite_learned','penalized_error_deg']]
        axis.bar(range(3),values,color=colors);axis.set_title(MODEL_LABELS[model]+' | primary')
    for axis in axes:
        axis.set_xticks(range(3),labels,fontsize=9);axis.set_ylabel('Penalized pointing error (deg)');axis.grid(axis='y',alpha=.2)
    fig.suptitle('Matched adaptation gains: constant and learned residual bases',fontsize=16)
    save(fig,'matched_basis.png','같은 적응 게인: 상수 기저와 학습 기저 비교',
        'The learned method selected on development fixes Q/R and all other settings; only its basis is replaced by a constant.\n'
        'This 53-branch ablation was declared before final outcomes were inspected. It is supplementary and does not change primary method selection.')


def existing_mechanism_cards():
    for filename,title,note in (
        ('development_mechanism/mechanism_summary.png','개발 단계에서 찾은 구현 문제',
         'Two nominal development tasks isolate input-dependent reaction feedforward and cold INDI initialization. No final outcome selected these changes.'),
        ('development_mechanism/allocation/allocation_comparison.png','추정 추력으로 각도 배분 보정',
         'Four additional development branches keep requested total thrust and the motor surface fixed while scheduling private angular effectiveness.')):
        if (OUT/filename).exists():CARDS.append(dict(file=filename,title=title,note=note))


def existing_prediction_cards():
    for filename,title,note in (
        ('refinement/prediction/query_prediction.png','실측 잔차 예측: 상수·선형·학습 기저',
         'Frozen training representations, causal past-only head fitting and later measured residual queries. These residuals include model error; they are not measured external torque.'),
        ('refinement/prediction/feature_coverage.png','학습 데이터와 실제 평가 신호 범위',
         'Feature coverage diagnoses differences between training and evaluation inputs. Coverage alone does not establish predictive accuracy or closed-loop stability.')):
        if (OUT/filename).exists():CARDS.append(dict(file=filename,title=title,note=note))


def all_origins_plot(contexts):
    fig,axes=plt.subplots(3,3,figsize=(20,15))
    for ax,job in zip(axes.flat,jobs()):
        for method in KINDS:
            tr=pd.read_csv(trace_path(job,'baseline',method))
            ax.plot(tr.arm_s-job['origin'],tr.target_pointing_error_deg,color=COLORS[method],
                ls=STYLES[method],lw=1.2,label=LABELS[method])
        measured=measured_reference(contexts[job['run']],job)
        ax.plot(measured.arm_s-job['origin'],measured.target_pointing_error_deg,color='#111111',ls=(0,(5,2)),lw=2.,label='Recorded flight')
        ax.set_title(f"{job['run']} {job['event']} | t0={job['origin']:.4f}s\n{job['group']}",fontsize=10)
        ax.set_xlabel('Time from measured origin (s)');ax.set_ylabel('Pointing error (deg)');ax.grid(alpha=.2)
    handles,labels=axes.flat[0].get_legend_handles_labels()
    fig.legend(handles,labels,ncol=5,loc='upper center',bbox_to_anchor=(.5,.985),fontsize=9)
    fig.suptitle('Every frozen measured origin under M0; no example chosen for its result',fontsize=16,y=1.015)
    save(fig,'all_measured_origins.png','고정된 실측 초기조건 9개 전체',
        'All nine origins, including both strong-push starts. Origins from one push are not independent experiments.\n'
        'Prediction ends on a 45 deg model-domain exit; absent tails are not evidence of recovery. Ground/contact dynamics are not simulated.')


def engagement_plot():
    real=pd.read_csv(RESULT/'measured/metrics.csv');synthetic=pd.read_csv(RESULT/'synthetic/metrics.csv')
    jumps=real.groupby('method').first_command_difference_deg.max().reindex(KINDS)
    sat=synthetic[synthetic.group!='strong'].groupby('method').saturation_fraction.mean().reindex(KINDS)
    fig,axes=plt.subplots(1,2,figsize=(16,6));x=np.arange(len(KINDS))
    axes[0].barh(x,jumps,color=[COLORS[m] for m in KINDS]);axes[0].set_yticks(x,[LABELS[m] for m in KINDS])
    axes[0].invert_yaxis();axes[0].set_xlabel('Worst same-state first command difference (deg)');axes[0].grid(axis='x',alpha=.2)
    axes[0].set_title(f'Bumpless transfer: maximum {jumps.max():.3g} deg')
    # Fixed tiny scale makes roundoff visible without suggesting meaningful motion.
    if jumps.max()<1e-10:axes[0].set_xlim(0,1e-12)
    axes[1].bar(x,100*sat,color=[COLORS[m] for m in KINDS]);axes[1].set_xticks(x,[LABELS[m] for m in KINDS],rotation=50,ha='right',fontsize=9)
    axes[1].set_ylabel('Allocated ring saturation (% of post-push samples)');axes[1].grid(axis='y',alpha=.2)
    axes[1].set_title('Final ordinary synthetic tasks: mean saturation')
    fig.suptitle('Command continuity and available actuator authority are separate checks',fontsize=15)
    save(fig,'engagement_saturation.png','보상 전환 연속성과 짐벌 포화',
        'First-command difference is against PID at the same state, not the change from the preceding flight sample.\n'
        'Zero engagement difference does not prove later stability. Saturation refers to commanded/model limits, not measured servo tracking.')


def training_plot():
    document=json.loads((OUT/'learning/representation_100.json').read_text(encoding='utf-8'))
    history=pd.DataFrame(document['training_history']);mapping=document['task_domain_mapping']
    values=list(mapping.values()) if isinstance(mapping,dict) else mapping
    counts=pd.Series(values).value_counts().to_numpy(dtype=float);probability=counts/counts.sum()
    entropy=float(-np.sum(probability*np.log(probability)));majority=float(probability.max())
    fig,axes=plt.subplots(1,3,figsize=(18,5.7))
    axes[0].plot(history.epoch,history.prediction_mse,color='#257ca5',lw=2)
    axes[0].set_ylabel('Training query residual MSE ((rad/s²)²)');axes[0].set_title('Residual prediction during encoder training')
    axes[1].plot(history.epoch,history.domain_ce,color='#8b5bb7',lw=2,label='Recorded classifier CE')
    axes[1].axhline(math_log(len(counts)),color='#727b86',ls='--',label='Uniform-class CE')
    axes[1].axhline(entropy,color='#b17b12',ls=':',label='Task-prior CE')
    axes[1].set_ylabel('Domain cross entropy');axes[1].set_title(f'{len(counts)} declared training domains');axes[1].legend(fontsize=8)
    axes[2].plot(history.epoch,100*history.domain_accuracy,color='#258d82',lw=2,label='Recorded domain accuracy')
    axes[2].axhline(100*majority,color='#727b86',ls='--',label='Always choose majority domain')
    axes[2].set_ylabel('Domain classifier accuracy (%)');axes[2].set_title('Classifier capability must also be checked');axes[2].legend(fontsize=8)
    for ax in axes:
        ax.axvline(30,color='#727b86',ls=':',alpha=.7)
        ax.set_xlabel('Epoch (dotted marker: original 30-epoch budget)');ax.grid(alpha=.2)
    fig.suptitle('DAIML training diagnostics; no final-task signal used for fitting',fontsize=15)
    save(fig,'training_diagnostics.png','학습 과정과 도메인 판별기 진단',
        'These are training curves, not closed-loop validation. High classifier loss alone cannot prove domain invariance when the classifier is weak.\n'
        'The fixed epoch budget and TVC matched-filter/chronological adaptations differ from the original Neural-Fly flight experiment.')


def math_log(value):
    return float(np.log(value))


def gallery():
    cards='\n'.join(f'<section><h2>{html.escape(card["title"])}</h2><a href="{card["file"]}"><img src="{card["file"]}" alt="{html.escape(card["title"])}"></a><p>{html.escape(card["note"]).replace(chr(10),"<br>")}</p></section>' for card in CARDS)
    summary=json.loads((RESULT/'summary.json').read_text(encoding='utf-8'))['methods']
    baseline=next(row for row in summary if row['method']=='baseline')
    dob=next(row for row in summary if row['method']=='dob')
    lead=(f"실측 초기조건의 M0 주 평가에서 ESO/DOB 평균 자세 오차는 "
          f"{baseline['primary_baseline_error_deg']:.3f}° → {dob['primary_baseline_error_deg']:.3f}° "
          f"({dob['primary_baseline_improvement_pct']:.1f}% 감소)였습니다. "
          "초기 회복의 일부 구간은 더 나빠졌고 강한 밀침의 회복을 입증하지 못했습니다. "
          "학습 기저가 같은 적응 게인의 상수 기저보다 우수하다는 결과도 얻지 못했습니다.")
    page=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>TVC 비행 도메인 제어 비교</title><style>body{{margin:0;background:#f5f3ed;color:#20262c;font:16px/1.6 system-ui,sans-serif}}main{{max-width:1500px;margin:auto;padding:32px}}h1{{font-size:30px}}h2{{font-size:22px}}section{{background:white;padding:20px;margin:24px 0;border:1px solid #dcdad2;border-radius:8px}}img{{width:100%;height:auto}}a{{color:#195c86}}p{{max-width:1200px}}.links{{display:flex;gap:20px;flex-wrap:wrap}}.scope{{border-left:4px solid #247b95;padding-left:16px}}</style>
<main><h1>TVC 비행 도메인 제어 비교</h1><p class="scope"><strong>오프라인·조건부 결과입니다.</strong> {html.escape(lead)}</p><p>PID 기준선과 실측 초기조건을 고정했습니다. 32개 설정은 개발 구간에서 선택했으며, 최종 합성 과제와 실측 비행 구간은 선택 후 평가했습니다. 실제 기체 제어 코드는 변경하지 않았습니다.</p>
<nav class="links"><a href="../../../studies/attitude_learning/flight_domain/REPORT.md">결과 보고서</a><a href="../../../studies/attitude_learning/flight_domain/LITERATURE_IMPLEMENTATIONS.md">원문·구현 감사</a><a href="refinement/selection.json">고정된 설정</a><a href="refinement/protocol.json">평가 규약</a><a href="refinement/receipt.json">검증 기록</a></nav>
<p>실측과 중첩한 다른 제어기의 응답은 시뮬레이션입니다. 실측 이후의 손 접촉과 지면 충돌은 재현하지 않으므로 비행 검증 또는 추락 방지 입증으로 해석하지 않습니다.</p>{cards}</main></html>'''
    (OUT/'index.html').write_text(page,encoding='utf-8',newline='\n')


def generate():
    if not (RESULT/'receipt.json').exists():
        raise RuntimeError('Final evaluation receipt required before publishing plots')
    CARDS.clear();PLOTS.mkdir(parents=True,exist_ok=True)
    plt.rcParams.update({'font.family':'DejaVu Sans','axes.spines.top':False,'axes.spines.right':False})
    contexts={run:model_api.load_run(run) for run in ('U135','U139')}
    compact_primary_plot(contexts);synthetic_plot();measured_plot();matched_basis_plot();existing_prediction_cards()
    actual_plot(contexts);all_origins_plot(contexts);engagement_plot()
    existing_mechanism_cards()
    development_plot(OUT,'initial_development_ranking.png','Initial integration, preserved');development_plot()
    training_plot();gallery()
    sources=[Path(__file__),OUT/'protocol.json',OUT/'selection.json',OUT/'development/ranking.csv',
        RESULT/'protocol.json',RESULT/'selection.json',RESULT/'receipt.json',RESULT/'summary.json',
        RESULT/'development/ranking.csv',RESULT/'synthetic/metrics.csv',RESULT/'measured/metrics.csv',
        RESULT/'measured/group_summary.csv',OUT/'learning/representation_100.json']
    for context in contexts.values():
        path=context['source'];sources.append(path/'controller.csv' if path.is_dir() else path)
    for job in jobs():
        sources.extend(trace_path(job,'baseline',method) for method in KINDS)
    if (OUT/'matched_basis/receipt.json').exists():
        sources.extend(OUT/'matched_basis'/name for name in
            ('protocol.json','receipt.json','synthetic/metrics.csv','measured/group_summary.csv'))
    if (RESULT/'prediction/plots_receipt.json').exists():
        sources.extend(RESULT/'prediction'/name for name in ('receipt.json','plots_receipt.json','metrics.csv','coverage.csv'))
    outputs=[OUT/card['file'] for card in CARDS]+[PLOTS/'actual_overlay_samples.csv',PLOTS/'actual_alignment.json',OUT/'index.html']
    dump(OUT/'plots_receipt.json',dict(scope='Read-only postprocessing; no simulation, refitting or selection.',
        source_sha256={str(path.relative_to(ROOT)).replace('\\','/'):sha(path) for path in sources},
        output_sha256={str(path.relative_to(OUT)).replace('\\','/'):sha(path) for path in outputs},cards=CARDS))
    print(f'Published {len(CARDS)} figures and gallery: {OUT / "index.html"}',flush=True)


if __name__=='__main__':generate()
