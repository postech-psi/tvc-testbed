"""Publish completed outputs without importing the control or simulation code."""
from pathlib import Path
import hashlib
import html
import json
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
OUT=ROOT/'out/attitude_learning/paper_reproduction'
LABEL={'pid_archived_U139':'PID (archived U139)','linsen_R0.5':'Linsen NMPC','spannagl_L0.5':'Spannagl NMPC + PID'}
COLORS={'pid_archived_U139':'#303e50','linsen_R0.5':'#d26c30','spannagl_L0.5':'#008b8b'}
METHODS=list(LABEL)
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'axes.titleweight':'bold','figure.facecolor':'white','axes.labelcolor':'#303e50'})


def write(path,text):
    Path(path).write_text(text,encoding='utf-8',newline='\n')


def trace(record,group='validation'):
    return pd.read_csv(OUT/group/'traces'/f'{record.branch_id}.csv')


def figures(data,dev,diag):
    primary=data[data.role.eq('primary')]
    fig,axs=plt.subplots(1,3,figsize=(13,4.5))
    for ax,col,label in zip(axs,['xy_rms_m','height_rms_m','tilt_rms_deg'],['XY RMS [m]','Height RMS [m]','Vertical tilt RMS [deg]']):
        values=primary.groupby('method')[col].mean().reindex(METHODS)
        ax.bar(range(3),values,color=[COLORS[m] for m in METHODS],width=.65)
        for i,v in enumerate(values):ax.text(i,v,f'{v:.3f}',ha='center',va='bottom',fontsize=10)
        ax.set_xticks(range(3),['PID','Linsen','Spannagl']);ax.set_ylabel(label);ax.set_ylim(0,max(values)*1.2);ax.grid(axis='y',alpha=.2)
    fig.suptitle('Locked U139 late-origin comparison: 2 pushes × 3 model hypotheses\nFailed tail penalized; correlated scenarios, not 6 independent flights',fontsize=13)
    fig.tight_layout();fig.savefig(OUT/'summary.png',dpi=165);plt.close(fig)

    nominal=primary[primary.model.eq('baseline')]
    fig,axs=plt.subplots(2,3,figsize=(13,8),sharex='col')
    for row,event in enumerate(['push1','push2']):
        records=nominal[nominal.event.eq(event)]
        for method in METHODS:
            tr=trace(records[records.method.eq(method)].iloc[0])
            for ax,col in zip(axs[row],['xy_error_m','height_m','tilt_deg']):ax.plot(tr.t_s,tr[col],color=COLORS[method],label=LABEL[method],lw=1.8)
        observed=pd.read_csv(OUT/'observed'/f'U139_{event}_late.csv')
        for ax,col in zip(axs[row],['xy_error_m','z','tilt_deg']):ax.plot(observed.t_s,observed[col],color='#888888',ls=':',lw=1.3,label='Observed historical flight')
        axs[row,1].axhline(.6,color='#999999',ls='--',lw=.8)
        for ax in axs[row]:ax.grid(alpha=.2);ax.set_xlabel('Time after measured origin [s]')
        axs[row,0].set_ylabel(f'{event}: XY error [m]');axs[row,1].set_ylabel('Height [m]');axs[row,2].set_ylabel('Vertical tilt [deg]')
    axs[0,0].legend(fontsize=8)
    fig.suptitle('Baseline plant hypothesis: faster XY return can spend height/attitude margin\nDotted observed trajectory is context, not alternate-controller validation')
    fig.tight_layout();fig.savefig(OUT/'nominal_recovery.png',dpi=165);plt.close(fig)

    cases=data[['job','model','role']].drop_duplicates().sort_values(['role','job','model'])
    cases=cases[~cases.role.eq('censored_stress')]
    arr=[];labels=[];notes=[]
    for c in cases.itertuples():
        subset=data[data.job.eq(c.job)&data.model.eq(c.model)].set_index('method')
        baseline=subset.loc[METHODS[0],'objective'];arr.append([100*(subset.loc[m,'objective']/baseline-1) for m in METHODS[1:]])
        notes.append(['FAIL' if subset.loc[m,'domain_exit'] else f"{arr[-1][i]:+.0f}%" for i,m in enumerate(METHODS[1:])])
        labels.append(c.job.replace('U139_','')+' / '+c.model)
    fig,ax=plt.subplots(figsize=(10,7))
    im=ax.imshow(arr,cmap='RdBu_r',vmin=-70,vmax=70,aspect='auto')
    for i,row in enumerate(notes):
        for j,v in enumerate(row):ax.text(j,i,v,ha='center',va='center',fontsize=9)
    ax.set_xticks([0,1],['Linsen NMPC','Spannagl NMPC + PID']);ax.set_yticks(range(len(labels)),labels,fontsize=8)
    ax.set_title('Common-goal cost change vs PID: negative is better\nXY/0.5m, height/0.2m, tilt/10deg squared + 100 per domain exit')
    fig.colorbar(im,ax=ax,label='Cost change [%]; colors clipped at ±70%');fig.tight_layout();fig.savefig(OUT/'model_sensitivity.png',dpi=165);plt.close(fig)

    fig,axs=plt.subplots(2,2,figsize=(12,8),sharex=True)
    for method in METHODS:
        row=data[data.job.eq('U139_strong_late')&data.model.eq('baseline')&data.method.eq(method)].iloc[0];tr=trace(row)
        for ax,col in zip(axs.flat,['tilt_deg','height_m','inner_deg','thrust_N']):ax.plot(tr.t_s,tr[col],label=LABEL[method],color=COLORS[method])
    for ax,label in zip(axs.flat,['Vertical tilt [deg]','Height [m]','Inner command [deg]','Nominal mapped thrust [N]']):ax.set_ylabel(label);ax.set_xlabel('Time after measured origin [s]');ax.grid(alpha=.2)
    axs[0,0].legend(fontsize=8);fig.suptitle('Strong push: only 0.5494 s of comparable post-origin evidence\nNo complete-recovery claim; failed NLPs may retain previous commands')
    fig.tight_layout();fig.savefig(OUT/'strong_censored.png',dpi=165);plt.close(fig)

    fig,axs=plt.subplots(1,2,figsize=(13,4.8))
    means=dev.groupby('method').objective.mean().sort_index()
    axs[0].bar(range(len(means)),means,color=['#d26c30' if n.startswith('linsen') else '#008b8b' for n in means.index]);axs[0].set_yscale('log');axs[0].set_xticks(range(len(means)),means.index,rotation=45,ha='right',fontsize=8);axs[0].set_ylabel('Development cost (log scale)');axs[0].set_title('U135-derived development only')
    for i,m in enumerate(METHODS):
        vals=primary[primary.method.eq(m)].update_p99_ms
        axs[1].scatter(np.full(len(vals),i),vals,color=COLORS[m],alpha=.8)
    axs[1].set_xticks(range(3),['PID','Linsen','Spannagl']);axs[1].set_yscale('log');axs[1].set_ylabel('Per-branch p99 update time [ms]');axs[1].axhline(20,color='#d26c30',ls=':',label='Linsen period 20 ms');axs[1].axhline(40,color='#008b8b',ls=':',label='Spannagl period 40 ms');axs[1].legend(fontsize=8);axs[1].set_title('Laptop, two concurrent workers; not Pi')
    fig.tight_layout();fig.savefig(OUT/'tuning_runtime.png',dpi=165);plt.close(fig)

    guide=json.loads((OUT/'guidance.json').read_text());fig,axs=plt.subplots(2,2,figsize=(11,7))
    for item in guide:
        row=0 if item['scenario']=='transfer2m' else 1
        if item['method']=='Linsen':
            states=np.array(item['state']).T;t=np.array(item['time_s']);p=states[:,:3];v=states[:,3:6]
        else:
            p=np.array(item['position']);v=np.array(item['velocity']);t=np.linspace(0,item['duration'],len(p))
        color='#d26c30' if item['method']=='Linsen' else '#008b8b'
        axs[row,0].plot(p[:,0],p[:,2],'.-',color=color,label=item['method']);axs[row,1].plot(t,np.linalg.norm(v,axis=1),color=color,label=item['method'])
    for row,title in enumerate(['2 m horizontal transfer','2.0 m → 0.2 m descent, 0.5 m lateral']):
        axs[row,0].set_title(title);axs[row,0].set_xlabel('Horizontal position [m]');axs[row,0].set_ylabel('Height [m]');axs[row,0].grid(alpha=.2)
        axs[row,1].set_xlabel('Optimized time [s]');axs[row,1].set_ylabel('Speed [m/s]');axs[row,1].grid(alpha=.2);axs[row,1].axhline(.5,color='#888888',ls=':')
    axs[0,0].legend();fig.suptitle('Separate original-equation free-time guidance NLPs\nFeasible nodal point-mass plans; not executed landings. Spannagl speed bound is soft.')
    fig.tight_layout();fig.savefig(OUT/'guidance.png',dpi=165);plt.close(fig)

    if diag is not None:
        fig,axs=plt.subplots(1,2,figsize=(12,4.8))
        for ax,event in zip(axs,['push1','push2']):
            baseline=primary[primary.event.eq(event)&primary.model.eq('baseline')]
            table=diag[diag.event.eq(event)].pivot(index='intervention',columns='method',values='objective')
            table.loc['physical_primary']=[baseline[baseline.method.eq(m)].objective.iloc[0] for m in table.columns]
            table=table.reindex(['physical_primary','instant_actuation','observer_off','extra_delay_20ms','extra_delay_40ms','extra_delay_80ms'])
            for method in METHODS:
                ax.plot(range(len(table)),table[method],'.-',color=COLORS[method],label=LABEL[method])
            ax.set_xticks(range(len(table)),['Physical','Instant\nactuator','Observer\noff','+20ms','+40ms','+80ms'],rotation=20,ha='right',fontsize=8)
            ax.set_title(event);ax.set_ylabel('Common-goal cost');ax.grid(alpha=.2)
        axs[0].legend(fontsize=8);fig.suptitle('Post-hoc mechanism checks, baseline plant only\nNo retuning; ideal actuator is not a hardware upgrade claim')
        fig.tight_layout();fig.savefig(OUT/'mechanism.png',dpi=165);plt.close(fig)


def main():
    data=pd.read_csv(OUT/'validation/metrics.csv');dev=pd.read_csv(OUT/'development/metrics.csv')
    diag=pd.read_csv(OUT/'diagnostics/metrics.csv') if (OUT/'diagnostics/metrics.csv').exists() else None
    figures(data,dev,diag)
    primary=data[data.role.eq('primary')];summary=primary.groupby('method')[['xy_rms_m','height_rms_m','tilt_rms_deg','objective','domain_exit','update_p99_ms']].mean().reindex(METHODS)
    summary['failures_count']=primary.groupby('method').domain_exit.sum();summary.to_csv(OUT/'summary.csv',lineterminator='\n')
    pair=primary.pivot(index=['job','model'],columns='method',values='xy_rms_m')
    span_improve=100*(1-pair['spannagl_L0.5']/pair['pid_archived_U139'])
    nominal=primary[primary.model.eq('baseline')].groupby('method')[['xy_rms_m','height_rms_m','tilt_rms_deg','objective']].mean()
    nominal_gain=100*(1-nominal.loc['spannagl_L0.5','xy_rms_m']/nominal.loc['pid_archived_U139','xy_rms_m'])
    table='| Method | XY RMS m | Height RMS m | Tilt RMS deg | Domain exits /6 |\n|---|---:|---:|---:|---:|\n'
    for method,row in summary.iterrows():table+=f"| {LABEL[method]} | {row.xy_rms_m:.3f} | {row.height_rms_m:.3f} | {row.tilt_rms_deg:.2f} | {int(row.failures_count)}/6 |\n"
    report=f'''# Linsen / Spannagl equation-level transfer study

2026-11-10. **Keep the archived PID reference; neither transferred controller is qualified as an overall replacement.** This study changes no flight control, deployment or hardware. Source preservation is recorded in [verification.json](../../../out/attitude_learning/paper_reproduction/verification.json).

Spannagl's NMPC-over-PID has a useful conditional advantage: baseline-plant late-origin XY RMS improves **{nominal_gain:.1f}%**, from {nominal.loc['pid_archived_U139','xy_rms_m']:.3f} to {nominal.loc['spannagl_L0.5','xy_rms_m']:.3f} m. Across all three competing plant hypotheses it improves XY in **{int((span_improve>0).sum())}/6** late-origin branches, but the worst branch worsens **{-span_improve.min():.1f}%**. Height and tilt cost increase. Linsen's direct NMPC is substantially more fragile on these uncertain actuator/torque models.

## Locked validation result

Two physical small pushes × three correlated model hypotheses, with one conservative later origin per push. Failed remaining time receives 3 m XY, 1 m height and45° tilt penalties; exits are counted separately. These are conditional counterfactual simulations, not six independent flight tests.

{table}
The six release-origin sensitivity branches add additional failures: Linsen {int(data[data.role.eq('sensitivity')&data.method.eq('linsen_R0.5')].domain_exit.sum())}/6, Spannagl {int(data[data.role.eq('sensitivity')&data.method.eq('spannagl_L0.5')].domain_exit.sum())}/6, PID {int(data[data.role.eq('sensitivity')&data.method.eq('pid_archived_U139')].domain_exit.sum())}/6. Full per-branch metrics and traces are retained, including negative results.

At the nominal model, Spannagl trades XY {nominal.loc['pid_archived_U139','xy_rms_m']:.3f}→{nominal.loc['spannagl_L0.5','xy_rms_m']:.3f}m against height RMS {nominal.loc['pid_archived_U139','height_rms_m']:.4f}→{nominal.loc['spannagl_L0.5','height_rms_m']:.4f}m and vertical tilt RMS {nominal.loc['pid_archived_U139','tilt_rms_deg']:.2f}→{nominal.loc['spannagl_L0.5','tilt_rms_deg']:.2f}°. In the effective-half-lever hypothesis, the second push's Spannagl response has large XY/height error even without a45° domain exit. This prevents selection based only on the nominal positive result.

The strong-push comparison is censored at ARM96.75s: only0.5494s after the chosen initial state, with roughly2.60m/s horizontal speed and0.574m initial relative height. None establishes recovery. Linsen frequently fails its NLP and retains earlier commands in this window; numerical overlap with PID is not successful nonlinear control. Domain survival to a short endpoint is not landing or recovery evidence.

## What was implemented faithfully, and what was adapted

**Linsen:** direct actuator NMPC, full13-state quaternion Newton–Euler model plus two command-angle integrators, exact coupled thrust/moment geometry, degree6 CGL,2s horizon/50Hz, input/rate/motor constraints, CARE terminal cost, and21-state augmented EKF. Separate energy/free-time guidance uses two degree7 CGL segments. Detailed equation/source correspondence: [LINSEN_FIDELITY.md](LINSEN_FIDELITY.md).

**Spannagl:**16-state nonlinear outer MPC including body thrust lag, nine constant offsets,25Hz RK4, thrust pyramid and offset-free cost, retaining the common archived attitude PID. Separate30-node free-time guidance uses thrust-rate input and endpoint/corridor constraints. Detailed correspondence: [SPANNAGL_FIDELITY.md](SPANNAGL_FIDELITY.md).

Both are **nonlinear programs** here. They are not relabelled convex QPs/SOCPs. CasADi/IPOPT replaces PolyMPC SQP and FORCESPRO. The unavailable original revision and unreported numerical settings prevent a bit-exact author flight-software reproduction. Spannagl's q_sp extraction is especially underspecified: the development-only lookahead sweep selects0.5s, implemented at the nearest40ms stage (0.48s). Its outer model does not include our complete slow inner PID dynamics. Linsen follows the paper's upright-quaternion penalty where the accessible copy has a conflicting componentwise-subtraction implementation.

## Separation and data use

Development used two U135 measured attitude/rate origins (61.3508/84.0467s), with measured past commands and standardized position `[0,0,.8]`, velocity zero. This is **synthetic recovery initialized with measured attitude/rate**, not U135 position validation. Eight fixed candidates produce16 development branches: Linsen effort scales0.5/1/2 and Spannagl lookaheads0.04/0.12/0.24/0.5/1s. The selected values and source hashes were frozen before45 U139 branches. No U139 response was used to select these new controller parameters.

All historical flights were previously inspected; the existing model residual/lever hypotheses were partly fitted on U139push1. Consequently this is a retrospective controller holdout and physical-model sensitivity study, **not blind flight validation or an independently validated plant**. Origins/models of the same hand push are correlated. Feedback after each origin uses only simulated state; future recorded actuator/target/throttle/voltage sequences are excluded. A future-data poisoning test covers this boundary.

The shared plant preserves the archived full inertia, motor map, real asymmetric gimbal endpoints, servo/motor dynamics, ring reaction and transport delay. The baseline is the November6 U139 controller, not later live November10 navigation changes. Simulation advances at100Hz with2ms physical integration, sharing the same initial actuator queues. Voltage/RC are frozen at origin. Ground clearance uses estimated ground and rigid leg geometry; no contact/range-sensor model is claimed. Measurement feedback is ideal after initialization; GPS/attitude noise robustness remains untested.

| Vehicle/data information | Linsen | Spannagl | Limitation |
|---|---|---|---|
| Measured mass, full inertia, lever/known lateral CG | Direct rigid-body prediction | Direct rigid-body prediction | Historical calibrated geometry, not a new CG measurement |
| Coupled motor map and asymmetric gimbal range | Inside motor feasibility and inverse | Common inner allocator; conservative symmetric outer pyramid | Replaced motors' dynamic map not newly measured |
| Servo delay/resonance/ring reaction | Present in plant, absent nominal MPC | Present in plant, only scalar thrust lag in MPC | Largest unexploited measured dynamic structure |
| Actual thrust/voltage domain | Real prefix nominal map; EKF thrust scale; frozen actual voltage in plant | Real prefix; thrust-state/acceleration-offset estimate; frozen voltage in plant | Neither implements explicit measured-voltage feedforward; production voltage compensation stays unchanged |
| Real attitude, rate, XY, height and velocity | Full state plus past-only observer | Full state plus past-only offset filter | No servo/RPM feedback or oracle load supplied |
| Existing PID integral | Direct MPC replaces inner loop in simulation | Preserved; offsets affect outer prediction, no extra direct torque integrator | Outer offset/inner integral interaction still needs qualification |

## Mechanism, computation and paper decision

The primary comparison applies each computed command without charging its wall time to physical evolution. Desktop concurrent p99 update times can exceed20/40ms, especially on difficult NLPs. This is an ideal-compute control-law assay, not Pi real-time certification. [diagnostics/manifest.json](../../../out/attitude_learning/paper_reproduction/diagnostics/manifest.json) defines separate post-hoc instant-actuator, observer-off and added-command-delay checks; these do not change selection and cannot be counted as fresh heldout tests.

The post-hoc checks separate useful mechanisms. Removing actuator dynamics reduces Linsen baseline-plant mean cost from4.004 to2.828, but does not remove its height tradeoff. Turning its observer off causes a45° exit in the second push, so the observer is not simply a harmful extra term. Adding20ms command latency to Linsen or80ms to Spannagl causes a second-push domain exit; Spannagl with40ms extra latency remains comparable in these two baseline-model cases. These interventions support latency/model sensitivity, not a unique diagnosis of the real aircraft or a hardware improvement claim.

The defensible research direction is **preserving attitude/height recovery margin while exploiting predictive XY control under hidden servo-state and moment-effectiveness uncertainty**. The positive nominal Spannagl result identifies room for improvement; the shifted-model failure identifies the mechanism that a proposed method must address. Generic onboard optimization, force/moment coupling and disturbance-offset estimation already appear in both papers and are not new contributions.

Before claiming a paper contribution, compare an actuator-augmented nominal predictor against an uncertainty-aware version, the full transplanted methods and the unchanged tuned PID, with the same known maps, compute budget and constraints. Required prospective evidence is loaded command-to-body response and repeated released disturbances across battery/payload conditions. Existing data cannot identify servo state, CG and load uniquely. A robust QP/SOCP or sequential-convex implementation is a candidate implementation tool; merely using that solver is not novelty. These results do not yet justify a free-flight replacement of PID.

## Verification and mistakes retained

Twenty-seven mathematical/integration/causality checks passed before the locked rerun. The first16 development outputs were invalidated because previous-command/fallback synchronization after the observer prefix was incomplete. They are preserved in `invalid_prefix_sync/`; the same candidate grid was rerun before any U139 validation. Coordinate/order, quaternion-heading and known-CG mismatches found during independent review were fixed before the lock. No validation-driven gain change was made.

Sources: [Linsen ICRA2022 original manuscript](https://infoscience.epfl.ch/bitstreams/ad287a78-7931-46c9-8028-1e541a1e3a40/download), [pinned non-author source copy](https://github.com/junwoo091400/tvc_drone/tree/da996af336ad7875bd16970225b32ba2cec84fec), [Spannagl IROS2021 original paper](https://arxiv.org/abs/2103.04709). Consult the two fidelity records for precise source depth and adaptations.
'''
    if diag is not None:
        report+='\nPost-hoc diagnostic means (two late origins, baseline plant only; same fixed controllers):\n\n'
        report+='| Method / intervention | Common-goal cost | XY RMS m | Height RMS m | Tilt RMS deg |\n|---|---:|---:|---:|---:|\n'
        grouped=diag.groupby(['method','intervention'])[['objective','xy_rms_m','height_rms_m','tilt_rms_deg']].mean()
        for (method,intervention),row in grouped.iterrows():report+=f'| {LABEL[method]} / {intervention} | {row.objective:.3f} | {row.xy_rms_m:.3f} | {row.height_rms_m:.3f} | {row.tilt_rms_deg:.2f} |\n'
    write(HERE/'REPORT.md',report)
    gallery=['summary.png','nominal_recovery.png','model_sensitivity.png','strong_censored.png','tuning_runtime.png','guidance.png']+(['mechanism.png'] if diag is not None else [])
    images=''.join(f'<figure><a href="{name}"><img src="{name}" loading="lazy" alt="{html.escape(name)}"></a></figure>' for name in gallery)
    page=f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>Linsen · Spannagl · PID</title><style>body{{font:16px/1.7 system-ui;background:#f4f6f8;color:#24344a;margin:0}}main{{max-width:1200px;margin:48px auto;padding:0 24px}}h1{{font-size:36px;margin-bottom:8px}}.lead{{font-size:20px;max-width:1000px}}.facts{{display:flex;gap:14px;flex-wrap:wrap}}.facts span{{background:#fff;padding:12px 20px;border:1px solid #dae1e8;border-radius:8px}}figure{{background:white;border:1px solid #dae1e8;margin:24px 0;padding:12px;border-radius:10px}}img{{max-width:100%;height:auto}}a{{color:#007c85}}table{{border-collapse:collapse;background:white;width:100%}}td,th{{padding:10px;border-bottom:1px solid #dae1e8;text-align:left}}small{{color:#55677a}}</style><main><h1>Linsen · Spannagl · PID</h1><p class="lead">원문 수식 기반 이식과 U139 실측 초기조건 비교. <b>PID 유지.</b> Spannagl은 기준 모델에서 XY RMS {nominal_gain:.1f}% 개선하지만 모델 변화·높이·자세까지 포함하면 일관된 우위가 없습니다.</p><div class="facts"><span>16 개발 분기</span><span>45 고정 검증 분기</span><span>{len(diag) if diag is not None else 0} 사후 진단 분기</span><span>27 검사 통과</span><span>실제 제어 코드 유지</span></div><p><a href="../../../studies/attitude_learning/paper_reproduction/REPORT.md">상세 보고서</a> · <a href="validation/metrics.csv">전체 수치</a> · <a href="selection.json">튜닝 고정 기록</a> · <a href="verification.json">소스 보존 확인</a></p><p><small>과거 데이터를 이용한 조건부 시뮬레이션입니다. 원 저자의 비행 소프트웨어와 실시간 계산을 완전히 재현한 결과가 아닙니다. U139는 새 튜닝에서 제외했지만 과거 분석·모델 식별에 이미 사용됐습니다.</small></p>{summary.rename(index=LABEL).round(4).to_html()}{images}</main></html>'''
    write(OUT/'index.html',page)
    artifacts=[OUT/name for name in gallery]+[OUT/'index.html',OUT/'summary.csv',HERE/'REPORT.md',OUT/'selection.json',OUT/'validation/metrics.csv']
    receipt={str(p.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(p.read_bytes()).hexdigest() for p in artifacts}
    write(OUT/'publication.json',json.dumps(dict(artifact_hashes=receipt,plots=len(gallery),validation_branches=len(data),development_branches=len(dev),diagnostic_branches=len(diag) if diag is not None else 0),indent=2)+'\n')
    print('Published',OUT/'index.html');print(summary.round(4).to_string())


if __name__=='__main__':main()
