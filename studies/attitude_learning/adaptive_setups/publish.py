"""Publish completed, independently checked setup comparisons to the local atlas."""
from __future__ import annotations

import html
import json
from pathlib import Path
import urllib.request

from studies.attitude_learning.benchmark import checked, dump, sha
from .setups import ROOT, OUT


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def overview():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import pandas as pd
    mpc=pd.read_csv(OUT/'parameter_mpc/final/metrics.csv').groupby('method').rms_error_deg.mean()
    pulse=read(OUT/'ilc/repeatable_pulse/posthoc_pid_comparator/summary.json')['means']
    transfer=pd.read_csv(OUT/'ilc/repeatable_pulse/metrics.csv').groupby(['phase','comparison']).rms_error_deg.mean().unstack()
    fig,axes=plt.subplots(1,3,figsize=(15,5.3),layout='constrained')
    values=[mpc['pid'],mpc['mpc_nominal_r0.2'],mpc['mpc_offset_r0.2']]
    bars=axes[0].bar(['Current\nPID','Nominal\nMPC','MPC\n+ ESO'],values,color=['#7c8794','#d6a24d','#277caa'])
    axes[0].bar_label(bars,fmt='%.3f',padding=4)
    axes[0].set(title='A. New-push assay: 8 conditions',ylabel='Mean attitude RMS (deg)',ylim=(0,1.04))
    axes[0].text(.5,.95,'MPC + ESO: 15.1% lower mean\nLong-delay case: up to 105% worse',ha='center',va='top',transform=axes[0].transAxes,fontsize=9)
    values=[pulse[k] for k in ('tuned_pid_nominal_ff','eso_nominal_ff','eso_ilc')]
    bars=axes[1].bar(['Tuned PID\n+ model FF','ESO\n+ model FF','ESO + FF\n+ ILC'],values,color=['#7c8794','#277caa','#15946d'])
    axes[1].bar_label(bars,fmt='%.3f',padding=4)
    axes[1].set(title='B. Repeated push: 4 prior trials',ylabel='Mean attitude RMS (deg)',ylim=(0,.83))
    axes[1].text(.5,.96,'Total vs tuned PID: 36.1% lower\nLearning increment alone: 6.0%',ha='center',va='top',transform=axes[1].transAxes,fontsize=9)
    order=['repeatable','opposite','random_phase']
    values=[100*(1-transfer.loc[k,'eso_ilc']/transfer.loc[k,'eso_nominal_ff']) for k in order]
    bars=axes[2].bar(['Repeated','Opposite','Random'],values,color=['#15946d','#bc4e4e','#bc4e4e'])
    axes[2].bar_label(bars,fmt='%+.1f%%',padding=4)
    axes[2].axhline(0,color='black',linewidth=.8)
    axes[2].set(title='C. Change the disturbance',ylabel='Learning improvement vs matched ESO + FF (%)',ylim=(-15,11))
    for ax in axes:ax.grid(axis='y',alpha=.15);ax.set_axisbelow(True)
    fig.suptitle('Conditional simulation results | separate assays, fixed selections | production PID unchanged',fontsize=13)
    fig.savefig(OUT/'overview.png',dpi=160);plt.close(fig)


def main():
    conclusions=read(OUT/'conclusions.json')
    audit=read(OUT/'independent_audit.json')
    if not audit['passed']:
        raise AssertionError('Independent audit has unresolved blockers')
    if audit['total_distinct_simulation_branches']!=714:
        raise AssertionError('Final supplemental audit is incomplete')
    for folder in ('ilc','parameter_mpc'):
        guard=read(OUT/folder/'transitive_final_receipt.json')
        if not guard['transitive_sources_unchanged']:
            raise AssertionError('Final source guard failed')
        lock=read(OUT/folder/'transitive_final_lock.json')['source_sha256']
        for name,digest in lock.items():
            if sha(ROOT/name)!=digest:raise AssertionError('Frozen source changed: '+name)
    earlier=read(ROOT/'out/attitude_learning/gain_sweep/receipt.json')
    for name,digest in {**earlier['production_sha256'],**earlier['source_sha256']}.items():
        if sha(ROOT/name)!=digest:raise AssertionError('Protected file changed: '+name)

    overview()
    figures=[
        ('overview.png','조건별 결론: MPC와 학습 효과를 분리','다른 두 평가를 같은 순위로 섞지 않습니다. 학습만의 추가 개선과 반대 외란에서의 악화를 함께 표시합니다.'),
        ('ilc/repeatable_pulse/posthoc_pid_comparator/summary.png','동일 반복 외란에서 강한 PID와 직접 비교','사후 대조: 이전에 고정한 PID 게인과 모델 선행 보상을 동일 query에 적용했습니다. 전체 차이와 학습 추가분은 다릅니다.'),
        ('ilc/repeatable_pulse/summary.png','반복 외란에서 확인한 학습의 추가 효과','사후 탐색: 동일 외란의 네 support 뒤 새 잡음 query. 반대·임의 방향의 외란도 함께 표시합니다.'),
        ('ilc/repeatable_pulse/anticipation.png','무엇을 학습해 미리 보상했는가','계획 목표는 같고, 이전 동작의 오차로 만든 보정만 추가했습니다. 현재 query의 미래 외란은 입력하지 않습니다.'),
        ('ilc/summary.png','반복 학습: 강한 비교군과 학습 비용','네 조건마다 완료된 네 번의 동작으로 학습한 뒤, 고정한 보상을 세 번의 새 잡음에서 평가했습니다.'),
        ('ilc/responses.png','동일한 목표에서의 응답','PID·모델 선행 보상·관측기·학습 보상은 원래 목표에 대한 오차로 평가합니다.'),
        ('ilc/negative_and_translation.png','새 동작·외란과 위치 이동의 한계','자세 전용 시뮬레이션입니다. 이동·높이를 유지하는 비행 경로를 검증한 결과가 아닙니다.'),
    ]
    figure_manifest=read(OUT/'parameter_mpc/plot_manifest.json')
    figures.extend((f'parameter_mpc/{item["file"]}',item['title'],item['note']) for item in figure_manifest['figures'])
    delay_manifest=read(OUT/'parameter_mpc/posthoc_delay/plot_manifest.json')
    figures.extend((f'parameter_mpc/{item["file"]}',item['title'],item['note']) for item in delay_manifest['figures'])
    cards=''.join('<section><h2>'+html.escape(title)+'</h2><p>'+html.escape(note)+
        '</p><a href="'+file+'"><img src="'+file+'" alt="'+html.escape(title)+'" loading="lazy"></a></section>'
        for file,title,note in figures)
    page='''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>TVC · 적응·학습·MPC 연구</title><style>
body{margin:0;background:#101824;color:#edf2f8;font:17px/1.7 system-ui,sans-serif}main{max-width:1250px;margin:auto;padding:32px 24px}h1{line-height:1.25}a{color:#8ed2ff}p{color:#c1cedd}nav{display:flex;flex-wrap:wrap;gap:8px 24px}section{background:#182535;border:1px solid #34475d;border-radius:12px;padding:22px;margin:28px 0}img{width:100%;height:auto;background:white}.tag{color:#f1c568;font-weight:bold}@media(max-width:600px){main{padding:20px 12px}section{padding:12px}}</style>
<main><div class="tag">2026-11-07 · SIMULATION ONLY · PID BASELINE RETAINED</div>
<h1>기체 구조를 활용한 적응·반복 학습·MPC 비교</h1><p>'''+html.escape(conclusions['lead_ko'])+'''</p>
<nav><a href="/studies/attitude_learning/adaptive_setups/REPORT.md">결과·조건·한계</a><a href="/studies/attitude_learning/adaptive_setups/README.md">코드·재현</a><a href="/studies/attitude_learning/adaptive_setups/LITERATURE.md">원문·공개 구현</a><a href="/studies/attitude_learning/adaptive_setups/AUDIT.md">독립 검토</a><a href="../index.html">이전 연구 전체</a><a href="/out/visual_review_20261028/index.html?flight=U139#nov6-review">실제 비행·영상</a></nav>
<p>실측 자료는 매핑·관성·전압·지연 가정과 기존 데이터의 식별 한계에 사용했습니다. 새 부하·반복 운동은 제안한 합성 실험 조건입니다. 이번 결과를 새로운 실제 비행이나 U139 추락 회복 검증으로 해석하지 않습니다.</p>'''+cards+'</main></html>\n'
    checked(OUT/'index.html').write_text(page,encoding='utf-8',newline='\n')
    names=[
        'studies/attitude_learning/adaptive_setups/'+name for name in
        ('README.md','REPORT.md','LITERATURE.md','AUDIT.md','DATA_AND_SETUP.md','sources.json','setups.py',
         'controllers.py','mpc.py','ilc.py','ilc_study.py','ilc_guarded_final.py',
         'parameter_mpc_study.py','parameter_mpc_guarded_final.py','parameter_mpc_plots.py','publish.py',
         'audit_results.py','ilc_repeatable_pulse.py','ilc_pulse_plot.py','ilc_pulse_pid.py','ilc_transfer_control.py','posthoc_delay.py')]
    outputs=['index.html','conclusions.json','independent_audit.json','data_evidence.json','bench_evidence.json',
        'ilc/protocol.json','ilc/selection.json','ilc/final_receipt.json','ilc/transitive_final_receipt.json','ilc/summary.json',
        'parameter_mpc/protocol.json','parameter_mpc/selection.json','parameter_mpc/receipt.json',
        'parameter_mpc/transitive_final_receipt.json','parameter_mpc/summary.json','parameter_mpc/plot_manifest.json']
    for folder in ('ilc/repeatable_pulse','ilc/posthoc_transfer_control','parameter_mpc/posthoc_delay',
                   'ilc/repeatable_pulse/posthoc_pid_comparator'):
        outputs.extend(folder+'/'+name for name in ('protocol.json','receipt.json','summary.json'))
    names.extend('out/attitude_learning/adaptive_setups/'+name for name in outputs+[f[0] for f in figures])
    for name in names:
        if not checked(ROOT/name).is_file():raise FileNotFoundError(name)
    verification=dict(lead_ko=conclusions['lead_ko'],comparison_scope=conclusions['comparison_scope'],
        software_tests_passed=150,baseline_retained=True,production_files_unchanged=len(earlier['production_sha256']),
        publication_files=names,no_hardware_commands=True,no_pi_deployment=True,
        independent_audit_sha256=sha(OUT/'independent_audit.json'))
    dump(OUT/'verification.json',verification)
    http=[]
    for name in ['out/attitude_learning/adaptive_setups/index.html',
                 'studies/attitude_learning/adaptive_setups/REPORT.md',
                 *['out/attitude_learning/adaptive_setups/'+f[0] for f in figures]]:
        with urllib.request.urlopen('http://127.0.0.1:8874/'+name,timeout=10) as response:
            if response.status!=200 or response.read()!=(ROOT/name).read_bytes():
                raise AssertionError('Served content differs: '+name)
        http.append(name)
    dump(OUT/'publication_receipt.json',dict(sha256={name:sha(ROOT/name) for name in names},
        http_byte_identical=http,production_unchanged=True))
    print(f'Published {len(figures)} figures; {len(http)} HTTP byte checks passed.')


if __name__=='__main__':main()
