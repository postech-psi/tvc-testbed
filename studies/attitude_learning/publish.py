"""Publish this offline study into the existing local experiment atlas."""
import hashlib
import html
import json
from pathlib import Path
import re
import sys
import urllib.request

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from studies.attitude_learning.benchmark import OUT,checked,dump,sha


def main():
    followup = OUT/'compensation_review'/'verification.json'
    followup_record = json.loads(followup.read_text(encoding='utf-8')) if followup.exists() else None
    test_count = followup_record['tests_passed'] if followup_record else 23
    total_branches = 1405 if followup_record else 1000
    flight_domain_verification = OUT/'flight_domain'/'verification.json'
    flight_domain_record = (json.loads(flight_domain_verification.read_text(encoding='utf-8'))
                            if flight_domain_verification.exists() else None)
    flight_domain_block = None
    adaptive_path = OUT/'adaptive_setups'/'verification.json'
    adaptive_record = json.loads(adaptive_path.read_text(encoding='utf-8')) if adaptive_path.exists() else None
    adaptive_block = None
    if adaptive_record:
        for name in adaptive_record['publication_files']:
            if not isinstance(name,str) or Path(name).is_absolute() or '..' in Path(name).parts:
                raise ValueError(f'Invalid adaptive publication path: {name!r}')
            if not checked(ROOT/name).is_file():raise FileNotFoundError(name)
    if flight_domain_record:
        required={'publication_files','software_tests_passed','comparison_branches','lead_ko','baseline_retained'}
        if not required.issubset(flight_domain_record):
            raise ValueError('Flight-domain verification lacks publication metadata')
        if not isinstance(flight_domain_record['publication_files'],list):
            raise ValueError('Flight-domain publication_files must be explicit repository-relative paths')
        for name in flight_domain_record['publication_files']:
            if not isinstance(name,str) or Path(name).is_absolute() or '..' in Path(name).parts:
                raise ValueError(f'Invalid publication path: {name!r}')
            if not checked(ROOT/name).is_file():raise FileNotFoundError(name)
    paths=[
        'studies/attitude_learning/README.md','studies/attitude_learning/REPORT.md',
        'studies/attitude_learning/literature.md','studies/attitude_learning/sources.json',
        'studies/attitude_learning/gain_sweep.py','studies/attitude_learning/sweep_config.json',
        'studies/attitude_learning/controllers.py','studies/attitude_learning/learning.py',
        'studies/attitude_learning/benchmark.py','studies/attitude_learning/measured.py',
        'studies/attitude_learning/train.py','studies/attitude_learning/representation_check.py',
        'studies/attitude_learning/innovation_ablation.py','studies/attitude_learning/plots.py',
        'studies/attitude_learning/publish.py',
        'tests/test_attitude_learning.py','tests/test_attitude_learning_pipeline.py',
        'out/attitude_learning/protocol.json','out/attitude_learning/gain_sweep/receipt.json',
        'out/attitude_learning/learning/representation.json',
        'out/attitude_learning/learning/training_receipt.json',
        'out/attitude_learning/learning/heldout_prediction.json',
        'out/attitude_learning/synthetic/metrics.csv','out/attitude_learning/synthetic/receipt.json',
        'out/attitude_learning/measured/metrics.csv','out/attitude_learning/measured/pairs.csv',
        'out/attitude_learning/measured/receipt.json','out/attitude_learning/plots/summary.json',
        'out/attitude_learning/innovation_ablation/receipt.json',
        'out/attitude_learning/innovation_ablation/comparison_summary.json',
        'out/attitude_learning/independent_review.json',
        'out/attitude_learning/validation/controllers_receipt.json',
        'out/attitude_learning/validation/gain_sweep_audit.json',
        'out/attitude_learning/validation/linear_indi_extension.json',
        'out/attitude_learning/validation/native_tail_correction.json',
    ]
    figure_specs=[
        ('gain_sweep/training_heatmaps.png','100조합 게인 탐색','학습 사건에서 선택한 후보만 별도 사건에서 평가했습니다. 현재 baseline을 유지합니다.'),
        ('gain_sweep/training_pareto.png','게인 후보의 오차·반동 절충','학습 사건에서의 선택 근거입니다. 별도 사건의 검증 결과와 구분합니다.'),
        ('gain_sweep/heldout_actual_response.png','선택 게인의 별도 외란 응답','고정한 shortlist를 기존 baseline 및 실제 기록과 비교합니다.'),
        ('plots/synthetic_group_heatmap.png','조건별 응답과 실패','모든 7방법을 표시합니다. 미계산 실패 시간의 45°는 점수 패널티이며 실제 궤적이 아닙니다.'),
        ('plots/measured_m0_response.png','실제 외란 초기조건에서의 응답','검정은 실측입니다. 후보 제어기는 같은 측정 초기상태에서 계산한 조건부 예측입니다.'),
        ('plots/measured_model_sensitivity.png','기체 모델에 따른 결론 변화','기존 모델의 과도응답 검증 실패를 유지하고 세 가설에서 비교합니다.'),
        ('plots/training_query_curve.png','학습과 별도 잔차 예측','예측 오차 감소와 제어 성능 개선을 구분합니다.'),
        ('plots/synthetic_tradeoffs.png','포화와 실행시간','Windows 노트북의 연구 코드 측정입니다. Pi 실시간 성능 검증이 아닙니다.'),
        ('innovation_ablation/structural_ablation_comparison.png','사후 구조 비교','비선형 학습 표현을 뺀 같은 innovation 구조입니다. 재학습·게인 변경 없이 사후 추가했습니다.'),
    ]
    if followup_record:
        paths.extend([
            'studies/attitude_learning/COMPENSATION_REVIEW.md','studies/attitude_learning/METHOD_AUDIT.md',
            'studies/attitude_learning/compensation.py','studies/attitude_learning/compensation_review.py',
            'studies/attitude_learning/compensation_plots.py','studies/attitude_learning/shared_bias.py',
            'studies/attitude_learning/shared_bias_review.py','studies/attitude_learning/data_use_review.py',
            'studies/attitude_learning/compensation_actual_plot.py',
            'tests/test_compensation.py','tests/test_compensation_pipeline.py',
            'tests/test_shared_bias.py','tests/test_shared_bias_pipeline.py','tests/test_data_use_review.py',
            'out/attitude_learning/information_audit.json',
            'out/attitude_learning/compensation_review/protocol.json',
            'out/attitude_learning/compensation_review/receipt.json',
            'out/attitude_learning/compensation_review/metrics.csv',
            'out/attitude_learning/compensation_review/group_summary.csv',
            'out/attitude_learning/compensation_review/verification.json',
            'out/attitude_learning/compensation_review/shared_bias/protocol.json',
            'out/attitude_learning/compensation_review/shared_bias/receipt.json',
            'out/attitude_learning/compensation_review/shared_bias/metrics.csv',
            'out/attitude_learning/compensation_review/shared_bias/group_summary.csv',
            'out/attitude_learning/compensation_review/shared_bias/actual_overlay_receipt.json',
            'out/attitude_learning/compensation_review/shared_bias/actual_overlay_samples.csv',
            'out/attitude_learning/compensation_review/data_use/protocol.json',
            'out/attitude_learning/compensation_review/data_use/receipt.json',
            'out/attitude_learning/compensation_review/data_use/prediction.csv',
            'out/attitude_learning/compensation_review/data_use/coverage.csv',
            'out/attitude_learning/compensation_review/data_use/group_prediction.csv',
        ])
        figure_specs = [
            ('compensation_review/shared_bias/shared_bias_comparison.png','I와 잔차 보상의 통합 재비교','PID를 유지하고 전환 점프·독립 보정 상태를 수정했습니다. I 동결 대조와 지속 적분을 보존한 공유 보정 상태를 구분합니다.'),
            ('compensation_review/shared_bias/actual_overlay.png','실측 자세·각속도·명령과 비교','검정은 당시 비행 기록입니다. 후보는 같은 초기조건의 예측입니다. U135 당시 I 한계 2와 현재 baseline 한계 3의 차이도 있습니다.'),
            ('compensation_review/shared_bias/shared_bias_responses.png','실측 외란 초기조건의 응답','같은 9개 실측 시작점에서 계산한 모델 응답입니다. 검정은 PID 예측이며 새 제어기의 실제 비행 측정이 아닙니다.'),
            ('compensation_review/shared_bias/shared_bias_engagement_stress.png','전환 연속성과 강한 밀침','전환 순간은 PID와 일치하지만 그 이후의 회복 성능은 별도로 평가합니다.'),
            ('compensation_review/data_use/real_data_use.png','실제 정보 활용과 학습 범위','실제 추력·전압이 학습 범위를 벗어났고 단순한 과거 평균보다 복잡한 예측 head가 불리했습니다. 원 논문 전체의 성능 판정이 아닙니다.'),
            ('compensation_review/error_before_after.png','보존한 I 동결 실험','I를 동결하면 유용한 지속 오차 보정도 사라집니다. 악화한 결과를 삭제하지 않고 대조로 보존했습니다.'),
            ('compensation_review/engagement_detail.png','보상 전환의 상세 명령','기존 최대 전환 차이 사례의 명령과 보정 상태입니다. 이 그림의 corrected는 I 동결 버전입니다.'),
        ] + figure_specs
    if flight_domain_record:
        paths.extend(flight_domain_record['publication_files'])
        paths.append('out/attitude_learning/flight_domain/verification.json')
        figure_specs = [
            ('flight_domain/plots/primary_responses.png','비행 도메인 재비교: 실측과 자세 응답','실측 초기조건에서 PID·관측기·actuator INDI·학습 제어를 다시 비교했습니다. 검정 실측 이후의 후보 궤적은 조건부 시뮬레이션입니다.'),
            ('flight_domain/plots/measured_model_summary.png','실측 사건과 모델 가설별 결과','개발 구간에서 고정한 설정을 별도 실측 사건과 세 모델 가설에 적용했습니다. 실제 제어기 교체 비행 결과가 아닙니다.'),
            ('flight_domain/plots/synthetic_final.png','별도 합성 조건의 최종 비교','훈련·개발·최종 과제를 나눴습니다. 최종 결과로 설정을 다시 선택하지 않았으며 실패 분기도 점수에 포함합니다.'),
        ] + figure_specs
    for file,_,_ in figure_specs:paths.append('out/attitude_learning/'+file)
    report=ROOT/'studies/attitude_learning/REPORT.md'
    assert '<!--' not in report.read_text(encoding='utf-8')
    for name in (('README.md','REPORT.md','literature.md','COMPENSATION_REVIEW.md','METHOD_AUDIT.md') if followup_record else ('README.md','REPORT.md','literature.md')):
        p=ROOT/'studies/attitude_learning'/name
        for target in re.findall(r'\]\(([^)]+)\)',p.read_text(encoding='utf-8')):
            if '://' in target or target.startswith('#'):continue
            target=target.split('#',1)[0]
            if target:assert (p.parent/target).exists(),(name,target)
    if flight_domain_record:
        for name in ('README.md','REPORT.md','LITERATURE_IMPLEMENTATIONS.md'):
            p=ROOT/'studies/attitude_learning/flight_domain'/name
            for target in re.findall(r'\]\(([^)]+)\)',p.read_text(encoding='utf-8')):
                if '://' in target or target.startswith('#'):continue
                target=target.split('#',1)[0].strip('<>')
                if target:
                    linked=Path(target) if Path(target).is_absolute() else p.parent/target
                    assert linked.exists(),(str(p),target)
    sweep=json.loads((OUT/'gain_sweep/receipt.json').read_text())
    assert all(sha(ROOT/p)==h for p,h in sweep['production_sha256'].items())
    # Include raw logs and frozen upstream analysis dependencies already named by the sweep.
    assert all(sha(ROOT/p)==h for p,h in sweep['source_sha256'].items())

    sections=''.join(f'<section id="figure-{i}"><h2>{html.escape(title)}</h2><p>{html.escape(note)}</p><a href="{file}"><img src="{file}" alt="{html.escape(title)}" loading="lazy"></a></section>' for i,(file,title,note) in enumerate(figure_specs))
    page='''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>TVC · 자세 제어 연구</title>
<style>body{margin:0;background:#101824;color:#e7edf6;font:17px/1.65 system-ui,sans-serif}main{max-width:1180px;margin:auto;padding:42px 24px}h1{font-size:2.15rem;line-height:1.25}h2{margin:0 0 8px}p{color:#bbc9db}a{color:#84c9ff}nav{display:flex;flex-wrap:wrap;gap:12px 24px}section{margin:38px 0;background:#172232;border:1px solid #344258;border-radius:12px;padding:24px}img{width:100%;height:auto;background:white;border-radius:6px}.tag{color:#f3c46a;font-weight:700}.lead{font-size:1.12rem;max-width:950px}strong{color:#fff}@media(max-width:600px){main{padding:22px 12px}section{padding:14px}h1{font-size:1.7rem}}</style>
<main><div class="tag">2026-11-07 · OFFLINE RESEARCH</div><h1>현재 PID를 baseline으로 유지합니다.</h1>
<p class="lead">게인 100조합과 INDI·적응·학습 비교를 구현했습니다. 학습한 표현은 잔차 예측을 개선했지만 제어 응답의 일관된 개선으로 이어지지 않았습니다. 사후 구조 비교까지 총 1,000개 비교 분기이며 독립 비행 1,000회가 아닙니다.</p>
<nav><a href="/studies/attitude_learning/REPORT.md">전체 보고서</a><a href="/studies/attitude_learning/README.md">코드·재현 방법</a><a href="/studies/attitude_learning/literature.md">원문 확인</a><a href="/out/visual_review_20261028/index.html?flight=U139#nov6-review">기존 영상·실험 웹사이트</a><a href="plots/summary.json">기본 비교 수치</a><a href="innovation_ablation/comparison_summary.json">사후 비교 수치</a></nav>
<p><strong>실기 변경 없음.</strong> 현재 fast_plus 2.25 / 9 / 4.8, 5 Hz, 적분 기여 한계 3. 실제 짐벌각·RPM·simulator 외란 정답을 제어기에 넣지 않았습니다. 기존 모델의 불확실성, 합성 학습과 실기 분포 차이를 포함한 조건부 연구입니다.</p>
'''+sections+'</main></html>\n'
    if followup_record:
        page=re.sub(r'<p class="lead">.*?</p>',
            '<p class="lead">I와 새 보상의 통합·켜짐 연속성을 수정해 같은 실측 초기조건에서 405분기를 추가 계산했습니다. 첫 명령 차이는 제거했지만 PID보다 좋은 회복을 입증하지 못했습니다. 원 논문 재현과 실제 운용 데이터 활용에도 남은 차이를 함께 기록했습니다.</p>',
            page,count=1)
        page=page.replace('<nav>','<nav><a href="/studies/attitude_learning/COMPENSATION_REVIEW.md">보상 수정 재비교</a><a href="/studies/attitude_learning/METHOD_AUDIT.md">방법·정보 활용 감사</a>',1)
    if flight_domain_record:
        page=re.sub(r'<p class="lead">.*?</p>',
            '<p class="lead">'+html.escape(str(flight_domain_record['lead_ko']))+'</p>',page,count=1)
        page=page.replace('<nav>','<nav><a href="flight_domain/index.html">최신 비행 도메인 연구·전체 플롯</a>'
            '<a href="/studies/attitude_learning/flight_domain/REPORT.md">최신 비교 보고서</a>'
            '<a href="/studies/attitude_learning/flight_domain/LITERATURE_IMPLEMENTATIONS.md">원문 구현·정보 활용 감사</a>',1)
        if not flight_domain_record['baseline_retained']:
            page=page.replace('<h1>현재 PID를 baseline으로 유지합니다.</h1>',
                              '<h1>비행 운용 데이터로 제어 방법을 비교했습니다.</h1>',1)
        page=page.replace('</nav>','</nav><p>최신 비행 도메인 연구: '
            f"{int(flight_domain_record['comparison_branches']):,}개 비교 분기 · "
            f"소프트웨어 검사 {int(flight_domain_record['software_tests_passed'])}개 통과. "
            f'이전 게인·보상 연구 {total_branches:,}개 분기는 별도 기록으로 보존했습니다. 분기 수는 독립 비행 횟수가 아닙니다.</p>',1)
    checked(OUT/'index.html').write_text(page,encoding='utf-8',newline='\n')
    paths.append('out/attitude_learning/index.html')
    js=checked(ROOT/'tools/analysis/session_20261106.js');source=js.read_text(encoding='utf-8')
    anchor="addLink(links,'자세 외란·게인 개선 비교','/docs/vehicle/disturbance_attitude_improvement_20261107.md');"
    extra="addLink(links,'INDI·적응·학습 연구와 전체 플롯','/out/attitude_learning/index.html');"
    if extra not in source:
        assert anchor in source
        source=source.replace(anchor,anchor+extra,1)
        js.write_text(source,encoding='utf-8',newline='\n')
    paths.append('tools/analysis/session_20261106.js')
    if adaptive_record:
        paths.extend(adaptive_record['publication_files'])
        paths.append('out/attitude_learning/adaptive_setups/verification.json')
        page=page.replace('<nav>','<nav><a href="adaptive_setups/index.html">최신: 적응·반복 학습·MPC 비교</a>'
            '<a href="/studies/attitude_learning/adaptive_setups/REPORT.md">새 셋업 결과와 한계</a>',1)
        page=re.sub(r'<p class="lead">.*?</p>',
            '<p class="lead">'+html.escape(adaptive_record['lead_ko'])+'</p>',page,count=1)
        page=page.replace('</nav>','</nav><p>새 셋업 연구: 714개 계산 분기 · 소프트웨어 검사 '
            f"{int(adaptive_record['software_tests_passed'])}개 통과. 주 비교와 사후 탐색은 구분해 기록했습니다.</p>",1)
        checked(OUT/'index.html').write_text(page,encoding='utf-8',newline='\n')
    paths=list(dict.fromkeys(paths))
    hashes={name:sha(checked(ROOT/name)) for name in paths}
    pub=checked(ROOT/'out/session_20261106/publication.json')
    record=json.loads(pub.read_text(encoding='utf-8'))
    def refresh_shared(value):
        if isinstance(value,dict):
            for k,v in value.items():
                if k=='tools/analysis/session_20261106.js' and isinstance(v,str):
                    value[k]=hashes[k]
                else:refresh_shared(v)
        elif isinstance(value,list):
            for v in value:refresh_shared(v)
    refresh_shared(record)
    record['attitude_learning_study']=dict(date_kst='2026-11-07',comparison_branches=total_branches,
        predeclared_comparison_branches=947,posthoc_structural_branches=53,
        baseline_retained=True,production_changed=False,software_tests_passed=test_count,
        compensation_followup_branches=405 if followup_record else 0,
        report='studies/attitude_learning/REPORT.md',gallery='out/attitude_learning/index.html',sha256=hashes)
    if flight_domain_record:
        domain_names=list(dict.fromkeys([*flight_domain_record['publication_files'],
            'out/attitude_learning/flight_domain/verification.json',
            *['out/attitude_learning/'+file for file,_,_ in figure_specs if file.startswith('flight_domain/')]]))
        flight_domain_block=dict(date_kst='2026-11-07',
            comparison_branches=int(flight_domain_record['comparison_branches']),
            comparison_scope='Development570 + final424 + matched-basis53; training18 excluded. Previous study counts are separate.',
            software_tests_passed=int(flight_domain_record['software_tests_passed']),
            baseline_retained=bool(flight_domain_record['baseline_retained']),production_changed=False,
            report='studies/attitude_learning/flight_domain/REPORT.md',
            literature='studies/attitude_learning/flight_domain/LITERATURE_IMPLEMENTATIONS.md',
            gallery='out/attitude_learning/flight_domain/index.html',
            verification='out/attitude_learning/flight_domain/verification.json',
            sha256={name:hashes[name] for name in domain_names})
        record['flight_domain_followup']=flight_domain_block
    if adaptive_record:
        adaptive_names=list(dict.fromkeys([*adaptive_record['publication_files'],
            'out/attitude_learning/adaptive_setups/verification.json']))
        adaptive_block=dict(date_kst='2026-11-07',
            comparison_scope=adaptive_record['comparison_scope'],
            software_tests_passed=adaptive_record['software_tests_passed'],
            baseline_retained=True,production_changed=False,
            report='studies/attitude_learning/adaptive_setups/REPORT.md',
            gallery='out/attitude_learning/adaptive_setups/index.html',
            sha256={name:hashes[name] for name in adaptive_names})
        record['adaptive_setups_followup']=adaptive_block
    pub.write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n',encoding='utf-8',newline='\n')
    http=[]
    http_paths=['out/attitude_learning/index.html','studies/attitude_learning/REPORT.md',
                 'tools/analysis/session_20261106.js','out/session_20261106/publication.json',
                 'out/attitude_learning/innovation_ablation/structural_ablation_comparison.png']
    if followup_record:
        http_paths.extend(['studies/attitude_learning/COMPENSATION_REVIEW.md','studies/attitude_learning/METHOD_AUDIT.md',
            'out/attitude_learning/compensation_review/shared_bias/shared_bias_comparison.png'])
    if flight_domain_record:
        http_paths.extend(['out/attitude_learning/flight_domain/index.html',
            'studies/attitude_learning/flight_domain/REPORT.md',
            'out/attitude_learning/flight_domain/plots/primary_responses.png'])
    if adaptive_record:
        http_paths.extend(['out/attitude_learning/adaptive_setups/index.html',
            'studies/attitude_learning/adaptive_setups/REPORT.md',
            'out/attitude_learning/adaptive_setups/ilc/summary.png',
            'out/attitude_learning/adaptive_setups/parameter_mpc/summary.json'])
    for name in http_paths:
        with urllib.request.urlopen('http://127.0.0.1:8874/'+name,timeout=10) as response:
            data=response.read();assert response.status==200 and data==(ROOT/name).read_bytes()
        http.append(dict(path=name,status=200,byte_identical=True))
    dump(OUT/'publication_receipt.json',dict(sha256=hashes,http=http,local_markdown_links_valid=True,
        production_files_unchanged=len(sweep['production_sha256']),upstream_sources_unchanged=True,
        software_tests_passed=(int(adaptive_record['software_tests_passed']) if adaptive_record else
            int(flight_domain_record['software_tests_passed']) if flight_domain_record else test_count),
        previous_study_software_tests_passed=test_count,
        predeclared_comparison_branches=947,posthoc_structural_branches=53,
        compensation_followup_branches=405 if followup_record else 0,
        flight_domain_followup=flight_domain_block,
        adaptive_setups_followup=adaptive_block,
        no_hardware_commands=True,no_pi_deployment=True,voltage_compensation_still_deferred=True))
    print(f'Published offline study gallery and existing atlas links; production/source hashes and {len(http)} HTTP checks passed.')


if __name__=='__main__':main()
