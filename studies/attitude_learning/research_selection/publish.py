"""Publish verified output files only; never import vehicle/simulation modules."""
from __future__ import annotations

import hashlib
import html
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT/'out/attitude_learning/research_selection'
HERE = Path(__file__).resolve().parent
FULL = OUT/'full_loop/verified'


def checked(path):
    path = Path(path)
    if not path.resolve().is_relative_to(ROOT.resolve()):
        raise ValueError(path)
    for part in (path, *path.parents):
        if part == ROOT:
            break
        if part.is_symlink() or (hasattr(part, 'is_junction') and part.is_junction()):
            raise ValueError('Refusing link: '+str(path))
    return path


def read(path):
    return json.loads(checked(path).read_text(encoding='utf-8'))


def sha(path):
    return hashlib.sha256(checked(path).read_bytes()).hexdigest()


def write(path, value):
    checked(path).write_bytes(value.encode('utf-8'))


def overview():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import pandas as pd
    methods = ['pid_current', 'pid_previous_tuned', 'eso_previous',
               'mpc_hard_previous', 'mpc_soft', 'mpc_scenario']
    summary = pd.read_csv(FULL/'summary.csv', index_col=0)
    ilc = pd.read_csv(OUT/'robust_ilc/group_means.csv')
    info = pd.read_csv(OUT/'experiment_design/information_scores.csv')
    fig, axes = plt.subplots(1, 3, figsize=(16, 5.7), layout='constrained')
    values = summary.loc[methods, 'penalized_rms_error_deg']
    bars = axes[0].bar(range(6), values, color=['#636c79', '#8692a0', '#cd8c26', '#317ca4', '#b34d59', '#2a8d73'])
    axes[0].bar_label(bars, fmt='%.2f', padding=3, fontsize=9)
    axes[0].set_xticks(range(6), ['Current\nPID', 'Tuned\nPID', 'ESO', 'Hard\nMPC', 'Soft\nMPC', 'Scenario\nMPC'], fontsize=9)
    axes[0].set(title='A. Measured-origin coupled loops', ylabel='Small-event pointing RMS (deg)')
    axes[0].set_ylim(0, max(values)*1.22)
    axes[0].text(.5, .97, 'Two events; correlated model/origin sensitivities\nLower is better; ground/tilt exits penalized', transform=axes[0].transAxes, ha='center', va='top', fontsize=8)
    part = ilc[ilc.support_pattern.eq('repeat')].set_index('phase')
    order = ['repeatable', 'opposite', 'random']
    x = range(3)
    for offset, name, label, color in [(-.18, 'exact_qp', 'Exact ILC', '#317ca4'), (.18, 'scenario_qp_b0.3', 'Scenario ILC', '#2a8d73')]:
        val = [100*(1-part.loc[p, name]/part.loc[p, 'eso_ff']) for p in order]
        b = axes[1].bar([i+offset for i in x], val, .35, label=label, color=color)
        axes[1].bar_label(b, fmt='%+.1f%%', padding=3, fontsize=9)
    axes[1].axhline(0, color='black', lw=.7)
    axes[1].set_xticks(list(x), ['Repeated', 'Opposite', 'Random'])
    axes[1].set(title='B. Increment attributable to learning', ylabel='Improvement vs the same ESO + FF (%)', ylim=(-7.3, 5))
    axes[1].legend(loc='lower right', fontsize=8)
    axes[1].text(.5, .96, 'Four support trials; synthetic attitude assay\nPositive is better; tuned PID + FF wins overall', transform=axes[1].transAxes, ha='center', va='top', fontsize=8)
    q = info[info.split.eq('validation')].pivot(index='scenario', columns='design', values='normalized_variance_trace')
    gains = 100*(1-q.convex_design/q.uniform)
    b = axes[2].bar(range(3), gains, color=['#2a8d73', '#2a8d73', '#b34d59'])
    axes[2].bar_label(b, fmt='%+.1f%%', padding=4, fontsize=9)
    axes[2].axhline(0, color='black', lw=.7)
    axes[2].set_xticks(range(3), ['43 ms', '37 ms', '60 ms\nout of range'])
    axes[2].set(title='C. Convex experiment allocation', ylabel='Reduction in conditional variance proxy (%)', ylim=(-112, 70))
    axes[2].text(.5, .97, 'Same design budget; independent reset trials\nModel information, not measured accuracy', transform=axes[2].transAxes, ha='center', va='top', fontsize=8)
    for ax in axes:
        ax.grid(axis='y', alpha=.18); ax.set_axisbelow(True)
    fig.suptitle('Research selection | separate evidence, not one controller ranking | no new physical test', fontsize=14)
    fig.savefig(OUT/'overview.png', dpi=160); plt.close(fig)


def main():
    guard = read(FULL/'source_guard.json')
    if not guard.get('unchanged') or guard.get('completed_branches') != 168:
        raise AssertionError('Verified full-loop rerun required')
    if not read(OUT/'robust_ilc/analysis_audit.json')['passed']:
        raise AssertionError('ILC output audit required')
    if not read(OUT/'experiment_design/receipt.json')['completed']:
        raise AssertionError('Experiment design incomplete')
    guidance = read(OUT/'guidance_screen/source_guard.json')
    if not guidance['unchanged'] or guidance['cases'] != 18:
        raise AssertionError('Guidance screen incomplete')
    overview()
    figures = [
        ('overview.png', 'The three decisions', 'Separate full-loop, repeated-task and information-design assays. The axes measure different things.'),
        ('guidance_screen/feasibility.png', 'Guidance schedules under declared bounds', '18 SOCP cases. The assumed force cone is not a proven outer limit of the real vehicle; neither result establishes full TVC feasibility.'),
        ('guidance_screen/example_plans.png', 'Two candidate guidance profiles', 'Force smoothness is a penalty. The physical gimbal/body dynamics and PID tracking are not included in these curves.'),
        ('full_loop/verified/all_cases.png', 'Every measured-origin case', 'All fixed controllers and model hypotheses. An x is an offline domain exit, not a successful recovery.'),
        ('full_loop/verified/small_recovery.png', 'A small push: coupled recovery', 'Height and XY are recomputed from simulated feedback; future measured targets and thrust are not replayed.'),
        ('full_loop/verified/strong_censored.png', 'The strong push: short observation window', 'This window is censored before a complete recovery can be established.'),
        ('full_loop/verified/delay_sensitivity.png', 'Change the physical delay', 'Fixed controllers receive no oracle delay. These are model hypotheses, not fresh measured flights.'),
        ('robust_ilc/comparison.png', 'Strong controls and constrained learning', 'Keep PID plus model feedforward and the same ESO plus feedforward in the comparison.'),
        ('robust_ilc/transfer.png', 'Does learning transfer?', 'Repeated, opposite and random disturbances expose the cost of an incorrect learned anticipation.'),
        ('robust_ilc/learning_curves.png', 'Include the support cost', 'Each final correction uses four completed prior trials. Query weights are frozen.'),
        ('robust_ilc/response.png', 'What the learned correction does', 'A declared illustrative case; the complete aggregate and negative cases remain above.'),
        ('experiment_design/experiment_design.png', 'Which measurements are informative?', 'Convex allocation over a fixed probe library. The 60 ms out-of-range result is worse than broad uniform probing.'),
    ]
    for file, _, _ in figures:
        if not checked(OUT/file).is_file():
            raise FileNotFoundError(file)
    docs = ['REPORT.md', 'BROAD_RESEARCH_MAP.md', 'ONBOARD_GUIDANCE.md', 'ONBOARD_PRIOR_ART.md',
            'ONBOARD_LEARNING_NOTE.md', 'PAPER_AND_TEST_PLAN.md', 'CONVEX_METHODS.md',
            'LEARNING_METHODS.md', 'EXPERIMENT_DESIGN.md', 'AUDIT.md', 'README.md']
    links = ''.join(f'<a href="/studies/attitude_learning/research_selection/{p}">{html.escape(p.replace("_", " ").removesuffix(".md"))}</a>' for p in docs)
    cards = ''.join('<section><h2>'+html.escape(title)+'</h2><p>'+html.escape(note)+
                    '</p><a href="'+file+'"><img loading="lazy" src="'+file+'" alt="'+html.escape(title)+'"></a></section>' for file, title, note in figures)
    page = '''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>TVC research selection · 10 November 2026</title><style>
body{margin:0;background:#101824;color:#edf2f8;font:17px/1.65 system-ui,sans-serif}main{max-width:1250px;margin:auto;padding:32px 24px}h1{line-height:1.2;font-size:clamp(29px,4vw,46px)}a{color:#8ed2ff}p{color:#c1cedd}nav{display:flex;flex-wrap:wrap;gap:10px 22px}section{background:#182535;border:1px solid #34475d;border-radius:12px;padding:22px;margin:28px 0}img{width:100%;height:auto;background:white}.tag{color:#f1c568;font-weight:bold}.facts{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:18px}.facts div{padding:18px;background:#182535;border-left:3px solid #72b4cd}strong{color:#f2f5f8}details{margin:18px 0}summary{cursor:pointer}li{margin:9px 0}@media(max-width:600px){main{padding:20px 12px}section{padding:12px}}</style>
<main><div class="tag">2026-11-10 · RESEARCH ONLY · NO HARDWARE TEST</div>
<h1>Choose the experiment before choosing the algorithm.</h1>
<p>The best next investment is identifying delayed command-to-body response with PID retained. The paper hypothesis is whether credible uncertainty and body-only sensing can make constrained prediction useful on this narrow-authority TVC vehicle.</p>
<div class="facts"><div><strong>27 method families</strong><br>Broad review beyond solver names, with explicit read depth, close prior art and author-code provenance.</div><div><strong>168 coupled-loop forecasts</strong><br>Verified frozen-source rerun. Already-inspected U139 initial states; ideal future state feedback.</div><div><strong>360 learning branches</strong><br>Four support trials, matched feedforward and changed disturbances. Small learning gain; adverse transfer.</div><div><strong>18 SOCP guidance screens</strong><br>Ideal point-mass feasibility, not full TVC/SCvx tracking. Recent onboard QP/SOCP/SDP and guidance literature reviewed.</div></div>
<p>Current evidence does not establish a flight-ready PID replacement. Models, solver timing and the ILC attitude-only setup have material limits; each result links to its evidence.</p>
<nav>'''+links+'''<a href="../paper_reproduction/index.html">Linsen / Spannagl / PID: full nonlinear comparison</a><a href="../index.html">Earlier studies</a><a href="/out/visual_review_20261028/index.html?flight=U139#nov6-review">Flight/video atlas</a><a href="full_loop/verified/REPORT.md">Full-loop results</a><a href="robust_ilc/REPORT.md">ILC results</a><a href="guidance_screen/REPORT.md">SOCP guidance screen</a></nav>
<details><summary>Integrity and scope</summary><p>Concurrent external edits changed the shared production tree. They were preserved. The full-loop study was rerun with exact archived source bytes in an isolated folder; the rejected first run remains. ILC completed before observed source modifications and its independent output audit records that qualification. This page imports no simulator or vehicle module.</p><p>Simulation branches, multiple origins and model variations are not independent flights. Probe information scores are conditional model calculations. No new hardware command, deployment, gain or voltage-compensation change was made by this study.</p></details>
'''+cards+'</main></html>'
    write(OUT/'index.html', page)
    marker = '<!-- research-selection-20261110 -->'
    block = marker+'<section><h2>2026-11-10 · Research selection</h2><p>Convex MPC, constrained learning and informative experiments: full-loop comparisons, negative results and a physical-test/paper plan.</p><a href="/out/attitude_learning/research_selection/index.html">Open the expanded study and all plots</a></section><!-- /research-selection-20261110 -->'
    for path in (ROOT/'out/attitude_learning/index.html', ROOT/'out/visual_review_20261028/index.html'):
        original = checked(path).read_text(encoding='utf-8')
        if marker in original:
            updated = re.sub(re.escape(marker)+r'.*?<!-- /research-selection-20261110 -->', lambda _:block, original, count=1, flags=re.S)
        elif '<main>' in original:
            updated = original.replace('<main>', '<main>'+block, 1)
        else:
            raise ValueError('Existing gallery has no main landmark: '+str(path))
        write(path, updated)
    artifacts = [OUT/'index.html', OUT/'overview.png', *[OUT/file for file, _, _ in figures],
                 *[HERE/file for file in docs], HERE/'convex_sources.json', HERE/'learning_sources.json',
                 HERE/'onboard_sources.json', HERE/'onboard_learning_sources.json',
                 FULL/'source_guard.json', OUT/'robust_ilc/analysis_audit.json', OUT/'experiment_design/receipt.json',
                 OUT/'guidance_screen/source_guard.json', OUT/'guidance_screen/results.json']
    write(OUT/'publication.json', json.dumps(dict(date='2026-11-10', figures=len(figures),
        full_loop_branches=168, ilc_branches=360, guidance_cases=18, no_hardware_commands_by_study=True,
        production_workspace_unchanged_claim=False,
        files_sha256={p.relative_to(ROOT).as_posix():sha(p) for p in artifacts}), indent=2)+'\n')
    print('Published', OUT/'index.html', ';',len(figures),'figures')


if __name__ == '__main__':
    main()
