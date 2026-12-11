"""Export reproducible comparison figures and tables from a completed run."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from studies.attitude_learning.paper_reproduction.common import ROOT
from .benchmark import DEFAULT_OUTPUT


CONDITIONS = ('nominal', 'low_thrust_delay_noise')
TASKS = ('hover_push', 'transfer_2m', 'approach')
METHODS = ('PI fast_plus', 'PI + FF', 'Linsen', 'Spannagl', 'QuadRocket', 'Santos',
           'Chen', 'Chen stabilized', 'Denton')
TITLES = {'hover_push': 'Disturbed hover', 'transfer_2m': '2 m transfer', 'approach': 'Moving descent'}
COLORS = dict(zip(METHODS, ('#242632', '#6f6b73', '#0072b2', '#ce5700', '#00896c',
                            '#8a52a6', '#ba5060', '#856105', '#77814a')))


def style(ax):
    ax.spines[['top', 'right']].set_visible(False)
    ax.tick_params(labelsize=9)


def overview(common, out):
    methods = [name for name in METHODS if name in set(common['method'])]
    fig, ax = plt.subplots(1, 3, figsize=(12.4, 5.7), sharey=True,
                           gridspec_kw={'width_ratios': [1.1, 1.0, .9]})
    colors = ('#186692', '#bf5b28')
    for j, (condition, color) in enumerate(zip(CONDITIONS, colors)):
        group = common[common['condition']==condition].groupby('method')
        means = group[['xy_rms_m', 'z_rms_m', 'terminal_pass']].mean().reindex(methods)
        points = np.arange(len(methods))+(-.15 if j == 0 else .15)
        label = ('Nominal', 'Low thrust + delay + noise')[j]
        for panel, metric in zip(ax, ('xy_rms_m', 'z_rms_m', 'terminal_pass')):
            panel.plot(means[metric], points, 'o' if j == 0 else 's',
                       color=color, ms=6, label=label, zorder=3)
    for panel, title in zip(ax, ('Horizontal RMS (m)', 'Height RMS (m)', 'Pass rate across tasks')):
        panel.set_xlabel(title, fontsize=10)
        for y in range(len(methods)):
            panel.axhline(y, linewidth=.6, color='#e1e4e8', zorder=0)
        style(panel)
    ax[0].set_yticks(range(len(methods)), methods)
    ax[0].invert_yaxis()
    ax[2].set_xticks([0., .333, .667, 1.], ['0%', '33%', '67%', '100%'])
    handles, labels = ax[-1].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, loc='upper right',
               bbox_to_anchor=(.977, .93), ncol=2)
    fig.text(.13, .96, 'Closed-loop performance on the UGRP TVC vehicle model',
             fontsize=15, weight='semibold', va='top')
    fig.text(.13, .028, 'Mean of three tasks per condition. Early exits receive a fixed remaining-window error.',
             fontsize=9, color='#474e56')
    fig.subplots_adjust(left=.16, right=.96, bottom=.14, top=.84, wspace=.31)
    fig.savefig(out/'comparison.png', dpi=185)
    plt.close(fig)


def disturbances(common, out):
    trace_dir = out/'traces'
    columns = (('xy_error_m', 'XY error (m)'), ('z_error_m', 'Height error (m)'),
               ('tilt_deg', 'Body tilt (deg)'))
    fig, axes = plt.subplots(2, 3, figsize=(13.4, 7.3), sharex=True)
    for row, condition in enumerate(CONDITIONS):
        selected = common[(common['task']=='hover_push') & (common['condition']==condition)]
        for ax, (column, title) in zip(axes[row], columns):
            ax.set_ylabel(title)
            ax.axvspan(1.5, 1.78, color='#d5dae0', alpha=.45, linewidth=0, zorder=0)
            if column=='z_error_m':
                ax.axhline(0., color='#b5b9be', lw=.8, zorder=0)
            style(ax)
        for result in selected.itertuples():
            trace = pd.read_csv(trace_dir/result.trace)
            color = COLORS[result.method]
            dash = '--' if result.method in ('PI fast_plus', 'PI + FF', 'Chen') else '-'
            for ax, (column, _) in zip(axes[row], columns):
                ax.plot(trace['t_s'], trace[column], color=color, ls=dash, lw=1.4, label=result.method)
                if not result.completed:
                    ax.plot(trace['t_s'].iloc[-1], trace[column].iloc[-1], 'x', color=color, ms=7)
        axes[row, 0].text(.02, .98, ('Nominal', 'Low thrust + delay + noise')[row],
                          transform=axes[row, 0].transAxes, fontsize=10, weight='semibold', va='top')
    for ax in axes[-1]:
        ax.set_xlabel('Time (s)')
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper center', ncol=5, frameon=False, bbox_to_anchor=(.5, .94))
    fig.suptitle('Recovery from the same force pulse', y=.985, fontsize=15)
    fig.subplots_adjust(left=.065, bottom=.10, right=.975, top=.83, wspace=.31, hspace=.26)
    fig.savefig(out/'hover_response.png', dpi=185)
    plt.close(fig)


def guidance(native, out):
    fig, axes = plt.subplots(2, 2, figsize=(11.3, 8.0), sharey='row')
    for row, task in enumerate(TASKS[1:]):
        for col, source in enumerate(('linsen_guidance', 'spannagl_guidance')):
            ax = axes[row, col]
            selected = native[(native['condition']=='nominal') & (native['task']==task)
                              & (native['reference']==source)]
            for result in selected.itertuples():
                trace = pd.read_csv(out/'traces'/result.trace)
                column = 'target_x' if row == 0 else 'target_z'
                measured = 'x_m' if row == 0 else 'z_m'
                if result.Index == selected.index[0]:
                    ax.plot(trace['t_s'], trace[column], ':', color='#656575', label='Reference', lw=2.)
                ax.plot(trace['t_s'], trace[measured], color=COLORS[result.method],
                        ls='--' if result.method.startswith('PI') else '-',
                        label=result.method, lw=1.6)
            style(ax)
            ax.set_title(f"{TITLES[task]} · {source.split('_')[0].title()} plan", fontsize=11)
            ax.set_ylabel('Downrange x (m)' if row == 0 else 'Height (m)')
            ax.set_xlabel('Time (s)')
            ax.legend(frameon=False, fontsize=8)
    fig.suptitle('Tracking each paper’s optimal reference on the nominal plant', fontsize=15)
    fig.tight_layout(rect=(0., 0., 1., .96))
    fig.savefig(out/'native_guidance.png', dpi=185)
    plt.close(fig)


def publish(out):
    for name in ('comparison.png', 'hover_response.png', 'native_guidance.png', 'REPORT.md', 'traces'):
        path = out/name
        if not path.resolve().is_relative_to(out) or path.is_symlink():
            raise ValueError(f"Expected a local output path for {name}")
    manifest = json.loads((out/'manifest.json').read_text(encoding='utf-8'))
    data = pd.read_csv(out/'metrics.csv')
    if (len(data) != manifest['expected_cases'] or data['trace'].duplicated().any() or
            not all(Path(name).name == name and (out/'traces'/name).is_file() and
                    not (out/'traces'/name).is_symlink() for name in data['trace'])):
        raise RuntimeError('Comparison output is incomplete')
    common, native = data[data.reference=='common'], data[data.reference!='common']
    overview(common, out)
    if set(CONDITIONS).issubset(common.condition) and 'hover_push' in set(common.task):
        disturbances(common, out)
    if not native.empty:
        guidance(native, out)
    text = [
        '# TVC 문헌 6편의 폐루프 시뮬레이션 비교',
        '',
        f"2026-11-18. 공통 경로 {len(common)}회, 논문 유도 경로 {len(native)}회. "
        "설정·방법은 [재현 안내](../../studies/attitude_learning/gnc_comparison/README.md)에 기록했다.",
        '',
        '![공통 경로 성능 비교](comparison.png)',
        '',
        '## 공통 경로 결과',
        '',
        '| 제어기 | XY RMS 정상 / 복합 (m) | 높이 RMS 정상 / 복합 (m) | 최대 기울기 (°) | 종료까지 / 전체 | 도달 기준 통과 |',
        '|---|---:|---:|---:|---:|---:|',
    ]
    for name in METHODS:
        group = common[common.method==name]
        if group.empty:
            continue
        means = group.groupby('condition')[['xy_rms_m', 'z_rms_m']].mean().reindex(CONDITIONS)
        xy = ' / '.join(f'{v:.3f}' for v in means['xy_rms_m'])
        z = ' / '.join(f'{v:.3f}' for v in means['z_rms_m'])
        text.append(f"| {name} | {xy} | {z} | {group.peak_tilt_deg.max():.1f} | "
                    f"{group.completed.sum()}/{len(group)} | {group.terminal_pass.sum()}/{len(group)} |")

    text.extend(['', '## 논문 유도 경로', '',
        '| 유도 | 과제 | 이동시간 (s) | 최대 계획속도 (m/s, 유도 노드) | 종점 XY 오차 정상 / 복합 (m) | 논문 제어기 도달 |',
        '|---|---|---:|---:|---:|---:|'])
    for key, plan in manifest['plans'].items():
        name, task = key.split('_', maxsplit=1)
        branch = native[(native.method==name) & (native.task==task)].set_index('condition').reindex(CONDITIONS)
        peak = np.linalg.norm(np.asarray(plan['state'])[:, 3:], axis=1).max()
        terminal = ' / '.join(f'{v:.3f}' for v in branch['terminal_xy_m'])
        text.append(f"| {name} | {TITLES[task]} | {plan['time'][-1]:.2f} | {peak:.3f} | "
                    f"{terminal} | {int(branch.terminal_pass.sum())}/{branch.completed.count()} |")

    text.extend(['', '## 계산 시간', '',
        '| 방법 | 솔버 실패 / 호출 | 추종 주기 | 주기 초과 / 호출 | 시나리오별 솔버 p99 범위 (ms) |',
        '|---|---:|---:|---:|---:|'])
    for name, deadline in (('Linsen', 20), ('Spannagl', 40)):
        group = data[data.method==name]
        if group.empty:
            continue
        text.append(f"| {name} | {group.solver_failures.sum()}/{group.solves.sum()} | {deadline} ms | "
                    f"{group.solver_deadline_misses.sum()}/{group.solves.sum()} | "
                    f"{group.solver_p99_ms.min():.1f}–{group.solver_p99_ms.max():.1f} |")
    text.extend([
        '',
        '계산 시간은 데스크톱에서 여러 조건을 병렬 실행한 실측값이다. 시뮬레이션은 센서·통신·구동기 지연을 '
        '적용하고, 최적화 결과는 해당 제어 틱에서 사용할 수 있다고 가정한다.',
        '',
    ])
    extra = out/'latency_sensitivity.json'
    if extra.is_file():
        delayed = pd.read_json(extra)
        text.extend([
            '## 한 주기의 명령 지연을 추가한 비교',
            '',
            '공통 경로의 각 조건을 반복해 고정 지연을 명령에 추가했다. 솔버 호출 주기와 기체 모델은 같다. '
            '실측 계산 시간의 분포 대신 제어 주기 한 번에 해당하는 지연을 사용한다.',
            '',
            '| 제어기 | 추가 지연 | XY RMS 기본 → 지연 (m) | 높이 RMS 기본 → 지연 (m) | 도달 기준 기본 → 지연 |',
            '|---|---:|---:|---:|---:|',
        ])
        for name in ('Linsen', 'Spannagl'):
            base, new = common[common.method==name], delayed[delayed.method==name]
            if new.empty:
                continue
            text.append(f"| {name} | {1000.*new.extra_delay_s.iloc[0]:.0f} ms | "
                        f"{base.xy_rms_m.mean():.3f} → {new.xy_rms_m.mean():.3f} | "
                        f"{base.z_rms_m.mean():.3f} → {new.z_rms_m.mean():.3f} | "
                        f"{base.terminal_pass.sum()}/{len(base)} → {new.terminal_pass.sum()}/{len(new)} |")
        text.extend(['', '[지연 분기별 수치](latency_sensitivity.json)', ''])
    text.extend([
        '- [분기별 전체 수치](metrics.csv)',
        '- [구성·유도 노드·입력 해시](manifest.json)',
    ])
    if set(CONDITIONS).issubset(common.condition) and 'hover_push' in set(common.task):
        text.append('- [외란 응답](hover_response.png)')
    if not native.empty:
        text.append('- [논문 유도 추종 응답](native_guidance.png)')
    (out/'REPORT.md').write_text('\n'.join(text)+'\n', encoding='utf-8', newline='\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', nargs='?', default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    if Path(args.output).name != args.output:
        parser.error('Use a single folder name under out/')
    out = ROOT/'out'/args.output
    if not out.resolve().is_relative_to(ROOT/'out') or out.is_symlink():
        parser.error('Output must be under the repository out directory')
    publish(out)
