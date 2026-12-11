"""Render the completed benchmark using matched scenarios and explicit exits."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / 'out/attitude_learning/rl_recovery_20261114'
LABELS = dict(pid='PID', eso='PID + ESO', ppo_current='PPO, current', ppo_history='PPO, history')
COLORS = dict(pid='#395064', eso='#348478', ppo_current='#b86a27', ppo_history='#774e9c')
SYNTHETIC = ['in_range', 'long_delay_low_voltage', 'quiet', 'strong']


def shared_completion(frame):
    return frame.groupby('scenario').complete.all().loc[lambda completed: completed].index


def summary(frame, groups):
    subset = frame[frame.group.isin(groups)]
    shared = subset[subset.scenario.isin(shared_completion(subset))]
    rows = []
    for method in LABELS:
        all_runs = subset[subset.method.eq(method)]
        matched = shared[shared.method.eq(method)]
        rows.append(dict(method=method, attempts=len(all_runs), completed=int(all_runs.complete.sum()),
                         matched_scenarios=matched.scenario.nunique(), settled=int(all_runs.settled.sum()),
                         median_peak_xy_m=matched.peak_xy_m.median(),
                         median_lost_height_m=matched.lost_height_m.median(),
                         median_gimbal_s=matched.gimbal_limit_s.median(),
                         median_tilt_rms_deg=matched.tilt_rms_deg.median()))
    return pd.DataFrame(rows)


def plot(frame, root):
    synthetic = frame[frame.group.isin(SYNTHETIC)]
    labels = list(LABELS)
    positions = np.arange(len(labels))
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), layout='constrained')
    for index, group in enumerate(SYNTHETIC):
        group_data = synthetic[synthetic.group.eq(group)]
        rates = group_data.groupby('method').complete.mean().reindex(labels)
        axes[0].bar(positions + (index-1.5)*.19, rates, width=.18,
                    color=('#3d6576', '#72a09e', '#a8a8a1', '#ce874c')[index],
                    label={'in_range': 'In range', 'long_delay_low_voltage': 'Long delay / low voltage',
                           'quiet': 'Quiet', 'strong': 'Strong'}[group])
    axes[0].set(ylim=(0., 1.08), ylabel='Fraction of runs completed', title='Four-second recovery windows')
    axes[0].legend(loc='upper center', bbox_to_anchor=(.5, -.19), ncols=2, frameon=False, fontsize=8)
    matched = synthetic[synthetic.scenario.isin(shared_completion(synthetic))]
    for index, method in enumerate(labels):
        data = matched[matched.method.eq(method)]
        axes[1].scatter(np.full(len(data), index) + np.linspace(-.10, .10, len(data)), data.peak_xy_m,
                        s=12, alpha=.35, color=COLORS[method])
        axes[1].scatter(index, data.peak_xy_m.median(), s=55, marker='D', color=COLORS[method],
                        edgecolor='white', zorder=3)
    axes[1].set(ylabel='Peak horizontal error (m)', title=f'{matched.scenario.nunique()} scenarios completed by every run')
    for ax in axes:
        ax.set_xticks(positions, [LABELS[method] for method in labels], rotation=14, ha='right')
        ax.grid(axis='y', alpha=.2)
        ax.spines[['top', 'right']].set_visible(False)
    fig.savefig(root / 'recovery.png', dpi=170)
    plt.close(fig)

    base = root / 'traces'
    scenarios = matched[matched.method.eq('pid')].sort_values('peak_xy_m')
    if len(scenarios) < 1:
        return
    name = scenarios.scenario.iloc[len(scenarios)//2]
    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True, layout='constrained')
    for method in labels:
        matching = sorted(base.glob(f'{name}__{method}_*.csv'))
        for index, path in enumerate(matching):
            trace = pd.read_csv(path)
            for ax, signal in zip(axes, ('xy_m', 'height_error_m', 'tilt_deg'), strict=True):
                ax.plot(trace.time_s, trace[signal], color=COLORS[method], alpha=1. if len(matching)==1 else .55,
                        lw=1.5, label=LABELS[method] if index == 0 else None)
    for ax, ylabel in zip(axes, ('Horizontal error (m)', 'Height error (m)', 'Body tilt (deg)'), strict=True):
        ax.set_ylabel(ylabel)
        ax.grid(alpha=.2)
        ax.spines[['top', 'right']].set_visible(False)
    axes[0].set_title(f'Example at the median PID peak error: {name.replace("_", " ")}')
    axes[0].legend(ncol=2, frameon=False)
    axes[-1].set_xlabel('Time from scenario start (s)')
    fig.savefig(root / 'example_recovery.png', dpi=170)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, default=OUT)
    args = parser.parse_args()
    data = args.data
    receipt = json.loads((data / 'complete.json').read_text(encoding='utf-8'))
    frame = pd.read_csv(data / 'metrics.csv')
    if len(frame) != receipt['branches'] or frame.duplicated(['scenario', 'method', 'seed']).any():
        raise ValueError('Metrics must cover every benchmark branch exactly once')
    all_summary = []
    for group, categories in [('synthetic', SYNTHETIC), ('U139_nonstress', ['primary', 'sensitivity']),
                              ('U139_strong_censored', ['censored_stress'])] + [(x, [x]) for x in SYNTHETIC]:
        all_summary.append(summary(frame, categories).assign(group=group))
    out = pd.concat(all_summary, ignore_index=True)
    out.to_csv(data / 'summary.csv', index=False, lineterminator='\n')
    plot(frame, data)
    print(out[out.group.eq('synthetic')].to_string(index=False))


if __name__ == '__main__':
    main()
