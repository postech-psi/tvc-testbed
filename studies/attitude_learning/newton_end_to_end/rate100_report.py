"""Summarize the selected 100 Hz controller with completion-aware comparisons."""

import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from .rate100 import OUTPUT


METHODS = ('pid', 'eso', 'ppo25', 'ppo100')
LABELS = ('PID', 'PID + ESO', 'PPO 25 Hz', 'PPO 100 Hz')
COLORS = ('#526375', '#337878', '#aa8053', '#4166a8')


def summarize(data):
    rows = []
    for label, group in data.groupby('group', sort=False):
        jointly_finished = group.groupby('scenario').complete.all()
        matched = group[group.scenario.isin(jointly_finished[jointly_finished].index)]
        for method in METHODS:
            all_runs = group[group.method.eq(method)]
            shared = matched[matched.method.eq(method)]
            rows.append(dict(group=label, method=method, runs=len(all_runs), finished=int(all_runs.complete.sum()),
                             settled=int(all_runs.settled.sum()), jointly_finished=len(shared),
                             median_peak_xy_m=shared.peak_xy_m.median(), median_final_xy_m=shared.final_xy_m.median(),
                             median_height_loss_m=shared.lost_height_m.median(), median_tilt_rms_deg=shared.tilt_rms_deg.median()))
    return rows


def report(out):
    historical = pd.read_csv(out / 'previous_metrics.csv')
    fresh = pd.read_csv(out / 'test_metrics.csv')
    assert len(historical) == 204 and len(fresh) == 160
    assert not historical.duplicated(['scenario','method']).any() and not fresh.duplicated(['scenario','method']).any()
    historical_groups = pd.concat([historical[historical.group.isin(['in_range', 'quiet', 'strong', 'long_delay_low_voltage'])]
                                 .assign(group='all_synthetic'), historical[historical.group.isin(['primary', 'sensitivity'])]
                                 .assign(group='u139_three_seconds'), historical], ignore_index=True)
    fresh_groups = pd.concat([fresh.assign(group='all_fresh'), fresh[fresh.group.ne('quiet')].assign(group='all_fresh_pushes'), fresh])
    summary = pd.DataFrame(summarize(historical_groups)).assign(split='previous')
    summary = pd.concat([summary, pd.DataFrame(summarize(fresh_groups)).assign(split='fresh')], ignore_index=True)
    summary.to_csv(out / 'summary.csv', index=False, lineterminator='\n')

    fig, (left, right) = plt.subplots(1, 2, figsize=(11.5, 4.6), layout='constrained')
    groups = ('quiet', 'moderate', 'long_delay', 'strong')
    for i, method in enumerate(METHODS):
        subset = fresh[fresh.method.eq(method)]
        rate = subset.groupby('group').complete.mean().reindex(groups)
        left.bar(np.arange(len(groups)) + (i - 1.5) * .2, rate, width=.19, color=COLORS[i], label=LABELS[i])
    common = fresh.groupby('scenario').complete.all()
    matched = fresh[fresh.scenario.isin(common[common].index)]
    for i, method in enumerate(METHODS):
        sample = matched.loc[matched.method.eq(method), 'peak_xy_m']
        right.scatter(i + np.linspace(-.10, .10, len(sample)), sample, s=16, color=COLORS[i], alpha=.65)
        if len(sample):
            right.scatter(i, sample.median(), s=50, marker='D', color=COLORS[i], edgecolor='white', zorder=3)
    left.set(title='Fresh synthetic test set', ylabel='Fraction of runs finished', ylim=(0., 1.06),
             xticks=range(len(groups)), xticklabels=['Quiet', 'Moderate push', 'Long delay', 'Strong push'])
    left.legend(loc='upper center', bbox_to_anchor=(.5, -.15), frameon=False, ncols=2)
    right.set(title=f'Peak drift on {int(common.sum())} shared completions', ylabel='Peak horizontal error (m)',
              xticks=range(len(METHODS)), xticklabels=LABELS)
    for ax in (left, right):
        ax.grid(axis='y', alpha=.22)
        ax.spines[['top', 'right']].set_visible(False)
    fig.savefig(out / 'fresh_comparison.png', dpi=170)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=OUTPUT)
    report(parser.parse_args().out)
