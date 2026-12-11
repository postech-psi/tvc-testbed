"""Plot push completion and matched drift for the SAC comparison."""

import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from .sac100 import OUT


METHODS = ('pid', 'eso', 'ppo100', 'sac100')
LABELS = ('PID', 'PID + ESO', 'PPO 100 Hz', 'SAC 100 Hz')
COLORS = ('#536274', '#278385', '#b17d42', '#4166a8')


def report(out):
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), layout='constrained')
    for row, name, title in ((0, 'ppo_test', 'Original PPO held-out tests'), (1, 'test', 'New SAC held-out tests')):
        data = pd.read_csv(out / f'{name}_metrics.csv')
        left, right = axes[row]
        groups = ('quiet', 'moderate', 'long_delay', 'strong')
        shared = data.groupby('scenario').complete.all()
        matched = data[data.scenario.isin(shared[shared].index)]
        for i, method in enumerate(METHODS):
            results = data[data.method.eq(method)].groupby('group').complete.mean().reindex(groups)
            left.bar(np.arange(4)+(i-1.5)*.2, results, color=COLORS[i], label=LABELS[i], width=.19)
            drift = matched.loc[matched.method.eq(method), 'peak_xy_m']
            right.scatter(i+np.linspace(-.11, .11, len(drift)), drift, s=15, color=COLORS[i], alpha=.6)
            if len(drift):
                right.scatter(i, drift.median(), s=57, color=COLORS[i], edgecolor='white', marker='D', zorder=3)
        left.set(title=title, ylabel='Fraction completed', ylim=(0., 1.06), xticks=range(4),
                 xticklabels=('Quiet', 'Moderate', 'Long delay', 'Strong'))
        right.set(title=f'Peak drift on {int(shared.sum())} shared completions', ylabel='Peak horizontal error (m)',
                  xticks=range(4), xticklabels=LABELS)
        left.legend(ncols=2, frameon=False, fontsize=9)
        for ax in (left, right):
            ax.grid(axis='y', alpha=.22)
            ax.spines[['top', 'right']].set_visible(False)
    fig.savefig(out/'comparison.png', dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=OUT)
    report(parser.parse_args().out)
