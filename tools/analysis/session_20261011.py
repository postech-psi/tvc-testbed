"""Reproduce selected-window metrics and whole-run plots for the October 11 report.

Windows come from the dated field ledger, not a classifier or independent
contact sensor. Time zero is the first controller sample with armed == 1.
"""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from flight_report import read

ROOT = Path(__file__).resolve().parents[2]
WINDOWS = [
    ('R6', '183717_hover_r6_candidate', 7.85, 9.55),
    ('R7-a', '185850_hover_r7_fast', 20.0, 22.3),
    ('R7-b', '185850_hover_r7_fast', 40.8, 43.0),
    ('R10b-rise', '192253_hover_r10b_retuned', 24.5, 27.8),
]


def main():
    result = []
    for label, run, start, end in WINDOWS:
        d = read(ROOT / f'logs/pi/20261010_{run}/controller.csv')
        armed = d['armed'] > 0
        t = d['t_s'] - d['t_s'][armed][0]
        m = armed & (t >= start) & (t < end)
        result.append(dict(label=label, run=run, start_after_arm_s=start,end_after_arm_s=end,
                           samples=int(m.sum()),tilt_max_deg=float(d['tilt_deg'][m].max()),
                           tilt_rms_deg=float(np.sqrt(np.mean(d['tilt_deg'][m]**2))),
                           sat_gimbal_sample_fraction=float(d['sat_gimbal'][m].mean()),
                           estimated_height_change_m=float(d['height_m'][m][-1]-d['height_m'][m][0])))
    dest = ROOT / 'docs/vehicle/data_catalog/windows.json'
    if dest.is_symlink() or dest.parent.is_junction():
        raise ValueError('linked destination')
    dest.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8',newline='\n')
    fig, axs = plt.subplots(4, 2, figsize=(12, 11))
    for row,(label,run) in enumerate([('R6','183717_hover_r6_candidate'),('R7','185850_hover_r7_fast'),('R10b','192253_hover_r10b_retuned'),('R11','192537_hover_r11_retuned')]):
        d=read(ROOT/f'logs/pi/20261010_{run}/controller.csv')
        a=d['armed']>0
        t=d['t_s']-d['t_s'][a][0]
        axs[row,0].plot(t[a],d['tilt_deg'][a],lw=.8)
        axs[row,0].set(ylabel='Estimated tilt (deg)',title=label+' — entire armed record')
        axs[row,1].plot(t[a],d['battery_V'][a],color='#a64232',lw=.8,label='Pack voltage')
        axs[row,1].set(ylabel='Pack voltage (V)',title=label+' — measured battery voltage')
        for ax in axs[row]:
            ax.grid(alpha=.25)
            ax.set_xlabel('Seconds from first armed sample')
        for win in result:
            if win['run']==run:
                axs[row,0].axvspan(win['start_after_arm_s'],win['end_after_arm_s'],color='#249083',alpha=.2)
    fig.suptitle('2026-10-11: selected attitude-control successes within complete test records\nShading: ledger-selected windows; it does not measure tether tension',fontsize=12)
    fig.tight_layout(rect=[0,0,1,.95])
    dest=ROOT/'docs/figures/session_20261011.png'
    if dest.is_symlink() or dest.parent.is_junction():
        raise ValueError('linked destination')
    fig.savefig(dest,dpi=160)
    plt.close(fig)
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    main()
