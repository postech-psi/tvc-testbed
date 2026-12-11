"""Plots and braking metrics from saved continuous benchmark traces."""
import math

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from .continuous_campaign import CORE, OUT


def trace(job, method, label='flight'):
    return pd.read_csv(OUT/'traces'/f'{job}__{method}__{label}.csv'.replace('/', '-'))


def save(fig, name):
    fig.savefig(OUT/f'{name}.png', dpi=150)
    plt.close(fig)


def first_time(data, mask):
    return float(data.loc[mask, 't_s'].min()) if mask.any() else math.nan


def braking():
    fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True, layout='constrained')
    rows = []
    for method in CORE:
        d = trace('braking', method)
        command = d.outer_cmd_deg-d.outer_trim_deg
        ring = d.outer_ring_deg-d.outer_trim_deg
        # Backward difference estimates mean acceleration over the preceding
        # 10 ms. Stamp the end of the first braking interval.
        braking_mask = (d.pitch_accel_dps2 > 0.) & (d.pitch_rate_dps < 0.) & (d.pitch_deg > 0.)
        onset = first_time(d, braking_mask)
        color = axes[0].plot(d.t_s, d.pitch_deg, label=method)[0].get_color()
        axes[1].plot(d.t_s, d.pitch_rate_dps, color=color)
        axes[2].plot(d.t_s, d.pitch_accel_dps2, color=color)
        axes[3].plot(d.t_s, ring, color=color)
        axes[3].step(d.t_s, command, where='post', linestyle='--', alpha=.55, color=color)
        if np.isfinite(onset):
            point = d[d.t_s == onset].iloc[0]
            axes[1].scatter(onset, point.pitch_rate_dps, color=color, edgecolor='white', s=50, zorder=5)
        crossing = first_time(d, d.pitch_deg <= 0.)
        crossing_rate = float(d.loc[d.t_s.eq(crossing), 'pitch_rate_dps'].iloc[0]) if np.isfinite(crossing) else math.nan
        rows.append(dict(method=method, command_reversal_ms=1000*first_time(d, command<0.),
            ring_reversal_ms=1000*first_time(d, ring<0.), body_braking_ms=1000*onset,
            first_upright_ms=1000*crossing, crossing_rate_dps=crossing_rate,
            overshoot_deg=max(0., -d.pitch_deg.min()), fastest_return_dps=-d.pitch_rate_dps.min()))
    for ax, label in zip(axes, ['Signed tilt (°)', 'Angular rate (°/s)', 'Angular acceleration (°/s²)',
                                'Outer ring relative to trim (°)']):
        ax.set_ylabel(label)
        ax.axhline(0., color='.55', linewidth=.7)
        ax.axvspan(0., .043, color='.85', alpha=.55)
        ax.grid(alpha=.2)
        ax.set_xlim(0., .85)
    axes[0].legend(ncol=4, loc='upper right')
    axes[0].set_title('Braking from +3° tilt and −10°/s with the outer ring already restoring')
    axes[-1].set_xlabel('Time (s)   ·   dashed: commanded ring   ·   solid: simulated ring')
    save(fig, 'braking')
    frame = pd.DataFrame(rows)
    frame.to_csv(OUT/'braking_timing.csv', index=False, lineterminator='\n')
    print(frame.round(3).to_string(index=False))


def flight():
    metrics = pd.read_csv(OUT/'flight_metrics.csv')
    events = pd.read_csv(OUT/'flight_events.csv')
    severe = OUT/'severe_completed.json'
    if severe.exists():
        metrics = pd.concat([metrics, pd.read_csv(OUT/'severe_metrics.csv')], ignore_index=True)
        events = pd.concat([events, pd.read_csv(OUT/'severe_events.csv')], ignore_index=True)
    names = [j for j in metrics.job.unique() if j.startswith(('disturbance', 'severe'))]
    fig, axes = plt.subplots(len(names), 3, figsize=(15, 4.0*len(names)), layout='constrained', squeeze=False)
    for row, job in enumerate(names):
        t_events = events[events.job.eq(job)][['start','size']].drop_duplicates()
        for method in metrics[metrics.job.eq(job)].method:
            d = trace(job, method, label='stress' if job.startswith('severe') else 'flight')
            color = axes[row, 0].plot(d.t_s, d.xy_error_m, label=method)[0].get_color()
            axes[row, 1].plot(d.t_s, d.height_error_m, color=color)
            axes[row, 2].plot(d.t_s, d.tilt_deg, color=color)
            if not metrics[(metrics.job == job) & (metrics.method == method)].completed.iloc[0]:
                axes[row, 0].scatter(d.t_s.iloc[-1], d.xy_error_m.iloc[-1], marker='x', color=color)
        for ax, unit in zip(axes[row], ['XY error (m)', 'Height error (m)', 'Tilt (°)']):
            for event in t_events.itertuples():
                ax.axvline(event.start, color='.65', linestyle=':', lw=.8)
            ax.set(xlabel='Time (s)', ylabel=unit, title=f'{job.replace("_"," ").capitalize()} · {unit}')
            ax.grid(alpha=.18)
        axes[row, 0].set_yscale('symlog', linthresh=.25)
        axes[row, 0].axhline(2., color='.45', linestyle='--', lw=.8)
    axes[0, 0].legend(ncol=2, fontsize=7)
    save(fig, 'disturbance_sequences')

    jobs = ['figure8', 'helix', 'multisine', 'figure8_stress']
    fig, axes = plt.subplots(2, 2, figsize=(11, 8), layout='constrained')
    for job, ax in zip(jobs, axes.flat):
        for method in CORE:
            d = trace(job, method)
            ax.plot(d.x, d.y, label=method)
        ax.plot(d.goal_x, d.goal_y, 'k--', label='Reference')
        ax.set(title=job.replace('_', ' ').capitalize(), xlabel='World x (m)', ylabel='World y (m)', aspect='equal')
        ax.grid(alpha=.2)
    axes[0, 0].legend(fontsize=8)
    save(fig, 'trajectory_tracking')
    fig, axes = plt.subplots(4, 2, figsize=(13, 10), layout='constrained')
    for row, job in enumerate(jobs):
        for method in metrics[metrics.job.eq(job)].method:
            d = trace(job, method)
            color = axes[row, 0].plot(d.t_s, d.xy_error_m, label=method)[0].get_color()
            axes[row, 1].plot(d.t_s, d.height_error_m, color=color)
        for ax, label in zip(axes[row], ['XY error (m)', 'Height error (m)']):
            ax.set(title=f'{job.replace("_", " ").capitalize()} · {label}', xlabel='Time (s)', ylabel=label)
            ax.grid(alpha=.2)
    axes[0, 0].legend(ncol=2, fontsize=7)
    save(fig, 'trajectory_errors')


def mass():
    labels = ['fixed', 'schedule', 'vertical_RLS', 'software_label_linear',
              'software_label_neural', 'varying_plant_linear', 'varying_plant_neural']
    fig, axes = plt.subplots(3, 2, figsize=(12, 10), layout='constrained')
    for row, job in enumerate(['software_only', 'physical_axial', 'physical_off_axis']):
        for label in labels:
            d = trace(job, 'PI', label)
            line, = axes[row, 0].plot(d.t_s, d.assumed_mass_kg, label=label.replace('_', ' '))
            axes[row, 1].plot(d.t_s, d.height_error_m, color=line.get_color())
        axes[row, 0].plot(d.t_s, d.true_mass_kg, 'k--', label='Simulated true mass')
        axes[row, 0].set(title=job.replace('_', ' ').capitalize(), ylabel='Mass (kg)')
        axes[row, 1].set(ylabel='Height error (m)')
        for ax in axes[row]:
            ax.set_xlabel('Time (s)')
            ax.grid(alpha=.2)
    axes[0, 0].legend(ncol=2, fontsize=7)
    save(fig, 'mass_loss')


def frequency_sweep():
    metrics = pd.read_csv(OUT/'frequency_sweep_metrics.csv')
    fig, axes = plt.subplots(2, 3, figsize=(14, 7), layout='constrained')
    for row, job in enumerate(['chirp', 'chirp_uncertain']):
        for method in metrics[metrics.job.eq(job)].method:
            d = trace(job, method, 'stress')
            d = d[d.t_s.between(3., 31.)]
            freq = .15 + (3.-.15)*(d.t_s-3.)/28.
            color = axes[row, 0].plot(freq, d.xy_error_m, label=method)[0].get_color()
            axes[row, 1].plot(freq, d.height_error_m, color=color)
            axes[row, 2].plot(freq, d.tilt_deg, color=color)
        for ax, label in zip(axes[row], ['XY error (m)', 'Height error (m)', 'Tilt (°)']):
            ax.set(title=f'{job.replace("_", " ").capitalize()} · {label}',
                   xlabel='Instantaneous forcing frequency (Hz)', ylabel=label)
            ax.grid(alpha=.2)
        axes[row, 0].set_yscale('symlog', linthresh=.25)
    axes[0, 0].legend(ncol=2, fontsize=7)
    save(fig, 'frequency_sweep')


if __name__ == '__main__':
    braking()
    if (OUT/'flight_completed.json').exists():
        flight()
    if (OUT/'mass_completed.json').exists():
        mass()
    if (OUT/'frequency_sweep_completed.json').exists():
        frequency_sweep()
