"""Compare only lateral angle P on the archived U139 full-loop plant."""
from pathlib import Path
from unittest.mock import patch

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from . import engine
from tvc_control.control.mathx import quat_to_rotmat


OUTPUT = engine.ROOT / 'out/attitude_learning/angle_p_only_20261114'
GAINS = (2.25, 2.50)
COLORS = ('#167586', '#bf4a17')
BASELINE_MODEL = 'baseline'
REBOUND_DEADBAND = 0.10  # deg


def run_pair(job, limits, model, output):
    traces = []
    summaries = []
    case = engine.prepare_case(job, limits)
    bounds = np.degrees([case['p'].delta_min, case['p'].delta_max])
    original_update = engine.InnerAdapter.update
    for angle_p in GAINS:
        correction = []

        def record(adapter, q, *args, **kwargs):
            command = original_update(adapter, q, *args, **kwargs)
            error = adapter.inner.last_error
            correction.append(np.asarray(quat_to_rotmat(q)) @ [error[0], error[1], 0.])
            return command

        method = dict(id='pid_current' if angle_p == GAINS[0] else 'pid_angle_2p50',
                      kind='pid', gains=dict(engine.DEFAULT_GAINS, angle_p=angle_p))
        with patch.object(engine.InnerAdapter, 'update', record):
            trace, summary = engine.run(job, method, limits, model)
        if len(correction) != len(trace):
            raise RuntimeError(f"Attitude samples do not align for {job['id']}")
        vectors_deg = np.degrees(np.asarray(correction))
        trace['tracking_error_deg'] = np.linalg.norm(vectors_deg, axis=1)
        if not traces:
            initial = vectors_deg[0]
            norm = np.linalg.norm(initial)
            direction = initial / norm if norm >= REBOUND_DEADBAND else np.full(3, np.nan)
        elif not np.allclose(vectors_deg[0], initial, rtol=0, atol=1e-10):
            raise RuntimeError(f"Initial attitude errors differ for {job['id']}")
        trace['signed_tracking_error_deg'] = vectors_deg @ direction
        name = f"{job['id']}__{method['id']}__{limits['id']}__{model['name']}.csv"
        summary['archived_parity'] = False
        if angle_p == GAINS[0]:
            archived = engine.OUT / 'A' / 'validation' / 'traces' / name
            if archived.is_file():
                previous = pd.read_csv(archived)
                cols = ['t_s', *engine.api.STATE_COLUMNS, 'inner_deg', 'outer_deg', 'thrust_N']
                np.testing.assert_allclose(trace[cols], previous[cols], rtol=0, atol=1e-9)
                summary['archived_parity'] = True
        trace.to_csv(output / 'traces' / name, index=False, lineterminator='\n')
        traces.append(trace)
        summaries.append(dict(summary, angle_p=angle_p))
    common_rows = min(map(len, traces))
    curves = [trace.iloc[:common_rows] for trace in traces]
    np.testing.assert_array_equal(curves[0].t_s, curves[1].t_s)
    np.testing.assert_array_equal(curves[0][engine.api.STATE_COLUMNS].iloc[0],
                                  curves[1][engine.api.STATE_COLUMNS].iloc[0])
    metrics = [measure(trace) for trace in curves]
    return curves, [dict(s, **m) for s, m in zip(summaries, metrics)], bounds


def first_rebound(error):
    """First opposite-side peak confirmed by a deadband-sized return."""
    if not np.isfinite(error[0]):
        return None, 'initial_axis_undefined'
    peak = None
    for i, value in enumerate(error):
        if value <= -REBOUND_DEADBAND and (peak is None or value < error[peak]):
            peak = i
        if peak is not None and value - error[peak] >= REBOUND_DEADBAND:
            return peak, 'observed'
    if peak is None:
        return None, 'no_crossing_above_deadband'
    return peak, 'unconfirmed_at_window_end'


def measure(trace):
    t = trace.t_s.to_numpy()
    angle = trace.tracking_error_deg.to_numpy()
    projection = trace.signed_tracking_error_deg.to_numpy()
    index, status = first_rebound(projection)
    result = dict(common_window_s=t[-1], first_rebound_status=status,
                  first_rebound_deg=abs(projection[index]) if index is not None else np.nan,
                  first_rebound_time_s=t[index] if index is not None else np.nan,
                  gimbal_limit_s=float(np.diff(t) @ trace.sat_gimbal.to_numpy()[:-1]),
                  peak_rate_common_dps=float(trace.lateral_rate_dps.max()))
    for key, values in [('tracking_rms_deg', angle), ('body_tilt_rms_common_deg', trace.tilt_deg)]:
        result[key] = float(np.sqrt(np.trapezoid(values**2, t) / t[-1])) if t[-1] else np.nan
    return result


def plot_cases(groups, titles, output):
    fig, axes = plt.subplots(4, len(groups), squeeze=False, sharex='col',
                             figsize=(6.6 * len(groups), 8.1), layout='constrained')
    for column, ((traces, summaries, bounds), title) in enumerate(zip(groups, titles)):
        ax = axes[:, column]
        ax[0].set_title(title, loc='left', fontweight='bold')
        ax[1].axhline(0, color='0.65', linewidth=.8)
        for name, label in zip(ax, ('Attitude error (°)', 'Signed error (°)',
                                    'Lateral rate (°/s)', 'Ring command (°)')):
            name.set_ylabel(label)
            name.grid(alpha=.24)
        for bound in np.unique(bounds):
            ax[3].axhline(bound, color='0.7', linewidth=.7)
        for trace, row, angle_p, color in zip(traces, summaries, GAINS, COLORS):
            t = trace.t_s
            for axis, field in zip(ax, ('tracking_error_deg', 'signed_tracking_error_deg',
                                       'lateral_rate_dps', 'inner_deg')):
                axis.plot(t, trace[field], color=color, label=f'Angle P {angle_p:.2f}')
            ax[3].plot(t, trace.outer_deg, '--', color=color, alpha=.8)
            sat = trace.sat_gimbal.to_numpy()
            # Use left-held commands, just as in the duration calculation.
            edges = np.flatnonzero(np.diff(np.r_[False, sat[:-1], False]))
            for start, end in zip(edges[::2], edges[1::2]):
                ax[3].axvspan(t.iloc[start], t.iloc[end], color=color, alpha=.12, linewidth=0)
            if row['first_rebound_status'] == 'observed':
                ax[1].scatter(row['first_rebound_time_s'], -row['first_rebound_deg'],
                              color=color, s=30, zorder=4)
        ax[3].set_xlabel('Time after initialization (s)  ·  inner solid, outer dashed')
    axes[0, 0].legend(frameon=False, ncol=2)
    fig.suptitle('U139  |  Angle P only  ·  Rate P 9.0  ·  Rate I 4.8', fontweight='bold')
    fig.savefig(output, dpi=156)
    plt.close(fig)


def main(output=OUTPUT):
    output = Path(output)
    (output / 'traces').mkdir(parents=True, exist_ok=True)
    before = engine.production_guard()
    summary = []
    plotted = {}
    for limits in (engine.LIMITS[0], engine.LIMITS[-1]):
        for job in engine.TEST:
            if job['role'] == 'unobserved_continuation' or (
                    limits['id'] == 'expanded' and job['role'] != 'primary'):
                continue
            for model in engine.MODELS:
                result = run_pair(job, limits, model, output)
                summary.extend(result[1])
                if limits['id'] == 'historical' and model['name'] == BASELINE_MODEL:
                    plotted[job['id']] = result
                print(limits['id'], job['id'], model['name'], flush=True)

    for name, identifiers, titles in [
        ('release_response.png', ('U139_push1_release', 'U139_push2_release'),
         ('Push 1 · release', 'Push 2 · release')),
        ('late_response.png', ('U139_push1_late', 'U139_push2_late'),
         ('Push 1 · late recovery', 'Push 2 · late recovery')),
        ('strong_response.png', ('U139_strong_late',), ('Strong push · 0.549 s observed window',)),
    ]:
        plot_cases([plotted[key] for key in identifiers], titles, output / name)
    if engine.production_guard() != before:
        raise RuntimeError('Production sources changed during simulation')
    pd.DataFrame(summary).to_csv(output / 'metrics.csv', index=False, lineterminator='\n')
    print(f'{len(summary)} runs, {sum(row["archived_parity"] for row in summary)} archived baselines matched, '
          f'{len(before)} production files identical. {output}', flush=True)


if __name__ == '__main__':
    main()
