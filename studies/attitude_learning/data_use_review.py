"""Audit synthetic-feature coverage and real-log residual prediction, offline only.

This diagnostic conditions on recorded gyro and commands throughout. It is NOT a
closed-loop rollout: query states enter only this prediction audit, never the
counterfactual controller. A fresh head sees the three-second PRE-ORIGIN prefix;
the frozen head then scores the subsequent real samples. No encoder is refitted.
"""
from __future__ import annotations

import copy
import json
from pathlib import Path
import sys

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from studies.attitude_learning.benchmark import OUT, dump, model_api, sha
from studies.attitude_learning.controllers import CausalObserver
from studies.attitude_learning.learning import FEATURE_NAMES, LearnedRepresentation
from studies.attitude_learning.measured import jobs, observed_allocation

DEST = OUT/'compensation_review'/'data_use'


def fit_head(phi, labels, ridge):
    """Fit on an explicitly supplied prefix only; no query argument exists."""
    phi, labels = np.asarray(phi), np.asarray(labels)
    return np.linalg.solve(phi.T @ phi + ridge*np.eye(phi.shape[1]), phi.T @ labels)


def real_samples(context, job):
    times = context['d'].arm_s.to_numpy()
    origin = int(np.argmin(np.abs(times-job['origin'])))
    start = int(np.searchsorted(times, job['origin']-3.))
    end = int(np.searchsorted(times, job['end'], side='right'))
    observer = CausalObserver(context['p'])
    previous = observed_allocation(context, context['d'].iloc[max(0, start-1)])
    records = []
    for i in range(start, end):
        row = context['d'].iloc[i]
        state = context['x'][i]
        d = observer.observe(state[6:10], state[10:13], float(row.dt_s), previous,
                             thrust=float(row.thrust_N), voltage=float(row.battery_V))
        if d['label_valid'] and times[i] >= times[start]+.5:
            records.append(dict(index=i, arm_s=float(times[i]), prefix=bool(i < origin),
                                x=d['feature_vector'].tolist(), y=d['residual_label'].tolist()))
        previous = observed_allocation(context, row)
    return records


def main():
    protocol = dict(scope='Read-only retrospective prediction/coverage audit; no controller selection',
        jobs=jobs(), support='Recorded three-second pre-origin prefix, first0.5s observer warmup omitted',
        query='Recorded origin to window end; head FROZEN, encoder/normalizer also frozen',
        labels='Matched5Hz gyro derivative minus nominal command-model acceleration; NOT true hand torque',
        note='Recorded query states are permitted for this prediction-only diagnostic, not for simulated control',
        representations=['normalized_linear', 'initial_random_features', 'learned_features'],
        phase_limitation='Same v1 one-sample-old unfiltered features versus filtered labels; no claim of phase-correct physical regression',
        bounds='Unprojected ridge prediction diagnostic, not the bounded runtime head',
        selection='No outcome-based changes to controller, representation, normalization, ridge or split')
    destination = DEST/'protocol.json'
    if destination.exists() and json.loads(destination.read_text(encoding='utf-8')) != protocol:
        raise RuntimeError('Refuse to change diagnostic protocol')
    dump(destination, protocol)
    model_path = OUT/'learning'/'representation.json'
    doc = json.loads(model_path.read_text(encoding='utf-8'))
    learned = LearnedRepresentation(doc)
    random_doc = copy.deepcopy(doc)
    random_doc['encoder'] = doc['initial_encoder']
    random_doc['encoder_bias'] = doc['initial_encoder_bias']
    maps = dict(normalized_linear=learned.linear_features,
                initial_random_features=LearnedRepresentation(random_doc), learned_features=learned)
    training = json.loads((OUT/'training'/'tasks.json').read_text(encoding='utf-8'))
    support = np.concatenate([np.asarray(t['X'])[:int(.6*len(t['X']))] for t in training])
    lo, hi = support.min(axis=0), support.max(axis=0)
    contexts = {run:model_api.load_run(run) for run in ('U135', 'U139')}
    scores, coverage = [], []
    for j, job in enumerate(jobs()):
        rows = real_samples(contexts[job['run']], job)
        x = np.array([r['x'] for r in rows]); y = np.array([r['y'] for r in rows])
        prefix = np.array([r['prefix'] for r in rows]); query = ~prefix
        if prefix.sum() < 10 or query.sum() < 10:
            raise ValueError('Insufficient samples for declared split')
        normalized = (x-learned.mean)/learned.scale
        for k, name in enumerate(FEATURE_NAMES):
            coverage.append(dict(**job, feature=name, samples=len(x),
                outside_support_range_fraction=float(np.mean((x[:,k]<lo[k]) | (x[:,k]>hi[k]))),
                over_4_scale_fraction=float(np.mean(abs(normalized[:,k])>4)),
                clipped_8_scale_fraction=float(np.mean(abs(normalized[:,k])>8)),
                max_absolute_scaled=float(abs(normalized[:,k]).max()),
                training_min=float(lo[k]), training_max=float(hi[k]),
                real_min=float(x[:,k].min()), real_max=float(x[:,k].max())))
        for name, feature_map in maps.items():
            phi = np.array([feature_map(r) for r in x])
            head = fit_head(phi[prefix], y[prefix], doc['ridge'])
            prediction = phi[query] @ head
            scores.append(dict(**job, method=name, support_rows=int(prefix.sum()), query_rows=int(query.sum()),
                query_mse_rad2_s4=float(np.mean((prediction-y[query])**2)),
                query_label_rms_rad_s2=float(np.sqrt(np.mean(y[query]**2))),
                prefix_constant_mse_rad2_s4=float(np.mean((y[prefix].mean(axis=0)-y[query])**2)),
                zero_mse_rad2_s4=float(np.mean(y[query]**2))))
        dump(DEST/f'samples_{j:02d}.json', dict(job=job, rows=rows))
    frame, cov = pd.DataFrame(scores), pd.DataFrame(coverage)
    frame.to_csv(DEST/'prediction.csv', index=False, lineterminator='\n')
    cov.to_csv(DEST/'coverage.csv', index=False, lineterminator='\n')
    # Average correlated origins within an event before comparing whole events.
    event_scores = frame.groupby(['group','run','event','method'], as_index=False).query_mse_rad2_s4.mean()
    means = event_scores.groupby(['group','method'], as_index=False).query_mse_rad2_s4.mean()
    # These two references were computed for every case above from the outset.
    # Showing only expressive heads would conceal failure to beat a constant.
    for name, column in [('prefix_constant','prefix_constant_mse_rad2_s4'),('zero','zero_mse_rad2_s4')]:
        baseline = frame[frame.method=='normalized_linear'].groupby(
            ['group','run','event'],as_index=False)[column].mean()
        baseline = baseline.groupby('group',as_index=False)[column].mean().rename(
            columns={column:'query_mse_rad2_s4'})
        baseline['method']=name
        means=pd.concat([means,baseline],ignore_index=True)
    means.to_csv(DEST/'group_prediction.csv', index=False, lineterminator='\n')
    fig, axs = plt.subplots(1,2,figsize=(15,6.5))
    ordered = list(FEATURE_NAMES)
    table = cov.groupby(['run','feature']).outside_support_range_fraction.mean().unstack(0).reindex(ordered)
    im = axs[0].imshow(100*table.to_numpy(), aspect='auto', cmap='YlOrRd', vmin=0,vmax=100)
    axs[0].set_yticks(range(len(ordered)), [n.replace('_',' ') for n in ordered], fontsize=8)
    axs[0].set_xticks(range(len(table.columns)),table.columns)
    axs[0].set_title('Real samples outside synthetic support range (%)')
    for i in range(len(ordered)):
        for k in range(len(table.columns)):
            axs[0].text(k,i,f'{100*table.iloc[i,k]:.1f}',ha='center',va='center',fontsize=8)
    fig.colorbar(im,ax=axs[0],shrink=.7)
    for offset,(method,label,color) in enumerate([
        ('normalized_linear','Linear','#2678b5'),('initial_random_features','Random features','#888888'),
        ('learned_features','Learned features','#a84e96'),('prefix_constant','Prefix mean','#23854d'),
        ('zero','Zero residual','#d2942b')]):
        data = means[means.method==method].set_index('group').reindex(['primary','early_sensitivity','stress'])
        positions=np.arange(3)+(offset-2)*.16
        axs[1].bar(positions, data.query_mse_rad2_s4,width=.15,label=label,color=color)
        for position,value in zip(positions,data.query_mse_rad2_s4):
            axs[1].text(position,value*1.08,f'{value:.2f}',ha='center',va='bottom',fontsize=7,rotation=45)
    axs[1].set_xticks(range(3),['Later release','Earlier release','Strong push'])
    axs[1].set_ylabel('Frozen-head real query MSE (rad²/s⁴)')
    axs[1].set_yscale('log');axs[1].set_ylim(1,400)
    axs[1].set_title('Fit past 3s only; predict subsequent real residual proxy')
    axs[1].legend(ncol=2,fontsize=8);axs[1].grid(axis='y',alpha=.2)
    fig.suptitle('Data use audit: synthetic coverage and real-log transfer',fontsize=15)
    fig.text(.5,.015,'Retrospective diagnostic, not a controller rollout. Heads/encoder frozen during query; labels include contact, sensor and actuator-model errors.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.045,1,.95))
    fig.savefig(DEST/'real_data_use.png',dpi=165);plt.close(fig)
    dump(DEST/'receipt.json', dict(protocol_sha256=sha(destination),representation_sha256=sha(model_path),
        training_data_sha256=sha(OUT/'training'/'tasks.json'),source_sha256=sha(__file__),
        methods=len(maps),simple_references=['prefix_constant','zero'],origins=len(jobs()),query_labels_used_for_fit=False,encoder_refit=False,
        no_controller_changes=True,group_means=json.loads(means.to_json(orient='records')),
        warning='Coverage ranges are descriptive, not statistical uncertainty bounds. Overlapping windows are not independent flights.'))
    print(means.to_string(index=False))


if __name__ == '__main__':
    main()
