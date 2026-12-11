"""Posthoc attribution check: stale nominal FF versus stale learned FF.

Declared after the primary result exposed a wrong-motion comparison confound.
No tuning, fitting or changes to the frozen primary experiment.
"""
from pathlib import Path
import numpy as np
import pandas as pd
from . import ilc_study as study
from .ilc import unstack_axes
from .ilc_guarded_final import verify_sources


def main():
    out = study.OUT/'posthoc_transfer_control'
    if (out/'protocol.json').exists():
        raise FileExistsError('Supplement already started; preserve it')
    source_lock = study.read(study.OUT/'transitive_final_lock.json')['source_sha256']
    verify_sources(source_lock)
    original_receipt_path = study.OUT/'final_receipt.json'
    original_receipt = study.read(original_receipt_path)
    for path, digest in original_receipt['trace_sha256'].items():
        assert study.sha(study.OUT/path) == digest, path
    parent = study.read(study.OUT/'protocol.json')
    task = next(t for t in parent['final_tasks'] if t['id'] == 'final_load15')
    wrong = dict(task, id='negative_wrong_motion', phase=task['phase']+.9,
                 amplitude_deg=task['amplitude_deg']*.8)
    cache = study.OUT/'nominal/final_load15/eso_w0.5/model.npz'
    assert study.sha(cache) == study.read(cache.with_name('receipt.json'))['model_sha256']
    with np.load(cache) as model:
        correction = unstack_axes(model['basis']@model['w0'])
    bindings = {str(p.relative_to(study.ROOT)).replace('\\', '/'): study.sha(p) for p in (
        Path(__file__), original_receipt_path, study.OUT/'selection.json', cache,
        study.OUT/'metrics.csv', study.OUT/'final/final_load15/learning/learning.json')}
    protocol = dict(status='Posthoc mechanism-attribution diagnostic, after primary results. No tuning or learning.',
        question='Does wrong-motion error come from reusing old nominal FF, or its learned increment?',
        trials=3, noise_seeds=[task['seed']+200+i for i in range(3)],
        fixed_task=wrong, correction='Original final_load15 nominal FF only, without any learned update.',
        unchanged_comparators='Previously frozen wrong-motion fresh nominal FF and reused learned FF, same three noise seeds.',
        binding_sha256=bindings)
    study.dump(out/'protocol.json', protocol)
    rows = []
    for query, seed in enumerate(protocol['noise_seeds']):
        frame, metric = study.setups.run_trial(wrong, study.ESO, correction, noise_seed=seed,
                                               save=out/f'query{query}_stale_nominal_ff.csv')
        rows.append(study.enrich(frame, metric, 'stale_nominal_ff', 'posthoc_negative'))
    table = pd.DataFrame(rows)
    table.to_csv(out/'metrics.csv', index=False, lineterminator='\n')
    primary = pd.read_csv(study.OUT/'metrics.csv')
    old = primary[primary.task == 'negative_wrong_motion']
    scores = old.groupby('comparison').rms_error_deg.mean().to_dict()
    scores['stale_nominal_ff'] = float(table.rms_error_deg.mean())
    learned_increment = scores['eso_ilc_reused']-scores['stale_nominal_ff']
    fresh_vs_stale = scores['stale_nominal_ff']-scores['eso_nominal_ff']
    result = dict(mean_rms_error_deg=scores,
        learned_increment_effect_deg=learned_increment,
        stale_nominal_ff_effect_deg=fresh_vs_stale,
        interpretation='Old-motion nominal correction dominates the reuse penalty. This does not isolate learned-representation transfer or prove a neural learning limitation.')
    study.dump(out/'summary.json', result)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 4.8), constrained_layout=True)
    labels = ['New motion\nfresh model FF', 'New motion\nold model FF', 'New motion\nold model FF + learned increment']
    values = [scores['eso_nominal_ff'], scores['stale_nominal_ff'], scores['eso_ilc_reused']]
    bars = ax.bar(labels, values, color=['#e28728', '#7a7f87', '#168e69'])
    ax.bar_label(bars, fmt='%.4f°', padding=3); ax.set_ylim(0, max(values)*1.2)
    ax.set_ylabel('Original-reference pointing RMS (deg)')
    ax.set_title('Posthoc attribution control; 3 matched-noise trials, no learning')
    fig.savefig(out/'transfer_attribution.png', dpi=160); plt.close(fig)
    verify_sources(source_lock); verify_sources(bindings)
    for path, digest in original_receipt['trace_sha256'].items():
        assert study.sha(study.OUT/path) == digest, path
    study.dump(out/'receipt.json', dict(protocol_sha256=study.sha(out/'protocol.json'),
        primary_results_unchanged=True, sources_unchanged=True, branches=3,
        traces={p.name: study.sha(p) for p in out.glob('query*.csv')},
        metrics_sha256=study.sha(out/'metrics.csv')))
    print(result)


if __name__ == '__main__':
    main()
