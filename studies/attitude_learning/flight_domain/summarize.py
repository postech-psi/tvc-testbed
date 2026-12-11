"""Read-only, event-weighted reporting of the frozen final comparison."""
import json
from pathlib import Path

import pandas as pd

from .refinement import OUT,ROOT,read,check_frozen,sha,dump


def summarize():
    if not (OUT/'receipt.json').exists():raise RuntimeError('Final receipt required')
    selection=read(OUT/'selection.json');check_frozen(selection)
    assert sha(OUT/'source_lock.json')==selection['source_lock_sha256']
    synthetic=pd.read_csv(OUT/'synthetic/metrics.csv')
    measured=pd.read_csv(OUT/'measured/metrics.csv')
    grouped=pd.read_csv(OUT/'measured/group_summary.csv')
    assert len(synthetic)==208 and len(measured)==216
    assert synthetic.groupby('method').size().eq(26).all()
    assert measured.groupby('method').size().eq(27).all()
    summary=[]
    ordinary=synthetic[synthetic.group!='strong']
    baseline_syn=float(ordinary[ordinary.method=='baseline'].penalized_error_deg.mean())
    for c in selection['candidates']:
        name=c['kind'];s=ordinary[ordinary.method==name]
        score=float(s.penalized_error_deg.mean())
        row=dict(method=name,synthetic_ordinary_error_deg=score,
            synthetic_improvement_pct=100*(1-score/baseline_syn),
            synthetic_stops=int(s.failure.sum()),synthetic_cases=len(s),
            stress_stops=int(synthetic[(synthetic.method==name)&(synthetic.group=='strong')].failure.sum()),
            first_command_difference_deg=float(measured[measured.method==name].first_command_difference_deg.max()))
        all_primary=True;all_early=True;no_extra=True
        for group,label in [('primary','primary'),('early_sensitivity','early'),('stress','strong')]:
            for model in ('baseline','bias_xy','scale_bias_xy'):
                b=grouped[(grouped.method=='baseline')&(grouped.group==group)&(grouped.model==model)].iloc[0]
                value=grouped[(grouped.method==name)&(grouped.group==group)&(grouped.model==model)].iloc[0]
                improvement=1-float(value.penalized_error_deg)/float(b.penalized_error_deg)
                row[f'{label}_{model}_error_deg']=float(value.penalized_error_deg)
                row[f'{label}_{model}_improvement_pct']=100*improvement
                row[f'{label}_{model}_events_with_stop']=int(value.events_with_stop)
                if group=='primary':all_primary&=(improvement>=.10 and b.penalized_error_deg-value.penalized_error_deg>=.10)
                if group=='early_sensitivity':all_early&=(improvement>=-.10)
                no_extra&=(value.events_with_stop<=b.events_with_stop)
        base_groups=synthetic[synthetic.method=='baseline'].groupby('group').failure.sum()
        method_groups=synthetic[synthetic.method==name].groupby('group').failure.sum()
        no_extra&=bool((method_groups<=base_groups).all())
        row.update(primary_improves_all_three_models=bool(all_primary),early_deterioration_bounded=bool(all_early),
            no_extra_stops_in_any_group=bool(no_extra),
            all_conservative_thresholds_pass=bool((1-score/baseline_syn)>=.10 and all_primary and all_early and no_extra))
        summary.append(row)
    frame=pd.DataFrame(summary);frame.to_csv(OUT/'summary.csv',index=False,lineterminator='\n')
    dump(OUT/'summary.json',dict(methods=summary,
        aggregation='Synthetic ordinary24 tasks equal weighted; stress2 separate. Measured origins first averaged within hand event, then physical events equally weighted; model hypotheses never averaged together.',
        interpretation='Report each fixed gate and each model, with conjunction as a conservative summary. This is retrospective model testing, not qualification of real hardware.',
        source_sha256={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in
            (Path(__file__),OUT/'synthetic/metrics.csv',OUT/'measured/metrics.csv',OUT/'measured/group_summary.csv',OUT/'selection.json')}))
    print(frame[['method','synthetic_ordinary_error_deg','synthetic_improvement_pct','primary_baseline_error_deg',
                 'primary_baseline_improvement_pct','all_conservative_thresholds_pass']].to_string(index=False))


if __name__=='__main__':summarize()
