"""Post-hoc structural ablation; no parameter or encoder refit.

After the declared seven-method study, test whether its hybrid result depends
on learned nonlinear features or the same predictor/innovation architecture
with normalized linear features. Preserve original results separately.
"""
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
import pandas as pd
from studies.attitude_learning.benchmark import OUT,dump,sha,run_task,score,model_api
from studies.attitude_learning.measured import jobs,branch,penalized_error


def main():
    folder=OUT/'innovation_ablation'
    definition=dict(status='Post-hoc structural ablation after the original seven-method results; not predeclared validation.',
        changes='Replace learned nonlinear feature map with frozen-normalized linear features; preserve same ridge/head/2Hz innovation/limits.',
        no_encoder_refit=True,no_hyperparameter_search=True,method='linear_indi',
        reference_model_sha256=sha(OUT/'learning/representation.json'),
        original_synthetic_metrics_sha256=sha(OUT/'synthetic/metrics.csv'),
        original_measured_metrics_sha256=sha(OUT/'measured/metrics.csv'))
    dump(folder/'protocol.json',definition)
    context=model_api.load_run('U139');representation=OUT/'learning/representation.json'
    protocol=json.loads((OUT/'protocol.json').read_text())
    rows=[]
    for task in protocol['heldout']:
        tr,_=run_task(context,task,'linear_indi',model_path=representation)
        rows.append(score(tr,task))
        tr.to_csv(folder/f"{task['id']}_linear_indi.csv",index=False,lineterminator='\n')
    pd.DataFrame(rows).to_csv(folder/'synthetic_metrics.csv',index=False,lineterminator='\n')
    print('Structural ablation: 26 synthetic tasks complete',flush=True)
    contexts={'U139':context,'U135':model_api.load_run('U135')}
    for run,c in contexts.items():model_api.prepare_run(c,[j['origin'] for j in jobs() if j['run']==run])
    frozen=json.loads((ROOT/'out/disturbance_attitude_review/model/frozen_models.json').read_text())
    rows=[]
    for j in jobs():
        for m in frozen['models']:
            plant=model_api.AttitudeModel.from_dict(m)
            tr,_=branch(contexts[j['run']],j,plant,'linear_indi',representation)
            duration=float(tr.arm_s.iloc[-1]-tr.arm_s.iloc[0]);planned=j['end']-tr.arm_s.iloc[0]
            rows.append(dict(**j,model=plant.name,method='linear_indi',stop_reason=tr.attrs['stop_reason'],
                duration_s=duration,mean_error_deg=float(tr.target_pointing_error_deg.mean()),
                penalized_mean_error_deg=penalized_error(tr,planned,tr.attrs['stop_reason']),
                saturation_fraction=float(tr.sat_gimbal.mean())))
            tr.to_csv(folder/f"{j['run']}_{j['event']}_{j['origin']:.4f}_{plant.name}_linear_indi.csv",index=False,lineterminator='\n')
    pd.DataFrame(rows).to_csv(folder/'measured_metrics.csv',index=False,lineterminator='\n')
    dump(folder/'receipt.json',dict(**definition,synthetic_branches=26,measured_branches=27,
        source_sha256=sha(__file__),controllers_sha256=sha(ROOT/'studies/attitude_learning/controllers.py'),
        production_changes=False))
    print('Structural ablation complete: 53 branches; original outputs preserved.',flush=True)


if __name__=='__main__':main()
