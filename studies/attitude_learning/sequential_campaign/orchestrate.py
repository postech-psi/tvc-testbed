"""Sequential B-E dispatch; stage-local source/data locks preserve prior runs."""
from __future__ import annotations
import argparse
import copy
import json
from pathlib import Path
import pandas as pd
from . import engine as e
from . import stages

HERE=Path(__file__).resolve().parent
BASE_LOCK=stages.source_hashes
ORIGINAL_WORKER=stages.worker


def lock(phase):
    result=BASE_LOCK()
    files=[HERE/'orchestrate.py']
    folders=[]
    if phase in ['B','C']:
        folders += [e.ROOT/'studies/attitude_learning/flight_domain',e.ROOT/'studies/attitude_learning/adaptive_setups']
        files += [e.ROOT/'studies/attitude_learning'/name for name in ['controllers.py','learning.py']]
    if phase=='C':files += [HERE/'predictive.py',e.ROOT/'studies/attitude_learning/paper_reproduction/linsen.py',e.ROOT/'studies/attitude_learning/paper_reproduction/spannagl.py']
    if phase in ['D','E']:files += [HERE/'tasks.py',HERE/'learning_guidance.py']
    files += [e.ROOT/'out/u139_model_review/propulsion'/name for name in ['voltage_model.py','voltage_grid.json']]
    for folder in folders:files.extend(folder.glob('*.py'))
    for path in files:
        if path.is_symlink():raise ValueError(path)
        result[path.relative_to(e.ROOT).as_posix()]=e.sha(path)
    return result


def archive_lock(phase,hashes):
    for name,digest in hashes.items():
        source=e.ROOT/name;dest=e.OUT/phase/'source_snapshot'/name
        if source.is_symlink() or e.sha(source)!=digest:raise RuntimeError(name)
        dest.parent.mkdir(parents=True,exist_ok=True)
        if dest.exists() and e.sha(dest)!=digest:raise RuntimeError('Refuse to replace frozen source '+name)
        dest.write_bytes(source.read_bytes())
    e.dump(e.OUT/phase/'source_lock.json',hashes)


def corrected_direct_warm(controller,case):
    """A constructed development p/v reset is known, not a disturbance sample."""
    _ORIGINAL_WARM(controller,case)
    if controller is None or case['ctx']['d'] is None:return
    if case.get('synthetic') or case['ctx'].get('run')!='U139':
        if hasattr(controller,'observer') and hasattr(controller.observer,'z'):controller.observer.z[:13]=case['x']
        if hasattr(controller,'filter') and hasattr(controller.filter,'mean'):controller.filter.mean[:13]=case['x']
        if hasattr(controller,'synchronize'):controller.synchronize(case['x'],case['previous'])


_ORIGINAL_WARM=e.archive.warm


def c_worker(item):
    original=e.archive.warm;e.archive.warm=corrected_direct_warm
    try:return ORIGINAL_WORKER(item)
    finally:e.archive.warm=original


def stage_c(workers):
    if not (e.OUT/'B/validation/completed.json').exists():raise RuntimeError('Complete B before C')
    gains=json.loads((e.OUT/'A/selection.json').read_text())['method']['gains']
    candidates=[dict(id=f'spannagl_L{value:g}',kind='spannagl',config={'lookahead':value},gains=gains) for value in [.24,.5,.76]]
    candidates += [dict(id=f'actuator_rti_obs{int(enabled)}',kind='actuator_nmpc',config={'solver':'rti','wrench_observer':enabled},gains=gains) for enabled in [False,True]]
    train=stages.execute([stages.branch(j,m,e.LIMITS[-1],e.MODELS[0],'C/development') for j in e.DEV for m in candidates],'C/development',workers)
    means=train.groupby('method').objective.mean()
    selected=[]
    for kind in ['spannagl','actuator_nmpc']:
        selected.append(min([m for m in candidates if m['kind']==kind],key=lambda m:(means[m['id']],m['id'])))
    methods=[dict(id='pid_selected',kind='pid',gains=gains),
        dict(id='mpc_eso',kind='mpc_inner',controller='mpc_offset',config={'effort_weight':.2},gains=gains),
        dict(id='linsen_direct',kind='linsen',config={'effort_scale':.5},gains=gains)]+selected
    e.dump(e.OUT/'C/selection.json',dict(selected=selected,development_objectives=means.to_dict(),methods=methods,
        development_sha256=e.sha(e.OUT/'C/development/metrics.csv'),u139_used_for_C_selection=False))
    jobs=[j for j in e.TEST if j['role']=='primary']
    branches=[stages.branch(j,m,e.LIMITS[-1],model,'C/validation') for j in jobs for model in e.MODELS for m in methods]
    branches += [stages.branch(j,m,e.LIMITS[-1],e.MODELS[0],'C/validation') for j in e.TEST if j['role']=='censored_stress' for m in methods]
    frame=stages.execute(branches,'C/validation',workers)
    summary=frame[frame.role.eq('primary')].groupby('method')[['objective','xy_rms_m','height_rms_m','tilt_rms_deg','domain_exit','update_p99_ms','solver_failures']].mean()
    summary.to_csv(e.OUT/'C/summary.csv',lineterminator='\n');print(summary.round(4).to_string(),flush=True)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('stage',choices=['B','C','D']);parser.add_argument('--workers',type=int,default=2);args=parser.parse_args()
    phase=args.stage
    previous={'B':'A/validation','C':'B/validation','D':'C/validation','E':'D'}[phase]
    marker=e.OUT/previous/('completed.json' if phase in ['B','C','D'] else 'metrics.csv')
    if not marker.exists():raise RuntimeError('Prior stage not complete: '+str(marker))
    hashes=lock(phase);archive_lock(phase,hashes)
    stages.source_hashes=lambda:hashes.copy()
    if phase=='B':stages.stage_b(args.workers)
    elif phase=='C':
        stages.worker=c_worker
        stage_c(args.workers)
    else:
        from .learning_guidance import stage_d
        gains=json.loads((e.OUT/'A/selection.json').read_text())['method']['gains']
        stage_d(e.run,e.LIMITS[-1],gains,e.MODELS,e.OUT/'D')
    stages.check_sources(hashes)
    e.dump(e.OUT/phase/'stage_completed.json',dict(source_guard=True,previous_stage=previous,hardware_commands=False))
    before=json.loads((e.OUT/'production_before.json').read_text());after=e.production_guard()
    e.dump(e.OUT/'production_guard.json',dict(unchanged=before==after,checked=len(before),phase=phase))


if __name__=='__main__':main()
