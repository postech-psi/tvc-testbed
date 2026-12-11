"""Reproduce the fixed30/100-epoch DAIML training artifacts without overwrites.

Both budgets start from the same seed, architecture and existing training tasks.
The100-epoch command is deterministic retraining from epoch1, not loading only
encoder weights and losing the Adam/discriminator/random-generator states.
No development or final labels are loaded by this command.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

from studies.attitude_learning.benchmark import ROOT,checked,dump,sha
from studies.attitude_learning.flight_domain.learning import train_daiml

BASE=ROOT/'out/attitude_learning/flight_domain'
SEED=20261107


def artifact_paths(output_dir,epochs):
    if epochs not in (30,100):raise ValueError('This study freezes only30 and100epoch recipes')
    folder=Path(output_dir);suffix='' if epochs==30 else '_100'
    return dict(model=folder/f'representation{suffix}.json',
                recipe=folder/f'training_recipe{suffix}.json',receipt=folder/f'receipt{suffix}.json')


def assert_new_outputs(paths):
    existing=[str(path) for path in paths.values() if Path(path).exists()]
    if existing:raise FileExistsError('Frozen artifact exists; use a new --output-dir: '+', '.join(existing))


def first30_identity(document,reference):
    if reference.get('epochs')!=30 or len(reference.get('training_history',[]))!=30:
        raise ValueError('Reference must be a complete30epoch DAIML artifact')
    if document.get('epochs')!=100:raise ValueError('Only100epoch artifact can compare its first30epochs')
    same_tasks=document.get('training_tasks')==reference.get('training_tasks')
    same_normalizer=(document.get('input_mean')==reference.get('input_mean') and
                     document.get('input_scale')==reference.get('input_scale'))
    exact=document['training_history'][:30]==reference['training_history']
    return dict(first30_history_exact=exact,training_tasks_exact=same_tasks,
                normalizer_exact=same_normalizer,passed=exact and same_tasks and same_normalizer)


def run(epochs,tasks_path=None,output_dir=None,protocol_path=None,reference30=None):
    tasks_path=(Path(tasks_path) if tasks_path is not None else BASE/'training/tasks.json').resolve()
    output_dir=(Path(output_dir) if output_dir is not None else BASE/'learning').resolve()
    protocol_path=(Path(protocol_path) if protocol_path is not None else BASE/'protocol.json').resolve()
    paths={key:checked(path) for key,path in artifact_paths(output_dir,epochs).items()}
    assert_new_outputs(paths)
    tasks=json.loads(tasks_path.read_text(encoding='utf-8'))
    protocol=json.loads(protocol_path.read_text(encoding='utf-8'))
    expected={task['id'] for task in protocol['training']}|{
        task['id'] for task in protocol['training_domain']['training_segments']}
    if {task['id'] for task in tasks}!=expected or len(tasks)!=len(expected):
        raise ValueError('Training tasks do not match the frozen synthetic plus real-training recipe')
    if any(task.get('split') not in ('train','training') for task in tasks):
        raise ValueError('Development/final tasks cannot enter representation fitting')
    reference=None;reference_path=None
    if epochs==100:
        candidate=Path(reference30).resolve() if reference30 is not None else output_dir/'representation.json'
        if reference30 is not None and not candidate.exists():raise FileNotFoundError(candidate)
        if candidate.exists():
            reference_path=candidate;reference=json.loads(candidate.read_text(encoding='utf-8'))
            if reference.get('epochs')!=30 or reference.get('seed')!=SEED:
                raise ValueError('Reference is not the frozen30epoch same-seed recipe')
    source_paths=[Path(__file__),Path(__file__).with_name('learning.py'),Path(__file__).with_name('daiml.py'),
                  Path(__file__).with_name('data.py'),Path(__file__).with_name('controllers.py')]
    frozen={str(path):sha(path) for path in [tasks_path,protocol_path,*source_paths]}
    if reference_path is not None:frozen[str(reference_path)]=sha(reference_path)
    recipe=dict(seed=SEED,epochs=int(epochs),training_tasks=len(tasks),
        tasks_path=str(tasks_path),tasks_sha256=sha(tasks_path),protocol_path=str(protocol_path),protocol_sha256=sha(protocol_path),
        optimizer='DAIML fixed defaults: Adam5e-4,alpha.01,K32/query256,SN2,headnorm10,chronological60/40,Butterworth5Hz,ridge.001',
        split='Existing declared training tasks only; support fits taskhead/normalizer, training-query fits encoder; no development/final examples.',
        domain_recipe='18 synthetic condition labels plus two real-run labels; four real task heads per run share its domain label.',
        budget='Fixed30 or100epochs from identical initial seed;100replays fromepoch1 with Adam/classifier/RNG state intact.',
        source_sha256={str(path.relative_to(ROOT)).replace('\\','/'):sha(path) for path in source_paths},
        reference30_path=str(reference_path) if reference_path is not None else None,
        reference30_sha256=sha(reference_path) if reference_path is not None else None,
        final_data_used=False,existing_model_overwritten=False)
    dump(paths['recipe'],recipe)
    start=time.perf_counter()
    document=train_daiml(tasks,paths['model'],seed=SEED,epochs=epochs)
    elapsed=time.perf_counter()-start
    comparison=first30_identity(document,reference) if reference is not None else dict(
        checked=False,reason='No30epoch artifact supplied or present in this output directory')
    changed=[path for path,digest in frozen.items() if sha(path)!=digest]
    receipt=dict(**recipe,representation_sha256=sha(paths['model']),elapsed_s=elapsed,
        encoder_updates=document['encoder_updates'],classifier_updates=document['classifier_updates'],
        train_final_mse=document['training_history'][-1]['prediction_mse'],first30_comparison=comparison,
        frozen_inputs_unchanged=not changed,changed_frozen_paths=changed)
    dump(paths['receipt'],receipt)
    if changed:raise AssertionError('Training inputs/sources changed; artifact and failed receipt retained')
    if reference is not None and not comparison['passed']:
        raise AssertionError('First30identity failed;100artifact and failed receipt retained for inspection')
    print(f'Frozen{epochs}epoch representation: {paths["model"]}',flush=True)
    return receipt


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--epochs',type=int,choices=(30,100),required=True)
    parser.add_argument('--tasks',type=Path,default=BASE/'training/tasks.json')
    parser.add_argument('--output-dir',type=Path,default=BASE/'learning')
    parser.add_argument('--protocol',type=Path,default=BASE/'protocol.json')
    parser.add_argument('--reference30',type=Path,default=None,
        help='Optional30epoch artifact for exactfirst30history check; defaultoutput-dir/representation.json whenpresent')
    args=parser.parse_args();run(args.epochs,args.tasks,args.output_dir,args.protocol,args.reference30)


if __name__=='__main__':main()
