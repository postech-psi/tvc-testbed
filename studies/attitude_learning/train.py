"""Fit the representation on the declared synthetic training tasks only."""
import json
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from studies.attitude_learning.benchmark import OUT,dump,sha
from studies.attitude_learning.learning import train_representation


def main():
    source=OUT/'training'/'tasks.json'
    tasks=json.loads(source.read_text(encoding='utf-8'))
    protocol=json.loads((OUT/'protocol.json').read_text(encoding='utf-8'))
    expected={t['id'] for t in protocol['training']}
    if {t['id'] for t in tasks}!=expected:raise ValueError('Unexpected task in training')
    if expected & {t['id'] for t in protocol['heldout']}:raise ValueError('Task leakage')
    path=OUT/'learning'/'representation.json'
    path.parent.mkdir(parents=True,exist_ok=True)
    start=time.perf_counter()
    result=train_representation(tasks,path,seed=61107)
    dump(OUT/'learning'/'training_receipt.json',dict(training_tasks=sorted(expected),
        training_data_sha256=sha(source),protocol_sha256=sha(OUT/'protocol.json'),
        model_sha256=sha(path),elapsed_s=time.perf_counter()-start,
        true_actuator_states_used=False,oracle_torque_labels=False,heldout_tasks_used=False))
    print('Trained representation on',len(tasks),'tasks only.',flush=True)


if __name__=='__main__':main()
