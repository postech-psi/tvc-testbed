"""Score the best checkpoint with actual SAC updates alongside the warm-start control."""

import argparse
from pathlib import Path

import pandas as pd
import torch

from .sac100 import OUT, NewtonAdvance, actor_for, engine, read, replay, score, verify_sources


def evaluate(out):
    spec = read(out/'protocol.json')
    selection = read(out/'selection.json')
    trained = [row for row in selection['rankings'] if row[-1] > 0]
    cycle = max(trained)[-1]
    path = out/'training'/f'actor_{cycle}.pt'
    if engine.sha(path) != read(out/'training_complete.json')['actor_hashes'][str(cycle)]:
        raise RuntimeError('Trained actor checkpoint changed')
    actor = actor_for(path)
    target = out/'trained'
    target.mkdir(exist_ok=True)
    export = target/'sac_actor.pt'
    torch.jit.script(actor).save(str(export))
    engine.dump(target/'selection.json', dict(cycle=cycle, actor=export.name, actor_sha256=engine.sha(export),
                original_rankings_sha256=engine.sha(out/'selection.json'), candidate_kind='SAC-trained only'))
    backend = NewtonAdvance(engine.archive.static_context()['p'])
    traces = target/'traces'
    traces.mkdir(exist_ok=True)
    for split in ('previous', 'ppo_test', 'test'):
        rows = []
        for case in spec[split]:
            trace, reason, reward = replay(case, actor, backend)
            trace.to_csv(traces/f'{case["id"]}__sac100.csv', index=False, lineterminator='\n')
            rows.append(dict(scenario=case['id'], group=case['group'], method='sac100', **score(trace, reason, reward, case)))
        old = pd.read_csv(out/f'{split}_metrics.csv')
        base = old[old.method.ne('sac100')]
        result = pd.concat((base, pd.DataFrame(rows)), ignore_index=True)
        if len(result) != 4*len(spec[split]) or result.duplicated(['scenario', 'method']).any():
            raise RuntimeError(f'Invalid comparison data for {split}')
        result.to_csv(target/f'{split}_metrics.csv', index=False, lineterminator='\n')
        print(f'SAC checkpoint {cycle} scored on {split}: {len(rows)} cases', flush=True)
    verify_sources(spec['source_sha256'])
    engine.dump(target/'complete.json', dict(cycle=cycle, cases=sum(len(spec[k]) for k in ('previous','ppo_test','test')),
                production_unchanged=engine.production_guard() == spec['production_sha256']))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=OUT)
    args = parser.parse_args()
    torch.set_num_threads(1)
    evaluate(args.out)
