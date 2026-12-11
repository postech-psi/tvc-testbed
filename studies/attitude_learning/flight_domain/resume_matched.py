"""Serial completion after the archived-U135 import race in parallel workers.

The historical loader writes its derived Python cache before importing it.
Multiple processes can see a partly rewritten file. Preserve completed output
bytes and all frozen controller/selection files; serialize only orchestration.
"""
from pathlib import Path
import os

for name in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS'):os.environ[name]='1'

import pandas as pd
from . import matched_basis as m


def run():
    r=m.r;declaration=r.read(m.OUT/'protocol.json');selection=r.read(r.OUT/'selection.json')
    r.check_frozen(selection)
    assert r.sha(Path(m.__file__))==declaration['source_sha256']
    assert r.sha(r.OUT/'selection.json')==declaration['selection_sha256']
    if (m.OUT/'receipt.json').exists():raise RuntimeError('Completion already exists')
    preserved={}
    for path in sorted((m.OUT/'measured').glob('*.csv')):
        if path.name in ('metrics.csv','group_summary.csv'):continue
        assert path.resolve().is_relative_to(r.ROOT) and not path.is_symlink()
        copy=m.OUT/'attempt_before_serial_retry'/path.name
        if copy.exists():raise RuntimeError('Retry archive already exists')
        copy.parent.mkdir(parents=True,exist_ok=True);copy.write_bytes(path.read_bytes())
        preserved[path.name]=r.sha(path)
    before_synthetic=r.sha(m.OUT/'synthetic/metrics.csv')
    p=r.read(r.OUT/'protocol.json')
    plants=r.read(r.ROOT/'out/disturbance_attitude_review/model/frozen_models.json')['models']
    work=[dict(job=j,plant=p,candidate=declaration['candidate']) for j in p['real_final_jobs'] for p in plants]
    rows=[]
    for i,item in enumerate(work):
        rows.append(m.measured_worker(item))
        if (i+1)%3==0:print('Serial matched measured',i+1,'/',len(work),flush=True)
    frame=pd.DataFrame(rows)
    frame.to_csv(m.OUT/'measured/metrics.csv',index=False,lineterminator='\n')
    r.experiment.event_summary(frame).to_csv(m.OUT/'measured/group_summary.csv',index=False,lineterminator='\n')
    for name,digest in preserved.items():assert r.sha(m.OUT/'measured'/name)==digest,name
    assert r.sha(m.OUT/'synthetic/metrics.csv')==before_synthetic
    primary=r.read(m.OUT/'primary_before.json')['sha256'];r.verify_hashes(primary)
    r.check_frozen(selection)
    assert r.sha(Path(m.__file__))==declaration['source_sha256']
    r.dump(m.OUT/'receipt.json',dict(protocol_sha256=r.sha(m.OUT/'protocol.json'),synthetic_branches=26,measured_branches=len(rows),
        source_sha256=r.sha(Path(m.__file__)),selection_sha256=declaration['selection_sha256'],
        primary_results_unchanged=True,primary_files_checked=len(primary),hardware_commands=False,
        serial_retry=dict(reason='Parallel historical-U135 cache write/import race: PositionController import missing while another process rewrote position.py.',
            source_sha256=r.sha(Path(__file__)),preserved_partial_traces=len(preserved),partial_traces_byte_identical=True,
            synthetic_metrics_unchanged=True,controller_and_selection_unchanged=True)))


if __name__=='__main__':run()
