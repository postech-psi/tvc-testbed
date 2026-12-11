"""Import only the previously hash-verified frozen flight/simulation sources."""
from pathlib import Path
import hashlib
import json
import sys

ROOT=Path(__file__).resolve().parents[3]
FROZEN=ROOT/'out/attitude_learning/research_selection/isolated_full_loop'
if 'tvc_control' in sys.modules:
    module=Path(sys.modules['tvc_control'].__file__).resolve()
    if not module.is_relative_to(FROZEN):
        raise RuntimeError('A live production import preceded the archived-source bootstrap')
protocol=json.loads((FROZEN/'out/attitude_learning/research_selection/full_loop/protocol.json').read_text())
for name,digest in protocol['source_hashes'].items():
    path=FROZEN/name
    if path.is_symlink() or hashlib.sha256(path.read_bytes()).hexdigest()!=digest:
        raise RuntimeError('Archived source/data no longer matches: '+name)
sys.path.insert(0,str(FROZEN/'src/tvc_control'))
sys.path.insert(0,str(FROZEN/'tools/analysis'))
import disturbance_attitude_model as api
base=api.base


def static_context():
    """Archived settings/calibration only; no U139 response read for tuning."""
    p=base.load_vehicle_params(str(base.RUN/'settings/vehicle.yaml'))
    vehicle=base.load(base.RUN/'settings/vehicle.yaml')
    return dict(p=p,vehicle=vehicle)


def production_guard():
    paths=[]
    for folder in ('src','ground_station','config','docker'):
        for path in (ROOT/folder).rglob('*'):
            if path.is_file() and path.suffix in ('.py','.yaml','.yml','.params','.js','.html','.css'):
                if path.is_symlink() or any(p.is_symlink() or (hasattr(p,'is_junction') and p.is_junction()) for p in path.parents if p!=ROOT):
                    raise ValueError(path)
                paths.append(path)
    return {str(p.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}
