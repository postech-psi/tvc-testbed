"""Recover the frozen study in an explicitly named independent source tree.

Only named manifest members are copied; no link traversal or production edits.
This supports rerunning after an unrelated task changed working-tree sources.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import tarfile

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT/'out/attitude_learning/research_selection/full_loop'
DEST = ROOT/'out/attitude_learning/research_selection/isolated_full_loop'
ARCHIVE = ROOT/'logs/bench/20261106_gps_pi_final/payload.tgz'


def sha(data):
    return hashlib.sha256(data).hexdigest()


def checked(path, root):
    if not path.resolve().is_relative_to(root.resolve()):
        raise ValueError(path)
    for part in (path, *path.parents):
        if part == root:
            break
        if part.is_symlink() or (hasattr(part, 'is_junction') and part.is_junction()):
            raise ValueError('Refusing link: '+str(part))
    return path


def write(path, data):
    checked(path, DEST)
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists() and path.read_bytes() != data:
        raise ValueError('Refusing to change existing isolated snapshot: '+str(path))
    path.write_bytes(data)


def main():
    original_path = OUT/'protocol.json'
    original_bytes = original_path.read_bytes()
    protocol = json.loads(original_bytes)
    retained, excluded, recovered = {}, [], {}
    restore = {'src/tvc_control/tvc_control/control/flight.py',
               'src/tvc_control/tvc_control/control/position.py',
               'src/tvc_control/tvc_control/settings/flight.yaml'}
    with tarfile.open(ARCHIVE) as archive:
        for name, expected in protocol['source_hashes'].items():
            # These live UI/ROS modules are not imported by the offline assay.
            # They remain untouched in the working tree and are not claimed
            # unchanged by the isolated receipt.
            if (name.startswith(('ground_station/', 'src/tvc_control/tvc_control/ros/'))
                    or (name.startswith('tools/') and not name.startswith('tools/analysis/'))):
                excluded.append(name)
                continue
            if name in restore:
                member = archive.getmember(name)
                if not member.isfile():
                    raise ValueError('Nonregular archive source: '+name)
                data = archive.extractfile(member).read()
                recovered[name] = str(ARCHIVE.relative_to(ROOT))
            else:
                data = checked(ROOT/name, ROOT).read_bytes()
            if sha(data) != expected:
                raise ValueError('No exact frozen bytes for '+name)
            write(DEST/name, data)
            retained[name] = expected
    # Postprocessor has no controller behavior and was written during the run.
    for name in ('__init__.py', 'compare_full_loop.py'):
        relative = 'studies/attitude_learning/research_selection/'+name
        data = checked(ROOT/relative, ROOT).read_bytes()
        write(DEST/relative, data)
        retained[relative] = sha(data)
    protocol['source_hashes'] = retained
    protocol['isolated_rerun'] = dict(original_protocol_sha256=sha(original_bytes),
        reason='Concurrent external working-tree edits made the original end source guard fail; all branches rerun with exact frozen imported sources',
        recovery_archive_sha256=sha(ARCHIVE.read_bytes()), recovered_sources=recovered,
        excluded_unused_source_modules=excluded,
        methods_cases_parameters_unchanged=True,
        original_working_tree_modified_by_this_recovery=False)
    destination = DEST/'out/attitude_learning/research_selection/full_loop/protocol.json'
    write(destination, (json.dumps(protocol, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode())
    write(DEST/'original_protocol.json', original_bytes)
    write(DEST/'recovery_receipt.json', (json.dumps(protocol['isolated_rerun'], indent=2)+'\n').encode())
    print('Isolated exact-source tree:', DEST)
    print('Frozen dependencies:', len(retained), '; excluded unused modules:', len(excluded))


if __name__ == '__main__':
    main()
