"""Read-only proof of retained content for the 2026-10-15 cleanup.

Checks retained hashes, the old partial-file prefixes, and every regular file
inside the retained handoff tarball without extracting it. Deletes nothing.
"""
import hashlib
import json
import tarfile
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def local(name):
    p = ROOT / name
    if not p.resolve().is_relative_to(ROOT):
        raise ValueError(f'outside repository: {name}')
    for part in [p, *p.parents]:
        if part == ROOT.parent:
            break
        if part.is_symlink() or part.is_junction():
            raise ValueError(f'linked path: {name}')
    return p


def digest(stream):
    h = hashlib.sha256()
    for block in iter(lambda: stream.read(1024 * 1024), b''):
        h.update(block)
    return h.hexdigest()


def main():
    ledger = json.loads(local('docs/vehicle/data_catalog/cleanup_20261015.json').read_text())
    results, groups = [], defaultdict(lambda: dict(files=0, bytes=0))
    for a in ledger['actions']:
        action = a['action']
        if action == 'replace_incomplete_prefix':
            p = local(a['path'])
            with p.open('rb') as f:
                prefix_ok = hashlib.sha256(f.read(a['old_bytes'])).hexdigest() == a['old_sha256']
            with p.open('rb') as f:
                ok = digest(f) == a['new_sha256'] and prefix_ok and p.stat().st_size == a['new_bytes']
            key, change = 'completed_partial_files', a['old_bytes'] - a['new_bytes']
        elif action == 'remove_exact_duplicate':
            p = local(a['retained'])
            with p.open('rb') as f:
                ok = digest(f) == a['sha256'] and p.stat().st_size == a['bytes']
            ok = ok and not local(a['path']).exists()
            key = ('duplicate_compressed_bundle' if a['path'].endswith('.tar.gz') else
                   'duplicate_mcap' if a['path'].endswith('.mcap') else
                   'duplicate_csv' if a['path'].endswith('.csv') else 'duplicate_metadata_console_settings')
            change = a['bytes']
        elif action == 'remove_empty_file':
            ok = a['bytes'] == 0 and not local(a['path']).exists()
            key, change = 'empty_files', 0
        else:
            raise ValueError(f'unknown action: {action}')
        groups[key]['files'] += 1
        groups[key]['bytes'] += change
        results.append(dict(path=a['path'], action=action, passed=bool(ok)))
    members = []
    archive = local('logs/bench/20261010_reframe/20261011_handoff_records.tar.gz')
    with tarfile.open(archive, 'r:gz') as tf:
        for m in tf:
            if m.isdir():
                continue
            if not m.isfile():
                raise ValueError(f'nonregular archive member: {m.name}')
            p = local('logs/pi/' + m.name)
            with tf.extractfile(m) as f, p.open('rb') as g:
                ok = digest(f) == digest(g) and p.stat().st_size == m.size
            members.append(dict(member=m.name, bytes=m.size, passed=ok))
    result = dict(date_kst='2026-10-15', ledger_actions=results, retained_archive_members=members,
                  byte_breakdown=dict(groups), net_bytes_saved=sum(g['bytes'] for g in groups.values()),
                  all_passed=all(r['passed'] for r in results + members))
    local('docs/vehicle/data_catalog/cleanup_verification.json').write_text(
        json.dumps(result, indent=2)+'\n', encoding='utf-8', newline='\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('ledger_actions','retained_archive_members')}, indent=2))
    print(f'Checked {len(results)} actions and {len(members)} archived regular files.')
    if not result['all_passed']:
        raise SystemExit('Retained-content verification failed')


if __name__ == '__main__':
    main()
