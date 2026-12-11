"""Additional transitive-source/cache guard around the frozen ILC runner.

Added before any final trials following independent review. It does not change
the frozen protocol, development selection or numerical controller/learner.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import sys

from . import ilc_study as study


def verify_sources(sources):
    for path, expected in sources.items():
        if study.sha(study.ROOT/path) != expected:
            raise AssertionError(f'Locked source/input changed: {path}')


def cache_hashes():
    result = {}
    for path in study.OUT.glob('nominal/*/*/model.npz'):
        receipt = study.read(path.with_name('receipt.json'))
        actual = study.sha(path)
        if receipt['model_sha256'] != actual:
            raise AssertionError(f'Nominal cache differs from its generation receipt: {path}')
        result[str(path.relative_to(study.ROOT)).replace('\\', '/')] = actual
    return result


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--workers', type=int, default=2)
    args = parser.parse_args()
    if not 1 <= args.workers <= 4:
        raise ValueError('Use one to four workers')
    lock_path = study.OUT/'transitive_final_lock.json'
    if lock_path.exists() or (study.OUT/'final_receipt.json').exists():
        raise FileExistsError('Guarded final already started; do not overwrite frozen evidence')
    protocol = study.read(study.OUT/'protocol.json')
    sources = dict(protocol['source_sha256'])
    earlier_lock = study.ROOT/'out/attitude_learning/flight_domain/refinement/source_lock.json'
    earlier = study.read(earlier_lock)['sha256']
    verify_sources(earlier)
    sources.update(earlier)
    # Resolve the shared run context before enumerating imported modules.
    study.setups.context()
    for module in tuple(sys.modules.values()):
        source = getattr(module, '__file__', None)
        if not source:
            continue
        path = Path(source).resolve()
        if path.suffix == '.py' and path.is_relative_to(study.ROOT):
            sources[str(path.relative_to(study.ROOT)).replace('\\', '/')] = study.sha(path)
    for path in (Path(__file__), study.OUT/'protocol.json', study.OUT/'selection.json', earlier_lock):
        sources[str(path.relative_to(study.ROOT)).replace('\\', '/')] = study.sha(path)
    existing_caches = cache_hashes()
    sources.update(existing_caches)
    verify_sources(sources)
    study.dump(lock_path, dict(status='Written before any final query; independent-review provenance extension only.',
                               source_sha256=sources, preexisting_nominal_caches=existing_caches))
    study.final(args.workers)
    verify_sources(sources)
    all_caches = cache_hashes()
    study.dump(study.OUT/'transitive_final_receipt.json', dict(
        source_lock_sha256=study.sha(lock_path), transitive_sources_unchanged=True,
        source_count=len(sources), nominal_caches_verified=all_caches,
        final_receipt_sha256=study.sha(study.OUT/'final_receipt.json'),
        metrics_sha256=study.sha(study.OUT/'metrics.csv')))


if __name__ == '__main__':
    main()
