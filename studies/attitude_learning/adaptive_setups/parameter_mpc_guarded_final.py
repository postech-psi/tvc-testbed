"""Transitive source/output guard around the frozen parameter/MPC final runner.

Added before final evaluation, without changing numerical code or selection.
No development/final data is used to tune a method in this wrapper.
"""
from __future__ import annotations

import argparse
import importlib
import os
from pathlib import Path
import sys

from . import parameter_mpc_study as study


def verify_sources(sources):
    for relative, expected in sources.items():
        if study.sha(study.ROOT / relative) != expected:
            raise AssertionError(f'Locked source/input changed: {relative}')


def merge_expected(destination, expected):
    """Never replace an earlier expected digest with a new observed digest."""
    for relative, digest in expected.items():
        key = relative.replace('\\', '/')
        if key in destination and destination[key] != digest:
            raise AssertionError(f'Conflicting frozen digests: {key}')
        destination[key] = digest


def add_current(destination, path):
    path = Path(path).resolve()
    if not path.is_relative_to(study.ROOT):
        raise ValueError(f'Source is outside repository: {path}')
    key = path.relative_to(study.ROOT).as_posix()
    merge_expected(destination, {key: study.sha(path)})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workers', type=int, default=2)
    args = parser.parse_args()
    if not 1 <= args.workers <= 4:
        raise ValueError('Use one to four workers')
    for name in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
        os.environ[name] = '1'

    lock_path = study.OUT / 'transitive_final_lock.json'
    final_receipt = study.OUT / 'receipt.json'
    metrics_path = study.OUT / 'final/metrics.csv'
    if lock_path.exists() or final_receipt.exists() or metrics_path.exists():
        raise FileExistsError('Final evaluation already started; preserve its evidence')

    protocol_path = study.OUT / 'protocol.json'
    selection_path = study.OUT / 'selection.json'
    development_metrics = study.OUT / 'development/metrics.csv'
    protocol = study.read(protocol_path)
    selection = study.read(selection_path)
    study.check(protocol)
    if study.sha(protocol_path) != selection['protocol_sha256']:
        raise AssertionError('Selection is not bound to this protocol')
    if study.sha(development_metrics) != selection['metrics_sha256']:
        raise AssertionError('Development metrics differ from selected evidence')

    sources = {}
    merge_expected(sources, protocol['protected_sha256'])
    merge_expected(sources, protocol['source_sha256'])

    # Resolve lazy controller imports before recording transitive Python files.
    # None of these imports runs a trial, starts hardware or retunes a method.
    study.setups.context()
    for module_name in ('studies.attitude_learning.adaptive_setups.controllers',
                        'studies.attitude_learning.adaptive_setups.mpc'):
        importlib.import_module(module_name)
    for module in tuple(sys.modules.values()):
        filename = getattr(module, '__file__', None)
        if not filename:
            continue
        path = Path(filename).resolve()
        if path.suffix == '.py' and path.is_relative_to(study.ROOT):
            add_current(sources, path)
    for path in (Path(__file__), protocol_path, selection_path, development_metrics):
        add_current(sources, path)
    verify_sources(sources)

    study.dump(lock_path, dict(
        status='Locked before final outcomes; provenance extension only.',
        protocol_sha256=study.sha(protocol_path),
        selection_sha256=study.sha(selection_path),
        development_metrics_sha256=study.sha(development_metrics),
        source_sha256=sources))

    study.final(protocol, args.workers)
    verify_sources(sources)
    receipt = study.read(final_receipt)
    if (receipt['protocol_sha256'] != study.sha(protocol_path)
            or receipt['selection_sha256'] != study.sha(selection_path)):
        raise AssertionError('Final receipt is not bound to frozen protocol/selection')
    traces = sorted((study.OUT / 'final/traces').glob('*.csv'))
    expected = len(protocol['final']) * len(selection['candidates'])
    if len(traces) != expected or receipt['final_branches'] != expected:
        raise AssertionError('Final trace/receipt count differs from frozen protocol')
    outputs = {path.relative_to(study.OUT).as_posix(): study.sha(path)
               for path in traces + [metrics_path, final_receipt]}
    study.dump(study.OUT / 'transitive_final_receipt.json', dict(
        source_lock_sha256=study.sha(lock_path),
        transitive_sources_unchanged=True,
        source_count=len(sources),
        final_branches=expected,
        final_receipt_sha256=study.sha(final_receipt),
        metrics_sha256=study.sha(metrics_path),
        output_sha256=outputs,
        hardware_commands=False))
    print(study.OUT / 'transitive_final_receipt.json', flush=True)


if __name__ == '__main__':
    main()
