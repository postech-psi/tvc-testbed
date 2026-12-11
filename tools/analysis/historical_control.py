"""Load manifest-verified November 6 control laws without changing runtime imports.

Archive members stay in memory. No extraction, current-settings compatibility
shim, or write to previously published analysis output is involved.
"""
import hashlib
import importlib
import importlib.abc
import importlib.util
import json
from pathlib import Path
import pickle
import sys
import tarfile
import types


ROOT = Path(__file__).resolve().parents[2]
PREFIX = 'src/tvc_control/tvc_control/control/'
BENCH = ROOT / 'logs/bench'
BASE_MANIFEST = BENCH / '20261106_runtime_controls/controls_pi_manifest.json'
BASE_PAYLOAD = ROOT / 'out/navigation_flight_20261106/controls_pi_payload.tar.gz'
FINAL = BENCH / '20261106_gps_pi_final'
FIELD = BENCH / '20261106_gps_hold_field_update'
DEPENDENCIES = ('controller.py', 'attitude.py', 'experimental.py', 'altitude.py',
                'allocation.py', 'params.py', 'mathx.py', 'pid.py', 'lowpass.py',
                'lateral_response.py', 'types.py', 'effectiveness.py')


def digest(data):
    return hashlib.sha256(data).hexdigest()


def manifest(path):
    value = json.loads(path.read_text(encoding='utf-8'))
    return value.get('files', value)


def archived_sources(folder, names, *, archive_path=None, manifest_path=None):
    """Read only explicitly named regular members, verified before execution."""
    hashes = manifest(manifest_path or folder / 'manifest.json')
    sources, provenance = {}, {}
    archive_path = archive_path or folder / 'payload.tgz'
    with tarfile.open(archive_path) as archive:
        for filename in names:
            if filename not in ('flight.py', 'position.py', 'sequence.py', 'motion.py', *DEPENDENCIES):
                raise ValueError('Unexpected historical source: ' + filename)
            key = PREFIX + filename
            member = archive.getmember(key)
            if not member.isfile():
                raise ValueError('Not a regular archived source: ' + key)
            data = archive.extractfile(member).read()
            expected = hashes[key]
            if isinstance(expected, dict):
                expected = expected['sha256']
            if digest(data) != expected:
                raise ValueError('Archived source mismatch: ' + key)
            sources[filename] = data
            provenance[filename] = dict(sha256=expected, source=str(archive_path.relative_to(ROOT)))
    return sources, provenance


class _MemorySources(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def __init__(self):
        self.sources = {}

    def find_spec(self, fullname, path=None, target=None):
        if fullname in self.sources:
            return importlib.util.spec_from_loader(fullname, self)
        return None

    def create_module(self, spec):
        return None

    def exec_module(self, module):
        data, origin = self.sources[module.__name__]
        module.__file__ = origin
        exec(compile(data, origin, 'exec'), module.__dict__)


_loader = _MemorySources()
_packages = {}


def historical_modules(flight):
    """Return isolated U135/U139 control modules and the bytes' provenance.

    Common dependencies come from the manifest-matching November 6 payload.
    U135's missing original motion module is never exercised:
    its caller must reject records containing an active position test.
    """
    if flight not in ('u135', 'u139'):
        raise ValueError('Unknown historical flight: ' + str(flight))
    sources, provenance = archived_sources(FINAL, ('flight.py', 'position.py', 'sequence.py', 'motion.py'))
    baseline, baseline_provenance = archived_sources(BASE_MANIFEST.parent, DEPENDENCIES,
        archive_path=BASE_PAYLOAD, manifest_path=BASE_MANIFEST)
    sources.update(baseline)
    provenance.update(baseline_provenance)
    if flight == 'u135':
        field_sources, field_provenance = archived_sources(FIELD, ('flight.py', 'position.py'))
        sources.update(field_sources)
        provenance.update(field_provenance)
        sources['sequence.py'] = sources['sequence.py'].replace(
            b'ALTITUDE_TARGETS_M = (0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5)',
            b'ALTITUDE_TARGETS_M = (0.6, 0.7, 0.8, 0.9, 1.0)')
        expected = manifest(BASE_MANIFEST)[PREFIX + 'sequence.py']
        if digest(sources['sequence.py']) != expected:
            raise ValueError('Historical sequence reconstruction does not match manifest')
        provenance['sequence.py'] = dict(sha256=expected,
            source='Archived final sequence with preset-only delta reverted; exact U135 manifest hash')
        provenance['motion.py']['source'] += '; inactive-only fallback, original U135 source not recovered'
    package_name = '_tvc_history_' + flight + '_control'
    signature = tuple((name, digest(data)) for name, data in sorted(sources.items()))
    if package_name in _packages and _packages[package_name] != signature:
        raise ValueError('Historical source changed within this process: ' + flight)
    if package_name not in _packages:
        package = types.ModuleType(package_name)
        package.__path__ = []  # Never fall through to current production modules.
        sys.modules[package_name] = package
        for filename, data in sources.items():
            origin = '<' + package_name + '/' + filename + '>'
            _loader.sources[package_name + '.' + filename[:-3]] = (data, origin)
        if _loader not in sys.meta_path:
            sys.meta_path.insert(0, _loader)
        _packages[package_name] = signature
    modules = {name: importlib.import_module(package_name + '.' + name)
               for name in ('flight', 'position', 'sequence', 'mathx', 'types')}
    return modules, provenance


def is_historical_bounded_attitude(attitude):
    """Check the loaded, manifest-verified class rather than a source filename."""
    cls = type(attitude)
    package, _, module = cls.__module__.rpartition('.')
    return (package in _packages and module == 'experimental' and
            cls is sys.modules[cls.__module__].ExperimentalAttitudeController)


def load_snapshot_pickle(stream, flight='u139'):
    """Read an existing trusted local replay cache using its historical classes.

    Older caches named production modules. Ordinary pickle.load would silently
    apply today's control methods to yesterday's stored controller state.
    """
    modules, _ = historical_modules(flight)
    package = modules['flight'].__package__

    class HistoricalUnpickler(pickle.Unpickler):
        def find_class(self, module, name):
            if module.startswith('tvc_control.control.'):
                module = package + module.removeprefix('tvc_control.control')
            return super().find_class(module, name)

    return HistoricalUnpickler(stream).load()
