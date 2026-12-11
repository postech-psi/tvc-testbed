"""Historical replay must not inherit later runtime gates or write source copies."""
import io
from pathlib import Path
import pickle
import sys
from unittest.mock import MagicMock, patch

import pytest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/analysis'))
sys.path.insert(0, str(ROOT / 'src/tvc_control'))
import historical_control as history


pytestmark = pytest.mark.skipif(
    not all(path.is_file() for path in (history.BASE_MANIFEST, history.BASE_PAYLOAD, history.FINAL / 'payload.tgz',
                                        history.FINAL / 'manifest.json', history.FIELD / 'payload.tgz',
                                        history.FIELD / 'manifest.json')),
    reason='Ignored historical deployment artifacts are absent')


def test_control_modules_are_isolated_and_preserve_the_flown_timed_disarm():
    from tvc_control.control import flight as current
    with patch.object(Path, 'write_bytes', side_effect=AssertionError('No archive extraction')):
        modules, provenance = history.historical_modules('u139')
        older, older_provenance = history.historical_modules('u135')
    assert modules['flight'].FlightController is not current.FlightController
    assert modules['flight'].PositionHold is modules['position'].PositionHold
    assert modules['flight'].TvcController.__module__.startswith('_tvc_history_u139_control.')
    assert modules['position'].PositionHoldSettings().reference_s == 10.
    assert provenance['position.py']['sha256'] == '4e3b3e9f2563685a0535b6d7424b8be6fa9ad8517ac2032ef54041d453bda2b4'
    assert older_provenance['sequence.py']['sha256'] == '6c83ef3d5d9f3a9474e5993bf2b3ba281835f99ed7a638ae14ddce930ab9b616'
    assert older['position'].PositionHold is not modules['position'].PositionHold
    for runtime in (modules, older):
        profile = runtime['sequence'].FlightProfile(vertical='stick', spool_s=0.)
        assert profile.stick_stop_s == 3.
        sequence = runtime['sequence'].FlightSequence(profile, 12., 5., 20.)
        sequence.update(.01, True, 0.)
        for _ in range(200):
            sequence.update(.01, True, .6)
        for _ in range(301):
            result = sequence.update(.01, True, 0.)
        assert result.finished, 'historical low-stick behavior must not use the new runtime law'


def test_changed_archived_dependency_fails_even_after_modules_were_cached():
    history.historical_modules('u139')
    original = history.manifest

    def changed(path):
        hashes = original(path)
        if path == history.BASE_MANIFEST:
            hashes[history.PREFIX + 'altitude.py'] = '0' * 64
        return hashes

    with patch.object(history, 'manifest', changed), pytest.raises(ValueError, match='Archived source mismatch: .*altitude.py'):
        history.historical_modules('u139')


def test_archive_link_member_is_rejected_without_extracting_or_running_it():
    archive = MagicMock()
    archive.__enter__.return_value = archive
    archive.getmember.return_value.isfile.return_value = False
    with patch.object(history.tarfile, 'open', return_value=archive), pytest.raises(ValueError, match='Not a regular archived source'):
        history.archived_sources(history.FINAL, ('flight.py',))
    archive.extractfile.assert_not_called()


def test_existing_pickle_module_names_are_mapped_to_historical_laws():
    from tvc_control.control.sequence import FlightProfile
    current = FlightProfile(vertical='stick')
    current.stick_stop_s = 3.  # The attribute stored in an earlier production cache.
    cached = pickle.dumps(current, protocol=pickle.HIGHEST_PROTOCOL)
    restored = history.load_snapshot_pickle(io.BytesIO(cached), 'u139')
    modules, _ = history.historical_modules('u139')
    assert type(restored) is modules['sequence'].FlightProfile
    assert restored.stick_stop_s == 3.
