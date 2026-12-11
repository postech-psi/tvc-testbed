"""The video library must cover trials independently of presentation highlights."""
import json
import os
from pathlib import Path
import sys

import pytest


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools/analysis'))
import video_catalog as module


def write_json(root, relative, value):
    path = root / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value), encoding='utf-8', newline='\n')


def touch_media(root, relative):
    path = root / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b'fixture media; metadata supplied separately')
    return path


@pytest.fixture
def archive(tmp_path, monkeypatch):
    monkeypatch.setattr(module, 'ROOT', tmp_path)
    paths = {
        'short_trial': 'logs/video/20261011/KakaoTalk_20261011_034118235.mp4',
        'nov3': 'logs/video/20261103_04/IMG_3855.MP4',
        'nov4': 'logs/video/20261103_04/IMG_3860.MP4',
        'setup': 'logs/video/20261103_04/IMG_3857.MP4',
        'unassigned': 'logs/video/20261103_04/unassigned.MP4',
        'nov6': 'logs/video/20261106/KakaoTalk_20261106_134749195.mp4',
    }
    for relative in paths.values():
        touch_media(tmp_path, relative)
    videos = [
        dict(path=paths['short_trial'], video=Path(paths['short_trial']).name,
             run='R6', duration_s=13.36, era='October',
             status='Provisional alignment'),
        dict(path=paths['nov3'], video='IMG_3855.MP4', run='U109',
             ulog_id=109, duration_s=36.5, era='November',
             creation_time='2026-11-03T17:00:05.000000Z'),
        dict(path=paths['nov4'], video='IMG_3860.MP4', run='U114',
             ulog_id=114, duration_s=89.3, era='November',
             creation_time='2026-10-01T12:00:00.000000Z'),
        dict(path=paths['setup'], video='IMG_3857.MP4', run='setup',
             ulog_id=None, duration_s=.233333, era='November',
             include_in_review=True, status='setup_clip_unassigned',
             review_exclusion_reason='Reviewed seven-frame preparation fragment.'),
        dict(path=paths['unassigned'], video='unassigned.MP4', run=None,
             ulog_id=None, duration_s=2., era='November',
             creation_time='2026-11-03T17:00:00.000000Z'),
    ]
    write_json(tmp_path, 'docs/vehicle/data_catalog/video_session_20261104.json',
               dict(videos=videos))
    # The reviewed owner can be newer than the generated media catalogue.
    write_json(tmp_path, 'docs/vehicle/data_catalog/video_contact_review_20261104.json',
               dict(new_videos=[
                   dict(video='IMG_3857.MP4', include_in_review=False,
                        status='setup_clip_unassigned'),
                   dict(video='IMG_3855.MP4', ulog_id=109, status='event_supported'),
               ], old_videos=[]))
    # This older shortlist must not hide other meaningful experiments.
    write_json(tmp_path, 'docs/vehicle/data_catalog/session_highlights_20261104.json',
               dict(presentation_selection=[dict(video='IMG_3855.MP4', run='U109')]))
    write_json(tmp_path, 'out/todays_tests_20261104/summary.json', dict(sources=[
        dict(id=109, intervals=[dict(approximate_start_kst='2026-11-03T23:10:07+09:00')]),
        dict(id=114, intervals=[dict(approximate_start_kst='2026-11-04T00:27:20+09:00')]),
    ]))
    browser = 'out/session_video_20261104/browser_media/November_IMG_3855.webm'
    touch_media(tmp_path, browser)
    write_json(tmp_path, 'out/session_video_20261104/browser_media.json', dict(records={
        paths['nov3']: dict(playback_path=browser),
        paths['nov4']: dict(playback_path='out/missing.webm'),
    }))
    nov6_browser = 'out/session_video_20261106/browser_media/daylight.webm'
    touch_media(tmp_path, nov6_browser)
    write_json(tmp_path, 'out/session_video_20261106/media.json', dict(records=[
        dict(id=Path(paths['nov6']).stem, name=Path(paths['nov6']).name,
             path=paths['nov6'], duration_s=26.74,
             playback_url='/' + nov6_browser,
             poster_url='/out/session_video_20261106/daylight.jpg'),
    ]))
    write_json(tmp_path, 'docs/vehicle/data_catalog/video_sync_20261106.json',
               dict(date='2026-11-06', records=[
                   dict(video_id=Path(paths['nov6']).stem, run_id='U125',
                        status='reviewed_multi_event_match', offset_s=-.54),
               ]))
    return tmp_path, paths


def by_path(library):
    return {row['source_path']: row for row in library['records']}


def test_all_trials_survive_highlight_selection_but_reviewed_setup_is_omitted(archive):
    _, paths = archive
    result = module.build_library()
    rows = by_path(result)
    assert set(rows) == set(paths.values()) - {paths['setup']}
    assert result['total'] == len(rows)
    assert result['excluded_count'] == 1
    # A meaningful short trial and an unassigned clip are not setup fragments.
    assert rows[paths['short_trial']]['duration_s'] == pytest.approx(13.36)
    assert rows[paths['unassigned']]['duration_s'] == pytest.approx(2.)


def test_dates_follow_matched_experiments_not_camera_export_metadata(archive):
    _, paths = archive
    rows = by_path(module.build_library())
    assert rows[paths['nov3']]['date'] == '2026-11-03'
    assert rows[paths['nov4']]['date'] == '2026-11-04'
    assert rows[paths['unassigned']]['date'] is None
    assert rows[paths['nov6']]['date'] == '2026-11-06'
    assert rows[paths['nov6']]['run'] == 'U125'


def test_existing_browser_copies_are_used_and_missing_copies_fall_back(archive):
    root, paths = archive
    rows = by_path(module.build_library())
    for key in ['nov3', 'nov6']:
        playback = rows[paths[key]]['playback_path']
        assert playback.endswith('.webm')
        assert (root / playback.lstrip('/')).is_file()
    assert rows[paths['nov4']]['playback_path'].lstrip('/') == paths['nov4']


def test_new_uncatalogued_original_is_discoverable(archive):
    root, _ = archive
    relative = 'logs/video/20261107/new_trial.mp4'
    touch_media(root, relative)
    rows = by_path(module.build_library())
    assert relative in rows
    assert rows[relative]['playback_path'].lstrip('/') == relative


@pytest.mark.parametrize('original_key', ['setup', 'nov3', 'nov6'])
def test_repeated_camera_filename_does_not_inherit_another_sessions_review(archive, original_key):
    root, paths = archive
    relative = 'logs/video/20261108/' + Path(paths[original_key]).name
    touch_media(root, relative)
    result = module.build_library()
    rows = by_path(result)
    # Camera filenames can repeat; only the original reviewed source is excluded
    # or linked to its log. A new session requires its own identity and date.
    assert relative in rows
    assert paths['setup'] not in rows
    assert result['excluded_count'] == 1
    assert rows[relative]['run'] is None
    assert rows[relative]['date'] is None
    assert rows[relative]['synchronization_url'] is None
    assert rows[relative]['sync'] is None
    assert rows[relative]['playback_path'].lstrip('/') == relative
    assert len({row['id'] for row in result['records']}) == result['total']
    if original_key != 'setup':
        assert rows[relative]['id'] != rows[paths[original_key]]['id']


def test_library_skips_linked_files_and_directories(archive, tmp_path):
    root, paths = archive
    outside = tmp_path.parent / (tmp_path.name + '_outside')
    outside.mkdir()
    (outside / 'external.mp4').write_bytes(b'external original')
    file_link = root / 'logs/video/linked.mp4'
    directory_link = root / 'logs/video/linked_directory'
    try:
        file_link.symlink_to(outside / 'external.mp4')
        directory_link.symlink_to(outside, target_is_directory=True)
    except OSError as error:
        pytest.skip(f'This host cannot create test symlinks: {error}')
    rows = by_path(module.build_library())
    assert set(rows) == set(paths.values()) - {paths['setup']}
    assert (outside / 'external.mp4').read_bytes() == b'external original'


def test_local_archive_matches_all_reviewable_originals():
    root = Path(__file__).resolve().parents[1]
    source = root / 'logs/video'
    if not source.is_dir():
        pytest.skip('The local experimental media archive is not distributed in Git.')
    originals = set()
    for folder, directories, filenames in os.walk(source, followlinks=False):
        directories[:] = [name for name in directories
                          if not (Path(folder) / name).is_symlink()
                          and not os.path.isjunction(Path(folder) / name)]
        for name in filenames:
            path = Path(folder) / name
            if path.suffix.lower() in {'.mp4', '.mov', '.webm', '.m4v', '.avi', '.mkv'} \
                    and not path.is_symlink() and not os.path.isjunction(path):
                originals.add(path.relative_to(root).as_posix())
    catalogue = root / 'docs/vehicle/data_catalog/video_session_20261104.json'
    if not catalogue.is_file():
        pytest.skip('Reviewed media metadata is unavailable.')
    records = json.loads(catalogue.read_text(encoding='utf-8'))['videos']
    excluded = {row['path'] for row in records if row.get('include_in_review') is False}
    result = module.build_library()
    assert set(by_path(result)) == originals - excluded
    assert result['total'] == len(originals - excluded)


def test_two_cameras_share_run_trace_but_keep_their_own_clock(archive):
    root, paths = archive
    catalogue = root / 'docs/vehicle/data_catalog/video_session_20261104.json'
    data = json.loads(catalogue.read_text(encoding='utf-8'))
    original = data['videos'][0]
    original.update(offset_s=-2.5, working_tolerance_s=.4)
    other = dict(original, path='logs/video/20261011/another_camera.mp4',
                 video='another_camera.mp4', offset_s=7.25, working_tolerance_s=.8)
    data['videos'].append(other)
    touch_media(root, other['path'])
    write_json(root, catalogue.relative_to(root), data)
    rows = by_path(module.build_library())
    first, second = rows[paths['short_trial']]['sync'], rows[other['path']]['sync']
    assert first['trace_path'] == second['trace_path'] == 'out/video_library/traces/R6.json'
    assert first['offset_s'] == -2.5
    assert second['offset_s'] == 7.25
    assert first['uncertainty_s'] == .4
    assert second['uncertainty_s'] == .8
    # The same source event at ARM +10 s is at different camera positions.
    assert 10 - first['offset_s'] == 12.5
    assert 10 - second['offset_s'] == 2.75


def test_unmatched_video_does_not_get_an_invented_clock(archive):
    _, paths = archive
    rows = by_path(module.build_library())
    assert rows[paths['unassigned']]['sync'] is None
    assert rows[paths['nov6']]['sync']['offset_s'] == -.54
    assert rows[paths['nov6']]['sync']['trace_path'] == 'out/video_library/traces/U125.json'
