"""Inventory archived test media and create timestamped video contact sheets.

python tools/analysis/video_catalog.py
Requires PyAV and Pillow. Output is derived evidence, not an automatic flight classifier.
"""
import argparse
from datetime import datetime, timedelta, timezone
import hashlib
import json
import math
from pathlib import Path
import re

import av
from PIL import Image, ImageDraw, ImageOps

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'logs/video/20261011'
OUTPUT = ROOT / 'out/video_audit'
DETAILS = {
    '040245478': [12,13,14,15,16,17,32,33,34],
    '034118235': [2,3,4,5,6,7,8,9,10],
    '042515772': [27,28,29,30,31,32,33,34,35],
}


def library_path(name):
    """Name every source/output and refuse links, including parent junctions."""
    path = ROOT / name
    if not path.resolve().is_relative_to(ROOT.resolve()):
        raise ValueError(f'Outside repository: {name}')
    for part in (path, *path.parents):
        if part == ROOT.parent:
            break
        if part.is_symlink() or part.is_junction():
            raise ValueError(f'Linked path: {name}')
    return path


def library_json(name, default):
    path = library_path(name)
    return json.loads(path.read_text(encoding='utf-8')) if path.is_file() else default


def source_videos():
    """Inventory originals independently of the old six-video presentation list."""
    folder = library_path('logs/video')
    if not folder.exists():
        return []
    pending, found = [folder], []
    while pending:
        for path in sorted(pending.pop().iterdir()):
            if path.is_symlink() or path.is_junction():
                continue
            if path.is_dir():
                pending.append(path)
            elif path.is_file() and path.suffix.lower() in {'.mp4', '.mov', '.webm', '.m4v', '.avi', '.mkv'}:
                found.append(path)
    return sorted(found)


def existing_media(name):
    if not name:
        return None
    name = name.lstrip('/')
    try:
        return name if library_path(name).is_file() else None
    except ValueError:
        return None


def build_library():
    """All received experiment clips; only explicitly reviewed setup is omitted.

    Dates come from matched flight records, never MP4 export/forwarding clocks.
    Each request inventories disk so a newly acquired clip cannot disappear merely
    because nobody has added it to a presentation or matched its log yet.
    """
    metadata = {}
    for rows in (
        library_json('docs/vehicle/data_catalog/media.json', []),
        library_json('docs/vehicle/data_catalog/video_session_20261104.json', {}).get('videos', []),
        library_json('out/session_video_20261106/media.json', {}).get('records', []),
    ):
        for row in rows:
            if row.get('path'):
                key = row['path'].replace('\\', '/')
                metadata[key] = dict(metadata.get(key, {}), **row)
    # The review is the owner of exclusion decisions; a generated catalogue can
    # predate its latest edit. Never exclude a real trial just for being short.
    review = library_json('docs/vehicle/data_catalog/video_contact_review_20261104.json', {})
    decisions = {f"logs/video/{folder}/{r['video']}": r
                 for group, folder in (('new_videos', '20261103_04'), ('old_videos', '20261011'))
                 for r in review.get(group, [])}
    copies = library_json('out/session_video_20261104/browser_media.json', {}).get('records', {})
    sync = library_json('docs/vehicle/data_catalog/video_sync_20261106.json', {})
    matches = {r['video_id']: r for r in sync.get('records', [])}
    selected = library_json('docs/vehicle/data_catalog/session_highlights_20261104.json', {}).get('presentation_selection', [])
    replay_paths = {f"logs/video/{'20261011' if r['video'].startswith('KakaoTalk_20261011_') else '20261103_04'}/{r['video']}" for r in selected}
    run_dates = {}
    # The retained UTC acquisition record is also usable if generated plots were
    # removed. KST conversion matters for the tests either side of midnight.
    for row in library_json('docs/vehicle/data_catalog/flight_session_20261104.json', {}).get('sources', []):
        if row.get('utc') is not None:
            run_dates[row['id']] = datetime.fromtimestamp(row['utc'], timezone(timedelta(hours=9))).date().isoformat()
    for row in library_json('out/todays_tests_20261104/summary.json', {}).get('sources', []):
        times = [r['approximate_start_kst'] for r in row.get('intervals', []) if r.get('approximate_start_kst')]
        if times:
            run_dates[row['id']] = min(times)[:10]
    records, excluded = [], 0
    for path in source_videos():
        relative = path.relative_to(ROOT).as_posix()
        meta = dict(metadata.get(relative, {}))
        meta.update(decisions.get(relative, {}))
        if meta.get('include_in_review') is False:
            excluded += 1
            continue
        duration = meta.get('duration_s')
        note = meta.get('note', '')
        if duration is None:
            try:
                with av.open(str(path)) as container:
                    stream = container.streams.video[0]
                    duration = float(stream.duration * stream.time_base) if stream.duration else container.duration / av.time_base
            except (av.error.FFmpegError, IndexError, TypeError):
                note = '영상 정보를 읽지 못했습니다. 원본 파일을 확인해 주세요.'
        match = matches.get(path.stem, {}) if relative.startswith('logs/video/20261106/') else {}
        run = match.get('run_id') or meta.get('run')
        if meta.get('ulog_id'):
            run = f"U{meta['ulog_id']}"
        if run == 'setup':
            run = None
        date = run_dates.get(meta.get('ulog_id'))
        basis = '연결된 비행 기록의 한국 시각(KST) 기준'
        if not date and relative.startswith('logs/video/20261011/') and meta.get('path'):
            date, basis = '2026-10-11', '10월 11일 실험 보관 기록 기준'
        if not date and match:
            date, basis = sync.get('date', '')[:10] or None, '검토된 영상–비행 연결 기록의 실험 날짜(KST) 기준'
        label = date or ('2026-11-03–04 · 날짜 미확정' if '/20261103_04/' in relative else '날짜 미확정')
        if not date:
            basis = '실험 날짜 미확인. 파일 생성·내보내기 시각으로 날짜를 추정하지 않습니다.'
        playback = existing_media(copies.get(relative, {}).get('playback_path')) or existing_media(meta.get('playback_url')) or relative
        ident = hashlib.sha256(relative.encode('utf-8')).hexdigest()[:16]
        poster = existing_media(meta.get('poster_url')) or existing_media(f'out/video_library/posters/{ident}.jpg')
        if not poster and relative.startswith('logs/video/20261011/'):
            code = meta.get('code') or path.stem.rsplit('_', 1)[-1]
            poster = existing_media(f'out/visual_review_20261028/assets/{code}.jpg')
        poster = poster or existing_media(meta.get('overview')) or existing_media(meta.get('contact_sheet'))
        detail = None
        if match and run:
            detail = f'/out/visual_review_20261028/index.html?flight={run}#nov6-review'
        elif relative in replay_paths and run:
            detail = f'/out/visual_review_20261028/index.html?run={run}#explore'
        alignment = match or meta
        offset = alignment.get('offset_s')
        uncertainty = alignment.get('uncertainty_s', alignment.get('working_tolerance_s', alignment.get('tolerance_s')))
        synchronized = None
        if (run and re.fullmatch(r'(?:R\d+b?|U\d+)', run)
                and isinstance(offset, (int, float)) and math.isfinite(offset)):
            synchronized = dict(offset_s=offset,
                uncertainty_s=uncertainty if isinstance(uncertainty, (int, float)) and math.isfinite(uncertainty) else None,
                status=alignment.get('status', ''), trace_path=f'out/video_library/traces/{run}.json')
        records.append(dict(id=ident, name=path.name,
            source_path=relative, playback_path=playback, poster_path=poster, duration_s=duration,
            date=date, date_label=label, date_basis=basis, run=run,
            status=match.get('status') or meta.get('status', '실험 회차 미확인'), note=note,
            synchronization_url=detail, sync=synchronized))
    records.sort(key=lambda r: (r['date'] or '', r['name']), reverse=True)
    return dict(records=records, total=len(records), excluded_count=excluded)


def prepare_library():
    """Reuse browser copies and prepare missing full-duration media/posters."""
    from session_video_20261104 import browser_media, sha
    library = build_library()
    missing = []
    for row in library['records']:
        if row['playback_path'] == row['source_path']:
            source = library_path(row['source_path'])
            missing.append(dict(path=row['source_path'], video=row['name'], era=f"Archive_{row['id']}", sha256=sha(source)))
    if missing:
        browser_media(missing)
    folder = library_path('out/video_library/posters')
    folder.mkdir(parents=True, exist_ok=True)
    for row in library['records']:
        # One actual frame is easier to recognize than a tiny multi-frame sheet.
        dest = library_path(f"out/video_library/posters/{row['id']}.jpg")
        if dest.exists():
            continue
        with av.open(str(library_path(row['source_path']))) as container:
            target = min(3., (row['duration_s'] or 0) / 2)
            container.seek(int(target * av.time_base), backward=True)
            for frame in container.decode(video=0):
                if float(frame.pts * frame.time_base) >= target:
                    break
            rotation = int(getattr(frame, 'rotation', 0))
            picture = frame.to_image()
            if rotation:
                picture = picture.rotate(rotation, expand=True)
            ImageOps.contain(picture, (360, 240)).save(dest, quality=85)
    library = build_library()
    from video_trace import prepare_traces
    prepare_traces(library['records'])
    library_path('out/video_library/catalog.json').write_text(json.dumps(library, ensure_ascii=False, indent=2)+'\n', encoding='utf-8', newline='\n')
    print(f"Prepared {library['total']} experiment videos; {library['excluded_count']} reviewed setup fragments omitted.")


def main():
    from archive_audit import walk, sha
    if OUTPUT.is_symlink() or OUTPUT.is_junction():
        raise ValueError('linked output')
    OUTPUT.mkdir(parents=True, exist_ok=True)
    results = []
    for p in walk(SOURCE):
        if p.suffix.lower() not in ('.mp4', '.jpg'):
            continue
        row = dict(path=p.relative_to(ROOT).as_posix(), bytes=p.stat().st_size, sha256=sha(p))
        if p.suffix.lower() == '.mp4':
            with av.open(str(p)) as container:
                stream = container.streams.video[0]
                duration = float(stream.duration * stream.time_base) if stream.duration else float(container.duration / av.time_base)
                row.update(duration_s=duration, width=stream.width, height=stream.height,
                           fps=float(stream.average_rate), creation_time=container.metadata.get('creation_time',''))
                sheet = Image.new('RGB', (960, 1000), 'white')
                draw = ImageDraw.Draw(sheet)
                draw.text((8, 5), p.name, fill='black')
                sampled = []
                for i in range(12):
                    target = duration * (i + .25) / 12
                    container.seek(int(target / stream.time_base), stream=stream)
                    frame = None
                    for candidate in container.decode(stream):
                        frame = candidate
                        if float(frame.pts * stream.time_base) >= target:
                            break
                    if frame is None:
                        continue
                    actual = float(frame.pts * stream.time_base)
                    sampled.append(actual)
                    thumbnail = ImageOps.contain(frame.to_image(), (310, 210))
                    x, y = (i % 3) * 320, 30 + (i // 3) * 240
                    sheet.paste(thumbnail, (x, y))
                    draw.text((x+4, y+212), f'{actual:.2f} s', fill='black')
                dest = OUTPUT / (p.stem + '.jpg')
                if dest.is_symlink():
                    raise ValueError('linked output')
                sheet.save(dest, quality=85)
                row.update(contact_sheet=dest.relative_to(ROOT).as_posix(), sampled_pts_s=sampled)
                code = p.stem.rsplit('_',1)[-1]
                if code in DETAILS:
                    detail = Image.new('RGB',(1200,1680),'white')
                    draw = ImageDraw.Draw(detail)
                    for i,target in enumerate(DETAILS[code]):
                        container.seek(int(target/stream.time_base),stream=stream)
                        for frame in container.decode(stream):
                            if float(frame.pts*stream.time_base)>=target:
                                break
                        thumbnail = ImageOps.contain(frame.to_image(),(395,525))
                        x,y=i%3*400,i//3*560
                        detail.paste(thumbnail,(x,y))
                        draw.text((x,y+530),f'{float(frame.pts*stream.time_base):.3f} s',fill='black')
                    dest=OUTPUT/('detail_'+code+'.jpg')
                    if dest.is_symlink():
                        raise ValueError('linked output')
                    detail.save(dest,quality=92)
        results.append(row)
    dest = ROOT / 'docs/vehicle/data_catalog/media.json'
    if dest.is_symlink():
        raise ValueError('linked output')
    dest.write_text(json.dumps(results, indent=2)+'\n', encoding='utf-8', newline='\n')
    print(json.dumps([{k:v for k,v in r.items() if k not in ['sampled_pts_s','sha256']} for r in results], indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', nargs='?', choices=['audit', 'library'], default='audit')
    args = parser.parse_args()
    (prepare_library if args.action == 'library' else main)()
