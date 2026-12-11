"""Rebuild the local research catalogue without modifying original records.

Run from any directory: python tools/analysis/archive_audit.py
Requires numpy, PyYAML and pyulog. No hardware access.
"""
import csv
import argparse
import hashlib
import json
import math
import os
import re
from pathlib import Path
import struct
from collections import defaultdict
from datetime import datetime, timezone, timedelta

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
DEST = ROOT / 'docs/vehicle/data_catalog'
MAGIC = b'\x89MCAP0\r\n'


def linked(p):
    return p.is_symlink() or (hasattr(p, 'is_junction') and p.is_junction())


def walk(base):
    if linked(base):
        return
    for folder, dirs, files in os.walk(base, followlinks=False):
        dirs[:] = sorted(d for d in dirs if d not in {'.git', '.venv', '__pycache__', '.pytest_cache', 'node_modules', '.pio'} and not linked(Path(folder) / d))
        for name in sorted(files):
            p = Path(folder) / name
            if not linked(p):
                yield p


def sha(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def rel(p):
    return p.relative_to(ROOT).as_posix()


def preserved_file(path,expected_sha256=None):
    """Check a named original without following links or accepting changed bytes."""
    path=ROOT/Path(str(path).replace('\\','/'))
    if not path.resolve().is_relative_to(ROOT):raise ValueError('original outside repository')
    for part in (path,*path.parents):
        if part==ROOT:break
        if linked(part):raise ValueError('linked original')
    if not path.is_file():raise FileNotFoundError(path)
    digest=sha(path)
    if expected_sha256 is not None and digest!=expected_sha256:
        raise ValueError('original changed: '+rel(path))
    return dict(path=rel(path),bytes=path.stat().st_size,sha256=digest)


def preserve_recent_session():
    """Verify and catalogue every received recent original, independent of curation."""
    target=DEST/'session_preservation_20261104.json'
    if linked(target) or not target.resolve().is_relative_to(ROOT):raise ValueError('unsafe output')
    for part in target.parents:
        if part==ROOT:break
        if linked(part):raise ValueError('linked destination')
    previous=json.loads(target.read_text(encoding='utf-8')) if target.exists() else None
    # An existing preservation receipt cannot silently bless a missing/changed original.
    if previous:
        for item in previous['files']:preserved_file(item['path'],item['sha256'])
    flight=json.loads((DEST/'flight_session_20261104.json').read_text(encoding='utf-8'))
    videos=json.loads((DEST/'video_session_20261104.json').read_text(encoding='utf-8'))
    recent_videos=[r for r in videos['videos'] if r['era']=='November']
    assert sorted(r['id'] for r in flight['sources'])==list(range(109,120))
    assert len(recent_videos)==11
    records={r['path']:dict(r) for r in previous['files']} if previous else {}
    def add(path,kind,expected=None):
        item=preserved_file(path,expected);item['kind']=kind
        records[item['path']]=item
        return item
    ulogs={r['id']:add(r['path'],'pixhawk_original',r['sha256']) for r in flight['sources']}
    media={r['video']:add(r['path'],'video_original',r['sha256']) for r in recent_videos}
    folders={}
    for label,base,predicate in (
        ('pi',ROOT/'logs/pi',lambda n:n.startswith('20261103_')),
        ('ground',ROOT/'logs/ground',lambda n:n.startswith(('20261103_','20261104_')) and n.endswith('_flight'))):
        selected=sorted(p for p in base.iterdir() if p.is_dir() and not linked(p) and predicate(p.name))
        folders[label]=[rel(p) for p in selected]
        for folder in selected:
            for path in walk(folder):add(path,label+'_original')
    for path in walk(ROOT/'logs/analysis/20261104_full_retrieval'):add(path,'retrieval_receipt')
    runs=[]
    for run_id,item in sorted(ulogs.items()):
        video=next((v for v in recent_videos if v.get('ulog_id')==run_id),None)
        runs.append(dict(id=run_id,run=f'U{run_id}',ulog=item,
            kind='idle ARM 확인' if run_id==112 else '시험 원본',
            video=None if video is None else dict(media[video['video']],name=video['video'],duration_s=video['duration_s'])))
    unmatched=[dict(media[v['video']],name=v['video'],duration_s=v['duration_s']) for v in recent_videos if not v.get('ulog_id')]
    files=sorted(records.values(),key=lambda r:r['path'])
    counts={kind:sum(f['kind']==kind for f in files) for kind in sorted({f['kind'] for f in files})}
    result=dict(session_date_kst='2026-11-03/04',verified_at_kst=datetime.now(timezone(timedelta(hours=9))).isoformat(),
        policy='Preserve every received recent original regardless of length, outcome, hand/tether contact or presentation selection. Hiding a video never authorizes deleting its source.',
        immutable_originals=True,all_present_and_hash_verified=True,files=files,counts=counts,
        total_bytes=sum(f['bytes'] for f in files),folders=folders,runs=runs,unassigned_videos=unmatched,
        accepted_missing=flight['accepted_missing'],
        source_catalogues=['docs/vehicle/data_catalog/flight_session_20261104.json','docs/vehicle/data_catalog/video_session_20261104.json'],
        note='Local preservation verification, not a claim of an independent/off-device backup. No original was modified or deleted.')
    target.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8',newline='\n')
    print(json.dumps(dict(files=len(files),counts=counts,pi_folders=len(folders['pi']),ground_folders=len(folders['ground']),all_present_and_hash_verified=True),ensure_ascii=False))
    return result


def write_csv(name, rows, fields):
    p = DEST / name
    if linked(p) or not p.resolve().is_relative_to(ROOT):
        raise ValueError('unsafe output')
    with p.open('w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def mcap_check(p):
    """Check record framing and final footer, not chunk CRC or ROS semantics."""
    size = p.stat().st_size
    counts = {}
    op = None
    with p.open('rb') as f:
        if f.read(8) != MAGIC:
            return 'bad header'
        while f.tell() < size - 8:
            header = f.read(9)
            if len(header) != 9:
                return 'truncated record header'
            op, length = struct.unpack('<BQ', header)
            if f.tell() + length > size - 8:
                return 'truncated record payload'
            counts[op] = counts.get(op, 0) + 1
            f.seek(length, 1)
        if f.read(8) != MAGIC or op != 2:
            return 'missing final footer/magic'
    return 'framing/footer OK; chunk CRC and message decoding not checked'


def metrics(p):
    result = {'path': rel(p.parent), 'controller_sha256': sha(p)}
    with p.open(encoding='utf-8', newline='') as f:
        reader = csv.DictReader(line for line in f if not line.startswith('#'))
        cols = reader.fieldnames or []
        rows = list(reader)
    result['rows'] = len(rows)
    if not rows:
        return result
    def col(name):
        def number(v):
            try:
                return float(v)
            except (ValueError, TypeError):
                return math.nan
        return np.array([number(r.get(name)) for r in rows])
    t = col('t_s')
    armed = col('armed') > 0
    dt = np.diff(t)
    result['nonincreasing_t'] = int(np.sum(dt <= 0))
    result['csv_span_s'] = round(float(t[-1] - t[0]), 4)
    result['armed_samples'] = int(armed.sum())
    starts = np.flatnonzero(armed & ~np.r_[False, armed[:-1]])
    ends = np.flatnonzero(armed & ~np.r_[armed[1:], False])
    result['armed_intervals'] = len(starts)
    result['armed_observed_s'] = round(sum(float(t[b] - t[a]) for a, b in zip(starts, ends)), 4)
    result['armed_open_at_end'] = bool(armed[-1])
    result['armed_start_kst'] = ''
    result['armed_end_kst'] = ''
    stamps = col('stamp_s')
    if starts.size and np.isfinite(stamps[starts[0]]):
        tz = timezone(timedelta(hours=9))
        result['armed_start_kst'] = datetime.fromtimestamp(stamps[starts[0]], tz).isoformat()
        result['armed_end_kst'] = datetime.fromtimestamp(stamps[ends[-1]], tz).isoformat()
    for name, key, fun in [('tilt_deg','tilt_max_deg',np.max), ('tilt_deg','tilt_rms_deg',lambda a: np.sqrt(np.mean(a*a))),
                           ('battery_V','battery_min_V',np.min), ('battery_A','current_max_A',np.max),
                           ('state_age_s','state_age_max_s',np.max), ('dt_s','dt_max_s',np.max),
                           ('sat_gimbal','gimbal_saturated_sample_fraction',np.mean)]:
        a = col(name)[armed]
        a = a[np.isfinite(a)]
        result[key] = round(float(fun(a)), 6) if a.size else ''
    required = ['run.txt', 'settings/vehicle.yaml', 'settings/gains.yaml', 'settings/flight.yaml', 'settings/px4.yaml', 'bag/metadata.yaml']
    result['missing_standard_files'] = ';'.join(n for n in required if not (p.parent/n).is_file())
    result['bag_files'] = ';'.join(rel(q) for q in walk(p.parent/'bag') if q.suffix in ('.mcap','.db3'))
    args = {}
    if (p.parent/'run.txt').exists():
        for line in (p.parent/'run.txt').read_text(encoding='utf-8').splitlines():
            k, sep, v = line.partition(':')
            if sep:
                args[k.strip()] = v.strip()
    for key in ['motors_enabled','motor_limit','vertical','gains','hold_s','pilot_lean_supported','pilot_lean_deg']:
        result[key] = args.get(key, '')
    settings = p.parent/'settings/gains.yaml'
    if settings.exists():
        config = yaml.safe_load(settings.read_text(encoding='utf-8'))
        profile = args.get('gains') or config.get('default_profile', config.get('profile', 'simulation'))
        att = config.get('profiles',{}).get(profile,{}).get('attitude',{})
        result['effective_profile'] = profile
        for key in ['kp_angle','kp_rate','ki_rate','command_lowpass_hz','i_accel_limit']:
            result[key] = att.get(key, '')
    result['malformed_rows'] = sum(None in r or any(v is None for v in r.values()) for r in rows)
    return result


def main():
    from pyulog import ULog
    for p in [DEST, *DEST.parents]:
        if linked(p):
            raise ValueError('linked destination')
        if p == ROOT:
            break
    DEST.mkdir(parents=True, exist_ok=True)
    files, groups, runs, bags, errors, ulogs = [], {}, [], [], [], []
    for base in ['logs', 'out']:
        for p in walk(ROOT/base):
            stat = p.stat()
            digest = sha(p)
            files.append({'path':rel(p),'bytes':stat.st_size,'sha256':digest,'kind':'raw-record' if base=='logs' else 'derived-or-test'})
            groups.setdefault((stat.st_size,digest), []).append(rel(p))
            if base == 'logs' and p.name == 'controller.csv':
                try:
                    runs.append(metrics(p))
                except Exception as exc:
                    errors.append({'path':rel(p),'error':str(exc)})
            if base == 'logs' and p.suffix == '.mcap':
                try:
                    status = mcap_check(p)
                except Exception as exc:
                    status = str(exc)
                bags.append({'path':rel(p), 'bytes':stat.st_size,'check':status})
            if base == 'logs' and p.suffix == '.ulg':
                try:
                    u = ULog(str(p), message_name_filter_list=['vehicle_status','battery_status'])
                    ulogs.append(dict(path=rel(p),sha256=digest,file_corruption=u.file_corruption,
                                      start_us=u.start_timestamp,end_us=u.last_timestamp,
                                      dropouts=len(u.dropouts),parsed_topics=';'.join(sorted({d.name for d in u.data_list}))))
                except Exception as exc:
                    ulogs.append(dict(path=rel(p),error=str(exc)))
    duplicates = [{'bytes':size,'sha256':digest,'paths':paths} for (size,digest),paths in groups.items() if len(paths)>1]
    write_csv('files.csv', files, ['path','bytes','sha256','kind'])
    fields = sorted({k for r in runs for k in r})
    write_csv('runs.csv', sorted(runs,key=lambda r:r['path']), ['path'] + [k for k in fields if k!='path'])
    write_csv('bags.csv', bags, ['path','bytes','check'])
    links = []
    for r in runs:
        if not r.get('armed_start_kst'):
            continue
        start = datetime.fromisoformat(r['armed_start_kst'])
        matches = []
        for g in sorted((ROOT/'logs/ground').iterdir()):
            if not g.is_dir() or linked(g):
                continue
            try:
                gs = datetime.strptime(g.name[:15],'%Y%m%d_%H%M%S').replace(tzinfo=timezone(timedelta(hours=9)))
            except ValueError:
                continue
            if abs((start-gs).total_seconds()) < 2:
                matches.append(rel(g))
        runfile = ROOT/r['path']/'run.txt'
        runname = ''
        if runfile.is_file() and not linked(runfile):
            for line in runfile.read_text(encoding='utf-8').splitlines():
                if line.startswith('run: '):
                    runname = line[5:].strip()
        console = ROOT/'logs/pi'/('20261011_'+runname+'_console.txt')
        reason, source = '', ''
        if runname and console.is_file() and not linked(console):
            source = rel(console)
            content = console.read_text(encoding='utf-8')
            if 'landed: disarming' in content:
                reason = 'sequence landed: disarming'
            stops = re.findall(r'STOP: ([^\n]+)', content)
            if stops:
                reason = stops[-1]
        links.append(dict(run=r['path'],ground_candidates=';'.join(matches),
                          association='folder start within 2 s of first armed stamp; verify event alignment',
                          console=source,end_evidence=reason))
    write_csv('run_links.csv', links, ['run','ground_candidates','association','console','end_evidence'])
    telemetry=[]
    for p in walk(ROOT/'logs/ground'):
        if p.name!='telemetry.jsonl':continue
        sources=defaultdict(list)
        for line in p.read_text(encoding='utf-8').splitlines():
            r=json.loads(line)
            sources[r.get('src','unknown')].append(r.get('t',math.nan))
        for source,stamps in sources.items():
            t=np.array(stamps,dtype=float)
            diff=np.diff(t)
            positive=diff[np.isfinite(diff)&(diff>0)]
            telemetry.append(dict(path=rel(p),source=source,frames=len(t),host_span_s=round(float(t[-1]-t[0]),3),
                                  median_receive_hz=round(float(1/np.median(positive)),2) if len(positive) else '',
                                  max_receive_gap_s=round(float(positive.max()),3) if len(positive) else ''))
    write_csv('telemetry_sources.csv',telemetry,['path','source','frames','host_span_s','median_receive_hz','max_receive_gap_s'])
    external = []
    # Only these named experimental sources; never scan the sibling's network manual.
    for name in ['gimbal','motor','pid_hover_report_20261007','weekly_report_20261006']:
        base = ROOT.parent / 'tvc-data' / name
        for p in walk(base):
            external.append(dict(path='../tvc-data/'+p.relative_to(ROOT.parent/'tvc-data').as_posix(),bytes=p.stat().st_size,sha256=sha(p)))
    p = ROOT.parent/'tvc-data/motor_grid_stats.csv'
    if p.is_file() and not linked(p):
        external.append(dict(path='../tvc-data/motor_grid_stats.csv',bytes=p.stat().st_size,sha256=sha(p)))
    write_csv('external_files.csv',external,['path','bytes','sha256'])
    summary = {'scope':'Local logs/ and out/; named tvc-data experiment/report folders separately indexed; no hardware readback',
               'files':len(files),'bytes':sum(r['bytes'] for r in files),
               'controller_records':len(runs),'unique_controller_hashes':len({r['controller_sha256'] for r in runs}),
               'mcap_files':len(bags),'mcap_framing_issues':sum('OK' not in r['check'] for r in bags),
               'duplicate_groups':len(duplicates),'duplicate_extra_bytes':sum(r['bytes']*(len(r['paths'])-1) for r in duplicates),
               'external_files':len(external),'external_bytes':sum(r['bytes'] for r in external),'errors':errors}
    for name,data in [('duplicates.json',duplicates),('summary.json',summary),('ulog.json',ulogs)]:
        p = DEST/name
        if linked(p):
            raise ValueError('linked output')
        p.write_text(json.dumps(data,indent=2,ensure_ascii=False)+'\n',encoding='utf-8',newline='\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--preserve-recent',action='store_true',help='Verify all received November 3–4 originals and keep a strict preservation manifest')
    args=parser.parse_args()
    preserve_recent_session() if args.preserve_recent else main()
