"""Count configurations and comparable observations from the October rebuilt airframe.

    python tools/analysis/flown_gain_census.py

Uses local Pi CSV/settings, the recovered-card association catalog and original ULogs.
"""
import csv
import hashlib
import json
import re
from collections import Counter

import numpy as np
import yaml

from flight_evidence import RUNS, continuous, intervals, metrics, recovery
from flight_report import read
from r6b_r9_braking_sensitivity import ring_activity
from r6b_r9_returns import PRIMARY, BROAD, counts, detect_returns, masks, world_tilt
from ulog_coverage import load_ulog
from verify_cleanup import local

OUT='out/r6b_r9_braking_20261103/flown'
LABELS={v:k for k,v in RUNS.items()}
LABELS.update({'170345_lean_r3_candidate':'R3 attempt','190333_hover_r8_fast':'R8'})
CONTEXT={
    'R2':'Half-weight overhead-line and stick test, reported hand push; timed end.',
    'R3 attempt':'No armed interval.',
    'R3':'Half-weight overhead-line and hand disturbances; timed end.',
    'R4':'Floor lines, pilot throttle and large axial spin; throttle end.',
    'R5':'Floor lines still fitted; new axial cap; kill.',
    'R5b':'Floor lines retained; supported stick excitation; kill.',
    'R6':'Floor lines removed, overhead line present; short rise then tilt stop.',
    'R6b':'Earlier recoveries and final amplified return; final line load unknown; kill.',
    'R7':'Two short rises, pilot thrust changes and late tilt stop; support loading unknown.',
    'R8':'Armed idle only, kill; generic ULog association needs review, separate vertical trace favors ID 100.',
    'R8b':'Rest estimator offset; subsequent reboot. Pilot inputs, throttle completion.',
    'R9':'Team observed slack overhead line, hand disturbances, stick vertical, throttle completion.',
    'R10':'Supported low-thrust run, throttle end; no independent touchdown observation.',
    'R10b':'Quiet supported portion, short rise, substantial late motion, kill.',
    'R11':'Contact/line interaction and severe power collapse. Kept separate from nominal comparisons.'}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def spectral(d, eligible):
    t=d['time']
    angles=np.column_stack((d['gimbal_inner_deg'],d['gimbal_outer_deg']))
    spans=[]
    for a,b in intervals(eligible):
        edges=[a,*list(a+1+np.flatnonzero(np.diff(t[a:b])>.03)),b]
        for lo,hi in zip(edges,edges[1:]):
            duration=t[hi-1]-t[lo]
            if duration<2.05:
                continue
            n=len(np.arange(t[lo],t[hi-1],.01))
            windows=1+(n-200)//100
            spans.append(dict(start_s=float(t[lo]),end_s=float(t[hi-1]),duration_s=float(duration),
                max_gap_s=float(np.max(np.diff(t[lo:hi]))),welch_windows=windows,
                **ring_activity(t[lo:hi],angles[lo:hi],d['sat_gimbal'][lo:hi])))
    bands={}
    for axis in ('inner','outer'):
        values=[s[f'{axis}_band_rms_deg']**2 for s in spans]
        weights=[s['welch_windows'] for s in spans]
        bands[axis]=float(np.sqrt(np.average(values,weights=weights))) if spans else None
    return spans,bands


def sample_range(x):
    x=np.asarray(x)
    x=x[np.isfinite(x)]
    return (float(x.min()),float(np.median(x)),float(x.max())) if len(x) else (None,None,None)


def console_selections():
    found={}
    for path in local('logs/pi').glob('*console.txt'):
        if path.is_symlink() or not path.is_file():
            continue
        body=path.read_text(errors='replace')
        folders=re.findall(r'^run folder: /logs/([^\r\n]+)',body,re.M)
        settings=re.findall(r'\[controller_node\]: controller_node: [^\r\n]*?gains=([^\r\n]+)',body)
        if len(folders)==1 and len(set(settings))==1:
            assert folders[0] not in found
            found[folders[0]]=(settings[0].strip(),path)
    return found


def source_config(folder,px4,d,consoles):
    args={}
    if (folder/'run.txt').is_file():
        args=dict(line.split(': ',1) for line in (folder/'run.txt').read_text().splitlines() if ': ' in line)
    gains_file=folder/'settings/gains.yaml'
    gains=yaml.safe_load(gains_file.read_text()) if gains_file.is_file() else {}
    default=gains.get('default_profile')
    selected=args.get('gains') or default if 'gains' in args else None
    source='explicit launch' if args.get('gains') else 'archived YAML default' if selected else 'missing launch selection'
    runtime,path=consoles.get(folder.name,(None,None))
    if runtime is not None:
        observed=default if runtime=='<file default>' else runtime
        if selected and selected!=observed:
            raise ValueError(f'Disagreement in {folder.name}: {selected} vs {runtime}')
        selected=observed
        source='console runtime plus archived YAML default' if runtime=='<file default>' else 'console runtime and explicit launch'
    profile=gains.get('profiles',{}).get(selected,{})
    lat=profile.get('attitude',{})
    armed=d['armed']==1
    active=armed&(d['offboard']==1)&(d['phase']==3)&(d['thrust_N']>0)
    mot=(d['motor_a']>0)|(d['motor_b']>0)
    row=dict(folder=folder.name,configuration_id=px4.get('configuration_id'),requested_profile=args.get('gains'),
             selection_source=source,console_runtime_gains=runtime,console_name=path.name if path else None,
             console_sha256=sha(path) if path else None,
             profile=selected,angle_p=lat.get('kp_angle'),rate_p=lat.get('kp_rate'),
             rate_i=lat.get('ki_rate'),rate_d=lat.get('kd_rate'),lpf_hz=lat.get('command_lowpass_hz'),
             motors_enabled=args.get('motors_enabled'),motor_limit=args.get('motor_limit'),vertical=args.get('vertical'),
             software=args.get('version'),armed_samples=int(armed.sum()),fly_active_samples=int(active.sum()),
             active_with_motor_request_samples=int((active&mot).sum()),has_logged_motor_requests=bool((armed&mot).any()),
             launch_sha256=sha(folder/'run.txt') if args else None,gains_sha256=sha(gains_file) if gains else None)
    return row


def compare_run(label,folder,config,d,card):
    n=len(d['t_s'])
    armed=d['armed']==1
    d['time']=d['t_s']-(d['t_s'][armed][0] if armed.any() else d['t_s'][0])
    mass=yaml.safe_load((folder/'settings/vehicle.yaml').read_text())['mass_properties']['mass_kg']
    d['fraction']=d['thrust_N']/(mass*9.81)
    d['vector']=world_tilt(d)
    fly,near,neutral=masks(d)
    t=d['time']
    gate=continuous(fly&near&neutral&~np.r_[False,np.diff(t)>.1],t,1.)
    gated=metrics(d,gate)
    active=metrics(d,fly)
    err=np.hypot(d['err_x_deg'],d['err_y_deg'])
    rate=np.hypot(d['rate_x_dps'],d['rate_y_dps'])
    events=recovery(t,err,rate,d['fraction'],gate)
    projections={c:detect_returns(d,cohort=c) for c in (PRIMARY,BROAD)}
    spans,bands=spectral(d,gate)
    catalog=card[folder.name]
    assert sha(folder/'controller.csv')==catalog['csv_sha256']
    match=(catalog.get('candidates') or [{}])[0]
    u=None
    if match:
        u=next(x for x in load_ulog(local(match['ulog'])) if x['segment']==match['segment'])
        assert abs(u['start_boot_s']-match['ulog_arm_boot_s'])<1.e-5
    uv=sample_range(u['voltage'][(u['bt']>=0)&(u['bt']<u['duration_s'])]) if u else (None,None,None)
    pi_v=sample_range(d['battery_V'][armed])
    result=dict(run=label,folder=folder.name,profile=config['profile'],angle_p=config['angle_p'],
        rate_p=config['rate_p'],rate_i=config['rate_i'],lpf_hz=config['lpf_hz'],vertical=config['vertical'],
        context=CONTEXT[label],armed_min_pi_V=pi_v[0],armed_min_ulog_V=uv[0],
        ulog_file=match.get('ulog'),ulog_status=catalog['status'],ulog_tilt_rmse_deg=match.get('tilt_rmse_deg'),
        ulog_rate_rmse_dps=match.get('lateral_rate_rmse_dps'),ulog_shift_s=match.get('alignment_shift_s'),
        fly_seconds=active['observed_s'] if active else 0.,
        fly_error_rms_deg=active['error_rms_deg'] if active else None,
        fly_rate_rms_dps=active['lateral_rate_rms_dps'] if active else None,
        fly_sat_fraction=active['sat_fraction'] if active else None,
        fly_requested_weight_min=active['thrust_weight_min'] if active else None,
        fly_requested_weight_max=active['thrust_weight_max'] if active else None,
        gate_seconds=gated['observed_s'] if gated else 0.,gate_samples=int(gate.sum()),
        gate_error_rms_deg=gated['error_rms_deg'] if gated else None,
        gate_rate_rms_dps=gated['lateral_rate_rms_dps'] if gated else None,
        gate_sat_fraction=gated['sat_fraction'] if gated else None,
        gate_requested_weight_min=gated['thrust_weight_min'] if gated else None,
        gate_requested_weight_max=gated['thrust_weight_max'] if gated else None,
        gate_voltage_median_V=sample_range(d['battery_V'][gate])[1],
        recovery_episodes=len(events),recovered_confirmed=sum(e['outcome']=='recovered' for e in events),
        hf_segments=len(spans),hf_seconds=sum(s['duration_s'] for s in spans),
        hf_inner_8_16_rms_deg=bands['inner'],hf_outer_8_16_rms_deg=bands['outer'])
    lobes=[]
    for cohort,raw in projections.items():
        cc=counts(raw)
        for k in ('triggers','projected_crossings','complete_2s','censored_2s'):
            result[('primary' if cohort==PRIMARY else 'broad')+'_'+k]=cc[k]
        for j,e in enumerate(raw):
            k=e['cross_idx']
            row=dict(run=label,profile=config['profile'],cohort=cohort,lobe=j+1,**e)
            if k is not None:
                row.update(cross_requested_weight=float(d['fraction'][k]),cross_pi_V=float(d['battery_V'][k]),
                           cross_ulog_V=float(np.interp(t[k]+match['alignment_shift_s'],u['bt'],u['voltage'])) if u else None)
            lobes.append(row)
    audit=dict(samples=n,sha256={f:sha(folder/f) for f in ('controller.csv','run.txt','settings/gains.yaml','settings/vehicle.yaml','settings/flight.yaml')},
               ulog_sha256=sha(local(match['ulog'])) if match else None,catalog_status=catalog['status'],
               recovery_events=events,welch_spans=spans,gate_spans=[[float(t[a]),float(t[b-1])] for a,b in intervals(gate)])
    return result,audit,lobes


def write_csv(name,rows):
    fields=list(dict.fromkeys(k for row in rows for k in row))
    with local(OUT+'/'+name).open('w',encoding='utf-8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields,lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def main():
    local(OUT).mkdir(parents=True,exist_ok=True)
    src=local('docs/vehicle/data_catalog/px4_card_20261103.json')
    card={r['run'].split('/')[-1]:r for r in json.loads(src.read_bytes())['pi_runs']}
    groups=Counter()
    census=[]
    results=[]
    all_lobes=[]
    audit={}
    consoles=console_selections()
    for folder in sorted(local('logs/pi').iterdir()):
        if folder.is_symlink() or folder.is_junction() or not folder.is_dir():
            continue
        if not (folder/'controller.csv').is_file():
            continue
        px=folder/'settings/px4.yaml'
        px4=yaml.safe_load(px.read_text()) if px.is_file() else {}
        geometry=px4.get('configuration_id','missing_geometry_id' if px.is_file() else 'missing_px4_snapshot')
        groups[geometry]+=1
        if geometry!='post_hover_20261010':
            continue
        d=read(folder/'controller.csv')
        config=source_config(folder,px4,d,consoles)
        census.append(config)
        label=LABELS.get(folder.name.split('_',1)[1])
        if label:
            row,detail,lobes=compare_run(label,folder,config,d,card)
            results.append(row)
            audit[label]=detail
            all_lobes.extend(lobes)
    write_csv('run_comparison.csv',results)
    write_csv('rebuilt_configurations.csv',census)
    write_csv('projected_lobes.csv',all_lobes)
    summary=dict(scope='All direct Pi run directories containing controller.csv indexed by archived PX4 configuration_id. Exact-tuple evidence limited to post_hover_20261010 snapshots with archived selection and positive fly thrust plus motor requests and enabled motor outputs. Legacy/missing geometry outside this conclusion. A dirty deployment marker is not exact source identity.',
        run_types=dict(groups),catalog_sha256=sha(src),configs={},
        gate='Armed offboard fly; 0.90–1.15 requested weights, both lean sticks ≤0.1, continuous ≥1 s. RMS and saturation are sample-weighted per run; missing eligible exposure is blank. Detector counts use the existing instantaneous eligibility rule and its own censoring.',
        frequency='Actual logged ring requests, ° RMS 8–16 Hz, 100 Hz interpolation, 2s Hann Welch with 50% overlap. Eligible intervals split again for gaps >30 ms; at least 2.05 s per span. Pool linear power by number of Welch windows, not runs. No physical servo-angle or vibration measurement.',
        context_source='docs/vehicle/research_archive_20261011.md §§4–6; direct R9 team support observation supersedes earlier wording.',
        ulog='Use card catalog trace association (R8 generic classification remains manual), read original ULog arm segment and battery directly. Cross-event voltage interpolated using stored alignment shift. PX4-derived CSV and ULog are not independent physics measurements.',
        runs=audit)
    for target in ((2.,8.,3.5),(3.,6.,5.)):
        matching=[c for c in census if c['profile'] and (c['angle_p'],c['rate_p'],c['lpf_hz'])==target]
        summary['configs'][str(target)]={'all_archived_matches':[c['folder'] for c in matching],
            'powered_fly_matches':[c['folder'] for c in matching if c['motors_enabled']=='true' and c['active_with_motor_request_samples']>0]}
    local(OUT+'/census.json').write_text(json.dumps(summary,indent=2,allow_nan=False,default=lambda x:x.item())+'\n',
                                         encoding='utf-8',newline='\n')
    print(f'{len(census)} rebuilt snapshots; {len(results)} R2–R11 entries; {len(all_lobes)} cohort/trigger rows')


if __name__=='__main__':
    main()
