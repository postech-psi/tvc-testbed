"""Detect and score all qualifying R6b/R9 return lobes offline, on a common rule.

python tools/analysis/r6b_r9_returns.py
"""
import csv
import hashlib
import json
from collections import Counter

import numpy as np
import yaml

from flight_evidence import RUNS, intervals
from flight_report import read
from r6b_r9_review import world_tilt
from verify_cleanup import local

OUT = 'out/r6b_r9_all_returns_20261103'
PRIMARY = 'near_weight_neutral'
BROAD = 'all_positive_fly'
REARM_DEG = 2.
TURN_DEG = 1.
CROSS_TIMEOUT_S = 3.
WINDOW_S = 2.
MAX_GAP_S = .1


def load_run(run):
    root = local('logs/pi/20261010_'+RUNS[run])
    d = read(root/'controller.csv')
    vehicle = yaml.safe_load((root/'settings/vehicle.yaml').read_text())
    d['fraction'] = d['thrust_N']/(vehicle['mass_properties']['mass_kg']*9.81)
    d['time'] = d['t_s']-d['t_s'][d['armed']==1][0]
    d['vector'] = world_tilt(d)
    if np.any(np.diff(d['time'])<=0):
        raise ValueError(f'Nonmonotonic time in {run}')
    return d


def masks(d):
    fly = (d['armed']==1)&(d['offboard']==1)&(d['phase']==3)&(d['fraction']>0)
    near = (d['fraction']>=.9)&(d['fraction']<=1.15)
    neutral = (np.abs(d['stick_right'])<=.1)&(np.abs(d['stick_forward'])<=.1)
    return fly, near, neutral


def opposite_lobe(t, signed):
    """First negative minimum reaching 1°, confirmed by 1° return, within provided samples.

    Both indices are relative to the supplied array. An unconfirmed minimum is
    only a bound. The primary two-second maximum is computed independently.
    """
    t, signed = np.asarray(t), np.asarray(signed)
    if len(t)!=len(signed) or not len(t) or np.any(np.diff(t)<=0):
        raise ValueError('Supply aligned chronological crossing samples')
    stop = np.searchsorted(t,t[0]+WINDOW_S,side='right')
    y = signed[:stop]
    peak = confirmed = None
    low = 0
    status = 'negative_lobe_unconfirmed_at_boundary'
    for k, value in enumerate(y):
        if value < y[low]:
            low = k
        if y[low]<=-TURN_DEG and value-y[low]>=TURN_DEG:
            peak, confirmed = low,k
            status = 'first_negative_trough_confirmed'
            break
        if k and value>0:
            status = 'positive_recross_before_first_trough_confirmation'
            break
    return dict(peak_idx=peak,confirmed_idx=confirmed,
                peak_deg=None if peak is None else float(-y[peak]),
                max_observed_deg=float(max(0.,-np.min(y))),status=status)


def triggers(tilt, a, b, threshold):
    """Online radial excursion detector. Each confirmed crest can start at most one return."""
    active = None
    low = tilt[a]
    previous_peak = None
    for i in range(a,b):
        size = tilt[i]
        if active is None:
            low = min(low,size)
            rearmed = previous_peak is None or low <= previous_peak-REARM_DEG
            left = i==a and size>=threshold
            if left or (rearmed and size>=threshold and size-low>=REARM_DEG):
                active = {'trigger_idx':i,'peak_idx':i,'peak_confirm_idx':None,
                          'left_censored_trigger':bool(left)}
        if active is not None:
            if size>tilt[active['peak_idx']]:
                active['peak_idx'] = i
            elif tilt[active['peak_idx']]-size>=TURN_DEG:
                active['peak_confirm_idx'] = i
                previous_peak,low = tilt[active['peak_idx']],size
                yield active
                active = None
    if active is not None:
        yield active


def boundary(d, a, b):
    t = d['time']
    if b==len(t):
        return 'record_end'
    if t[b]-t[b-1]>MAX_GAP_S:
        return 'state_gap'
    if d['armed'][b]!=1 or d['offboard'][b]!=1 or d['phase'][b]!=3:
        return 'flight_state_exit'
    if abs(d['stick_right'][b])>.1 or abs(d['stick_forward'][b])>.1:
        return 'pilot_gate_exit'
    return 'thrust_gate_exit'


def detect_returns(d, threshold=5., cohort=PRIMARY):
    """One row per observable outward trigger; outcome fields never define a crossing.

    Indices address the complete run arrays returned by load_run. For a forecast use
    cross_idx and earlier data only. A known gate-entry excursion is flagged as
    left-censored. Re-crossing the same signed axis does not create a second row.
    """
    if cohort not in (PRIMARY,BROAD):
        raise ValueError(cohort)
    fly, near, neutral = masks(d)
    gate = fly&(near&neutral if cohort==PRIMARY else True)
    t,v = d['time'],d['vector']
    tilt = np.linalg.norm(v,axis=1)
    rate = np.hypot(d['rate_x_dps'],d['rate_y_dps'])
    settled = (np.hypot(d['err_x_deg'],d['err_y_deg'])<=3.)&(rate<=10.)
    rows = []
    for a,b in intervals(gate):
        breaks = [a,*list(a+1+np.flatnonzero(np.diff(t[a:b])>MAX_GAP_S)),b]
        for start,stop in zip(breaks,breaks[1:]):
            candidates = list(triggers(tilt,start,stop,threshold))
            for j, event in enumerate(candidates):
                i,p,c = event['trigger_idx'],event['peak_idx'],event['peak_confirm_idx']
                row = dict(event,trigger_s=float(t[i]),peak_s=None,peak_confirm_s=None,
                           peak_projected_deg=None,direction_x=None,direction_y=None,
                           cross_idx=None,cross_s=None,cross_speed_dps=None,
                           cross_projected_rate_dps=None,cross_total_tilt_deg=None,
                           near_vertical=None,window_end_idx=None,window_complete=False,
                           max_opposite_deg=None,max_opposite_ratio=None,outcome_idx=None,
                           opposite_lower_bound_deg=None,opposite_peak_idx=None,
                           opposite_peak_deg=None,rebound_ratio=None,opposite_confirm_idx=None,opposite_status=None,
                           censor_reason=None,status=None,
                           near_weight_at_trigger=bool(near[i]),neutral_at_trigger=bool(neutral[i]))
                rows.append(row)
                # Compare actual requested thrust and measured pilot input to the
                # trigger. Uninstrumented hand contact is never a censoring signal.
                end = stop
                why = boundary(d,i,stop)
                thrust = np.flatnonzero(np.abs(d['fraction'][i:stop]-d['fraction'][i])>.05)
                stick = np.flatnonzero(np.maximum(np.abs(d['stick_right'][i:stop]-d['stick_right'][i]),
                                    np.abs(d['stick_forward'][i:stop]-d['stick_forward'][i]))>.1)
                for ids,reason in ((thrust,'thrust_changed'),(stick,'pilot_input_changed')):
                    if len(ids) and i+ids[0]<end:
                        end,why = i+ids[0],reason
                next_i = candidates[j+1]['trigger_idx'] if j+1<len(candidates) else stop
                timeout = np.searchsorted(t,t[i]+CROSS_TIMEOUT_S,side='right')
                pre_end = min(end,next_i,timeout)
                pre_why = why if pre_end==end else (
                    'another_outward_lobe_before_crossing' if pre_end==next_i else 'crossing_timeout')
                if c is None or c>=pre_end:
                    # A peak beyond a censor boundary must not appear in a prefix.
                    row.update(peak_idx=None,peak_confirm_idx=None,status='crest_unconfirmed',
                               censor_reason=pre_why,window_end_idx=int(pre_end-1))
                    continue
                direction = v[p]/tilt[p]
                signed = v[p:end] @ direction
                row.update(peak_s=float(t[p]),peak_confirm_s=float(t[c]),peak_projected_deg=float(tilt[p]),
                           direction_x=float(direction[0]),direction_y=float(direction[1]))
                xs = np.flatnonzero(signed[:pre_end-p]<=0)
                # A later disturbance after a complete recovery cannot supply
                # a zero crossing for a previous stable approach to upright.
                search_end = p+xs[0]+1 if len(xs) else pre_end
                stable_end = None
                for s,e in intervals(settled[c:search_end]):
                    if t[c+e-1]-t[c+s]>=1.:
                        stable_end = int(np.searchsorted(t,t[c+s]+1.))
                        break
                if stable_end is not None:
                    row.update(status='no_eligible_crossing',censor_reason='settled_before_crossing',
                               window_end_idx=stable_end)
                    continue
                if not len(xs) or p+xs[0]<c:
                    row.update(status='no_eligible_crossing',censor_reason=pre_why if not len(xs)
                               else 'crossed_before_axis_confirmed',window_end_idx=int(pre_end-1))
                    continue
                k = int(p+xs[0])
                deadline = t[k]+WINDOW_S
                br = int(np.searchsorted(t,deadline))
                complete = br < end
                last = min(end-1,int(np.searchsorted(t,deadline,side='right')-1))
                window = signed[k-p:last-p+1]
                endpoint = min(last,int(k+np.argmin(window)))
                magnitude = float(max(0.,-signed[endpoint-p]))
                # Score the actual horizon, interpolating only between valid samples.
                deadline_binds = False
                if complete and t[last]<deadline:
                    at_deadline = np.interp(deadline,t[last:br+1],signed[last-p:br-p+1])
                    if -at_deadline>magnitude:
                        magnitude,deadline_binds = float(-at_deadline),True
                first = opposite_lobe(t[k:last+1],window)
                row.update(cross_idx=k,cross_s=float(t[k]),cross_speed_dps=float(rate[k]),
                           cross_projected_rate_dps=float((signed[k-p]-signed[k-p-1])/(t[k]-t[k-1])),
                           cross_total_tilt_deg=float(tilt[k]),near_vertical=bool(tilt[k]<=5.),
                           window_end_idx=last,window_complete=bool(complete),
                           max_opposite_deg=magnitude if complete else None,
                           max_opposite_ratio=magnitude/tilt[p] if complete else None,
                           outcome_idx=None if deadline_binds else endpoint,
                           opposite_lower_bound_deg=magnitude,opposite_status=first['status'],
                           status='complete' if complete else 'crossed_window_censored',
                           censor_reason=None if complete else why)
                if first['peak_idx'] is not None:
                    row.update(opposite_peak_idx=k+first['peak_idx'],
                               opposite_confirm_idx=k+first['confirmed_idx'],
                               opposite_peak_deg=first['peak_deg'],rebound_ratio=first['peak_deg']/tilt[p])
    return rows


def counts(rows):
    cross = [r for r in rows if r['cross_idx'] is not None]
    return dict(triggers=len(rows), projected_crossings=len(cross),
                near_vertical_crossings=sum(r['near_vertical'] for r in cross),
                complete_2s=sum(r['window_complete'] for r in cross),
                censored_2s=sum(not r['window_complete'] for r in cross),
                first_trough_confirmed=sum(r['opposite_peak_idx'] is not None for r in cross),
                left_censored_triggers=sum(r['left_censored_trigger'] for r in rows),
                statuses=dict(Counter(r['status'] for r in rows)),
                censor_reasons=dict(Counter(r['censor_reason'] for r in rows if r['censor_reason'])))


def validate_prefixes(d, rows):
    """Truncating all inputs at each crossing must preserve its origin and direction."""
    origin_fields = ('trigger_idx','peak_idx','peak_confirm_idx','direction_x','direction_y',
                     'cross_idx','cross_speed_dps','cross_projected_rate_dps')
    for row in rows:
        k = row['cross_idx']
        if k is None:
            continue
        truncated = detect_returns({key:v[:k+1] for key,v in d.items()})
        same = [r for r in truncated if r['trigger_idx']==row['trigger_idx']]
        assert len(same)==1 and all(same[0][f]==row[f] for f in origin_fields)
    xs = [r['cross_idx'] for r in rows if r['cross_idx'] is not None]
    assert len(xs)==len(set(xs))


def main():
    local(OUT).mkdir(parents=True,exist_ok=True)
    old = json.loads(local('docs/vehicle/data_catalog/flight_evidence.json').read_text())
    focus = json.loads(local('docs/vehicle/data_catalog/r6b_r9_review_20261028.json').read_text())
    raw = []
    summary = dict(
        rules=dict(primary='Instantaneous armed/offboard fly, requested 0.90–1.15 times weight, |lean sticks|≤0.10. No eligibility test uses future samples.',
                   broad='Separate overlapping census of all armed/offboard positive-thrust fly rows, including manual lean and lower thrust. The two census counts cannot be added.',
                   onset='Total tilt rises to ≥5° from a tracked trough by ≥2°. Gate-entry tilt ≥threshold is flagged left-censored. Later lobes require a ≥2° fall from the last crest and ≥2° fresh rise. Confirm peak with ≥1° falling radial tilt.',
                   cross='Freeze the projected axis at confirmed peak bearing; zero is first positive-to-nonpositive projection before a new outbound lobe, completed 1s settle, gate exit or 3s trigger timeout. near_vertical means total tilt at crossing ≤5°. Crossing speed predictor uses one backward projected difference. No inference of hand-force timing.',
                   outcome='Primary is the largest opposite projection from crossing through 2 s including interpolated endpoint if bracketed. Early cuts retain only a lower bound. Secondary is first negative trough ≥1° confirmed by ≥1° rebound before the first positive recross.',
                   censor='Any gate exit, >100 ms gap, change from trigger of >0.05 weight in requested thrust or >0.10 on either lean stick. Only observed pilot/command transitions are censored; unmeasured hand contacts may overlap.',
                   relationship='Lobes are not independent disturbances. Two-second windows can overlap. Archived episodes start at target error >5° and have a 1s dwell, so they group oscillations differently. For the crosswalk the trigger must fall within the archived episode or ≤0.1 s before its onset (tilt vs target-error definitions).'),
        runs={})
    for run in ('R6b','R9'):
        d=load_run(run)
        fly, near, neutral = masks(d)
        completed={}
        root = local('logs/pi/20261010_'+RUNS[run])
        prior = old['recovery'][run]['3deg_10dps_1s']
        primary = detect_returns(d)
        validate_prefixes(d,primary)
        sensitivity={str(h):counts(detect_returns(d,h)) for h in (3.,5.,7.)}
        for cohort,events in ((PRIMARY,primary),(BROAD,detect_returns(d,cohort=BROAD))):
            completed[cohort]=counts(events)
            for n,e in enumerate(events,1):
                e.update(run=run,cohort=cohort,event_id=f'{run}-{cohort}-{n:02d}')
                matched = [j+1 for j,v in enumerate(prior)
                           if v['onset_s']-.1<=e['trigger_s']<=v['observed_until_s']]
                e['previous_episode'] = matched[0] if matched else None
                raw.append(e)
        selected=focus['excursions'][run]
        focal = next(e for e in primary if e['cross_s'] is not None
                     and abs(e['cross_s']-selected['first_projection_crossing']['time_s'])<1e-8)
        assert np.isclose(focal['opposite_lower_bound_deg'], -selected['opposite_projected_tilt_deg'])
        coverage = {name:int(np.sum(mask)) for name,mask in
                    [('all',np.ones_like(fly,dtype=bool)),('fly',fly),('primary',fly&near&neutral),
                     ('fly_outside_weight',fly&~near),('fly_in_weight_active_lean',fly&near&~neutral)]}
        summary['runs'][run] = dict(sha256={name:hashlib.sha256((root/name).read_bytes()).hexdigest()
                                          for name in ('controller.csv','settings/vehicle.yaml','run.txt')},
                                    sample_counts=coverage,counts=completed,primary_trigger_sensitivity=sensitivity,
                                    prefix_and_unique_crossing_checks='passed',
                                    october_episode_to_primary_lobes={str(j+1):[r['event_id'] for r in primary
                                        if r['previous_episode']==j+1] for j in range(len(prior))},
                                    october_selected_crossing=dict(event_id=focal['event_id'],
                                        cross_s=focal['cross_s'],fixed_2s_complete=focal['window_complete'],
                                        observed_max_or_lower_bound_deg=focal['opposite_lower_bound_deg'],
                                        first_trough_deg=focal['opposite_peak_deg']))
    with local(OUT+'/returns.csv').open('w',encoding='utf-8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=['run','cohort','event_id',*[k for k in raw[0]
                              if k not in ('run','cohort','event_id')]],lineterminator='\n')
        writer.writeheader()
        writer.writerows(raw)
    local(OUT+'/detection.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n',
                                            encoding='utf-8',newline='\n')
    print(json.dumps({k:r['counts'] for k,r in summary['runs'].items()},indent=2))


if __name__=='__main__':
    main()
