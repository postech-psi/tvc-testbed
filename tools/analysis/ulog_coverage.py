"""Associate local Pi runs and ULogs by armed duration and measured trace agreement.

No filename dates are used for association. Results are screening evidence, not
independent sensor validation: both records originate in PX4's state estimate.
"""
import json

import numpy as np
from pyulog import ULog

from archive_audit import ROOT, DEST, walk
from flight_report import read


def segments(mask):
    return zip(np.flatnonzero(mask & ~np.r_[False,mask[:-1]]),
               np.flatnonzero(mask & ~np.r_[mask[1:],False]))


def topic(u, name):
    return next((d.data for d in u.data_list if d.name==name and d.multi_id==0),None)


def load_ulog(p):
    u=ULog(str(p),['vehicle_status','vehicle_attitude','vehicle_angular_velocity','battery_status'])
    s,a,w,b=[topic(u,k) for k in ['vehicle_status','vehicle_attitude','vehicle_angular_velocity','battery_status']]
    if s is None or a is None or b is None:
        return []
    q=np.array([a[f'q[{i}]'] for i in range(4)],dtype=float)
    q/=np.linalg.norm(q,axis=0)
    tilt=np.degrees(np.arccos(np.clip(1-2*(q[1]**2+q[2]**2),-1,1)))
    rows=[]
    for i,(left,right) in enumerate(segments(s['arming_state']==2)):
        start=float(s['armed_time'][left] or s['timestamp'][left])*1e-6
        end=float(s['timestamp'][min(right+1,len(s['timestamp'])-1)])*1e-6
        rows.append(dict(path=p.relative_to(ROOT).as_posix(),segment=i,start_boot_s=start,duration_s=end-start,
                         at=a['timestamp'].astype(float)*1e-6-start,tilt=tilt,
                         bt=b['timestamp'].astype(float)*1e-6-start,voltage=b['voltage_v'].astype(float),
                         wt=w['timestamp'].astype(float)*1e-6-start if w is not None else None,
                         rate=np.degrees(np.hypot(w['xyz[0]'],w['xyz[1]'])) if w is not None else None))
    return rows


def compare(d,start,end,u):
    duration=end-start
    if abs(duration-u['duration_s'])>1.1:
        return None
    grid=np.arange(.6,min(duration,u['duration_s'])-.6,.05)
    if len(grid)<20:
        return None
    dt=d['t_s']-start
    tilt=np.interp(grid,dt,d['tilt_deg'])
    rate=np.interp(grid,dt,np.hypot(d['rate_x_dps'],d['rate_y_dps']))
    voltage=np.interp(grid,dt,d['battery_V'])
    best=None
    for shift in np.arange(-.3,.3001,.01):
        angular=np.sqrt(np.mean((tilt-np.interp(grid+shift,u['at'],u['tilt']))**2))
        ut=np.interp(grid+shift,u['at'],u['tilt'])
        correlation=float(np.corrcoef(tilt,ut)[0,1]) if np.std(tilt)>.01 and np.std(ut)>.01 else 0.0
        rates=np.sqrt(np.mean((rate-np.interp(grid+shift,u['wt'],u['rate']))**2)) if u['wt'] is not None else np.nan
        volts=np.sqrt(np.nanmean((voltage-np.interp(grid+shift,u['bt'],u['voltage']))**2))
        if not np.isfinite(volts):
            continue
        score=angular+.03*(rates if np.isfinite(rates) else 100)+volts
        row=dict(ulog=u['path'],segment=u['segment'],ulog_arm_boot_s=u['start_boot_s'],
                 duration_difference_s=round(duration-u['duration_s'],4),
                 alignment_shift_s=round(float(shift),3),tilt_rmse_deg=round(float(angular),5),
                 lateral_rate_rmse_dps=round(float(rates),4),voltage_rmse_V=round(float(volts),5),score=round(float(score),6))
        row['tilt_correlation']=round(correlation,6)
        if best is None or score<best['score']:
            best=row
    return best


def classify(candidates):
    if not candidates:
        return 'no matching local ULog established'
    best=candidates[0]
    unique=len(candidates)<2 or candidates[1]['score']>best['score']*3+.05
    if (abs(best['duration_difference_s'])<.1 and abs(best['alignment_shift_s'])<.1
        and best['tilt_rmse_deg']<.12 and best['lateral_rate_rmse_dps']<5
        and best['voltage_rmse_V']<.15 and best['tilt_correlation']>.98 and unique):
        return 'trace-supported association'
    if best['score']<1 and best['tilt_correlation']>.9:
        return 'candidate: manual review required'
    return 'no matching local ULog established'


def main():
    ulogs=[seg for p in sorted((ROOT/'logs/px4').glob('*.ulg')) for seg in load_ulog(p)]
    results=[]
    for p in walk(ROOT/'logs/pi'):
        if p.name!='controller.csv':continue
        d=read(p)
        if 'armed' not in d or 'tilt_deg' not in d:continue
        if np.any(np.diff(d['t_s'])<=0):
            results.append(dict(run=p.parent.relative_to(ROOT).as_posix(),status='time resets: manual alignment required',candidates=[]))
            continue
        for n,(left,right) in enumerate(segments(d['armed']>0)):
            a=float(d['t_s'][left]);b=float(d['t_s'][right])
            candidates=[r for u in ulogs if (r:=compare(d,a,b,u)) is not None]
            candidates.sort(key=lambda r:r['score'])
            status=classify(candidates)
            results.append(dict(run=p.parent.relative_to(ROOT).as_posix(),armed_segment=n,
                                observed_duration_s=round(b-a,4),status=status,candidates=candidates[:3]))
    p=DEST/'ulog_coverage.json'
    if p.is_symlink() or p.parent.is_junction():raise ValueError('linked output')
    p.write_text(json.dumps(results,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    for r in results:
        if '20261010_' in r['run']:
            print(r['run'].split('/')[-1],r['status'],r['candidates'][:1])


if __name__=='__main__':
    main()
