"""Focused same-gain comparison, retaining the team's R9 slack-line observation.

Excursion windows are selected retrospectively. Their input forces are not
matched. Source camera/controller offsets remain the published event estimates.
"""
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml

from flight_evidence import RUNS
from flight_report import read
from verify_cleanup import local

OUT=local('out/r6b_r9_review_20261028')
WEIGHT=11.510073
WINDOWS={'R6b':(61.2,61.65,62.75),'R9':(93.4,94.2,96.65)}


def spans(mask):
    edges=np.flatnonzero(np.diff(np.r_[False,mask,False].astype(int)))
    return list(zip(edges[::2],edges[1::2]))


def world_tilt(d):
    """Rotation vector taking world vertical to the logged body-z direction."""
    x,y,z=np.radians([d['pitch_deg'],d['yaw_deg'],d['roll_deg']])
    nx=np.cos(z)*np.sin(y)*np.cos(x)+np.sin(z)*np.sin(x)
    ny=np.sin(z)*np.sin(y)*np.cos(x)-np.cos(z)*np.sin(x)
    nz=np.cos(y)*np.cos(x)
    horizontal=np.hypot(nx,ny)
    scale=np.arctan2(horizontal,nz)/np.maximum(horizontal,1e-12)
    return np.degrees(np.column_stack((-ny*scale,nx*scale)))


def summary(d,mask):
    t=d['time'];err=np.hypot(d['err_x_deg'],d['err_y_deg']);rate=np.hypot(d['rate_x_dps'],d['rate_y_dps'])
    return dict(sampled_span_s=sum(float(t[b-1]-t[a]) for a,b in spans(mask)),
                tilt_max_deg=float(d['tilt_deg'][mask].max()),
                tracking_error_rms_deg=float(np.sqrt(np.mean(err[mask]**2))),
                lateral_rate_max_dps=float(rate[mask].max()),
                gimbal_saturated_sample_fraction=float(d['sat_gimbal'][mask].mean()),
                requested_weight_min=float(d['thrust_N'][mask].min()/WEIGHT),
                requested_weight_max=float(d['thrust_N'][mask].max()/WEIGHT),
                voltage_min=float(d['battery_V'][mask].min()),voltage_median=float(np.median(d['battery_V'][mask])))


def excursion(d,start,first_end,end):
    t=d['time'];v=world_tilt(d)
    first=np.flatnonzero((t>=start)&(t<first_end))
    peak=first[np.argmax(d['tilt_deg'][first])]
    direction=v[peak]/np.linalg.norm(v[peak]);projected=v@direction
    later=np.flatnonzero((t>=t[peak])&(t<end));other=later[np.argmin(projected[later])]
    crossings=later[(projected[later]<=0)]
    zero=int(crossings[0]) if len(crossings) else None
    before_cut=np.flatnonzero((t>=start)&(d['thrust_N']<.9*WEIGHT))
    clamp=(d['gimbal_inner_deg']<=-6.979)&(d['phase']==3)&(d['armed']==1)
    clamp_spans=[(float(t[a]),float(t[b-1])) for a,b in spans(clamp) if start<=t[a]<end]
    result=dict(window_after_arm_s=[start,end],first_peak_s=float(t[peak]),first_peak_tilt_deg=float(d['tilt_deg'][peak]),
                opposite_peak_s=float(t[other]),opposite_projected_tilt_deg=float(projected[other]),
                opposite_total_tilt_deg=float(d['tilt_deg'][other]),
                rebound_ratio=float(-projected[other]/projected[peak]),
                first_lobe_lateral_rate_peak_dps=float(np.hypot(d['rate_x_dps'][first],d['rate_y_dps'][first]).max()),
                first_thrust_below_0_9_weight_s=float(t[before_cut[0]]) if len(before_cut) else None,
                negative_inner_limit_spans_s=clamp_spans,
                stats=summary(d,(t>=start)&(t<end)))
    drops=np.flatnonzero((t>=start)&(d['thrust_N']/WEIGHT < d['thrust_N'][np.searchsorted(t,start)]/WEIGHT-.005))
    result['first_requested_thrust_drop_over_0_005_weight_s']=float(t[drops[0]]) if len(drops) else None
    if zero is not None:
        result['first_projection_crossing']=dict(time_s=float(t[zero]),total_tilt_deg=float(d['tilt_deg'][zero]),
             lateral_rate_dps=float(np.hypot(d['rate_x_dps'][zero],d['rate_y_dps'][zero])),
             inner_command_deg=float(d['gimbal_inner_deg'][zero]),outer_command_deg=float(d['gimbal_outer_deg'][zero]))
    return result,projected


def main():
    OUT.mkdir(exist_ok=True)
    data={};settings={};provenance={}
    for run in ['R6b','R9']:
        folder=local('logs/pi/20261010_'+RUNS[run]);d=read(folder/'controller.csv')
        d['time']=d['t_s']-d['t_s'][d['armed']==1][0];data[run]=d
        settings[run]={name:yaml.safe_load((folder/'settings'/name).read_text()) for name in ['gains.yaml','flight.yaml','vehicle.yaml','px4.yaml']}
        provenance[run]={name:hashlib.sha256((folder/name).read_bytes()).hexdigest() for name in ['controller.csv','run.txt','settings/gains.yaml','settings/flight.yaml','settings/vehicle.yaml','settings/px4.yaml']}
    a,b=settings['R6b'],settings['R9']
    result=dict(date_kst='2026-10-28',operator_observation=dict(run='R9',statement='The overhead safety string was slack',source='Direct team clarification in this conversation',classification='Reported physical observation; no quantitative tension sensor'),
                source_sha256=provenance,
                unchanged=dict(candidate_profile=a['gains.yaml']['profiles']['candidate']==b['gains.yaml']['profiles']['candidate'],
                               vehicle_settings=a['vehicle.yaml']==b['vehicle.yaml'],px4_settings=a['px4.yaml']==b['px4.yaml'],
                               control_settings=a['flight.yaml']['control']==b['flight.yaml']['control']),
                active_candidate_gains=a['gains.yaml']['profiles']['candidate'],
                throttle_change=dict(old_knee=.5,old_fraction=1.,new_knee=.25,new_fraction=.85,old_near_weight_slope_below=2.,new_near_weight_slope=.4/.75),
                runs={},excursions={},quiet_window_definition='R9 [25,33) s after arm, chosen retrospectively before the first large recorded disturbance; camera approx [15.09,23.09) s +/-0.80 s')
    for run,d in data.items():
        use=(d['armed']==1)&(d['phase']==3)&(d['thrust_N']>0)
        result['runs'][run]=summary(d,use)
        result['runs'][run]['controller_dt_median_s']=float(np.median(d['dt_s'][use]))
        result['runs'][run]['controller_dt_max_s']=float(d['dt_s'][use].max())
        result['runs'][run]['state_age_p99_s']=float(np.percentile(d['state_age_s'][use],99))
        q=d['throttle'];f=d['thrust_N']/WEIGHT
        steady=use&(q>.3)&(q<(.499 if run=='R6b' else .85))&(np.abs(np.r_[0,np.diff(f)])<1e-6)
        coefficients=np.polyfit(q[steady],f[steady],1)
        result['runs'][run]['steady_logged_throttle_fit']=dict(slope=float(coefficients[0]),intercept=float(coefficients[1]),
             rms_residual=float(np.sqrt(np.mean((np.polyval(coefficients,q[steady])-f[steady])**2))),samples=int(steady.sum()))
    result['r9_quiet']=summary(data['R9'],(data['R9']['time']>=25)&(data['R9']['time']<33))
    fig,axs=plt.subplots(4,2,figsize=(13,10),sharex='col')
    for col,(run,(start,first_end,end)) in enumerate(WINDOWS.items()):
        d=data[run];info,projection=excursion(d,start,first_end,end);result['excursions'][run]=info
        t=d['time'];m=(t>=start-.3)&(t<end+.1);x=t-start
        axs[0,col].plot(x[m],projection[m],color='#194A70',label='Signed tilt in initial excursion direction')
        axs[0,col].plot(x[m],d['tilt_deg'][m],color='#087F79',alpha=.65,label='Total estimated tilt')
        axs[0,col].axhline(0,color='grey',lw=.6)
        axs[0,col].set(title=f'{run}: same candidate gains / log onset reference {start:.2f} s',ylabel='Degrees')
        axs[1,col].plot(x[m],np.hypot(d['rate_x_dps'],d['rate_y_dps'])[m],color='#194A70');axs[1,col].set_ylabel('Lateral rate (deg/s)')
        axs[2,col].plot(x[m],d['gimbal_inner_deg'][m],label='Inner');axs[2,col].plot(x[m],d['gimbal_outer_deg'][m],label='Outer');axs[2,col].set_ylabel('Ring request (deg)');axs[2,col].legend(fontsize=8)
        axs[3,col].plot(x[m],d['thrust_N'][m]/WEIGHT,color='#CA662B');axs[3,col].axhline(.9,color='grey',ls=':',lw=.8);axs[3,col].set_ylabel('Requested thrust / weight');axs[3,col].set_xlabel('Seconds after selected excursion reference (different trials)')
        for ax in axs[:,col]:
            ax.grid(alpha=.2);ax.spines[['top','right']].set_visible(False)
    fig.suptitle('R6b amplifies its final return; R9 damps a similar-size excursion\nDifferent unmeasured inputs and support conditions; projections remove heading-axis mixing',fontsize=13)
    fig.tight_layout(rect=(0,0,1,.94));fig.savefig(OUT/'excursion_comparison.png',dpi=180);plt.close(fig)
    fig,axs=plt.subplots(3,1,figsize=(12,7),sharex=True)
    for run,d in data.items():
        m=(d['armed']==1)&(d['thrust_N']>0)
        axs[0].plot(d['time'][m],d['tilt_deg'][m],label=run,lw=.8)
        axs[1].plot(d['time'][m],d['thrust_N'][m]/WEIGHT,label=run,lw=.8)
        axs[2].plot(d['time'][m],d['battery_V'][m],label=run,lw=.8)
    axs[0].axvspan(25,33,color='#087F79',alpha=.12,label='R9 newly selected quiet interval')
    for ax,label in zip(axs,['Tilt (deg)','Requested thrust / weight','Pack voltage (V)']):ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend(fontsize=8)
    axs[-1].set_xlabel('Seconds after each run armed (not a common physical input)')
    fig.suptitle('R9 is a longer sustained recovery demonstration with the same attitude controller')
    fig.tight_layout(rect=(0,0,1,.95));fig.savefig(OUT/'run_comparison.png',dpi=180);plt.close(fig)
    text=json.dumps(result,indent=2)+'\n'
    local('docs/vehicle/data_catalog/r6b_r9_review_20261028.json').write_text(text,encoding='utf-8',newline='\n')
    print(text)


if __name__=='__main__':main()
