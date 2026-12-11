"""Offline attitude-control candidate assay on measured disturbance origins.

Candidates change only a copied attitude controller at the branch origin.
No production settings, hardware commands, deployment, or voltage feedforward.
The model adapter supplies measured initial states and past-only actuator memory;
future recorded attitude reference and thrust are explicit external conditions.
"""
from __future__ import annotations

import argparse
import copy
from dataclasses import replace
import json
import math
from pathlib import Path
import sys

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'out/disturbance_attitude_review/control'
sys.path.insert(0, str(ROOT/'src/tvc_control'))
from tvc_control.control.experimental import ExperimentalAttitudeController
from tvc_control.control.pid import PID
from historical_control import is_historical_bounded_attitude

# Frozen before any candidate forecast. The current-profile reference is an
# extra U135-only comparison, not a fitted tenth candidate; U139 duplicates it.
CANDIDATES = {
    'flown_baseline': dict(kind='reference', label='Run-specific flown fast_plus'),
    'fast_profile': dict(kind='profile', label='Existing fast profile', kp_angle=2., kp_rate=8., ki_rate=4.8,
                         i_accel_limit=2., command_lowpass_hz=5.),
    'angle_p_2': dict(kind='isolated_gain', label='Angle P only: 2.0', kp_angle=2.),
    'angle_p_2_5': dict(kind='isolated_gain', label='Angle P only: 2.5', kp_angle=2.5),
    'rate_p_8': dict(kind='isolated_gain', label='Rate P only: 8', kp_rate=8.),
    'rate_p_10': dict(kind='isolated_gain', label='Rate P only: 10', kp_rate=10.),
    'rate_i_3_5': dict(kind='isolated_gain', label='Rate I only: 3.5', ki_rate=3.5),
    'rate_i_6': dict(kind='isolated_gain', label='Rate I only: 6', ki_rate=6.),
    'transient_i_freeze': dict(kind='control_hypothesis', label='Freeze lateral I during fast motion',
                               freeze_lateral_rate_dps=10.),
    'current_fast_plus_reference': dict(kind='extra_U135_reference', label='Current fast_plus / I cap 3',
        kp_angle=2.25, kp_rate=9., ki_rate=4.8, i_accel_limit=3., command_lowpass_hz=5.),
}


class GuardedPID(PID):
    """Additional offline I hold; P, D and previous-error update are unchanged."""
    _offline_freeze = False

    def update(self, err, dt, freeze=False):
        return super().update(err, dt, freeze=freeze or self._offline_freeze)


class TransientFreezeAttitude(ExperimentalAttitudeController):
    """Keep the learned lateral bias while body lateral rate exceeds 10deg/s.

    This is a research hypothesis, not another implementation of anti-windup.
    During the gate it also blocks otherwise-permitted integral unwinding.
    The existing directional allocation anti-windup resumes unchanged outside it.
    No hysteresis is added; switching count is reported to expose possible chatter.
    """
    def desired_moment(self, q, omega, pitch_des, yaw_des, roll_des, dt,
                       roll_hold=True, hold_integrators=False, tilt_offset=(0.,0.)):
        active = math.hypot(float(omega[0]),float(omega[1])) > math.radians(self._offline_gate_dps)
        previous = getattr(self, '_offline_i_guard_active', False)
        self._offline_i_guard_transitions = getattr(self, '_offline_i_guard_transitions', 0) + int(active!=previous)
        self._offline_i_guard_active = active
        for pid in (self.pid_pitch_rate,self.pid_yaw_rate):
            pid._offline_freeze = active
        moment = super().desired_moment(q,omega,pitch_des,yaw_des,roll_des,dt,
            roll_hold=roll_hold,hold_integrators=hold_integrators,tilt_offset=tilt_offset)
        self.last_integral_inhibited = tuple(bool(v or active) for v in self.last_integral_inhibited)
        return moment


def configure_attitude(attitude, name):
    """Transform a branch-local attitude object without resetting its history.

    The caller must deep-copy the flown snapshot first. Changing Ki preserves
    its angular-acceleration contribution, except where the selected integral
    bound explicitly requires clipping (notably fast's cap2 on U139 cap3).
    """
    if not (isinstance(attitude, ExperimentalAttitudeController) or is_historical_bounded_attitude(attitude)):
        raise TypeError('This assay expects the verified flown bounded-I attitude implementation')
    config=CANDIDATES[name]
    before=tuple(float(pid.ki*pid.integral) for pid in (attitude.pid_pitch_rate,attitude.pid_yaw_rate))
    old_limits=tuple(float(v) for v in attitude.integral_limit_rad_s2)
    gain_changes={key:config[key] for key in ('kp_angle','kp_rate','ki_rate','i_accel_limit','command_lowpass_hz') if key in config}
    attitude.gains=replace(attitude.gains,**gain_changes)
    for pid in (attitude.pid_pitch_angle,attitude.pid_yaw_angle):
        if 'kp_angle' in config:pid.kp=float(config['kp_angle'])
    limits=((float(config['i_accel_limit']),)*2 if 'i_accel_limit' in config else old_limits)
    attitude.integral_limit_rad_s2=limits
    for pid,contribution,limit in zip((attitude.pid_pitch_rate,attitude.pid_yaw_rate),before,limits):
        if 'kp_rate' in config:pid.kp=float(config['kp_rate'])
        if 'ki_rate' in config:pid.ki=float(config['ki_rate'])
        pid.i_limit=limit/abs(pid.ki) if pid.ki else 0.
        retained=float(np.clip(contribution,-limit,limit))
        pid.integral=retained/pid.ki if pid.ki else 0.
    if 'command_lowpass_hz' in config:
        for filt in (attitude.lowpass_x,attitude.lowpass_y):filt.cutoff_hz=float(config['command_lowpass_hz'])
    attitude._offline_i_guard_active=False
    attitude._offline_i_guard_transitions=0
    if 'freeze_lateral_rate_dps' in config:
        attitude.__class__=TransientFreezeAttitude
        attitude._offline_gate_dps=float(config['freeze_lateral_rate_dps'])
        for pid in (attitude.pid_pitch_rate,attitude.pid_yaw_rate):
            pid.__class__=GuardedPID
            pid._offline_freeze=False
    after=tuple(float(pid.ki*pid.integral) for pid in (attitude.pid_pitch_rate,attitude.pid_yaw_rate))
    attitude._offline_switch=dict(candidate=name,integral_accel_before=before,integral_accel_after=after,
        integral_accel_change=tuple(b-a for a,b in zip(before,after)),limits_before=old_limits,limits_after=limits,
        memory='All filter/notch states, previous errors, allocator state and physical actuator memory retained. No reset.')
    return attitude


def candidate_names(run):
    return [name for name in CANDIDATES if name!='current_fast_plus_reference' or run=='U135']


def protocol():
    return dict(candidates=CANDIDATES,production_changed=False,hardware_commands=False,
        candidate_selection='Fixed before reading candidate forecasts; no subsequent coefficient or threshold sweep.',
        baseline='Per-run flown fast_plus: U135 integral cap2, U139 cap3. Current cap3 is a separately labelled U135-only reference.',
        initialization='Common measured physical state and actual actuator prefix, plus copied historical flown controller memory. Gains switch at origin; no reset. Ki change preserves ki*integral, clipped only by explicit selected cap.',
        limits='Calibrated ring/PWM/force limits, mapping, rate filter, torque allocator unchanged; existing fast profile includes its own integral cap2. No deployed voltage compensation.',
        freeze='At body lateral angular-speed norm>10deg/s freeze BOTH lateral I updates, including unwinding. Keep P,D,axial I running. Existing signed saturation anti-windup remains. No hysteresis; report guard switching count.',
        comparison='Attitude-only conditional assay. Recorded external attitude reference and thrust request may be inputs; future actual q,rate,position cannot drive the forecast.',
        literature='Existing signed saturation anti-windup already serves the principle in PX4 v1.17 rate_control.cpp; it is not added again.',
        px4_source='https://raw.githubusercontent.com/PX4/PX4-Autopilot/v1.17.0/src/lib/rate_control/rate_control.cpp',
        reference_studies=['docs/vehicle/r6b_r9_braking_20261103.md','docs/vehicle/model_update_and_next_gain_20261104.md'])


def write_protocol():
    OUT.mkdir(parents=True,exist_ok=True)
    dest=OUT/'candidate_protocol.json'
    value=json.dumps(protocol(),indent=2)+'\n'
    if dest.exists() and dest.read_text()!=value:
        raise RuntimeError('Refusing to overwrite the frozen candidate protocol')
    dest.write_text(value,encoding='utf-8',newline='\n')
    print('Frozen candidate protocol:',dest)


def build_jobs(validation_protocol):
    definitions={run:{e['id']:e for e in json.loads((ROOT/path).read_text())['event_definitions']}
        for run,path in {'U135':'out/u135_review/events/initial_conditions.json',
                         'U139':'out/u139_model_review/events/initial_conditions.json'}.items()}
    jobs=[]
    for item in validation_protocol['training']:
        run,event=item['run'],item['event'];e=definitions[run][event]
        for category,origin in [('training_late',item['response_origin_arm_s']),
                                ('training_early',e['nominal_post_peak_start_arm_s'])]:
            jobs.append(dict(run=run,event=event,category=category,origin=float(origin),
                end=min(float(origin)+3.,float(e['end']))))
    for item in validation_protocol['heldout']['primary']:
        jobs.append(dict(run=item['run'],event=item['event'],category='heldout_primary',
            origin=float(item['origin_arm_s']),end=float(item['end_arm_s'])))
    for category in ('early_sensitivity','stress'):
        for item in validation_protocol['heldout'][category]:
            for origin in item['origins_arm_s']:
                jobs.append(dict(run=item['run'],event=item['event'],category='heldout_'+category,
                    origin=float(origin),end=float(item['end_arm_s'])))
    for j,job in enumerate(jobs):job['job_id']=f"{job['run']}_{job['event']}_{job['origin']:.4f}"
    return jobs


def axis(q):
    w,x,y,z=np.asarray(q,float).T
    return np.column_stack((2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)))


def sustained(t,condition,hold=.5):
    start=None
    for tt,yes in zip(t,condition):
        if not yes:start=None;continue
        if start is None:start=float(tt)
        if tt-start>=hold-1e-9:return start
    return None


def metrics(trace):
    """No position/height score: this is the prescribed-thrust inner-loop assay."""
    from tvc_control.control.mathx import euler_to_quat
    t=trace.arm_s.to_numpy()-trace.arm_s.iloc[0]
    duration=float(t[-1])
    dt=np.diff(t)
    e=trace.target_pointing_error_deg.to_numpy()
    rate=np.degrees(np.hypot(trace.wx,trace.wy).to_numpy())
    target=np.array([euler_to_quat(math.radians(p),math.radians(y),0.)
                     for p,y in zip(trace.reference_pitch_deg,trace.reference_yaw_deg)])
    a=axis(trace[['qw','qx','qy','qz']].to_numpy());r=axis(target)
    direction=a[0]-np.dot(a[0],r[0])*r[0]
    if np.linalg.norm(direction)>1e-8:
        direction/=np.linalg.norm(direction)
        projection=np.degrees(np.arctan2((a-r)@direction,np.sum(a*r,axis=1)))
        overshoot=float(max(0.,-projection.min()))
    else:overshoot=None
    tail=t>=max(0.,duration-1.)
    tail_half=t>=max(0.,duration-.5)
    settled=(e<2.)&(rate<10.)
    settle=sustained(t,settled)
    tail_e=e[tail];tail_rate=rate[tail]
    rings=trace[['gimbal_inner_deg','gimbal_outer_deg']].to_numpy()
    increments=np.diff(rings,axis=0)
    guard=trace.integral_guard_active.to_numpy().astype(bool)
    return dict(duration_s=duration,stop_reason=trace.attrs.get('stop_reason','unknown'),
        peak_pointing_error_deg=float(e.max()),peak_body_tilt_deg=float(trace.tilt_deg.max()),
        peak_lateral_rate_dps=float(rate.max()),
        pointing_integral_deg_s=float(np.trapezoid(e,t)),
        mean_pointing_error_deg=float(np.trapezoid(e,t)/duration) if duration>0 else float(e[0]),
        opposite_side_projected_error_deg=overshoot,
        settling_start_s=settle,settling_confirm_s=None if settle is None else settle+.5,
        terminal_halfsecond_settled=bool(duration>=.5 and settled[tail_half].all()),
        gimbal_saturation_s=float(np.sum(trace.sat_gimbal.to_numpy()[:-1]*dt)),
        gimbal_saturation_fraction=float(np.sum(trace.sat_gimbal.to_numpy()[:-1]*dt)/duration) if duration>0 else 0.,
        gimbal_total_variation_deg=float(np.linalg.norm(increments,axis=1).sum()),
        peak_inner_command_deg=float(abs(trace.gimbal_inner_deg).max()),
        peak_outer_command_deg=float(abs(trace.gimbal_outer_deg).max()),
        late_window_duration_s=float(t[tail][-1]-t[tail][0]),
        late_pointing_error_mean_deg=float(tail_e.mean()),
        late_pointing_error_peak_to_peak_deg=float(np.ptp(tail_e)),
        late_pointing_error_ac_rms_deg=float(np.sqrt(np.mean((tail_e-tail_e.mean())**2))),
        late_lateral_rate_rms_dps=float(np.sqrt(np.mean(tail_rate**2))),
        initial_integral_x_accel=float(trace.integral_x_accel.iloc[0]),
        initial_integral_y_accel=float(trace.integral_y_accel.iloc[0]),
        final_integral_x_accel=float(trace.integral_x_accel.iloc[-1]),
        final_integral_y_accel=float(trace.integral_y_accel.iloc[-1]),
        integral_guard_transitions=int(trace.integral_guard_transitions.iloc[-1]),
        integral_guard_fraction=float(np.sum(guard[:-1]*dt)/duration) if duration>0 else 0.,
        projected_error_definition='Signed pointing error projected on initial body-thrust-axis departure tangent; opposite side relative to prescribed reference. Not a pure static step when reference moves.')


def write_new_json(path,value):
    if not path.resolve().is_relative_to(OUT.resolve()):raise ValueError(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')


def main():
    import disturbance_attitude_model as model_api
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    write_protocol()
    model_path=ROOT/'out/disturbance_attitude_review/model/frozen_models.json'
    if not model_path.exists():raise SystemExit('Waiting for frozen models; no gain grid run.')
    validation_path=ROOT/'out/disturbance_attitude_review/validation/protocol.json'
    validation=json.loads(validation_path.read_text())
    frozen=json.loads(model_path.read_text())
    models=[model_api.AttitudeModel.from_dict(v) for v in frozen['models']]
    jobs=build_jobs(validation)
    sensitivity_cases={('U135','push_1'),('U135','push_2'),('U139','push_2')}
    sensitivity_candidates=('flown_baseline','fast_profile','transient_i_freeze')
    reference_jobs=[job for job in jobs if (job['run'],job['event']) in sensitivity_cases and
                    job['category'] in ('training_early','heldout_early_sensitivity') and
                    abs(job['origin']-{'U135':{'push_1':60.2829,'push_2':96.173},
                                      'U139':{'push_2':86.5097}}[job['run']][job['event']])<.005]
    assay=dict(jobs=jobs,reference_sensitivity_jobs=reference_jobs,
        reference_sensitivity_candidates=sensitivity_candidates,
        candidate_protocol_sha256=hashlib.sha256((OUT/'candidate_protocol.json').read_bytes()).hexdigest(),
        model_source_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest(),
        validation_protocol_sha256=hashlib.sha256(validation_path.read_bytes()).hexdigest(),
        ranking='Mean pointing error is the ranking column; independent overshoot/rate/settling/saturation/late oscillation are reported as tradeoffs. Equal event weight after averaging correlated origins. No threshold or coefficient revision from heldout scores.',
        settling='Target pointing error<2deg and body lateral angular speed<10deg/s for0.5s; also report final0.5s continuously below both. Short strong-event windows cannot demonstrate long-term stability.',
        reference_test='Preselected3earlycases, baseline/fast/transientIhold, all3plants, targetfrozenatbranch; main grid uses recorded proxyreference.')
    write_new_json(OUT/'assay_protocol.json',assay)
    protected=json.loads((ROOT/'out/u139_cap_review/production_unchanged_snapshot.json').read_text())
    before={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in protected}
    contexts={run:model_api.load_run(run) for run in ('U135','U139')}
    for run,context in contexts.items():
        model_api.prepare_run(context,[j['origin'] for j in jobs if j['run']==run])
    results=[];traces={};switches=[]
    configurations=[(job,'recorded',candidate_names(job['run'])) for job in jobs]
    configurations += [(job,'frozen',sensitivity_candidates) for job in reference_jobs]
    for job,refmode,names in configurations:
        context=contexts[job['run']]
        for plant in models:
            for name in names:
                switch=[]
                def transform(att):
                    att=configure_attitude(att,name)
                    switch.append(copy.deepcopy(att._offline_switch))
                    return att
                trace=model_api.forecast(context,job['origin'],job['end'],plant,
                    mode='feedback',controller_transform=transform,reference_mode=refmode)
                label=dict(**job,model=plant.name,candidate=name,reference_mode=refmode)
                stats=metrics(trace)
                results.append(dict(label,**stats))
                switches.append(dict(label,**switch[0]))
                key=(job['job_id'],plant.name,name,refmode)
                traces[key]=trace
                filename=f"{job['job_id']}_{plant.name}_{name}_{refmode}.csv"
                trace.to_csv(OUT/filename,index=False,lineterminator='\n')
        print('Completed',job['job_id'],refmode,flush=True)
    result=pd.DataFrame(results)
    result.to_csv(OUT/'metrics.csv',index=False,lineterminator='\n')
    write_new_json(OUT/'initial_switches.json',switches)
    # Recompute paired metrics on common horizons if either branch hits the
    # angular model-domain stop. Do not compare a short failure's IAE with3s.
    paired=[]
    for row in results:
        if row['candidate']=='flown_baseline':continue
        key=(row['job_id'],row['model'],row['candidate'],row['reference_mode'])
        baseline_key=(row['job_id'],row['model'],'flown_baseline',row['reference_mode'])
        candidate,baseline=traces[key],traces[baseline_key]
        end=min(candidate.arm_s.iloc[-1],baseline.arm_s.iloc[-1])
        cm=metrics(candidate[candidate.arm_s<=end].copy())
        bm=metrics(baseline[baseline.arm_s<=end].copy())
        label={k:row[k] for k in ('run','event','category','origin','end','job_id','model','candidate','reference_mode')}
        record=dict(label,common_duration_s=cm['duration_s'],
            candidate_stopped_earlier=bool(candidate.arm_s.iloc[-1]<baseline.arm_s.iloc[-1]-1e-8),
            mean_error_ratio=cm['mean_pointing_error_deg']/max(bm['mean_pointing_error_deg'],1e-9),
            mean_error_change_deg=cm['mean_pointing_error_deg']-bm['mean_pointing_error_deg'],
            peak_rate_change_dps=cm['peak_lateral_rate_dps']-bm['peak_lateral_rate_dps'],
            saturation_time_change_s=cm['gimbal_saturation_s']-bm['gimbal_saturation_s'],
            opposite_side_change_deg=(None if cm['opposite_side_projected_error_deg'] is None or bm['opposite_side_projected_error_deg'] is None
                                      else cm['opposite_side_projected_error_deg']-bm['opposite_side_projected_error_deg']),
            late_rate_rms_change_dps=cm['late_lateral_rate_rms_dps']-bm['late_lateral_rate_rms_dps'])
        # Immediate commands share the same measured state and flown history.
        initial_delta=np.linalg.norm(candidate[['gimbal_inner_deg','gimbal_outer_deg']].iloc[0].to_numpy()-
                                     baseline[['gimbal_inner_deg','gimbal_outer_deg']].iloc[0].to_numpy())
        record.update(initial_gimbal_command_difference_deg=float(initial_delta),
            initial_both_saturated=bool(candidate.sat_gimbal.iloc[0] and baseline.sat_gimbal.iloc[0]))
        paired.append(record)
    pairs=pd.DataFrame(paired);pairs.to_csv(OUT/'paired_metrics.csv',index=False,lineterminator='\n')
    ranks=result.copy()
    ranks['mean_error_rank']=ranks.groupby(['job_id','model','reference_mode']).mean_pointing_error_deg.rank(method='min')
    ranks.to_csv(OUT/'ranks.csv',index=False,lineterminator='\n')
    eventmean=pairs[pairs.reference_mode=='recorded'].groupby(['run','event','category','model','candidate']).mean_error_ratio.mean().reset_index()
    eventmean.to_csv(OUT/'event_model_error_ratios.csv',index=False,lineterminator='\n')
    summary=eventmean.groupby(['category','model','candidate']).mean_error_ratio.agg(['mean','min','max','count']).reset_index()
    summary.to_csv(OUT/'category_summary.csv',index=False,lineterminator='\n')
    # Full candidate plots avoid hiding a poor alternative behind a winner plot.
    colors=plt.get_cmap('tab10')
    for job in jobs:
        for plant in models:
            fig,axs=plt.subplots(4,1,figsize=(10.5,11),sharex=True)
            for k,name in enumerate(candidate_names(job['run'])):
                tr=traces[(job['job_id'],plant.name,name,'recorded')]
                t=tr.arm_s-tr.arm_s.iloc[0]
                values=[tr.target_pointing_error_deg,np.degrees(np.hypot(tr.wx,tr.wy)),
                        tr.gimbal_inner_deg,tr.gimbal_outer_deg]
                for ax,y in zip(axs,values):
                    ax.plot(t,y,color='black' if name=='flown_baseline' else colors(k%10),
                            lw=2. if name=='flown_baseline' else .95,label=name)
            for ax,label in zip(axs,('Target pointing error (deg)','Lateral rate (deg/s)',
                                    'Inner command (deg)','Outer command (deg)')):
                ax.set_ylabel(label);ax.grid(alpha=.2)
            axs[0].legend(fontsize=6.8,ncol=2);axs[-1].set_xlabel('Seconds after measured-state origin')
            fig.suptitle(f"{job['job_id']} / {plant.name} / {job['category']}")
            fig.text(.5,.01,'Conditional attitude assay: recorded thrust/reference; common past memory; unchanged actuator limits. No position or height outcome claim.',ha='center',fontsize=7.5)
            fig.tight_layout(rect=(0,.025,1,.96));fig.savefig(OUT/f"{job['job_id']}_{plant.name}.png",dpi=135);plt.close(fig)
    after={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in protected}
    assert before==after
    sources=[Path(__file__),Path(model_api.__file__),model_path,validation_path,OUT/'candidate_protocol.json',
             ROOT/'src/tvc_control/tvc_control/control/experimental.py',ROOT/'src/tvc_control/tvc_control/control/pid.py']
    write_new_json(OUT/'results.json',dict(branches=len(results),jobs=len(jobs),models=frozen['models'],
        selected_model=frozen.get('selected_model'),production_unchanged_sha256=after,
        sources={str(p.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
        limits=['Counterfactual conditional responses, not observed alternate-gain flights.',
            'Past-only common memory with gains changed atorigin is not a prediction of an entire flight started on new gains.',
            'Early origins may still contain handforce; report conservative origins and model dependence.',
            'All candidate metrics use prescribed reference/thrust; position and altitude are excluded.',
            'Guard gate freezes unwinding as well as newbias learning. Switching counts expose possible chatter; no gate retuning.']))
    print(summary.to_string(index=False),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol-only',action='store_true')
    args=parser.parse_args()
    if args.protocol_only:write_protocol()
    else:main()
