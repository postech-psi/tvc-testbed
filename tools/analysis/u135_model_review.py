"""Frozen cross-flight U135 response review; offline, no parameter fitting.

U135 archived controller modules/settings, U139 physical/voltage model, and an
optional frozen U139 residual are evaluated on every video-supported episode.
Continued contact is an explicitly input-conditioned diagnostic, not recovery.
"""
import argparse
import copy
from collections import deque
import json
import math
from pathlib import Path
import sys

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

import u139_model_review as base
from historical_control import historical_modules as load_historical_modules

ROOT = base.ROOT
OUT = ROOT / 'out/u135_review/simulation'
RUN = ROOT / 'logs/pi/20261106_102406_station_fast_plus_20261106_192630'
NAV = ROOT / 'out/u135_review/navigation/aligned_navigation.csv'
NAV_EVIDENCE = ROOT / 'out/u135_review/navigation/evidence.json'
EVENTS = ROOT / 'out/u135_review/events/initial_conditions.json'
ARCHIVE = ROOT / 'logs/bench/20261106_gps_hold_field_update/payload.tgz'
MANIFEST = ROOT / 'logs/bench/20261106_gps_hold_field_update/manifest.json'
INNER_MANIFEST = ROOT / 'logs/bench/20261106_runtime_controls/controls_pi_manifest.json'
BIAS_SOURCE = ROOT / 'out/u139_model_review/simulation/prefix_replay.json'
VARIANTS = ('voltage', 'voltage_bias')
STATE_COLUMNS = ['x','y','z','vx','vy','vz','qw','qx','qy','qz','wx','wy','wz']


def write_json(name, value):
    path = OUT / name
    if not path.resolve().is_relative_to(OUT.resolve()):
        raise ValueError(path)
    for part in (path, *path.parents):
        if part == ROOT:
            break
        if part.is_symlink() or (hasattr(part, 'is_junction') and part.is_junction()):
            raise ValueError(part)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False)+'\n',
                    encoding='utf-8', newline='\n')


def historical_modules():
    """Exact archived laws; never reconstruct history from mutable production code."""
    return load_historical_modules('u135')


def dataset():
    modules, provenance = historical_modules()
    flight, position, sequence = (modules[n] for n in ('flight','position','sequence'))
    class PrefixPositionHold(position.PositionHold):
        prefix_target = None
        def update(self, *args, **kwargs):
            target = super().update(*args, **kwargs)
            if self.prefix_target is not None and target is not None:
                self.pitch_yaw = tuple(self.prefix_target)
                return self.pitch_yaw
            return target
    d = pd.read_csv(RUN/'controller.csv', comment='#')
    if not d.position_test_active.eq(0).all():
        raise ValueError('Inactive motion fallback cannot reproduce active U135 position tests')
    d['arm_s'] = d.t_s-float(d.loc[d.armed.eq(1),'t_s'].iloc[0])
    targets = base.target_tilt(d)
    d['reconstructed_pitch_target_deg'],d['reconstructed_yaw_target_deg'] = targets.T
    nav = pd.read_csv(NAV)
    if len(nav) != len(d) or not np.allclose(nav['T'],d.arm_s,rtol=0,atol=1e-8):
        raise ValueError('U135 navigation must have exact native Pi timestamps')
    for col in ('nav_x_m','nav_y_m','nav_vx_mps','nav_vy_mps'):
        d[col] = nav[col].to_numpy()
    q = np.array([base.euler_to_quat(*a) for a in np.radians(d[['pitch_deg','yaw_deg','roll_deg']].to_numpy())])
    x = np.column_stack((d[['x_m','y_m','z_m']],d[['nav_vx_mps','nav_vy_mps','climb_mps']],q,
                         np.radians(d[['rate_x_dps','rate_y_dps','rate_z_dps']])))
    p = base.load_vehicle_params(str(RUN/'settings/vehicle.yaml'))
    cfg = base.load_flight(RUN/'settings/flight.yaml')
    profile = sequence.FlightProfile(**dict(cfg['flight'],vertical='stick'))
    ctrl = flight.FlightController(p,base.load_gains('fast_plus',RUN/'settings/gains.yaml'),profile,
        position_hold_settings=position.PositionHoldSettings(**cfg['navigation']),
        altitude_hold_settings=sequence.AltitudeHoldSettings(**cfg['altitude_hold']),
        **dict(cfg['control'],pilot_lean_supported=True))
    ctrl.position_hold.__class__ = PrefixPositionHold
    return d,x,p,ctrl,base.load(RUN/'settings/vehicle.yaml'),provenance


def transferred_bias():
    original = json.loads(BIAS_SOURCE.read_text(encoding='utf-8'))['bias']
    frame = json.loads(NAV_EVIDENCE.read_text(encoding='utf-8'))['transfer_from_U139']
    force = np.array(original['force_world_N'])
    force[:2] = force[:2] @ np.array(frame['row_matrix'])
    return dict(force_world_N=force.tolist(),moment_body_Nm=original['moment_body_Nm'],
        original_U139=original,meaning='Frozen later-flight residual transferred as fixed NED force and body-fixed moment; not a U135 fit or identified physical disturbance.')


def control_step(ctrl, x, row, previous=None, observed=False):
    if observed:
        # All observed selections are prefix-only. Historical PositionHold has
        # no outer integrator; setting an unused attribute is avoided here.
        pe = bool(row.position_hold_enabled)
        if previous is None or pe != bool(previous.position_hold_enabled):
            if pe:
                ctrl.position_hold.reference_xy = (float(row.position_reference_x_m),float(row.position_reference_y_m))
                ctrl.position_hold.valid = True
                ctrl.position_hold.enabled = True
                ctrl.position_hold._armed = bool(row.armed)
                ctrl.position_hold._reset_key = (0,0,0)
            else:
                ctrl.request_position_hold(False)
        ae = bool(row.altitude_hold_enabled)
        changed = previous is None or ae != bool(previous.altitude_hold_enabled)
        target_changed = previous is None or row.altitude_hold_target_m != previous.altitude_hold_target_m
        if changed or (ae and target_changed):
            if ae:
                ctrl._altitude_target = float(row.altitude_hold_target_m)
                if not ctrl._altitude_enabled:
                    ctrl.controller.altitude.reset()
                    ctrl._altitude_throttle = float(row.throttle)
                    ctrl._altitude_enabled = True
            elif ctrl._altitude_enabled:
                ctrl.request_altitude_hold(False)
        target = np.radians((row.reconstructed_pitch_target_deg,row.reconstructed_yaw_target_deg))
        ctrl.position_hold.prefix_target = tuple(target) if np.isfinite(target).all() else None
    t = float(row.arm_s)
    pilot = base.Pilot(float(row.throttle) if np.isfinite(row.throttle) else None,
                       float(row.stick_right),float(row.stick_forward))
    engaged = bool(row.armed and row.offboard) if observed else True
    armed = bool(row.armed) if observed else True
    result = ctrl.step(base.state(x,t),float(row.dt_s),engaged,pilot,
        navigation=base.nav_sample(x,t,(row.nav_x_m,row.nav_y_m) if observed else None),
        now_s=t,armed=armed,height_stamp_s=t,height_valid=True)[0]
    ctrl.position_hold.prefix_target = None
    return result


def prepare(d, x, p, controller, vehicle, indices):
    """Reconstruct only pre-origin controller and actuator memory; no U135 fit."""
    ctrl = copy.deepcopy(controller)
    chain = base.make_chain(p,vehicle)
    pending = deque([(-math.inf,((0.,0.),0.,0.))])
    sensor = vehicle.raw['sensors']
    delay = sensor['state_delay_s']+sensor['command_delay_s']
    rows = list(d.itertuples())
    snaps, errors, hidden = {},[],{}
    for i,row in enumerate(rows):
        if i in indices:
            snaps[i] = (copy.deepcopy(ctrl),copy.deepcopy(chain),copy.deepcopy(pending))
            # Base summarizer expects a new-revision integral, absent historically.
            att = ctrl.controller.attitude
            hidden[str(row.arm_s)] = dict(initial_state=x[i].tolist(),
                rate_integrals={n:getattr(att,n).integral for n in ('pid_pitch_rate','pid_yaw_rate','pid_roll_rate')},
                altitude_integral=ctrl.controller.altitude.pid_vz.integral,
                lean_rad=list(ctrl._lean),position_reference=list(ctrl.position_hold.reference_xy),
                ground_z=ctrl.sequence.ground_z,altitude_target=ctrl._altitude_target,
                motor_thrust=chain.motor.T,motor_torque=chain.motor.tau_p,
                gimbal_rad=chain.gimbal.delta.tolist(),gimbal_rate=chain.gimbal.rate.tolist(),
                pending_count=len(pending),outer_integrator='Absent in U135 controller')
        if i >= max(indices):
            break
        cmd = control_step(ctrl,x[i],row,rows[i-1] if i else None,True)
        if row.armed and row.phase == 3 and row.thrust_N > 0:
            errors.append((row.arm_s,math.degrees(cmd.gimbal_inner_rad)-row.gimbal_inner_deg,
                           math.degrees(cmd.gimbal_outer_rad)-row.gimbal_outer_deg,cmd.thrust_n-row.thrust_N))
        c = base.command(p,(row.motor_a,row.motor_b),np.radians((row.gimbal_inner_deg,row.gimbal_outer_deg)),row.battery_V,'voltage')
        base.advance(None,chain,pending,row.arm_s,rows[i+1].arm_s-row.arm_s,c,delay,p)
    replay = pd.DataFrame(errors,columns=['arm_s','inner_error_deg','outer_error_deg','thrust_error_N'])
    summary = {label:{c:float(np.sqrt(np.mean(replay.loc[mask,c]**2))) for c in replay.columns[1:]}
               for label,mask in [('all',replay.arm_s>0),('reviewed',replay.arm_s.between(38,105))]}
    return snaps,delay,summary,replay,hidden


def jobs(d, definitions):
    """Censor before explicit target/mode changes, plus visual-contact end."""
    result = []
    for event in definitions:
        for n,t in enumerate(event['candidate_native_arm_s']):
            a = int(np.argmin(np.abs(d.arm_s.to_numpy()-t)))
            end = min(event['end'],float(d.arm_s.iloc[a])+5.)
            b = int(np.searchsorted(d.arm_s,end,side='right')-1)
            changes = []
            # Decisions only select validation windows; these future state flags
            # are never feedback inputs to a forecast.
            for col in ('altitude_hold_target_m','altitude_hold_enabled','position_hold_enabled','offboard','armed','phase'):
                candidates = d.index[(d.index>a)&(d.index<=b)&d[col].ne(d[col].shift())]
                if len(candidates):
                    changes.append((int(candidates[0]),col))
            reason = event['end_censor_reason']
            if changes:
                cut,col = min(changes)
                b = cut-1
                reason = 'Before native '+col+' edge at ARM %.7f'%d.arm_s.iloc[cut]
            if b <= a:
                raise ValueError('No valid post-origin data: '+event['id'])
            result.append(dict(event=event['id'],a=a,b=b,origin_arm_s=float(d.arm_s.iloc[a]),
                end_arm_s=float(d.arm_s.iloc[b]),origin_kind='early_release_estimate' if n==0 else 'conservative_or_second_contact_origin',
                primary=bool(n==1 and event['closed_loop_eligible']),nominal=n==0,
                closed_loop_eligible=event['closed_loop_eligible'],censor_reason=reason))
    return result


def forecast(d,x,p,snapshot,delay,a,b,variant,bias,mode='closed_loop',step=base.STEP):
    if variant not in VARIANTS or mode not in ('closed_loop','input_conditioned'):
        raise ValueError((variant,mode))
    ctrl,chain,pending = copy.deepcopy(snapshot)
    env = base.ConstantWrench(bias['force_world_N'],bias['moment_body_Nm']) if variant=='voltage_bias' else None
    z = x[a].copy()
    rows = list(d.iloc[a:b+1].itertuples())
    ground = float(ctrl.sequence.ground_z)
    trace = []
    stop = 'window_end'
    for k,row in enumerate(rows):
        t = float(row.arm_s)
        cmd = control_step(ctrl,z,row) if mode=='closed_loop' else None
        e = np.degrees(base.quat_to_euler(z[6:10]))
        tilt = math.degrees(math.acos(float(np.clip(1-2*(z[7]**2+z[8]**2),-1,1))))
        outputs = ([cmd.thrust_n,math.degrees(cmd.gimbal_inner_rad),math.degrees(cmd.gimbal_outer_rad),int(cmd.sat_gimbal),int(cmd.sat_thrust)]
                   if mode=='closed_loop' else [row.thrust_N,row.gimbal_inner_deg,row.gimbal_outer_deg,row.sat_gimbal,row.sat_thrust])
        trace.append([t,*z,tilt,*e,z[2]-ground,*outputs])
        if tilt >= 45. or z[2]-ground <= 0.:
            stop = 'tilt45_domain' if tilt>=45. else 'height_zero_proxy_domain'
            break
        if k==len(rows)-1:
            break
        c = (base.command(p,(cmd.motor_a,cmd.motor_b),(cmd.gimbal_inner_rad,cmd.gimbal_outer_rad),row.battery_V,variant)
             if mode=='closed_loop' else base.command(p,(row.motor_a,row.motor_b),np.radians((row.gimbal_inner_deg,row.gimbal_outer_deg)),row.battery_V,variant))
        z = base.advance(z,chain,pending,t,float(rows[k+1].arm_s-t),c,delay,p,env,step)
        if not np.isfinite(z).all():
            raise ValueError('Nonfinite U135 forecast')
    frame = pd.DataFrame(trace,columns=['arm_s',*STATE_COLUMNS,'tilt_deg','pitch_deg','yaw_deg','roll_deg','height_m',
                                         'thrust_N','gimbal_inner_deg','gimbal_outer_deg','sat_gimbal','sat_thrust'])
    frame.attrs['stop_reason'] = stop
    return frame


def protocol(d, provenance):
    definitions = json.loads(EVENTS.read_text(encoding='utf-8'))['event_definitions']
    plan = jobs(d,definitions)
    sources = [RUN/'controller.csv',RUN/'settings/vehicle.yaml',RUN/'settings/flight.yaml',RUN/'settings/gains.yaml',
               NAV,NAV_EVIDENCE,EVENTS,ARCHIVE,MANIFEST,INNER_MANIFEST,BIAS_SOURCE,
               Path(base.__file__),ROOT/'out/u139_model_review/propulsion/voltage_model.py',
               ROOT/'out/u139_model_review/propulsion/voltage_grid.json']
    return dict(run='U135',purpose='Frozen cross-flight, retrospective model evaluation; no parameter fitting or controller changes.',
        variants=list(VARIANTS),events=definitions,jobs=plan,branch_count=sum(4 if j['closed_loop_eligible'] else 2 for j in plan),
        primary='Conservative post-release origins for four eligible episodes. Early origins are contact/timing sensitivity; three other episodes are contact-contaminated input-conditioned diagnostics only.',
        source_hashes={str(f.relative_to(ROOT)):base.sha(f) for f in sources},historical_modules=provenance,
        bias=transferred_bias(),parameter_fit='None. Rejected U139 damping refinement leaves c=0. U139 residual transferred without any U135 adjustment.',
        future_inputs='Recorded timing, RC sticks and battery voltage only in closed loop; frozen pre-origin targets/selection. Input-conditioned mode additionally uses recorded motor/gimbal commands. No future physical state feedback.',
        horizons=dict(closed_loop_max_s=5,input_conditioned_max_s=1,stop='First predicted tilt>=45deg or relative HEIGHT<=0 proxy; no post-stop/contact model.'),
        metrics=['pointing RMSE','lateral rate vector RMSE','XY position RMSE','horizontal velocity vector RMSE','relative height RMSE'],
        interpretation=['U135 is chronologically before U139; later-flight load transfer is retrospective, not online causal identification.',
            'World residual rotated as fixed NED load; body moment retained. This is a hypothesis, not identified wind or physical CG.',
            'Historical core modules hash verified; manifest-verified later archived motion used only inactive because original U135 motion source is missing. All U135 position test flags are zero.',
            'Near-exact prefix replay conditions inner memory on observed past target, not independent proof of actual gimbal angle/hidden state.',
            'Sensor/actuator model and loaded-voltage slope remain conditional. No controller voltage compensation.',
            'Window selection uses future recorded command/mode edges to censor evidence; they do not enter model feedback.',
            'Hand force/release and independent true height are not measured; contact-contaminated mismatch cannot identify plant error.'])


def plot_results(traces,d,plan):
    colors = dict(voltage='#527cb7',voltage_bias='#208568')
    for job in plan:
        a = job['a']
        origin = job['origin_arm_s']
        # Show conservative free-release origins; first contact-only origins.
        if not (job['primary'] or (not job['closed_loop_eligible'] and job['nominal'])):
            continue
        for mode in ('closed_loop','input_conditioned'):
            items = [(v,traces[(job['event'],origin,v,mode)]) for v in VARIANTS if (job['event'],origin,v,mode) in traces]
            if not items:
                continue
            hi=max(f.arm_s.iloc[-1] for _,f in items)
            actual=d[d.arm_s.between(origin,hi)]
            fig,axes=plt.subplots(3,2,figsize=(12,10),sharex=True)
            variables=[('tilt_deg','Body tilt (deg)'),('height_m','Relative HEIGHT (m)'),
                       ('rate_y_dps','Body-y angular rate (deg/s)'),('xy_error','Distance from held XY target (m)'),
                       ('gimbal_inner_deg','Inner command (deg)'),('speed','Horizontal speed (m/s)')]
            target=d.iloc[a][['position_reference_x_m','position_reference_y_m']].to_numpy(dtype=float)
            for ax,(col,label) in zip(axes.flat,variables):
                obs=(np.hypot(actual.nav_vx_mps,actual.nav_vy_mps) if col=='speed' else
                     np.linalg.norm(actual[['x_m','y_m']].to_numpy()-target,axis=1) if col=='xy_error' else actual[col])
                ax.plot(actual.arm_s-origin,obs,c='black',lw=1.5,label='Measured')
                for v,f in items:
                    val=(np.hypot(f.vx,f.vy) if col=='speed' else np.linalg.norm(f[['x','y']].to_numpy()-target,axis=1) if col=='xy_error'
                         else np.degrees(f.wy) if col=='rate_y_dps' else f[col])
                    ax.plot(f.arm_s-origin,val,c=colors[v],label=v,lw=1.2)
                ax.set_ylabel(label);ax.grid(alpha=.2)
            axes[0,0].legend(fontsize=8)
            for ax in axes[-1]:ax.set_xlabel('Seconds after measured-state initialization')
            fig.suptitle('U135 '+job['event']+': '+mode+'; ARM %.3fs'%origin)
            label='Contact-contaminated diagnostic; not free recovery.' if not job['closed_loop_eligible'] else 'Conservative release origin; camera/log uncertainty remains.'
            fig.text(.5,.015,label+' Frozen U139 load; no U135 fit.',ha='center',fontsize=8)
            fig.tight_layout(rect=(0,.035,1,.96))
            fig.savefig(OUT/(job['event']+'_'+mode+'.png'),dpi=150);plt.close(fig)


def run():
    frozen=json.loads((OUT/'protocol.json').read_text(encoding='utf-8'))
    for name,digest in frozen['source_hashes'].items():
        if base.sha(ROOT/name)!=digest:
            raise ValueError('Protocol source changed: '+name)
    d,x,p,ctrl,vehicle,provenance=dataset()
    plan=frozen['jobs']
    snaps,delay,replay,error_frame,hidden=prepare(d,x,p,ctrl,vehicle,{j['a'] for j in plan})
    write_json('prefix_replay.json',dict(rmse=replay,qualification='Observed pre-origin target constrains inner memory; actuator states reconstructed, not measured.'))
    write_json('initial_hidden_states.json',hidden)
    error_frame.to_csv(OUT/'controller_replay.csv',index=False,lineterminator='\n')
    print('Prefix',replay,flush=True)
    metrics=[];traces={}
    for job in plan:
        a,b=job['a'],job['b']
        for mode in (('closed_loop','input_conditioned') if job['closed_loop_eligible'] else ('input_conditioned',)):
            end=min(b,int(np.searchsorted(d.arm_s,d.arm_s.iloc[a]+1.,side='right')-1)) if mode=='input_conditioned' else b
            for variant in VARIANTS:
                trace=forecast(d,x,p,snaps[a],delay,a,end,variant,frozen['bias'],mode)
                score=base.score(trace,d.iloc[a:a+len(trace)],job['event'],variant,job['origin_arm_s'],job['nominal'],mode)
                vel=trace[['vx','vy']].to_numpy()-d.iloc[a:a+len(trace)][['nav_vx_mps','nav_vy_mps']].to_numpy()
                score.update(horizontal_velocity_vector_rmse_mps=float(np.sqrt(np.mean(np.sum(vel*vel,axis=1)))),
                    primary=job['primary'],origin_kind=job['origin_kind'],contact_contaminated=not job['closed_loop_eligible'],
                    stop_reason=trace.attrs['stop_reason'],censor_reason=job['censor_reason'])
                metrics.append(score)
                filename='%s_%.4f_%s_%s.csv'%(job['event'],job['origin_arm_s'],variant,mode)
                trace.to_csv(OUT/filename,index=False,lineterminator='\n')
                traces[job['event'],job['origin_arm_s'],variant,mode]=trace
        print('Completed',job['event'],job['origin_arm_s'],flush=True)
    pd.DataFrame(metrics).to_csv(OUT/'metrics.csv',index=False,lineterminator='\n')
    plot_results(traces,d,plan)
    finalize(provenance,replay,len(metrics),delay)
    print('Completed',len(metrics),'branches',flush=True)


def finalize(provenance,replay,branch_count,delay):
    frozen=json.loads((OUT/'protocol.json').read_text(encoding='utf-8'))
    cfg=base.load_flight(RUN/'settings/flight.yaml')
    write_json('method.json',dict(protocol_sha256=base.sha(OUT/'protocol.json'),script_sha256=base.sha(Path(__file__)),
        frozen_sources=frozen['source_hashes'],historical_modules=provenance,controller_replay=replay,branch_count=branch_count,
        actual_settings=dict(nav=cfg['navigation'],altitude_presets=cfg['altitude_hold']['height_presets_m']),
        plant_dt_s=base.STEP,transport_delay_s=delay,production_changed=False))
    summarize()
    write_json('artifact_manifest.json',{str(p.relative_to(ROOT)):base.sha(p) for p in OUT.iterdir() if p.is_file() and p.name!='artifact_manifest.json'})


def summarize():
    """Descriptive summaries only; no model selection, fitting or reruns."""
    metrics=pd.read_csv(OUT/'metrics.csv')
    fields=['attitude_geodesic_rmse_deg','pointing_rmse_deg','lateral_rate_vector_rmse_dps',
            'xy_rmse_m','horizontal_velocity_vector_rmse_mps','height_rmse_m','duration_s']
    primary=metrics[metrics.primary & metrics['mode'].eq('closed_loop')]
    inputs=metrics[metrics['mode'].eq('input_conditioned')]
    means=primary.groupby('variant')[fields].mean().reset_index().to_dict('records')
    input_table=[]
    for (event,variant),g in inputs.groupby(['event','variant'],sort=False):
        row=dict(event=event,variant=variant,origins=len(g),contact_contaminated=bool(g.contact_contaminated.iloc[0]),
                 mean_over_dependent_origins={c:float(g[c].mean()) for c in fields},
                 domain_stop_count=int(g.stop_reason.ne('window_end').sum()))
        input_table.append(row)
    # Domain stops can shorten one variant; compare each pair on identical rows.
    d=pd.read_csv(RUN/'controller.csv',comment='#')
    d['arm_s']=d.t_s-float(d.loc[d.armed.eq(1),'t_s'].iloc[0])
    nav=pd.read_csv(NAV)
    for col in ('nav_vx_mps','nav_vy_mps'):
        d[col]=nav[col].to_numpy()
    matched=[]
    for (event,origin,mode),g in metrics.groupby(['event','origin_arm_s','mode'],sort=False):
        frames={v:pd.read_csv(OUT/('%s_%.4f_%s_%s.csv'%(event,origin,v,mode))) for v in VARIANTS}
        end=min(f.arm_s.iloc[-1] for f in frames.values())
        a=int(np.argmin(np.abs(d.arm_s.to_numpy()-origin)))
        for v,f in frames.items():
            f=f[f.arm_s<=end+1e-9]
            actual=d.iloc[a:a+len(f)]
            score=base.score(f,actual,event,v,float(origin),bool(g.nominal.iloc[0]),mode)
            velocity=f[['vx','vy']].to_numpy()-actual[['nav_vx_mps','nav_vy_mps']].to_numpy()
            score['horizontal_velocity_vector_rmse_mps']=float(np.sqrt(np.mean(np.sum(velocity*velocity,axis=1))))
            score['primary']=bool(g.primary.iloc[0])
            matched.append(score)
    match=pd.DataFrame(matched)
    match.to_csv(OUT/'matched_horizon_metrics.csv',index=False,lineterminator='\n')
    write_json('summary.json',dict(
        primary_closed_loop_mean=means,
        primary_closed_loop_by_event=primary[['event','variant',*fields]].to_dict('records'),
        primary_input_conditioned=inputs[inputs.primary][['event','variant',*fields,'stop_reason']].to_dict('records'),
        all_seven_input_conditioned=input_table,
        paired_common_horizon_metrics='matched_horizon_metrics.csv',
        primary_input_paired_common_horizon_means=match[match.primary & match['mode'].eq('input_conditioned')].groupby('variant')[fields].mean().reset_index().to_dict('records'),
        cautions=['Primary means weight four episodes equally, with different 2.25–4.34s horizons; these are not independent trials.',
            'Each input table mean uses two dependent origins of the same contact episode; not an enlarged sample count.',
            'Input modes are conditional on recorded actuator commands. Three voltage-only runs reach model45deg domain before1s; paired metrics remove unequal horizons.',
            'Pointing excludes twist: full quaternion error is also reported. Track-release full attitude error worsens with transferred residual despite better pointing/XY.',
            'Large input-conditioned attitude mismatch remains. Closed-loop feedback can suppress or hide plant/model error; improved closed-loop agreement is not physical-model validation.',
            'No fit, tuning, controller voltage compensation or production changes.'] ))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage',choices=('protocol','run'),required=True)
    args=parser.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    if args.stage=='protocol':
        if (OUT/'protocol.json').exists():
            raise ValueError('Protocol is already frozen')
        d,_,_,_,_,provenance=dataset()
        write_json('protocol.json',protocol(d,provenance))
        print('Frozen protocol',base.sha(OUT/'protocol.json'))
    else:
        run()


if __name__=='__main__':
    main()
