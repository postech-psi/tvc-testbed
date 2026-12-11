"""Conditional U139 push forecasts from measured state and past-only memory.

Offline only. Original records and vehicle settings are never changed. Future
RC, commanded height and battery voltage are stipulated external inputs; future
attitude, position, velocity and actuator commands are not forecast inputs.
"""
import argparse
import copy
import hashlib
import json
import math
from collections import deque
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/tvc_control'))
from tvc_control.config import load, load_flight, load_gains, load_vehicle_params
from tvc_control.control.mathx import euler_to_quat, quat_normalize, quat_to_euler
from tvc_control.control.types import EstimatedState
from tvc_control.physics.actuators import ActuatorChain
from tvc_control.physics.rigidbody import dynamics, rk4_step
from session_20261106 import target_tilt
from historical_control import historical_modules
sys.path.insert(0, str(ROOT / 'out/u139_model_review/propulsion'))
from voltage_model import VoltageCorrection

OUT = ROOT / 'out/u139_model_review/simulation'
RUN = ROOT / 'logs/pi/20261106_113825_station_fast_plus_20261106_204601'
NAV = ROOT / 'out/u139_hold_review/navigation/aligned_navigation.csv'
EVENTS = ROOT / 'out/u139_model_review/events/initial_conditions.json'
STEP = .002
V_SLOPE = 1.898355422
V_REFERENCE = 11.0774534
VARIANTS = ('physical', 'voltage', 'voltage_bias')
VOLTAGE = VoltageCorrection()
HISTORICAL, CONTROL_PROVENANCE = historical_modules('u139')
FlightController, Pilot = HISTORICAL['flight'].FlightController, HISTORICAL['flight'].Pilot
NavigationSample = HISTORICAL['position'].NavigationSample
PositionHoldSettings, PositionHold = HISTORICAL['position'].PositionHoldSettings, HISTORICAL['position'].PositionHold
AltitudeHoldSettings = HISTORICAL['sequence'].AltitudeHoldSettings


class PrefixPositionHold(PositionHold):
    """Observed prefix target constrains inner memory, never a forecast input."""
    prefix_target = None

    def update(self, *args, **kwargs):
        target = super().update(*args, **kwargs)
        if self.prefix_target is not None and target is not None:
            self.pitch_yaw = tuple(self.prefix_target)
            return self.pitch_yaw
        return target


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def output(name, value):
    path = OUT / name
    if not path.resolve().is_relative_to(ROOT):
        raise ValueError(path)
    for part in (path, *path.parents):
        if part == ROOT:
            break
        if part.is_symlink() or (hasattr(part, 'is_junction') and part.is_junction()):
            raise ValueError(part)
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n',
                    encoding='utf-8', newline='\n')


def dataset():
    d = pd.read_csv(RUN / 'controller.csv', comment='#')
    arm = float(d.loc[d.armed.eq(1), 't_s'].iloc[0])
    d['arm_s'] = d.t_s - arm
    targets = target_tilt(d)
    d['reconstructed_pitch_target_deg'], d['reconstructed_yaw_target_deg'] = targets.T
    nav = pd.read_csv(NAV)
    # This independently audited navigation series is already sampled at the
    # same Pi times. Use a backward hold if its grid is changed in the future.
    ix = np.maximum(0, np.searchsorted(nav['T'], d.arm_s, side='right') - 1)
    for col in ('nav_x_m', 'nav_y_m', 'nav_vx_mps', 'nav_vy_mps'):
        d[col] = nav[col].to_numpy()[ix]
    q = np.array([euler_to_quat(*a) for a in np.radians(d[['pitch_deg', 'yaw_deg', 'roll_deg']].to_numpy())])
    x = np.column_stack((d[['x_m', 'y_m', 'z_m']], d[['nav_vx_mps', 'nav_vy_mps', 'climb_mps']],
                         q, np.radians(d[['rate_x_dps', 'rate_y_dps', 'rate_z_dps']])))
    p = load_vehicle_params(str(RUN / 'settings/vehicle.yaml'))
    cfg = load_flight(RUN / 'settings/flight.yaml')
    control = dict(cfg['control'], pilot_lean_supported=True)
    ctrl = FlightController(p, load_gains('fast_plus', RUN / 'settings/gains.yaml'),
        HISTORICAL['sequence'].FlightProfile(**dict(cfg['flight'], vertical='stick')),
        position_hold_settings=PositionHoldSettings(**cfg['navigation']),
        altitude_hold_settings=AltitudeHoldSettings(**cfg['altitude_hold']), **control)
    ctrl.position_hold.__class__ = PrefixPositionHold
    vehicle = load(RUN / 'settings/vehicle.yaml')
    return d, x, p, ctrl, vehicle


def nav_sample(x, t, xy=None):
    a, b = x[:2] if xy is None else xy
    return NavigationSample(t, t, float(a), float(b), float(x[3]), float(x[4]), True, True, True, .3)


def state(x, t):
    return EstimatedState(tuple(x[:3]), tuple(x[3:6]), tuple(x[6:10]), tuple(x[10:13]), t)


def apply_requests(ctrl, row, previous):
    """Replay external toggle/target edges, not measured internal active flags."""
    pe = bool(row.position_hold_enabled)
    if previous is None or pe != bool(previous.position_hold_enabled):
        if pe:
            # Exact captured target was known before all forecast origins. The
            # logger lacks pre-arm navigation qualification timestamps; preserve
            # its recorded accepted selection instead of inventing that history.
            ctrl.position_hold.reference_xy = (float(row.position_reference_x_m), float(row.position_reference_y_m))
            ctrl.position_hold.valid = True
            ctrl.position_hold.enabled = True
            ctrl.position_hold._armed = bool(row.armed)
            ctrl.position_hold._reset_key = (0, 0, 0)
            ctrl.position_hold.integral_xy = (0., 0.)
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


def control_step(ctrl, x, row, previous, observed=False):
    if observed:
        apply_requests(ctrl, row, previous)
        target = np.radians((row.reconstructed_pitch_target_deg,row.reconstructed_yaw_target_deg))
        ctrl.position_hold.prefix_target = tuple(target) if np.isfinite(target).all() else None
    # All three scored windows have unchanged accepted GPS and ALT targets.
    # Future enabled/active/armed/priority flags are NOT inputs.
    t = float(row.arm_s)
    nav_xy = (row.nav_x_m, row.nav_y_m) if observed else None
    pilot = Pilot(float(row.throttle) if np.isfinite(row.throttle) else None,
                  float(row.stick_right), float(row.stick_forward))
    engaged = bool(row.armed and row.offboard) if observed else True
    armed = bool(row.armed) if observed else True
    result = ctrl.step(state(x, t), float(row.dt_s), engaged, pilot,
        navigation=nav_sample(x, t, nav_xy), now_s=t, armed=armed,
        height_stamp_s=t, height_valid=True)[0]
    ctrl.position_hold.prefix_target = None
    return result


def command(p, motors, rings, voltage, variant):
    a, b = np.clip(motors, 0., .9)
    thrust, torque = p.surface.forward_norm(2*a - 1, 2*b - 1)
    if variant != 'physical' and thrust > 0 and np.isfinite(voltage):
        # Bench fixed-PWM correction relative to the loaded map reference,
        # deliberately NOT a 12 V normalization. Differential torque remains
        # uncorrected because no voltage-dependent torque map was measured.
        thrust = VOLTAGE.thrust(thrust, 1000.+1000.*a, 1000.+1000.*b, voltage, anchor='grid')
    return tuple(rings), max(0., float(thrust)), float(torque)


def make_chain(p, vehicle):
    motor = vehicle.motor_dynamics
    return ActuatorChain(p, motor_model=motor['model'], motor_tau_s=motor['tau_s'],
                         motor_deadtime_s=motor['deadtime_s'])


class ConstantWrench:
    def __init__(self, force, moment):
        self.force, self.moment = tuple(force), tuple(moment)

    def wrench(self, *args):
        return self.force, self.moment


def advance(x, chain, pending, t, elapsed, cmd, delay, p, env=None, step=STEP):
    pending.append((t, cmd))
    n = max(1, round(elapsed/step))
    h = elapsed/n
    for k in range(n):
        now = t+k*h
        while len(pending) > 1 and pending[1][0] <= now-delay:
            pending.popleft()
        rings, thrust, torque = pending[0][1]
        delta, achieved, tau = chain.update(rings, thrust, torque, h)
        if x is not None:
            x = rk4_step(dynamics, now, x, h, achieved, delta, p, tau, env, chain.gimbal.accel)
            x[6:10] = quat_normalize(x[6:10])
    return x


def memory_summary(ctrl, chain, pending):
    att = ctrl.controller.attitude
    return dict(
        rate_pid={n:dict(integral=getattr(att, n).integral, prev_err=getattr(att,n).prev_err)
                  for n in ('pid_pitch_rate','pid_yaw_rate','pid_roll_rate')},
        filter={n:dict(s1=getattr(att,n)._s1,s2=getattr(att,n)._s2) for n in ('lowpass_x','lowpass_y','lowpass_z')},
        altitude_pid=dict(integral=ctrl.controller.altitude.pid_vz.integral,
                          prev_err=ctrl.controller.altitude.pid_vz.prev_err),
        outer_integral_rad=list(ctrl.position_hold.integral_xy), lean_rad=list(ctrl._lean),
        commanded_N=ctrl._commanded_n, sequence_phase=ctrl.sequence.phase,
        ground_z=ctrl.sequence.ground_z, altitude_target_m=ctrl._altitude_target,
        position_target=list(ctrl.position_hold.commanded_xy),
        model_gimbal_rad=chain.gimbal.delta.tolist(), model_gimbal_rate_rps=chain.gimbal.rate.tolist(),
        model_motor_N=chain.motor.T, model_motor_torque_Nm=chain.motor.tau_p,
        transport_pending_count=len(pending), gimbal_pending_count=len(chain.gimbal._pending))


def prepare(d, x, p, controller, vehicle, indices):
    """Snapshot before each origin; measured outputs warm only past actuators."""
    ctrl = copy.deepcopy(controller)
    chains = {v:make_chain(p,vehicle) for v in ('physical','voltage')}
    pendings = {v:deque([(-math.inf, ((0.,0.),0.,0.))]) for v in chains}
    sensor = vehicle.raw['sensors']
    delay = sensor['state_delay_s'] + sensor['command_delay_s']
    rows = list(d.itertuples())
    snaps, errors, hidden, bias_terms = {}, [], {}, []
    for i, row in enumerate(rows):
        if i in indices:
            snaps[i] = (copy.deepcopy(ctrl), copy.deepcopy(chains), copy.deepcopy(pendings))
            hidden[str(float(row.arm_s))] = memory_summary(ctrl, chains['physical'], pendings['physical'])
            hidden[str(float(row.arm_s))]['voltage_model_motor_N'] = chains['voltage'].motor.T
            hidden[str(float(row.arm_s))]['initial_physical_state_xyz_vxyz_qwxyz_omega'] = x[i].tolist()
        if row.arm_s > 97.01:
            break
        predicted = control_step(ctrl, x[i], row, rows[i-1] if i else None, True)
        if row.armed and row.phase == 3 and row.thrust_N > 0:
            errors.append((row.arm_s, math.degrees(predicted.gimbal_inner_rad)-row.gimbal_inner_deg,
                math.degrees(predicted.gimbal_outer_rad)-row.gimbal_outer_deg,
                predicted.thrust_n-row.thrust_N))
        if i+1 >= len(rows):
            break
        elapsed = float(rows[i+1].arm_s-row.arm_s)
        for v, chain in chains.items():
            if 75. <= row.arm_s < 78. and v == 'voltage':
                # Equilibrium/load residual is identified strictly before the
                # first tested push and is frozen for every event thereafter.
                derivative = dynamics(row.arm_s, x[i], chain.motor.T or 0., chain.gimbal.delta,
                                      p, chain.motor.tau_p, None, chain.gimbal.accel)
                bias_terms.append((i, elapsed, derivative[3:6], derivative[10:13]))
            cmd = command(p, (row.motor_a,row.motor_b), np.radians((row.gimbal_inner_deg,row.gimbal_outer_deg)), row.battery_V, v)
            advance(None, chain, pendings[v], row.arm_s, elapsed, cmd, delay, p)
    a, b = bias_terms[0][0], bias_terms[-1][0]+1
    duration = float(d.arm_s.iloc[b]-d.arm_s.iloc[a])
    velocity_prediction = sum(h*acc for _,h,acc,_ in bias_terms)
    omega_prediction = sum(h*acc for _,h,_,acc in bias_terms)
    force = p.m*(x[b,3:6]-x[a,3:6]-velocity_prediction)/duration
    inertia = np.array(((p.Ix,p.Ixy,p.Ixz),(p.Ixy,p.Iy,p.Iyz),(p.Ixz,p.Iyz,p.Iz)))
    raw_moment = inertia @ (x[b,10:13]-x[a,10:13]-omega_prediction)/duration
    moment = np.clip(raw_moment,-.04,.04)
    bias = dict(window_arm_s=[float(d.arm_s.iloc[a]),float(d.arm_s.iloc[b])],
                force_world_N=force.tolist(), raw_moment_body_Nm=raw_moment.tolist(),
                moment_body_Nm=moment.tolist(), moment_cap_Nm=.04,
                meaning='Past quiet-flight residual load, not identified CG/servo angle/wind or a physical parameter fit.')
    error_frame = pd.DataFrame(errors, columns=['arm_s','inner_error_deg','outer_error_deg','thrust_error_N'])
    error_frame.to_csv(OUT/'controller_replay.csv',index=False,lineterminator='\n')
    replay = {}
    for label,mask in [('all',error_frame.arm_s>0),('late',error_frame.arm_s.between(60,95.5))]:
        replay[label] = {c:float(np.sqrt(np.mean(error_frame.loc[mask,c]**2))) for c in error_frame.columns[1:]}
    output('initial_hidden_states.json',hidden)
    output('prefix_replay.json',dict(replay_rmse=replay,bias=bias,
        qualifications='Reconstructed hidden memory, not logged exact controller/actuator state; inspect command replay error.',
        navigation='Valid ideal source times; true pre-arm topic freshness unavailable. Exact accepted target/selection preserved.'))
    return snaps, delay, bias, replay


def forecast(d, x, p, snap, delay, a, b, variant, bias, step=STEP, mode='closed_loop'):
    """Read future rows only as RC/target/voltage/timing exogenous input."""
    ctrl, chains, pendings = copy.deepcopy(snap)
    base = 'physical' if variant == 'physical' else 'voltage'
    chain, pending = chains[base], pendings[base]
    env = ConstantWrench(bias['force_world_N'],bias['moment_body_Nm']) if variant=='voltage_bias' else None
    z = x[a].copy()
    trace = []
    rows = list(d.iloc[a:b+1].itertuples())
    previous = next(d.iloc[a-1:a].itertuples()) if a else None
    ground = ctrl.sequence.ground_z
    for k,row in enumerate(rows):
        t = float(row.arm_s)
        if mode == 'closed_loop':
            cmd = control_step(ctrl,z,row,previous)
        elif mode != 'input_conditioned':
            raise ValueError(mode)
        e = np.degrees(quat_to_euler(z[6:10]))
        tilt = math.degrees(math.acos(float(np.clip(1-2*(z[7]**2+z[8]**2),-1,1))))
        outputs = ([cmd.thrust_n,math.degrees(cmd.gimbal_inner_rad),math.degrees(cmd.gimbal_outer_rad),
                    int(cmd.sat_gimbal),int(cmd.sat_thrust)] if mode == 'closed_loop' else
                   [row.thrust_N,row.gimbal_inner_deg,row.gimbal_outer_deg,row.sat_gimbal,row.sat_thrust])
        trace.append([t,*z,tilt,*e,z[2]-ground,*outputs])
        if k == len(rows)-1:
            break
        if mode == 'closed_loop':
            c = command(p,(cmd.motor_a,cmd.motor_b),(cmd.gimbal_inner_rad,cmd.gimbal_outer_rad),row.battery_V,variant)
        else:
            c = command(p,(row.motor_a,row.motor_b),np.radians((row.gimbal_inner_deg,row.gimbal_outer_deg)),row.battery_V,variant)
        z = advance(z,chain,pending,t,float(rows[k+1].arm_s-t),c,delay,p,env,step)
        if not np.isfinite(z).all():
            raise ValueError('Nonfinite forecast')
        previous = row
    cols = ['arm_s','x','y','z','vx','vy','vz','qw','qx','qy','qz','wx','wy','wz',
            'tilt_deg','pitch_deg','yaw_deg','roll_deg','height_m','thrust_N',
            'gimbal_inner_deg','gimbal_outer_deg','sat_gimbal','sat_thrust']
    return pd.DataFrame(trace,columns=cols)


def score(predicted, measured, event, variant, origin, nominal, mode='closed_loop'):
    n = len(predicted)
    actual = measured.iloc[:n]
    q = np.array([euler_to_quat(*v) for v in np.radians(actual[['pitch_deg','yaw_deg','roll_deg']].to_numpy())])
    qp = predicted[['qw','qx','qy','qz']].to_numpy()
    geodesic = np.degrees(2*np.arccos(np.clip(np.abs(np.sum(q*qp,axis=1)),-1,1)))
    def axis(v):
        w,x,y,z=v.T
        return np.column_stack((2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)))
    pointing = np.degrees(np.arccos(np.clip(np.sum(axis(q)*axis(qp),axis=1),-1,1)))
    xy = predicted[['x','y']].to_numpy()-actual[['x_m','y_m']].to_numpy()
    rate = np.degrees(predicted[['wx','wy']].to_numpy())-actual[['rate_x_dps','rate_y_dps']].to_numpy()
    out = dict(event=event,variant=variant,mode=mode,origin_arm_s=origin,nominal=nominal,
               duration_s=float(predicted.arm_s.iloc[-1]-origin),
               attitude_geodesic_rmse_deg=float(np.sqrt(np.mean(geodesic**2))),
               pointing_rmse_deg=float(np.sqrt(np.mean(pointing**2))),
               lateral_rate_vector_rmse_dps=float(np.sqrt(np.mean(np.sum(rate**2,axis=1)))),
               xy_rmse_m=float(np.sqrt(np.mean(np.sum(xy*xy,axis=1)))),
               height_rmse_m=float(np.sqrt(np.mean((predicted.height_m.to_numpy()-actual.height_m.to_numpy())**2))),
               tilt_rmse_deg=float(np.sqrt(np.mean((predicted.tilt_deg.to_numpy()-actual.tilt_deg.to_numpy())**2))),
               predicted_max_tilt_deg=float(predicted.tilt_deg.max()),
               measured_max_tilt_deg=float(actual.tilt_deg.max()),
               predicted_end_height_m=float(predicted.height_m.iloc[-1]),
               measured_end_height_m=float(actual.height_m.iloc[-1]))
    for name,condition in [('first_predicted_tilt45_arm_s',predicted.tilt_deg>=45.),
                           ('first_predicted_height_zero_arm_s',predicted.height_m<=0.)]:
        found=predicted.loc[condition,'arm_s']
        out[name]=float(found.iloc[0]) if len(found) else None
    for horizon in (.25,.5,1.,2.,3.):
        mask = predicted.arm_s.to_numpy()-origin <= horizon+1e-6
        if out['duration_s'] >= horizon-.02:
            out[f'attitude_rmse_{horizon:g}s_deg'] = float(np.sqrt(np.mean(geodesic[mask]**2)))
            out[f'pointing_rmse_{horizon:g}s_deg'] = float(np.sqrt(np.mean(pointing[mask]**2)))
            out[f'height_rmse_{horizon:g}s_m'] = float(np.sqrt(np.mean((predicted.height_m.to_numpy()[mask]-actual.height_m.to_numpy()[mask])**2)))
    return out


def plots(traces, d, definitions):
    colors = dict(physical='#b77622',voltage='#567bb4',voltage_bias='#27886f')
    for event,mode in [(e,m) for e in definitions for m in ('closed_loop','input_conditioned')]:
        name = event['id']
        items = [(v,f) for (ev,v,nom,m),f in traces.items() if ev==name and nom and m==mode]
        if not items:
            continue
        lo,hi=items[0][1].arm_s.iloc[[0,-1]]
        actual=d[d.arm_s.between(lo,hi)]
        fig,axes=plt.subplots(3,2,figsize=(12,10),sharex=True)
        variables=[('tilt_deg','Body tilt (deg)'),('height_m','Relative HEIGHT (m)'),
                   ('rate_y_dps','Body-y angular rate (deg/s)'),('thrust_N','Thrust command (N)'),
                   ('gimbal_inner_deg','Inner command (deg)'),('horizontal_speed','Horizontal speed (m/s)')]
        for ax,(col,label) in zip(axes.flat,variables):
            observed=(np.hypot(actual.nav_vx_mps,actual.nav_vy_mps) if col=='horizontal_speed' else actual[col])
            ax.plot(actual.arm_s-lo,observed,c='black',lw=1.6,label='Measured')
            for variant,pred in items:
                val=(np.degrees(pred.wy) if col=='rate_y_dps' else np.hypot(pred.vx,pred.vy) if col=='horizontal_speed' else pred[col])
                ax.plot(pred.arm_s-lo,val,c=colors[variant],lw=1.2,label=variant)
            ax.set_ylabel(label);ax.grid(alpha=.2)
        axes[0,0].legend(fontsize=8)
        for ax in axes[-1]:ax.set_xlabel('Seconds after measured-state initialization')
        fig.suptitle(f'U139 {name}: {mode}, origin ARM {lo:.3f} s')
        text = ('Predicted-state closed loop; recorded RC/voltage, frozen targets.' if mode=='closed_loop' else
                'Recorded actuator inputs drive the plant; this is input-conditioned validation, not a free prediction.')
        fig.text(.5,.015,text+' No future measured-state feedback; actual ring angles and release uncertain.',ha='center',fontsize=8)
        fig.tight_layout(rect=(0,.035,1,.96));fig.savefig(OUT/f'{name}_{mode}_comparison.png',dpi=160);plt.close(fig)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--nominal-only',action='store_true')
    args=ap.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    d,x,p,ctrl,vehicle=dataset()
    definitions=json.loads(EVENTS.read_text(encoding='utf-8'))['event_definitions']
    jobs=[]
    for e in definitions:
        times=[e['nominal_post_peak_start_arm_s']] if args.nominal_only else e['candidate_native_arm_s']
        end=96.75 if 'strong' in e['id'] else e['end']
        for t in times:
            a=int(np.argmin(np.abs(d.arm_s.to_numpy()-t)))
            b=int(np.searchsorted(d.arm_s,end,side='right')-1)
            nominal=abs(t-e['nominal_post_peak_start_arm_s'])<.005
            jobs.append((e,a,b,nominal))
    snaps,delay,bias,replay=prepare(d,x,p,ctrl,vehicle,{a for _,a,_,_ in jobs})
    print('Prefix replay:',replay,'bias:',bias,flush=True)
    metrics=[];traces={}
    for e,a,b,nom in jobs:
        for mode in ('closed_loop','input_conditioned'):
            # Open-input plant validation has no modeled feedback/ground contact.
            # Restrict it to a local 1 s diagnostic rather than interpreting its
            # later free-space divergence as a physical underground trajectory.
            end = min(b,int(np.searchsorted(d.arm_s,d.arm_s.iloc[a]+1.,side='right')-1)) if mode=='input_conditioned' else b
            for variant in VARIANTS:
                trace=forecast(d,x,p,snaps[a],delay,a,end,variant,bias,mode=mode)
                origin=float(d.arm_s.iloc[a])
                metrics.append(score(trace,d.iloc[a:end+1],e['id'],variant,origin,nom,mode))
                trace.to_csv(OUT/f"{e['id']}_{origin:.4f}_{variant}_{mode}.csv",index=False,lineterminator='\n')
                traces[e['id'],variant,nom,mode]=trace
        print('Completed',e['id'],origin,'nominal',nom,flush=True)
    frame=pd.DataFrame(metrics);frame.to_csv(OUT/'metrics.csv',index=False,lineterminator='\n')
    censor=[]
    for e,a,b,nom in jobs:
        if 'strong' not in e['id'] or not nom:
            continue
        extended_end=int(np.searchsorted(d.arm_s,97.,side='right')-1)
        for variant in VARIANTS:
            trace=forecast(d,x,p,snaps[a],delay,a,extended_end,variant,bias)
            for cutoff in (96.5,96.75,97.):
                view=trace[trace.arm_s<=cutoff]
                row=score(view,d.iloc[a:a+len(view)],e['id'],variant,float(d.arm_s.iloc[a]),True)
                row.update(censor_arm_s=cutoff,potential_contact=bool(cutoff>96.75))
                censor.append(row)
    pd.DataFrame(censor).to_csv(OUT/'terminal_censor_sensitivity.csv',index=False,lineterminator='\n')
    plots(traces,d,definitions)
    output('method.json',dict(sources={str(f.relative_to(ROOT)):sha(f) for f in
        (RUN/'controller.csv',RUN/'settings/vehicle.yaml',RUN/'settings/gains.yaml',RUN/'settings/flight.yaml',NAV,EVENTS,Path(__file__),
         ROOT/'out/u139_model_review/propulsion/voltage_model.py',ROOT/'out/u139_model_review/propulsion/voltage_grid.json')},
        state_initialization='Measured project q/xyz/body omega + native nav vx/vy + Pi climb; hidden controller and actuator state reconstructed using prefix only.',
        future_inputs='Closed loop: recorded RC sticks, timing and battery voltage, frozen pre-origin GPS/ALT targets; no future measured state/output/hold flags. Input-conditioned plant mode alone additionally uses recorded future motor/gimbal commands.',
        prefix_target_constraint='Pre-origin attitude targets reconstructed from measured q and logged attitude error constrain inner-loop replay; never supplied after forecast origin. Outer PI is reconstructed using prior navigation, not measured directly.',
        frame_provenance='Fixed NED-to-project orthogonal registration was independently audited on ARM0-94s; coordinate registration includes held-out times but no dynamic parameter selection. No per-branch frame fitting.',
        controller_replay=replay,historical_control=CONTROL_PROVENANCE,variants=list(VARIANTS),bias=bias,
        input_conditioned_horizon_s=1.,
        terminal_censor_arm_s=dict(primary=96.75,sensitivity=[96.5,97.],
            late_sensitivity='97.0 lies in camera gap and may include contact; not clean airborne validation.'),
        actual_model_parameters=dict(mass_kg=p.m,lever_m=p.L,plant_lateral_cg_m=[p.dx,p.dy],
            lateral_inertia_kg_m2=[p.Ix,p.Iy],controller_cg_comp_m=[p.cg_trim_x,p.cg_trim_y],
            gimbal_bounds_deg=[np.degrees(p.delta_min).tolist(),np.degrees(p.delta_max).tolist()],
            gimbal_delay_s=p.gimbal_deadtime_s,motor_dynamics=vehicle.motor_dynamics),
        voltage_correction=dict(slope_N_per_V=V_SLOPE,reference='PWM-dependent bilinear original 121-dwell loaded voltage grid',torque_correction=False),
        plant_step_s=STEP,transport_delay_s=delay,
        limits=['Post-peak does not prove hand release; start-time sensitivity retained.',
                'Strong event primary end96.75 s before camera gap; contact timing is not independently measured.',
                'No ground/tether/hand contact model after origin.',
                'FlightController is simulated without the separate PX4 bridge stop state machine. Any prediction past tilt45 or relative-height zero is marked outside this operational model; it is not an actual underground/post-stop flight.',
                'No parameters fitted to the future push response; same prior quiet residual frozen for all three events.',
                'Bench voltage slope transfer to replacement motors and changing PWM is conditional.',
                'This retrospective replay is not flight qualification or proof of a successful higher-altitude recovery.']))
    print(frame[frame.nominal].to_string(index=False),flush=True)


if __name__=='__main__':
    main()
