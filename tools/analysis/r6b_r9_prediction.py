"""Retrospective transfer test, in lateral attitude only. No hardware access.

Fit the rebuilt R2/R5b supported-excitation windows, then freeze the diagonal
model before evaluating R6b/R9. Nothing is fitted to the latter runs. The
fixed origins test local conditional predictions. The separately named late
returns are retrospective diagnostic cases, initialized at the first peak.

    python tools/analysis/r6b_r9_prediction.py
"""
import copy
import csv
import hashlib
import json
import math
import platform
from collections import deque

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import scipy
from scipy.ndimage import gaussian_filter1d

from flight_evidence import RUNS
from lean_response import allocated_body_moment, modelled, read, signals
from r6b_r9_review import WINDOWS, world_tilt
from verify_cleanup import local
from tvc_control.config import load, load_flight, load_flight_profile, load_gains
from tvc_control.control.flight import FlightController, Pilot
from tvc_control.control.mathx import (
    attitude_error, euler_to_quat, quat_mul, quat_normalize, quat_rotate,
)
from tvc_control.control.types import EstimatedState
from tvc_control.physics.actuators import ActuatorChain
from tvc_control.physics.rigidbody import dynamics, rk4_step

OUT = 'out/r6b_r9_20261103/prediction'
TRAIN = {'R2': (5., 29.5), 'R5b': (20., 35.)}
HORIZONS = (.25, .5, 1.)
EMPIRICAL = ('recorded_commands', 'closed_loop')
PHYSICAL = ('physical_commands', 'physical_closed')
MODES = ('persistence', 'constant_rate', *EMPIRICAL, *PHYSICAL)
PLANT_STEP = .002
UPRIGHT = (1., 0., 0., 0.)


def dataset(name):
    folder = local('logs/pi/20261010_' + RUNS[name])
    run = read(folder)
    log = run['log']
    log['time'] = log['stamp_s'] - log['stamp_s'][log['armed'] == 1][0]
    if not np.all(np.diff(log['time']) > 0):
        raise ValueError(f'{name}: nonmonotonic state timestamps')
    run['hashes'] = {file: hashlib.sha256((folder / file).read_bytes()).hexdigest()
                     for file in ('controller.csv', 'run.txt', 'settings/vehicle.yaml',
                                  'settings/gains.yaml', 'settings/flight.yaml')}
    return run


def training_part(run, window):
    log = run['log']
    a, b = np.searchsorted(log['time'], window)
    t, tilt, rate, nominal = signals(log, a, b, run['params'])
    dt = np.median(np.diff(t))
    tilt, rate, nominal = [gaussian_filter1d(x, .05/dt, axis=0, mode='nearest')
                           for x in (tilt, rate, nominal)]
    ix = np.flatnonzero((t >= .5) & (t <= t[-1]-.5))[::round(.05/dt)]
    return t, tilt, rate, nominal, ix, np.gradient(rate, t, axis=0)[ix]


def fit_model(parts):
    """Equal weighting by run and axis variance; 0–300 ms shared effective lag."""
    best = None
    for delay in np.linspace(0., .30, 31):
        coeffs, loss = [], 0.
        for axis in range(2):
            xs, ys = [], []
            for t, tilt, rate, nominal, ix, acc in parts:
                weight = 1 / (np.sqrt(len(ix)) * max(np.std(acc[:, axis]), 1e-8))
                delayed = np.interp(t[ix]-delay, t, nominal[:, axis])
                xs.append(weight * np.column_stack((delayed, -tilt[ix, axis],
                                                    -rate[ix, axis], np.ones(len(ix)))))
                ys.append(weight * acc[:, axis])
            x, y = np.concatenate(xs), np.concatenate(ys)
            c = np.linalg.lstsq(x, y, rcond=None)[0]
            coeffs.append(c.tolist())
            loss += np.sum((x @ c-y)**2)
        if best is None or loss < best[0]:
            best = loss, float(delay), coeffs
    return dict(delay_s=best[1], coefficients=best[2], weighted_training_sse=float(best[0]))


def states(log):
    euler = np.radians(np.column_stack([log[k] for k in ('pitch_deg', 'yaw_deg', 'roll_deg')]))
    return (np.array([euler_to_quat(*x) for x in euler]),
            np.radians(np.column_stack([log[k] for k in ('rate_x_dps', 'rate_y_dps', 'rate_z_dps')])))


def plant_command(p, limit, motors, rings):
    motor_a, motor_b = np.clip(motors, 0., limit)
    thrust, torque = p.surface.forward_norm(2*motor_a-1, 2*motor_b-1)
    return rings, max(0., thrust), torque


def physical_interval(x, chain, pending, t, elapsed, command, delay, p):
    """ZOH applied command. Advance actuators and optionally the physical body."""
    pending.append((t, command))
    steps = max(1, round(elapsed/PLANT_STEP))
    h = elapsed/steps
    for k in range(steps):
        step_time = t+k*h
        while len(pending)>1 and pending[1][0] <= step_time-delay:
            pending.popleft()
        rings, thrust, torque = pending[0][1]
        achieved, force, moment = chain.update(rings, thrust, torque, h)
        if x is not None:
            x = rk4_step(dynamics, step_time, x, h, force, achieved, p, moment,
                         None, chain.gimbal.accel)
            x[6:10] = quat_normalize(x[6:10])
    return x


def prepare(run, origins):
    """Observed prefix reconstructs controller memory. Save it BEFORE each origin."""
    log, p = run['log'], run['params']
    settings = load_flight(path=run['settings']/'flight.yaml')
    profile = load_flight_profile(settings, vertical=run['args']['vertical'])
    if 'stick_knee' not in settings['flight']:
        # Legacy hardcoded law: see control/sequence.py in the independent
        # pre_leaninput source archive, and the Oct 11 deployment ledger.
        # Mutate this offline profile only; current flight-profile validation
        # requires its new knee to be strictly below one vehicle weight.
        profile.stick_knee, profile.stick_knee_fraction = .5, 1.
    control = dict(run['control'], pilot_lean_supported=run['args']['pilot_lean_supported']=='true')
    ctrl = FlightController(p, load_gains(run['gains'], path=run['settings']/'gains.yaml'), profile, **control)
    run['q'], run['omega'] = states(log)
    run['nominal'] = signals(log, 0, len(log['time']), p)[3]
    run['engaged'] = (log['armed']==1) & (log['offboard']==1)
    vehicle = load(run['settings']/'vehicle.yaml')
    motor = vehicle.motor_dynamics
    chain = ActuatorChain(p, motor_model=motor['model'], motor_tau_s=motor['tau_s'],
                          motor_deadtime_s=motor['deadtime_s'])
    sensor = vehicle.raw['sensors']
    run['transport_s'] = sensor['state_delay_s'] + sensor['command_delay_s']
    run['motor_limit'] = float(run['args']['motor_limit'])
    rings = np.radians(np.column_stack((log['gimbal_inner_deg'],log['gimbal_outer_deg'])))
    run['plant_commands'] = [plant_command(p, run['motor_limit'], (a,b), r)
                             for a,b,r in zip(log['motor_a'], log['motor_b'], rings)]
    pending = deque([(-math.inf, (np.zeros(2), 0., 0.))])
    run['actuator_snapshots'] = {}
    run['pilots'] = [Pilot(float(th) if np.isfinite(th) else None, float(x), float(y))
                     for th, x, y in zip(log['throttle'], log['stick_right'], log['stick_forward'])]
    ring_err, thrust_err = [], []
    snapshots = {}
    for i in range(len(log['time'])):
        if i in origins:
            snapshots[i] = copy.deepcopy(ctrl)
            run['actuator_snapshots'][i] = copy.deepcopy((chain, pending))
        cmd, _ = ctrl.step(EstimatedState(quat=run['q'][i], omega_b=run['omega'][i]),
                           log['dt_s'][i], run['engaged'][i], run['pilots'][i])
        if run['engaged'][i] and log['phase'][i] == 3 and log['thrust_N'][i] > 0:
            ring_err.append(np.degrees([cmd.gimbal_inner_rad, cmd.gimbal_outer_rad]) -
                            [log['gimbal_inner_deg'][i], log['gimbal_outer_deg'][i]])
            thrust_err.append(cmd.thrust_n-log['thrust_N'][i])
        if i+1 < len(log['time']):
            physical_interval(None, chain, pending, log['time'][i],
                              log['time'][i+1]-log['time'][i], run['plant_commands'][i],
                              run['transport_s'], p)
    run['snapshots'] = snapshots
    return dict(ring_rmse_deg_by_axis=np.sqrt(np.mean(np.square(ring_err),axis=0)).tolist(),
                thrust_rmse_N=float(np.sqrt(np.mean(np.square(thrust_err)))), active_samples=len(ring_err))


def advance(q, omega, dt):
    speed = np.linalg.norm(omega)
    if speed == 0:
        return q
    half = speed*dt/2
    dq = (math.cos(half), *(math.sin(half)*omega/speed))
    return np.asarray(quat_normalize(quat_mul(q, dq)))


def physical_forecast(run, a, b, mode):
    """Free-space nominal plant; scored only on attitude and lateral rate."""
    log, p = run['log'], run['params']
    t = log['time']
    x = np.r_[[0.,0.,1.], np.zeros(3), run['q'][a], run['omega'][a]]
    history = [x]
    chain, pending = copy.deepcopy(run['actuator_snapshots'][a])
    ctrl = copy.deepcopy(run['snapshots'][a]) if mode=='physical_closed' else None
    for i in range(a,b):
        if ctrl is None:
            command = run['plant_commands'][i]
        else:
            cmd, _ = ctrl.step(EstimatedState(quat=x[6:10], omega_b=x[10:]),
                               log['dt_s'][i], True, run['pilots'][i])
            command = plant_command(p, run['motor_limit'], (cmd.motor_a, cmd.motor_b),
                                    (cmd.gimbal_inner_rad, cmd.gimbal_outer_rad))
        x = physical_interval(x, chain, pending, t[i], t[i+1]-t[i], command, run['transport_s'], p)
        history.append(x)
    trace = np.asarray(history)
    return trace[:,6:10], trace[:,10:]


def forecast(run, a, b, model, mode):
    """Forward propagation uses one observed q,omega and pre-origin command history.

    The axial rate stays at its initial value in all methods. At/after origin
    the closed-loop path reads only the pilot inputs and sample intervals.
    """
    if mode in PHYSICAL:
        return physical_forecast(run, a, b, mode)
    log, p = run['log'], run['params']
    t = log['time']
    q, omega = run['q'][a].copy(), run['omega'][a].copy()
    qtrace, wtrace = [q], [omega]
    gain, stiffness, damping, bias = np.asarray(model['coefficients']).T
    delay = model['delay_s']
    start = max(0, np.searchsorted(t, t[a]-delay)-1)
    history = deque((t[k], run['nominal'][k]) for k in range(start, a))
    ctrl = copy.deepcopy(run['snapshots'][a]) if mode == 'closed_loop' else None
    plain = modelled(p)
    for i in range(a,b):
        dt = t[i+1]-t[i]
        if mode in ('persistence', 'constant_rate'):
            acc = np.zeros(2)
        else:
            if mode == 'recorded_commands':
                command = run['nominal'][i]
            else:
                cmd, _ = ctrl.step(EstimatedState(quat=q, omega_b=omega), log['dt_s'][i],
                                   True, run['pilots'][i])
                m = allocated_body_moment((cmd.gimbal_inner_rad, cmd.gimbal_outer_rad),
                                           cmd.thrust_n, cmd.tau_p_nm, plain)
                command = (m[0]/p.Ix, m[1]/p.Iy)
            history.append((t[i], command))
            while len(history)>1 and history[1][0] <= t[i]-delay:
                history.popleft()
            tilt = -np.asarray(attitude_error(q, UPRIGHT)[:2])
            acc = gain*history[0][1]-stiffness*tilt-damping*omega[:2]+bias
        next_omega = omega.copy()
        next_omega[:2] += dt*acc
        if mode != 'persistence':
            q = advance(q, .5*(omega+next_omega), dt)
        omega = next_omega
        qtrace.append(q)
        wtrace.append(omega)
    return np.asarray(qtrace), np.asarray(wtrace)


def projection(q):
    n = np.array(quat_rotate(q, (0., 0., 1.)))
    theta = math.atan2(np.hypot(*n[:2]), n[2])
    return np.array([-n[1], n[0]]) * theta/max(np.hypot(*n[:2]), 1e-12)


def write_table(path, header, rows):
    with local(OUT+'/'+path).open('w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(header)
        writer.writerows(rows)


def compare(run, train_models):
    log = run['log']
    t = log['time']
    valid = (log['armed']==1) & (log['offboard']==1) & (log['phase']==3) & (log['thrust_N']>0)
    # Nonoverlapping one-second forecasts, same origin set for each horizon.
    origins = []
    for second in range(1, int(t[valid][-1])):
        a = np.searchsorted(t, second)
        b = np.searchsorted(t, t[a]+max(HORIZONS))
        if valid[a:b+1].all() and np.max(np.diff(t[a:b+1])) < .05:
            origins.append(int(a))
    name = next(name for name in WINDOWS if run['name'].endswith(RUNS[name]))
    start, first_end, end = WINDOWS[name]
    lobe = np.flatnonzero((t>=start) & (t<first_end))
    peak = int(lobe[np.argmax(log['tilt_deg'][lobe])])
    last = int(np.searchsorted(t, end)-1)
    world = world_tilt(log)
    axis = world[peak]/np.linalg.norm(world[peak])
    signed = world[peak:last+1]@axis
    crossing = peak + int(np.flatnonzero(signed<=0)[0])
    replay = prepare(run, {*origins, peak, crossing})
    results = []
    for a in origins:
        endpoints = [int(np.argmin(np.abs(t-(t[a]+h)))) for h in HORIZONS]
        for mode in MODES:
            quats, rates = forecast(run, a, endpoints[-1], train_models['pooled'], mode)
            for h, b in zip(HORIZONS, endpoints):
                predicted, actual = quats[b-a], run['q'][b]
                theta_err = math.degrees(np.linalg.norm(attitude_error(predicted, actual)[:2]))
                rate_err = np.degrees(np.linalg.norm(rates[b-a,:2]-run['omega'][b,:2]))
                results.append((name, float(t[a]), h, mode, theta_err, float(rate_err)))
    aggregate = {}
    for mode in MODES:
        aggregate[mode] = {}
        for h in HORIZONS:
            err = np.array([r[-2:] for r in results if r[2:4] == (h,mode)])
            aggregate[mode][str(h)] = dict(rmse=np.sqrt(np.mean(err**2, axis=0)).tolist(),
                                           median=np.median(err,axis=0).tolist(),
                                           p90=np.percentile(err,90,axis=0).tolist())
    # A known disturbed event, conditional on the measured first lobe. This
    # cannot predict when the external push happens nor reproduce its force.
    ts = t[peak:last+1]
    if not valid[peak:last+1].all():
        raise ValueError(f'{name}: disturbed response extends outside active control')
    curves = {'observed': signed}
    for family, model in train_models.items():
        for mode in MODES if family=='pooled' else EMPIRICAL:
            quats,_ = forecast(run, peak, last, model, mode)
            curves[f'{family}/{mode}'] = np.degrees([projection(q)@axis for q in quats])
    event = {}
    for key, series in curves.items():
        ix = np.flatnonzero(series<=0)
        event[key] = dict(first_nonpositive_s=float(ts[ix[0]]-ts[0]) if len(ix) else None,
                          min_signed_tilt_deg=float(min(series)),
                          min_at_horizon_s=float(ts[np.argmin(series)]-ts[0]),
                          rebound_ratio=float(max(0.,-min(series))/series[0]))
    # Now start from the measured state at the first crossing. At this time
    # the projection direction and original lobe size are both in the past.
    crossing_trace = {'observed': world[crossing:last+1]@axis}
    for mode in MODES:
        quats, _ = forecast(run, crossing, last, train_models['pooled'], mode)
        crossing_trace[mode] = np.degrees([projection(q)@axis for q in quats])
    conditional = {}
    for key, series in crossing_trace.items():
        minimum = int(np.argmin(series))
        conditional[key] = dict(min_signed_deg=float(series[minimum]),
                                rebound_ratio=float(max(0.,-series[minimum])/signed[0]),
                                time_to_min_s=float(t[crossing+minimum]-t[crossing]),
                                min_on_window_boundary=minimum in (0,len(series)-1))
    write_table(name+'_from_crossing.csv', ['after_arm_s',*crossing_trace],
                zip(t[crossing:last+1],*crossing_trace.values()))
    # Poison every future measured orientation/rate, and even the post-origin
    # recorded actuator requests. Closed-loop predictions must be unchanged.
    poisoned = dict(run)
    for key in ('q', 'omega', 'nominal'):
        poisoned[key] = run[key].copy()
        poisoned[key][peak+(key != 'nominal'):] = np.nan
    poisoned['plant_commands'] = list(run['plant_commands'])
    poisoned['plant_commands'][peak:] = [None] * (len(t)-peak)
    for mode in ('closed_loop','physical_closed'):
        original = forecast(run, peak, last, train_models['pooled'], mode)
        repeated = forecast(poisoned, peak, last, train_models['pooled'], mode)
        if not all(np.array_equal(x,y) for x,y in zip(original,repeated)):
            raise RuntimeError('Closed-loop prediction used post-origin measurements')
    fig, ax = plt.subplots(figsize=(7.4,3.4), layout='constrained')
    for key, values in curves.items():
        if key=='observed' or key.startswith('pooled/'):
            ax.plot(ts-ts[0], values, label=key.replace('pooled/',''))
    ax.axhline(0, color='.7', lw=.75)
    ax.set(xlabel='Seconds after observed first peak', ylabel='Signed tilt (deg)', title=name)
    ax.legend(fontsize=8)
    fig.savefig(local(OUT+'/'+name+'_return.png'), dpi=160)
    plt.close(fig)
    write_table(name+'_return.csv', ['after_arm_s',*curves], zip(ts,*curves.values()))
    summary = dict(origin_count=len(origins), active_prefix_replay=replay, fixed_horizons=aggregate,
                   closed_loop_future_poison_check='exact equality (quaternion and rates)',
                   event_start_after_arm_s=float(ts[0]), event_end_after_arm_s=float(ts[-1]), event=event,
                   conditional_from_crossing=dict(after_arm_s=float(t[crossing]),
                       remaining_window_s=float(t[last]-t[crossing]),
                       initial_lateral_rate_dps=float(np.degrees(np.linalg.norm(run['omega'][crossing,:2]))),
                       methods=conditional))
    return summary, results


def plot_return_forecasts(runs):
    """Two observed episodes and two prospective propagation origins in each."""
    fig, axes = plt.subplots(2, 2, figsize=(9.4, 6.2), sharey=True, sharex='col')
    fig.subplots_adjust(left=.09, right=.98, top=.77, bottom=.15, wspace=.14, hspace=.33)
    fig.suptitle('Observed and predicted tilt during two returns',
                 x=.09, y=.98, ha='left', fontsize=17, fontweight='semibold')
    fig.text(.09,.911,'Retrospective comparison of two episodes. Both models use the recorded pilot inputs.',
             ha='left', fontsize=10, color='#414852')
    traces = [('observed', 'Observed', '#151e28', '-'),
              ('closed_loop', 'Empirical model', '#006f78', '--'),
              ('physical_closed', 'Nominal physical model', '#b74912', '-.')]
    limits = []
    for col, (name, summary) in enumerate(runs.items()):
        for row, (suffix, origin_label) in enumerate((('return', 'First peak'), ('from_crossing', 'Projected zero crossing'))):
            ax = axes[row,col]
            with local(f'{OUT}/{name}_{suffix}.csv').open(encoding='utf-8') as f:
                data = list(csv.DictReader(f))
            time = np.array([float(r['after_arm_s']) for r in data])
            for key, label, colour, style in traces:
                column = ('pooled/'+key) if row==0 and key!='observed' else key
                values = np.array([float(r[column]) for r in data])
                limits.extend([min(values),max(values)])
                ax.plot(time, values, style, color=colour, lw=2.0, label=label)
            ax.axhline(0, color='#bbc0c6', lw=.75, zorder=0)
            ax.axvline(time[0], ymax=.86, color='#9ca1a7', ls=':', lw=1, zorder=0)
            ax.grid(axis='y', color='#e3e5e7', lw=.6)
            ax.spines[['top','right']].set_visible(False)
            ax.spines[['bottom','left']].set_color('#9ca1a7')
            panel = 'ABCD'[row*2+col]
            ax.set_title(f'{panel}   {name}  ·  {origin_label}', loc='left', fontweight='semibold', fontsize=11)
            interval = f'{time[0]:.2f}–{time[-1]:.2f} s  ·  {time[-1]-time[0]:.2f} s ahead'
            if row==1:
                rate = summary['conditional_from_crossing']['initial_lateral_rate_dps']
                interval += f'  ·  start rate {rate:.0f}°/s'
            ax.text(.01,.98, interval,
                    ha='left', va='top', transform=ax.transAxes, fontsize=8, color='#444d56')
            if col==0:
                ax.set_ylabel('Signed tilt (°)')
            if row==1:
                ax.set_xlabel('Time after arming (s)')
            ax.set_xlim(summary['event_start_after_arm_s']-.025, summary['event_end_after_arm_s']+.025)
    lo, hi = 10*math.floor(min(limits)/10), 10*math.ceil(max(limits)/10)
    axes[0,0].set_ylim(lo-1, hi+9)
    handles, labels = axes[0,0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper left', bbox_to_anchor=(.085,.885), frameon=False,
               ncol=3, fontsize=10, handlelength=3.3, columnspacing=2.3)
    fig.text(.09,.035,'Negative tilt is motion to the opposite side of the first peak. '
             'Each curve ends at the last sample in its selected event window.',
             fontsize=8.5, color='#414852')
    fig.savefig(local(OUT+'/return_forecasts.png'), dpi=190)
    plt.close(fig)


def main():
    local(OUT).mkdir(parents=True,exist_ok=True)
    train = {name: dataset(name) for name in TRAIN}
    parts = {name:training_part(run, TRAIN[name]) for name,run in train.items()}
    models = {'pooled':fit_model(list(parts.values()))}
    models.update({name:fit_model([part]) for name,part in parts.items()})
    source_files = [
        'tools/analysis/'+s+'.py' for s in
        ('r6b_r9_prediction','lean_response','r6b_r9_review','flight_evidence','verify_cleanup')
    ] + [
        'src/tvc_control/tvc_control/'+s+'.py' for s in (
            'config','control/flight','control/sequence','control/controller','control/types',
            'control/attitude','control/experimental','control/allocation','control/mathx',
            'control/lateral_response','control/params','control/lowpass','control/pid',
            'control/effectiveness','control/altitude','control/position',
            'physics/actuators','physics/rigidbody','physics/aero',
        )
    ]
    metadata = dict(training_windows_after_arm_s=TRAIN, training_hashes={n:r['hashes'] for n,r in train.items()},
                    training_rows={n:len(part[-1]) for n,part in parts.items()},
                    python=platform.python_version(), scipy=scipy.__version__, numpy=np.__version__,
                    source_sha256={s: hashlib.sha256(local(s).read_bytes()).hexdigest() for s in source_files},
                    legacy_curve=dict(source='logs/pi/20261011_pre_leaninput_source.tar.gz',
                                      member='src/tvc_control/tvc_control/control/sequence.py',
                                      sha256=hashlib.sha256(local('logs/pi/20261011_pre_leaninput_source.tar.gz').read_bytes()).hexdigest(),
                                      interpretation='Earlier source confirms 0.5 -> weight hardcoded law; the October 11 change ledger and R6b command replay support using that law. This archive is not the exact R6b deployment.'),
                    models=models, coefficients=['command effectiveness','restoring (s^-2)','damping (s^-1)','bias (rad/s^2)'],
                    metrics=['thrust-axis separation deg','lateral rate vector error deg/s'],
                    nominal_physics='Existing ActuatorChain and 13-state rigidbody RK4. Archived force/torque surfaces with motor limit, gimbal delay/slew/resonance, motor lag, ring-to-body stack reaction, tensor and CG. Sample-to-output transport set to the sum of archive state and command delays. Command prehistory initializes the actuator states. Free-space comparison: no floor/line/hand wrench or battery derating, simulated state directly observed, nominal 2 ms substeps. Translation initialized at 1 m, zero speed; translation is not scored. Axial rate is dynamic in this benchmark.',
                    method='Retrospective whole-run transfer. No target-fit parameters. Thresholds and representative scenes were known before evaluation. Forecasts condition on a known pilot-input trace and empirical sample times. No estimated disturbance time series, future states, or post-origin ring requests in closed-loop mode. Constant axial rate, supported-training dynamics, one-second horizons, estimated attitude as reference. Separate-training fits are sensitivity cases, not confidence bounds.',
                    runs={}, target_hashes={})
    rows=[]
    for name in WINDOWS:
        run = dataset(name)
        metadata['target_hashes'][name]=run['hashes']
        metadata['runs'][name], records = compare(run, models)
        rows.extend(records)
    plot_return_forecasts(metadata['runs'])
    write_table('forecast_errors.csv',
                ['run','origin_s','horizon_s','mode','tilt_error_deg','rate_error_dps'], rows)
    local(OUT+'/summary.json').write_text(json.dumps(metadata,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    print(local(OUT+'/summary.json'))


if __name__ == '__main__':
    main()

