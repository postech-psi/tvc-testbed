"""Past-initialized full-loop U139 research forecasts, never a vehicle program.

The new inner loop receives only simulated observations after the origin.
Position/height references and internal memories come from the earlier prefix;
future measured attitude targets and thrust are deliberately not replayed.
"""
from __future__ import annotations

from collections import deque
import copy
import importlib
import math
from pathlib import Path
import time

import numpy as np
import pandas as pd

from studies.attitude_learning.benchmark import ROOT, model_api
from studies.attitude_learning.measured import observed_allocation
from tvc_control.control.mathx import euler_to_quat, quat_to_rotmat

OUT = ROOT/'out/attitude_learning/research_selection/full_loop'
_CONTEXT = None


def jobs():
    """Eight previously inspected origins of three physical U139 events.

    Early origins are release-timing sensitivity, not certainly contact-free.
    The second small event was previously evaluated: no blind-data claim.
    """
    definitions = [
        ('push_1', 'early', 79.9926, 82.9926),
        ('push_1', 'release', 80.2521, 83.2521),
        ('push_1', 'late', 81.2501, 84.2501),
        ('push_2', 'early', 86.5097, 89.5097),
        ('push_2', 'release', 87.2483, 90.2483),
        ('push_2', 'late', 88.2463, 91.2463),
        ('push_3_strong', 'early', 95.8014, 96.75),
        ('push_3_strong', 'late', 96.2006, 96.75),
    ]
    return [dict(id=f'U139_{event}_{stage}', run='U139', event=event, stage=stage,
                 origin=origin, end=end, prefix_s=3., exogenous='frozen_rc_voltage')
            for event, stage, origin, end in definitions]


def context():
    global _CONTEXT
    if _CONTEXT is None:
        _CONTEXT = model_api.load_run('U139')
        model_api.prepare_run(_CONTEXT, [j['origin'] for j in jobs()])
    return _CONTEXT


def default_factory(attitude, method, *, warmup_s=0.):
    """Lazy new registry, with old-study controls usable before it exists."""
    try:
        module = importlib.import_module('studies.attitude_learning.research_selection.controllers')
    except ModuleNotFoundError as exc:
        if exc.name != 'studies.attitude_learning.research_selection.controllers':
            raise
    else:
        return module.make_controller(attitude, method, warmup_s=warmup_s)
    kind = method['kind']
    if kind == 'baseline':
        return copy.deepcopy(attitude)
    if kind.startswith('mpc_'):
        from studies.attitude_learning.adaptive_setups.mpc import make_controller
    else:
        from studies.attitude_learning.flight_domain.effective_allocation import make_controller
    return make_controller(attitude, kind, config=method.get('config', {}), warmup_s=warmup_s)


def root_controller(controller):
    """Unwrap only known research prefix adapters, not the physical observer."""
    while 'controller' in getattr(controller, '__dict__', {}):
        controller = controller.__dict__['controller']
    return controller


def prime_controller(controller, ctx, origin_index, prefix_s=3.):
    """Warm observers from measured *past commands*, never plant ring states."""
    d = ctx['d']
    origin = float(d.arm_s.iloc[origin_index])
    start = int(np.searchsorted(d.arm_s.to_numpy(), origin-prefix_s))
    c = root_controller(controller)
    previous = observed_allocation(ctx, d.iloc[max(0, start-1)])
    elapsed = 0.
    if hasattr(c, 'prime_history'):
        # Explicit extension hook; receives prefix-only rows and observations.
        c.prime_history(d.iloc[start:origin_index].copy(), ctx['x'][start:origin_index].copy(), previous)
        return dict(rows=origin_index-start, first_arm_s=float(d.arm_s.iloc[start]), last_arm_s=float(d.arm_s.iloc[origin_index-1]))
    for k, row in enumerate(d.iloc[start:origin_index].itertuples()):
        state = ctx['x'][start+k]
        dt = float(row.dt_s)
        if hasattr(c, 'set_context'):
            c.set_context(thrust=float(row.thrust_N), voltage=float(row.battery_V), dt=dt,
                          reference=tuple(np.radians([row.reconstructed_pitch_target_deg,
                                                      row.reconstructed_yaw_target_deg])))
        if hasattr(c, 'observe'):
            c.observe(state[6:10], state[10:13], dt, previous_allocation=previous,
                      voltage=float(row.battery_V), allow_adaptation=True)
        elif hasattr(c, 'observer'):
            diagnostic = c.observer.observe(state[6:10], state[10:13], dt, previous,
                                            thrust=float(row.thrust_N), voltage=float(row.battery_V))
            if hasattr(c, 'eso'):
                c.eso.update(state[10:13], diagnostic['interval_nominal_acceleration'], dt)
        previous = observed_allocation(ctx, row)
        if '_history' in c.__dict__:
            c._history.append((elapsed, np.asarray(previous.delta_cmd)))
            while len(c._history) > 500:
                c._history.popleft()
        elapsed += dt
    synchronize_previous(controller, previous, time_s=elapsed)
    return dict(rows=origin_index-start, first_arm_s=float(d.arm_s.iloc[start]),
                last_arm_s=float(d.arm_s.iloc[origin_index-1]), duration_s=elapsed,
                actual_actuator_state_supplied=False)


def synchronize_previous(controller, allocation, time_s=None):
    c = root_controller(controller)
    if hasattr(c, 'set_previous_allocation'):
        c.set_previous_allocation(allocation)
    if '_previous' in c.__dict__:
        c._previous = copy.deepcopy(allocation)
    if '_last_command' in c.__dict__:
        c._last_command = np.asarray(allocation.delta_cmd).copy()
    if time_s is not None and 'time' in c.__dict__:
        c.time = float(time_s)
    if '_history' in c.__dict__ and c._history:
        c._history[-1] = (c._history[-1][0], np.asarray(allocation.delta_cmd).copy())
    # Only the copied controller's allocator memory is synchronized.
    target = c.inner if 'inner' in c.__dict__ else c
    target.last_alloc = copy.deepcopy(allocation)


def feet_body(vehicle):
    raw = vehicle.raw
    legs = raw['gazebo_model']['legs']
    cg = np.asarray(raw['mass_properties']['cg_mm'])/1000.
    length = float(legs['length_mm'])/1000.
    splay = math.radians(legs['splay_deg'])
    radius = float(legs['hinge_radius_mm'])/1000.+length*math.sin(splay)
    height = float(legs['hinge_z_mm'])/1000.-length*math.cos(splay)
    return np.array([[radius*math.cos(math.radians(az)), radius*math.sin(math.radians(az)), height]
                     for az in legs['azimuth_deg']])-cg


def clearance_proxy(x, ground_z, feet):
    """Frozen estimated ground datum plus rigid geometry; not range sensing."""
    rotation = np.asarray(quat_to_rotmat(tuple(x[6:10])))
    return float(x[2]-ground_z + np.min((rotation@feet.T)[2])-np.min(feet[:, 2]))


def forecast_inputs(selected, mode='frozen_rc_voltage'):
    """Narrow causal boundary: no future flight response/commands can escape.

    Native time increments are retained. Primary assays freeze external inputs
    at the origin; the optional recorded-input mode is separately labelled.
    """
    columns = ['arm_s', 'dt_s', 'throttle', 'stick_right', 'stick_forward', 'battery_V']
    result = selected[columns].copy()
    if mode == 'frozen_rc_voltage':
        for name in columns[2:]:
            result[name] = float(result[name].iloc[0])
    elif mode != 'recorded_rc_voltage':
        raise ValueError('Unknown external-input conditioning')
    return result


def change_plant_delay(ctx, chain, plant, origin_index, delay_s):
    """Change forecast FIFO length using known past commands, keeping state.

    GimbalActuator pops one queue item per integration step. Merely shortening
    its parameter would leave the old, longer queue in place indefinitely.
    Reconstructing the queue from a past-only one-second replay fixes both
    shorter and longer delays without inventing historical commands or using
    hidden actuator measurements. Angle/rate/acceleration remain identical at
    the forecast origin; this is explicitly a post-origin sensitivity.
    """
    plant.gimbal_deadtime_s = float(delay_s)
    history = model_api.base.make_chain(plant, ctx['vehicle'])
    pending = deque([(-math.inf, ((0., 0.), 0., 0.))])
    d = ctx['d']
    origin = float(d.arm_s.iloc[origin_index])
    start = int(np.searchsorted(d.arm_s.to_numpy(), origin-1.))
    rows = list(d.iloc[start:origin_index+1].itertuples())
    for row, following in zip(rows[:-1], rows[1:]):
        cmd = model_api.base.command(ctx['p'], (row.motor_a, row.motor_b),
            np.radians((row.gimbal_inner_deg, row.gimbal_outer_deg)), row.battery_V, 'voltage')
        model_api.base.advance(None, history, pending, row.arm_s,
            following.arm_s-row.arm_s, cmd, ctx['delay'], plant)
    chain.gimbal.p = copy.deepcopy(plant)
    chain.gimbal._pending = copy.deepcopy(history.gimbal._pending)


class ContextualInner:
    """Inject *current* full-loop thrust/reference, with one common PID move."""
    def __init__(self, controller, baseline):
        self.controller = controller
        self.baseline = baseline
        self.voltage = None
        self.first = True
        self.last_reference = np.zeros(2)
        self.last_runtime_ms = 0.
        self.first_command_difference_deg = None

    def __getattr__(self, name):
        return getattr(self.controller, name)

    def update(self, q, omega, pitch_des, yaw_des, T_des, dt, *args, **kwargs):
        self.last_reference = np.array((pitch_des, yaw_des))+np.asarray(kwargs.get('tilt_offset', (0., 0.)))
        if hasattr(self.controller, 'set_context'):
            self.controller.set_context(thrust=T_des, voltage=self.voltage, dt=dt,
                                        reference=tuple(self.last_reference))
        started = time.perf_counter()
        result = self.controller.update(q, omega, pitch_des, yaw_des, T_des, dt, *args, **kwargs)
        self.last_runtime_ms = 1000.*(time.perf_counter()-started)
        if self.first:
            common = self.baseline.update(q, omega, pitch_des, yaw_des, T_des, dt, *args, **kwargs)
            self.first_command_difference_deg = float(np.degrees(np.linalg.norm(np.asarray(result)-common)))
            synchronize_previous(self.controller, self.baseline.last_alloc)
            result = common
            self.first = False
        return result


def summarize(trace, planned_end, reason):
    duration = planned_end-float(trace.arm_s.iloc[0])
    elapsed = float(trace.arm_s.iloc[-1]-trace.arm_s.iloc[0])
    error = trace.target_pointing_error_deg.to_numpy()
    area = float(np.trapezoid(error**2, trace.arm_s)) if len(trace)>1 else 0.
    # A normal native-sample tail is not a failure; use its last value.
    tail = max(0., duration-elapsed)
    tail_error = float(error[-1]) if reason == 'window_end' else 45.
    def finite_max(column):
        values = trace[column].to_numpy(dtype=float)
        values = values[np.isfinite(values)]
        return float(values.max()) if len(values) else None
    return dict(duration_s=elapsed, planned_duration_s=duration, stop_reason=reason,
        penalized_rms_error_deg=math.sqrt((area+tail*tail_error**2)/max(duration, 1e-9)),
        peak_tilt_deg=float(trace.tilt_deg.max()),
        min_height_m=float(trace.height_m.min()), final_height_m=float(trace.height_m.iloc[-1]),
        min_clearance_proxy_m=float(trace.clearance_proxy_m.min()),
        max_xy_error_m=float(trace.xy_error_m.max()), final_xy_error_m=float(trace.xy_error_m.iloc[-1]),
        max_horizontal_speed_mps=float(trace.horizontal_speed_mps.max()),
        max_lateral_rate_dps=float(trace.lateral_rate_dps.max()),
        saturation_fraction=float(trace.sat_gimbal.mean()),
        thrust_saturation_fraction=float(trace.sat_thrust.mean()),
        update_p99_ms=float(np.quantile(trace.update_ms, .99)),
        mpc_solver_failures=int(trace.mpc_solver_failures.max()),
        max_mpc_slack_normalized=finite_max('mpc_slack_max_normalized'),
        max_mpc_predicted_violation_normalized=finite_max('mpc_predicted_violation_max_normalized'),
        mpc_total_solves=int(trace.mpc_total_solves.max()),
        max_mpc_solver_iterations=int(trace.mpc_solver_iterations.max()),
        source='Retrospective U139 initialization; closed XY/height/attitude; ideal navigation; ground proxy, not contact dynamics')


def run_measured(job, method, model, *, controller_factory=None, save=None):
    if job['run'] != 'U139':
        raise ValueError('Full-loop archive adapter is explicitly U139 only')
    ctx = context(); d = ctx['d']
    a = int(np.argmin(np.abs(d.arm_s.to_numpy()-job['origin'])))
    b = int(np.searchsorted(d.arm_s.to_numpy(), job['end'], side='right')-1)
    if a not in ctx['snapshots']:
        raise ValueError('Origin not prepared in declared jobs')
    if b <= a:
        raise ValueError('Empty forecast')
    flight, chain, pending = copy.deepcopy(ctx['snapshots'][a])
    baseline = copy.deepcopy(flight.controller.attitude)
    factory = controller_factory or default_factory
    candidate = factory(copy.deepcopy(baseline), method, warmup_s=0.)
    warmup = prime_controller(candidate, ctx, a, float(job.get('prefix_s', 3.)))
    inner = ContextualInner(candidate, baseline)
    flight.controller.attitude = inner
    flight.position_hold.prefix_target = None
    # No acceptance/selection flags are replayed after the initial snapshot.
    target_xy = np.asarray(flight.position_hold.reference_xy, dtype=float)
    ground_z = float(flight.sequence.ground_z)
    target_height = float(flight._altitude_target)
    feet = feet_body(ctx['vehicle'])
    plant = copy.deepcopy(ctx['p'])
    plant.L *= float(model.get('lever_scale', 1.))
    if 'servo_delay_s' in model:
        # Observer belief stays nominal. Plant history was also inferred at the
        # nominal dynamics; this is an origin-onward uncertainty sensitivity.
        change_plant_delay(ctx, chain, plant, a, model['servo_delay_s'])
    moment = model.get('moment_body_Nm', model_api.BASE_BIAS['moment_body_Nm'])
    env = model_api.base.ConstantWrench(ctx['force_world'], moment)
    x = ctx['x'][a].copy()
    mode = job.get('exogenous', 'frozen_rc_voltage')
    selected = forecast_inputs(d.iloc[a:b+1], mode)
    previous = None  # Ignored by observed=False; never pass a future log row.
    rows=[]; reason='window_end'
    for k, row in enumerate(selected.itertuples()):
        inner.voltage = float(row.battery_V)
        command = model_api.base.control_step(flight, x, row, previous, observed=False)
        reference = inner.last_reference
        qtarget = np.asarray(euler_to_quat(*reference, 0.))
        error = float(np.degrees(model_api.pointing_error(x[6:10][None, :], qtarget[None, :]))[0])
        tilt = math.degrees(math.acos(float(np.clip(1-2*(x[7]**2+x[8]**2), -1, 1))))
        clearance = clearance_proxy(x, ground_z, feet)
        diagnostics = getattr(candidate, 'diagnostics', {})
        rows.append(dict(arm_s=float(row.arm_s), **dict(zip(model_api.STATE_COLUMNS, x)),
            tilt_deg=tilt, target_pointing_error_deg=error,
            reference_x_deg=math.degrees(reference[0]), reference_y_deg=math.degrees(reference[1]),
            target_height_m=target_height, height_m=float(x[2]-ground_z), clearance_proxy_m=clearance,
            target_x_m=target_xy[0], target_y_m=target_xy[1], xy_error_m=float(np.linalg.norm(x[:2]-target_xy)),
            horizontal_speed_mps=float(np.linalg.norm(x[3:5])), lateral_rate_dps=float(np.degrees(np.linalg.norm(x[10:12]))),
            thrust_N=command.thrust_n, inner_deg=math.degrees(command.gimbal_inner_rad),
            outer_deg=math.degrees(command.gimbal_outer_rad), motor_a=command.motor_a, motor_b=command.motor_b,
            sat_gimbal=int(command.sat_gimbal), sat_thrust=int(command.sat_thrust),
            voltage_V=float(row.battery_V), throttle=float(row.throttle), update_ms=inner.last_runtime_ms,
            mpc_solver_failures=int(diagnostics.get('mpc_solver_failures', 0)),
            mpc_total_solves=int(diagnostics.get('mpc_total_solves', diagnostics.get('mpc_solve_count', 0))),
            mpc_solver_iterations=int(diagnostics.get('mpc_solver_iterations', -1)),
            mpc_slack_max_normalized=float(diagnostics.get('mpc_slack_max_normalized', 0.)),
            mpc_predicted_violation_max_normalized=float(diagnostics.get('mpc_predicted_violation_max_normalized', 0.)),
            mpc_predicted_angle_excess_rad=float(diagnostics.get('mpc_predicted_angle_excess_rad', 0.)),
            mpc_predicted_rate_excess_rad_s=float(diagnostics.get('mpc_predicted_rate_excess_rad_s', 0.)),
            mpc_solve_status=str(diagnostics.get('mpc_solve_status', 'not_mpc'))))
        if not np.isfinite(x).all():reason='nonfinite_domain';break
        if tilt>=45.:reason='tilt45_domain';break
        if clearance<=0.:reason='ground_proxy_domain';break
        if k==len(selected)-1:break
        delta=(command.gimbal_inner_rad, command.gimbal_outer_rad)
        actuation=model_api.base.command(ctx['p'],(command.motor_a,command.motor_b),delta,row.battery_V,'voltage')
        elapsed=float(selected.arm_s.iloc[k+1]-row.arm_s)
        x=model_api.base.advance(x,chain,pending,row.arm_s,elapsed,actuation,ctx['delay'],plant,env)
        previous=row
    trace=pd.DataFrame(rows)
    trace.attrs.update(stop_reason=reason, warmup=warmup, exogenous=mode)
    metric=summarize(trace,float(job['end']),reason)
    metric.update(job=job['id'],event=job['event'],stage=job['stage'],method=method['id'],model=model['name'],
                  raw_first_command_difference_deg=inner.first_command_difference_deg,
                  applied_first_command_difference_deg=0.)
    if save:
        path=Path(save);path.parent.mkdir(parents=True,exist_ok=True)
        trace.to_csv(path,index=False,lineterminator='\n')
    return trace,metric


def worker(item):
    return run_measured(item['job'],item['method'],item['model'],save=item.get('save'))[1]
