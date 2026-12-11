"""Run a matched comparison on the current analytic TVC plant, without ROS."""

import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import replace
from functools import lru_cache, partial
import itertools
import math
from pathlib import Path
import sys
import time

import numpy as np
import pandas as pd
import yaml

from studies.attitude_learning.paper_reproduction.common import ROOT, dump, make_spec, sha

PACKAGE = ROOT/'src/tvc_control'
sys.path.insert(0, str(PACKAGE))
from tvc_control.config import load, load_flight, load_gains, load_px4, load_vehicle_params
from tvc_control.control.allocation import motor_setpoint
from tvc_control.control.mathx import quat_normalize, quat_to_rotmat, tilt_angle
from tvc_control.physics.actuators import ActuatorChain
from tvc_control.physics.environment import Environment, Push, feet_from_settings
from tvc_control.physics.rigidbody import dynamics, rk4_step
from tvc_control.physics.sensors import PerfectEstimator, SensorSettings, VehicleEstimator

from .controllers import Cascaded, Chen, DentonAttitude, ERocket, Predictive, QuadRocket
from .guidance import CommonReference, PlannedReference, native_plan

HERE = Path(__file__).resolve().parent
DEFAULT_OUTPUT = 'gnc_comparison_20261118_flight_pi'
METHODS = ('PI fast_plus', 'PI + FF', 'Linsen', 'Spannagl', 'QuadRocket', 'Santos',
           'Chen', 'Chen stabilized', 'Denton')
SETTINGS = PACKAGE/'tvc_control/settings'
STATE = ('x_m', 'y_m', 'z_m', 'vx_mps', 'vy_mps', 'vz_mps',
         'qw', 'qx', 'qy', 'qz', 'wx_rad_s', 'wy_rad_s', 'wz_rad_s')


@lru_cache(maxsize=1)
def settings():
    return yaml.safe_load((HERE/'scenarios.yaml').read_text(encoding='utf-8'))


def vehicle_inputs():
    if not Path(sys.modules['tvc_control'].__file__).resolve().is_relative_to(PACKAGE):
        raise RuntimeError('Run this benchmark in a fresh Python process with the current vehicle package')
    # Pass paths explicitly while the working tree's settings relocation is in progress.
    path = SETTINGS/'vehicle.yaml'
    vehicle, params = load(path), load_vehicle_params(path)
    flight, px4 = load_flight(SETTINGS/'flight.yaml'), load_px4(SETTINGS/'px4.yaml')
    cfg = settings()
    spec = make_spec(dict(p=params, vehicle=vehicle))
    spec.update(thrust_max=min(params.T_max, params.m*params.g*flight['flight']['cap_fraction']),
                torque_max=params.tau_p_max, motor_max=cfg['motor_limit'],
                control_dt=cfg['control_dt_s'])
    return vehicle, params, flight, px4, spec


class Observation:
    """Common delayed fused-state emulator with optional colored horizontal errors."""

    def __init__(self, vehicle, condition, initial, step, config):
        sensor = SensorSettings.from_yaml(vehicle.raw['sensors'])
        delay_steps = round(sensor.state_delay_s/step)
        self.history = deque([initial.copy()]*(delay_steps+1), maxlen=delay_steps+1)
        self.error = np.zeros(4)
        self.rng = np.random.default_rng(condition['seed']+1)
        self.noisy = condition['nav_noise']
        self.estimate = PerfectEstimator()
        if self.noisy:
            sensor = replace(sensor, height_wander_m=config['height_wander_m'],
                             height_thrust_error_m=config['height_thrust_error_m'])
            self.estimate = VehicleEstimator(sensor, condition['seed'])
            self.decay = math.exp(-settings()['control_dt_s']/config['correlation_s'])
            self.innovation = math.sqrt(1.-self.decay**2)*np.repeat(
                [config['horizontal_position_m'], config['horizontal_velocity_mps']], 2)

    def sample(self, t, thrust_fraction):
        x = self.history[0]
        estimate = self.estimate.estimate(x[:3], x[3:6], x[6:10], x[10:13], t,
                                          motors_on=True, thrust_fraction=thrust_fraction)
        if not self.noisy:
            return estimate
        self.error = self.decay*self.error + self.innovation*self.rng.standard_normal(4)
        return replace(estimate,
            pos_i=tuple(np.asarray(estimate.pos_i)+np.r_[self.error[:2], 0.]),
            vel_i=tuple(np.asarray(estimate.vel_i)+np.r_[self.error[2:], 0.]))


def motor_command(requested, params, spec):
    rings = np.clip(requested[:2], params.delta_min, params.delta_max)
    thrust = float(np.clip(requested[2], params.T_min, spec['thrust_max']))
    torque = float(np.clip(requested[3], -spec['torque_max'], spec['torque_max']))
    motors = np.clip(motor_setpoint(thrust, torque, params)[:2], 0., spec['motor_max'])
    t, q = params.surface.forward_norm(*(2.*motors-1.))
    return np.r_[rings, max(0., t), q], motors


def controller(name, params, gains, flight, spec, state, previous):
    config = settings()['controllers'].get(name, {})
    if name in ('Linsen', 'Spannagl'):
        return Predictive(name, params, gains, spec, config, state, previous)
    if name in ('PI fast_plus', 'PI + FF', 'Denton'):
        inner = DentonAttitude(params, gains, config) if name == 'Denton' else None
        return Cascaded(params, gains, flight, previous, inner, feedforward=name == 'PI + FF')
    factory = {'QuadRocket': QuadRocket, 'Santos': ERocket, 'Chen': Chen, 'Chen stabilized': Chen}[name]
    return factory(params, spec, config)


def score(trace, task, duration, reason, cfg):
    t = trace['t_s'].to_numpy()
    remaining = max(0., duration-t[-1])
    tail = cfg['missing_tail']
    final = trace.iloc[-1]
    target = np.asarray(task['goal'])
    position = final[['x_m', 'y_m', 'z_m']].to_numpy(dtype=float)
    terminal_xy = float(np.linalg.norm(position[:2]-target[:2]))
    terminal_z = float(abs(position[2]-target[2]))
    terminal_speed = float(np.linalg.norm(final[['vx_mps', 'vy_mps', 'vz_mps']].to_numpy(dtype=float)))
    limits = cfg['terminal']

    def rms(column, missing):
        values = trace[column].to_numpy()
        return math.sqrt((np.trapezoid(values**2, t)+remaining*missing**2)/duration)

    attempts = trace[trace['solve_attempted']]
    return {
        'stop': reason, 'duration_s': float(t[-1]), 'planned_s': duration,
        'completed': reason == 'window_end',
        'terminal_pass': (reason == 'window_end' and terminal_xy <= limits['xy_m']
                          and terminal_z <= limits['z_m'] and terminal_speed <= limits['speed_mps']),
        'xy_rms_m': rms('xy_error_m', tail['xy_m']),
        'z_rms_m': rms('z_error_m', tail['z_m']),
        'tilt_rms_deg': rms('tilt_deg', tail['tilt_deg']),
        'terminal_xy_m': terminal_xy, 'terminal_z_m': terminal_z,
        'terminal_speed_mps': terminal_speed,
        'peak_tilt_deg': float(trace['tilt_deg'].max()),
        'minimum_clearance_m': float(trace['clearance_m'].min()),
        'gimbal_at_limit_pct': 100.*float(trace['gimbal_at_limit'].iloc[:-1].mean()),
        'thrust_at_limit_pct': 100.*float(trace['thrust_at_limit'].iloc[:-1].mean()),
        'thrust_impulse_Ns': float(np.trapezoid(trace['applied_thrust_N'], t)),
        'updates_p99_ms': float(trace['update_ms'].iloc[:-1].quantile(.99)),
        'solves': len(attempts),
        'solver_failures': int(final['solver_failures']),
        'solver_p99_ms': float(attempts['solve_ms'].quantile(.99)) if len(attempts) else None,
        'solver_deadline_misses': int((attempts['solve_ms'] > attempts['deadline_ms']).sum()),
    }


def simulate(name, task, condition, path, *, step=None):
    cfg = settings()
    vehicle, params, flight, _, spec = vehicle_inputs()
    dt = cfg['control_dt_s']
    physics_dt = cfg['physics_dt_s'] if step is None else step
    substeps = round(dt/physics_dt)
    if substeps*physics_dt != dt:
        raise ValueError('Use a physics step that divides the control step')
    plant = replace(params, L=params.L*condition['lever_scale'],
                    gimbal_deadtime_s=params.gimbal_deadtime_s+condition['extra_servo_delay_s'])
    motor = vehicle.motor_dynamics
    chain = ActuatorChain(plant, motor['model'], motor['tau_s'], motor['deadtime_s'])
    env = Environment([Push(**task['push'])] if 'push' in task else [])
    x = np.r_[path(0.)['position'], np.zeros(3), 1., np.zeros(6)]
    weight = params.m*params.g
    previous, motors = motor_command(np.r_[0., 0., weight, 0.], params, spec)
    active = previous.copy()
    achieved_ring, thrust, _ = chain.update(active[:2], active[2]*condition['thrust_scale'],
                                             active[3], physics_dt)
    law = controller(name, params, load_gains(cfg['gains'], SETTINGS/'gains.yaml'),
                     flight, spec, x, previous)
    observer = Observation(vehicle, condition, x, physics_dt, cfg['nav_noise'])
    history = deque()
    feet = np.asarray(feet_from_settings(vehicle))
    z_offset = float(feet[:, 2].min())
    consecutive_tilt = 0
    rows = []
    reason = 'window_end'
    for k in range(math.ceil(path.duration/dt)+1):
        t = min(path.duration, k*dt)
        if not np.isfinite(x).all():
            reason = 'nonfinite'
            break
        goal = path(t)
        rotation = np.asarray(quat_to_rotmat(tuple(x[6:10])))
        tilt = math.degrees(tilt_angle(tuple(x[6:10])))
        clearance = float(x[2] + (feet@rotation[2]).min()-z_offset)
        consecutive_tilt = consecutive_tilt+1 if tilt > flight['stops']['max_tilt_deg'] else 0
        if clearance <= 0.:
            reason = 'ground_intersection'
        elif consecutive_tilt >= flight['stops']['tilt_samples']:
            reason = 'tilt_stop'
        terminal = reason != 'window_end' or t >= path.duration-1e-10
        attempted, runtime = False, 0.
        if not terminal:
            state = observer.sample(t, thrust/weight)
            started = time.perf_counter()
            if isinstance(law, Predictive):
                requested = law.step(state, previous, goal, dt, path)
                attempted = law.solver_call
            else:
                requested = law.step(state, previous, goal, dt)
            previous, motors = motor_command(requested, params, spec)
            runtime = 1000.*(time.perf_counter()-started)
        rows.append(dict(t_s=t, **dict(zip(STATE, x)),
            target_x=goal['position'][0], target_y=goal['position'][1], target_z=goal['position'][2],
            xy_error_m=np.linalg.norm(x[:2]-goal['position'][:2]), z_error_m=x[2]-goal['position'][2],
            tilt_deg=tilt, clearance_m=clearance, applied_thrust_N=thrust,
            applied_inner_deg=np.degrees(achieved_ring[0]), applied_outer_deg=np.degrees(achieved_ring[1]),
            ring_inner_deg=np.degrees(previous[0]), ring_outer_deg=np.degrees(previous[1]),
            pwm_a_us=1000.+1000.*motors[0], pwm_b_us=1000.+1000.*motors[1],
            gimbal_at_limit=np.any(previous[:2] <= np.asarray(params.delta_min)+math.radians(.05))
                           or np.any(previous[:2] >= np.asarray(params.delta_max)-math.radians(.05)),
            thrust_at_limit=previous[2] >= spec['thrust_max']-.02 or np.max(motors) >= spec['motor_max']-1e-5,
            update_ms=runtime, solve_attempted=attempted,
            solve_ms=law.runtime_ms if attempted else 0.,
            deadline_ms=1000.*law.period if attempted else 1000.*dt,
            solver_failures=getattr(law, 'failures', 0)))
        if terminal:
            break

        history.append((t+cfg['transport_delay_s'], previous))
        for j in range(substeps):
            now = t+j*physics_dt
            h = min(physics_dt, path.duration-now)
            if h <= 1e-10:
                break
            while history and history[0][0] <= now+1e-10:
                _, active = history.popleft()
            achieved_ring, thrust, torque = chain.update(active[:2],
                condition['thrust_scale']*active[2], active[3], physics_dt)
            x = rk4_step(dynamics, now, x, h, thrust, achieved_ring, plant, torque,
                         env, chain.gimbal.accel)
            x[6:10] = quat_normalize(tuple(x[6:10]))
            observer.history.append(x.copy())
    trace = pd.DataFrame(rows)
    return trace, score(trace, task, path.duration, reason, cfg)


def run_case(case, destination):
    name, task_id, condition_id, label, plan = case
    cfg = settings()
    task = cfg['tasks'][task_id]
    path = CommonReference(task) if plan is None else PlannedReference(task, plan)
    trace, metrics = simulate(name, task, cfg['conditions'][condition_id], path)
    file = f"{label}_{task_id}_{condition_id}_{name.replace(' ', '_')}.csv"
    metrics.update(method=name, task=task_id, condition=condition_id, reference=label, trace=file)
    with (destination/'traces'/file).open('x', encoding='utf-8', newline='\n') as result:
        trace.to_csv(result, index=False, lineterminator='\n')
    return metrics


def inputs():
    sources = [*SETTINGS.glob('*.yaml'), HERE/'scenarios.yaml']
    sources.extend(HERE/f'{name}.py' for name in ('benchmark', 'controllers', 'guidance'))
    for folder in ('control', 'physics'):
        sources.extend((PACKAGE/'tvc_control'/folder).glob('*.py'))
    sources += [PACKAGE/'tvc_control/config.py', ROOT/'config/px4/tvc_pixhawk6c_v1.17.params']
    sources += [HERE.parent/'paper_reproduction'/f'{name}.py' for name in ('common', 'linsen', 'spannagl')]
    sources.append(HERE.parent/'sequential_campaign'/'vertical_ff.py')
    return {path.relative_to(ROOT).as_posix(): sha(path) for path in sorted(sources)}


def main():
    cfg = settings()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default=DEFAULT_OUTPUT, help='new folder name under out/')
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--method', action='append', choices=METHODS)
    parser.add_argument('--task', action='append', choices=cfg['tasks'])
    parser.add_argument('--condition', action='append', choices=cfg['conditions'])
    parser.add_argument('--common-only', action='store_true')
    args = parser.parse_args()
    if Path(args.output).name != args.output or args.output in ('.', '..'):
        parser.error('--output must be a folder name')
    destination = ROOT/'out'/args.output
    if (not destination.resolve().is_relative_to(ROOT/'out') or
            destination.parent.is_symlink() or getattr(destination.parent, 'is_junction', lambda: False)()):
        parser.error('Output must be inside the repository out folder')
    destination.mkdir(exist_ok=False)
    (destination/'traces').mkdir()
    before = inputs()
    _, _, _, px4, spec = vehicle_inputs()
    methods, tasks = args.method or METHODS, args.task or list(cfg['tasks'])
    conditions = args.condition or list(cfg['conditions'])
    cases = [(name, task, condition, 'common', None)
             for name, task, condition in itertools.product(methods, tasks, conditions)]
    plans = {}
    if not args.common_only:
        for task in tasks:
            if task not in cfg['native_guidance']:
                continue
            for name in ('Linsen', 'Spannagl'):
                if name in methods:
                    label = name.lower()+'_guidance'
                    plan = native_plan(name, cfg['tasks'][task], spec, cfg['native_guidance'][task])
                    plans[f'{name}_{task}'] = plan
                    print(f"{name} {task} guidance: {plan['status']}, {plan['time'][-1]:.2f} s", flush=True)
                    if plan['success']:
                        matched = [candidate for candidate in (name, 'PI fast_plus', 'PI + FF')
                                   if candidate in methods]
                        cases.extend((candidate, task, condition, label, plan)
                                     for candidate, condition in itertools.product(matched, conditions))
    dump(destination/'manifest.json', dict(source_hashes=before, options=vars(args),
        settings=cfg, vehicle_spec=spec, px4_configuration=px4['configuration_id'],
        expected_cases=len(cases), plans=plans))
    metrics = []
    if args.workers == 1:
        for case in cases:
            metrics.append(run_case(case, destination))
            print(f"{len(metrics)}/{len(cases)} {metrics[-1]['trace']} {metrics[-1]['stop']}", flush=True)
    else:
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            work = [pool.submit(run_case, case, destination) for case in cases]
            for result in as_completed(work):
                metrics.append(result.result())
                print(f"{len(metrics)}/{len(cases)} {metrics[-1]['trace']} {metrics[-1]['stop']}", flush=True)
    if inputs() != before:
        raise RuntimeError('Comparison source inputs changed while the experiment ran')
    metrics.sort(key=lambda row: (row['reference'], row['task'], row['condition'], METHODS.index(row['method'])))
    dump(destination/'metrics.json', metrics)
    pd.DataFrame(metrics).to_csv(destination/'metrics.csv', index=False, lineterminator='\n')
    print(destination, flush=True)


if __name__ == '__main__':
    main()
