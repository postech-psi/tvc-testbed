"""Continuous offline trials with archived command bounds and shared flight loops."""
from collections import deque
import copy
from dataclasses import replace
import math
import time
from types import SimpleNamespace

import numpy as np
import pandas as pd

from . import engine as e
from .horizontal_ff import HorizontalFeedforward
from .lqr import HoverLQR
from .tasks import reference
from .vertical_ff import AltitudeFeedforward
from studies.attitude_learning.adaptive_setups import mpc, controllers as adaptive
from studies.attitude_learning.flight_domain.effective_allocation import make_controller
from studies.attitude_learning.flight_domain.controllers import ring_effectiveness
from tvc_control.control.mathx import euler_to_quat, quat_to_rotmat, quat_to_euler
from tvc_control.control.allocation import motor_setpoint


LIMITS = e.LIMITS[0]
REPRESENTATION = e.ROOT/'out/attitude_learning/flight_domain/learning/representation_100.json'
DT = .01

METHODS = {
    'PI': ('pid', {}),
    'PI+ESO': ('dob', {'dob_bandwidth_hz': .5}),
    'LQR+ESO': ('lqr', {}),
    'MPC+ESO': ('mpc', {'effort_weight': .2}),
    'INDI': ('actuator_indi', {'indi_gain_scale': .75}),
    'RLS trim/effectiveness': ('param_adaptive', {}),
    'Constant composite': ('composite_constant', {'process_noise': 1., 'measurement_noise': 1.}),
    'Physics composite': ('composite_physical', {'process_noise': .1, 'measurement_noise': 1.}),
    'Linear-feature composite': ('composite_linear', {'process_noise': 1., 'measurement_noise': .3}),
    'DAIML composite': ('composite_learned', {'process_noise': 1., 'measurement_noise': 1.}),
}


def ramp(t, start, end):
    return float(np.clip((t - start)/(end - start), 0., 1.))


def mass_properties(dry, extra_mass, location):
    """Instantaneous rigid properties for a point payload relative to dry CG."""
    total = dry.m + extra_mass
    location = np.asarray(location, dtype=float)
    shift = extra_mass / total * location
    inertia = dry.m * extra_mass / total * (np.dot(location, location)*np.eye(3)
                                          - np.outer(location, location))
    return replace(dry, m=total, dx=dry.dx-shift[0], dy=dry.dy-shift[1], L=dry.L+shift[2],
                   Ix=dry.Ix+inertia[0, 0], Iy=dry.Iy+inertia[1, 1], Iz=dry.Iz+inertia[2, 2],
                   Ixy=dry.Ixy+inertia[0, 1], Ixz=dry.Ixz+inertia[0, 2], Iyz=dry.Iyz+inertia[1, 2])


class Environment:
    def __init__(self, pulses, bias_force, bias_moment, chirp=None):
        self.pulses = pulses
        self.force = np.asarray(bias_force)
        self.moment = np.asarray(bias_moment)
        self.chirp = chirp

    def wrench(self, t, *_):
        if self.chirp:
            start, duration, f0, f1, strength = self.chirp
            elapsed = t - start
            if 0. <= elapsed <= duration:
                envelope = math.sin(math.pi * min(elapsed, duration-elapsed, 1.)/2)**2
                phase = 2.*math.pi*(f0*elapsed + .5*(f1-f0)*elapsed**2/duration)
                a, b = strength * envelope * np.array([math.sin(phase), math.sin(phase+math.pi/2)])
                return self.force + np.array([1.5*b, -1.5*a, -.25*envelope]), self.moment + .095*np.array([a,b,0.])
        for pulse in self.pulses:
            phase = (t - pulse['start']) / pulse['duration']
            if 0. <= phase <= 1.:
                scale = pulse['size'] * math.sin(math.pi*phase)
                return self.force + scale*np.asarray(pulse['force']), self.moment + scale*np.asarray(pulse['moment'])
        return self.force, self.moment


def initialize_controller(inner, method, case, braking, augmentation=None):
    kind, config = METHODS.get(method, ('augmentation', {}))
    if kind == 'pid' and augmentation is None:
        return inner
    if augmentation is not None:
        result = augmentation(inner)
    elif kind == 'lqr':
        result = HoverLQR(inner, use_eso=True)
    elif kind == 'mpc':
        result = mpc.make_controller(inner, 'mpc_offset', config, warmup_s=0.)
    elif kind == 'param_adaptive':
        result = adaptive.make_controller(inner, kind, config={'motor_limit': LIMITS['motor_max']}, warmup_s=0.)
    else:
        result = make_controller(inner, kind, config=dict(config, motor_limit=LIMITS['motor_max']),
            warmup_s=0., model_path=REPRESENTATION)
    if isinstance(result, mpc.AttitudeMPC) and augmentation is not None:
        kind = 'mpc'
    current = result.__dict__.get('controller', result)
    previous = e.allocation(case['p'], case['previous'])
    if braking:
        # Set the known steady input history and corresponding nominal observer
        # state. Start with no measured acceleration innovation.
        observer = current.observer
        observer.active = (tuple(case['previous'][:2]), case['previous'][2], 0.)
        observer.chain.gimbal.delta = case['previous'][:2].copy()
        observer.chain.motor.T = float(case['previous'][2])
        observer.previous_omega = None
        current.eso.rate = None
        if kind in ('lqr', 'mpc'):
            current.time = 1.
            current._active = True
            current._handoff_start = 0.
            current._next_solve = current.time
            current._last_command = case['previous'][:2].copy()
            current._history = deque((current.time - DT*j, case['previous'][:2].copy()) for j in range(9, 0, -1))
            current.compute_latency_s = .01 if kind == 'mpc' else 0.
        elif kind == 'dob':
            current._active = True
            current._bias[:] = 0.
    else:
        for i in range(1, len(case['prefix_t'])):
            dt = float(case['prefix_t'][i] - case['prefix_t'][i-1])
            state = case['prefix_x'][i]
            command = e.allocation(case['p'], case['prefix_u'][i-1])
            current.set_context(thrust=command.T_cmd, voltage=case['voltage'], dt=dt, reference=(0., 0.))
            if kind in ('lqr', 'mpc'):
                estimate = current.observer.observe(state[6:10], state[10:13], dt, command,
                    thrust=command.T_cmd, voltage=case['voltage'])
                current.eso.update(state[10:13], estimate['interval_nominal_acceleration'], dt)
            else:
                current.observe(state[6:10], state[10:13], dt, previous_allocation=command,
                                voltage=case['voltage'], allow_adaptation=False)
        if kind in ('lqr', 'mpc'):
            current.time = case['origin'] - case['prefix_t'][0]
            current._history = deque((float(t-case['prefix_t'][0]), u[:2].copy())
                                     for t, u in zip(case['prefix_t'], case['prefix_u']))
            current._last_command = case['previous'][:2].copy()
            current.compute_latency_s = .01 if kind == 'mpc' else 0.
    if hasattr(current, 'set_previous_allocation'):
        current.set_previous_allocation(previous)
    if '_previous' in current.__dict__:
        current._previous = previous
    current.inner.last_alloc = previous
    return result


def braking_initial(case, plant):
    """The worked +3 deg/-10 deg/s snapshot, with +4 deg above outer trim."""
    case['x'][6:10] = euler_to_quat(math.radians(3.), 0., 0.)
    case['x'][10:13] = np.radians([-10., 0., 0.])
    thrust = plant.m*plant.g
    from studies.attitude_learning.controllers import inertia_tensor
    inertia = inertia_tensor(plant)
    effect = ring_effectiveness(plant, np.zeros(2), thrust, 0.)
    drift = np.linalg.solve(inertia, np.cross((plant.dx, plant.dy, 0.), (0., 0., thrust)))[:2]
    trim = np.linalg.solve(effect, -drift)
    rings = trim + np.radians([0., 4.])
    inner = case['inner']
    inner.reset()
    for _ in range(300):
        inner.lowpass_x.update(float(effect[0, 1]*math.radians(4.)), DT)
    inner.last_alloc = e.allocation(plant, np.r_[rings, thrust, 0.])
    case['previous'] = np.r_[rings, thrust, 0.]
    chain = e.base.make_chain(plant, case['ctx']['vehicle'])
    chain.gimbal.delta = rings.copy()
    chain.gimbal._pending = [rings.copy() for _ in range(round(plant.gimbal_deadtime_s/.001))]
    chain.motor.T = thrust
    case['chain'] = chain
    case['pending'] = deque([(-1., (tuple(rings), thrust, 0.))])
    return trim


def run(job, method, *, mass_control='fixed', learner=None, augmentation=None, policy_factory=None):
    case = e.prepare_case(dict(id='continuous_base', duration=1., role='synthetic', synthetic=True), LIMITS)
    p = case['p']
    inner = e.configure_gains(case['inner'], None)
    plant = copy.deepcopy(p)
    plant.L *= job.get('lever_scale', 1.)
    plant.gimbal_deadtime_s += job.get('extra_delay', 0.)
    case['chain'].gimbal.p = plant
    braking = job['kind'] == 'braking'
    trim = braking_initial(case, plant) if braking else np.zeros(2)
    controller = initialize_controller(inner, method, case, braking, augmentation)
    flight = case['flight']
    x = case['x'].copy()
    if not braking:
        flight.controller.attitude = controller
        horizontal = HorizontalFeedforward(flight.position_hold, p.g)
        altitude = AltitudeFeedforward(flight.controller.altitude)
        flight.position_hold = horizontal
        flight.controller.altitude = altitude
        # Preserve the historical absolute force ceiling for all mass schedules.
        altitude.inner.p = copy.copy(p)
    model = e.MODELS[job.get('model', 0)]
    env = Environment(job.get('pulses', []), np.zeros(3) if braking else case['force'],
                      np.zeros(3) if braking else model['moment_body_Nm'], job.get('chirp'))
    feet = e.archive.feet(case['ctx']['vehicle'])
    chain, pending = case['chain'], case['pending']
    offset = case['offset']
    origin = 0. if braking else case['origin']
    voltage = None if braking else job.get('voltage', case['voltage'])
    mass_case = job.get('mass', {})
    extra = mass_case.get('extra_kg', 0.)
    location = mass_case.get('location', [0., 0., .16])
    drain_start, drain_end = mass_case.get('drain', [5., 30.])
    rows = []
    reason = 'window_end'
    force_proxy = None
    current = controller.__dict__.get('controller', controller)
    command_policy = policy_factory(dict(case, voltage=voltage), x) if policy_factory is not None else None
    for k in range(round(job['duration']/DT)+1):
        t = k * DT
        now = origin + t
        remaining = extra*(1.-ramp(t, drain_start, drain_end))
        actual = mass_properties(plant, remaining if mass_case.get('physical') else 0., location) if extra else plant
        rotation = np.asarray(quat_to_rotmat(tuple(x[6:10])))
        lean = np.asarray(quat_to_euler(tuple(x[6:10])))
        height = float(x[2])
        clearance = height+np.min((rotation@feet.T)[2])-np.min(feet[:, 2])
        target = reference(job['path'], t) if 'path' in job else dict(position=np.array([0., 0., 1.2]),
            velocity=np.zeros(3), acceleration=np.zeros(3))
        started = time.perf_counter()
        if hasattr(current, 'set_context'):
            current.set_context(thrust=case['previous'][2], voltage=voltage, dt=DT, reference=(0., 0.))
        # A separate propulsion estimate uses command history, not actual motor thrust.
        if force_proxy is None:
            force_proxy = CommandThrust(case, origin)
        proxy = force_proxy.project(rotation, voltage, k)
        if learner is not None:
            learner.observe(proxy, float(x[5]))
        estimate = p.m + extra
        if mass_control == 'schedule':
            estimate = p.m + remaining
        elif learner is not None:
            estimate = learner.mass(estimate)
        if command_policy is not None and hasattr(command_policy, 'reference'):
            target, estimate = command_policy.reference(x, target, case['previous'], proxy, t, estimate)
        if braking:
            controller.update(tuple(x[6:10]), tuple(x[10:13]), 0., 0., p.m*p.g, DT, roll_hold=False)
            alloc = controller.last_alloc
            u = np.r_[alloc.delta_cmd, alloc.T_cmd, alloc.tau_p]
        else:
            horizontal.reference_xy = tuple(target['position'][:2] + offset[:2])
            horizontal.motion.target_xy = None
            horizontal.velocity = target['velocity'][:2]
            horizontal.acceleration = target['acceleration'][:2]
            altitude.reference_velocity = target['velocity'][2]
            altitude.reference_acceleration = target['acceleration'][2]
            altitude.inner.p.m = estimate
            flight._altitude_target = float(target['position'][2])
            row = SimpleNamespace(arm_s=now, dt_s=DT, throttle=case['throttle'], stick_right=0., stick_forward=0.)
            cmd = e.base.control_step(flight, x+np.r_[offset, np.zeros(10)], row, None, observed=False)
            u = np.r_[cmd.gimbal_inner_rad, cmd.gimbal_outer_rad, cmd.thrust_n, cmd.tau_p_nm]
        if command_policy is not None and hasattr(command_policy, 'command'):
            u = command_policy.command(x, target, u, case['previous'], proxy, t)
        u[:2] = np.clip(u[:2], p.delta_min, p.delta_max)
        u[2] = np.clip(u[2], 0., case['spec']['thrust_max'])
        u[3] = np.clip(u[3], -case['spec']['torque_max'], case['spec']['torque_max'])
        motors = np.clip(motor_setpoint(u[2], u[3], p)[:2], 0., LIMITS['motor_max'])
        plant_command = e.mapped_command(p, motors, u[:2], np.nan if voltage is None else voltage, LIMITS['motor_max'])
        if 'plant_thrust_scale' in job:
            rings, delivered, moment = plant_command
            plant_command = (rings, delivered*job['plant_thrust_scale'], moment)
        thrust, torque = p.surface.forward_norm(2*motors[0]-1, 2*motors[1]-1)
        case['previous'] = np.r_[u[:2], thrust, torque]
        force_proxy.command = (tuple(u[:2]), tuple(motors))
        update_ms = 1000.*(time.perf_counter()-started)
        sat = np.any(np.minimum(u[:2]-np.array(p.delta_min), np.array(p.delta_max)-u[:2]) < math.radians(.05))
        tilt = math.degrees(math.acos(np.clip(rotation[2, 2], -1., 1.)))
        diagnostic = command_policy.diagnostics if command_policy is not None else getattr(current, 'diagnostics', {})
        rows.append(dict(t_s=t, x=x[0], y=x[1], z=height, vx=x[3], vy=x[4], vz=x[5],
            goal_x=target['position'][0], goal_y=target['position'][1], goal_z=target['position'][2],
            tilt_deg=tilt, pitch_deg=math.degrees(lean[0]), pitch_rate_dps=math.degrees(x[10]),
            inner_ring_deg=math.degrees(chain.gimbal.delta[0]), outer_ring_deg=math.degrees(chain.gimbal.delta[1]),
            inner_cmd_deg=math.degrees(u[0]), outer_cmd_deg=math.degrees(u[1]), outer_trim_deg=math.degrees(trim[1]),
            raw_pitch_alpha_dps2=math.degrees(inner.pid_pitch_rate.kp*(inner.last_rate_des[0]-x[10])
                                                +inner.pid_pitch_rate.ki*inner.pid_pitch_rate.integral),
            xy_error_m=np.linalg.norm(x[:2]-target['position'][:2]), height_error_m=height-target['position'][2],
            clearance_m=clearance, sat_gimbal=bool(sat),
            sat_thrust=bool(u[2]>=case['spec']['thrust_max']-1e-4 or max(motors)>=LIMITS['motor_max']-1e-5),
            thrust_N=float(chain.motor.T or 0.), thrust_proxy_N=proxy, true_mass_kg=actual.m,
            initial_assumed_mass_kg=p.m+extra, scheduled_mass_kg=p.m+remaining,
            assumed_mass_kg=estimate, cg_lever_m=actual.L, ix_kgm2=actual.Ix,
            update_ms=update_ms, motor_a=motors[0], motor_b=motors[1],
            solver_failures=diagnostic.get('mpc_solver_failures', diagnostic.get('failures', 0)),
            solver_attempts=diagnostic.get('mpc_total_solves', diagnostic.get('solves', 0)),
            adaptive_updates=diagnostic.get('adaptive_updates', 0),
            estimated_mass_kg=diagnostic.get('estimated_mass_kg', np.nan),
            gp_std=diagnostic.get('gp_std', np.nan)))
        if not np.isfinite(x).all() or tilt >= 45. or clearance <= 0.:
            reason = 'tilt45' if tilt >= 45. else 'ground_proxy' if clearance <= 0. else 'nonfinite'
            break
        if k < round(job['duration']/DT):
            # The archived integrator supplies separate transport and servo queues.
            # Non-braking jobs preserve the clock of the replayed command prefix.
            local_env = SimpleNamespace(wrench=lambda stamp, *args: env.wrench(stamp-origin, *args))
            step = .001 if braking else .002
            x = e.base.advance(x, chain, pending, now, DT, plant_command, case['delay'],
                               actual, local_env, step=step)
    trace = pd.DataFrame(rows)
    trace['pitch_accel_dps2'] = trace.pitch_rate_dps.diff()/DT
    return trace, reason


class CommandThrust:
    """Causal modeled vertical thrust using issued PWM, voltage and attitude."""
    def __init__(self, case, origin):
        self.params = case['p']
        self.chain = copy.deepcopy(case['chain'])
        self.chain.gimbal.p = self.params
        self.delay = case['delay']
        self.pending = copy.deepcopy(case['pending'])
        self.clock = origin
        self.command = None

    def project(self, rotation, voltage, k):
        if k:
            rings, motors = self.command
            command = e.mapped_command(self.params, motors, rings, np.nan if voltage is None else voltage,
                                       LIMITS['motor_max'])
            e.base.advance(None, self.chain, self.pending, self.clock, DT, command, self.delay,
                           self.params, step=.001)
            self.clock += DT
        from tvc_control.control.mathx import thrust_axis
        return float((self.chain.motor.T or 0.) * (rotation[2] @ thrust_axis(self.chain.gimbal.delta)))
