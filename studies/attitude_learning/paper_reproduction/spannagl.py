"""Research-only reconstruction of Spannagl et al. (IROS 2021), Eqs. 1--9.

This is not the authors' flight software. The paper leaves the horizon, weights,
filter tuning and extraction of q_sp unspecified. Those adaptation choices are
explicit here; FORCESPRO is replaced by CasADi/IPOPT. No production imports.
"""
from __future__ import annotations

import math
import time
import numpy as np
import casadi as ca
from .common import rotation as _rotation, quat_derivative as _qdot


def body_thrust(command):
    """Our inner-about-y, outer-about-x gimbal convention, in newtons."""
    inner, outer, thrust = np.asarray(command, dtype=float)[:3]
    return thrust*np.array([math.sin(inner),
                            -math.sin(outer)*math.cos(inner), math.cos(inner)*math.cos(outer)])


def symbolic_dynamics(spec):
    """Eq. 2/3 after cyclic axes x_paper -> z_ours, y -> x, z -> y.

    x16 = [p3,v3,qwxyz4,omega3,T_body3]; w9 = [dv3,da3,dalpha3].
    The paper's moment is cross(T, r_G) = cross([0,0,-L], T).
    The hardware port additionally retains the known lateral pivot/CG offsets.
    """
    x, u, w = ca.SX.sym('x', 16), ca.SX.sym('u', 3), ca.SX.sym('w', 9)
    inertia = ca.DM(spec['inertia'])
    torque = ca.cross(ca.DM(spec.get('pivot_offset', [0., 0., -spec['lever_arm']])), x[13:16])
    acceleration = _rotation(x[6:10])@x[13:16]/spec['mass'] + ca.DM([0., 0., -spec['gravity']])
    angular = ca.solve(inertia, torque-ca.cross(x[10:13], inertia@x[10:13]))
    rhs = ca.vertcat(x[3:6]+w[:3], acceleration+w[3:6],
                     _qdot(x[6:10], x[10:13]), angular+w[6:9],
                     (u-x[13:16])/spec['motor_tau'])
    return ca.Function('spannagl_rhs', [x, u, w], [rhs])


def rk4_step(rhs, x, u, w, dt, substeps=4):
    h = dt/substeps
    for _ in range(substeps):
        k1 = rhs(x, u, w)
        k2 = rhs(x+h*k1/2, u, w)
        k3 = rhs(x+h*k2/2, u, w)
        k4 = rhs(x+h*k3, u, w)
        x = x+h*(k1+2*k2+2*k3+k4)/6
    return x


class ContinuousDiscreteOffsetFilter:
    """Augmented CT/DT EKF for the paper's constant disturbance model.

    Our measurement boundary is p,v,q,omega only. The hidden T and offsets are
    jointly estimated; no servo angles, acceleration truth, or future samples
    are read. Paper's unspecified separate EKF/KF tuning is not claimed.
    """
    def __init__(self, spec, config=None):
        cfg = config or {}
        self.spec = spec
        rhs = symbolic_dynamics(spec)
        z, u, dt = ca.SX.sym('z', 25), ca.SX.sym('u', 3), ca.SX.sym('dt')
        predicted = ca.vertcat(rk4_step(rhs, z[:16], u, z[16:], dt), z[16:])
        self.transition = ca.Function('spannagl_ekf_transition', [z, u, dt], [predicted, ca.jacobian(predicted, z)])
        # Units follow the associated state. These are adaptation settings.
        self.noise = np.r_[np.full(3, .002**2), np.full(3, .03**2),
                           np.full(4, .002**2), np.full(3, .03**2),
                           np.full(3, .2**2), np.full(3, .005**2),
                           np.full(3, cfg.get('accel_process', .08)**2),
                           np.full(3, cfg.get('angular_process', .15)**2)]
        self.measurement = np.r_[np.full(3, .03**2), np.full(3, .04**2),
                                np.full(4, .005**2), np.full(3, .025**2)]
        self.mean = None
        self.initial_covariance = np.diag(np.r_[self.measurement, np.full(3, .1**2),
                                               np.full(3, .02**2), np.full(3, .15**2), np.full(3, .3**2)])
        self.covariance = self.initial_covariance.copy()
        self.enabled = bool(cfg.get('offset_enabled', True))

    def reset(self, state, command):
        self.mean = np.r_[np.asarray(state, float), body_thrust(command), np.zeros(9)]
        self.covariance = self.initial_covariance.copy()

    def update(self, previous, current, command, dt):
        if self.mean is None:
            self.reset(previous, command)
        dt = float(dt)
        if not 0. < dt <= .2:
            raise ValueError('Offset filter requires a positive, bounded measurement interval')
        pred, transition = self.transition(self.mean, body_thrust(command), dt)
        pred, transition = np.asarray(pred).ravel(), np.asarray(transition)
        covariance = transition@self.covariance@transition.T+np.diag(self.noise)*dt
        measured = np.asarray(current, float).copy()
        if np.dot(measured[6:10], pred[6:10]) < 0:
            measured[6:10] *= -1
        innovation = measured-pred[:13]
        residual_covariance = covariance[:13, :13]+np.diag(self.measurement)
        gain = np.linalg.solve(residual_covariance, covariance[:13, :]).T
        self.mean = pred+gain@innovation
        identity = np.eye(25)
        identity[:, :13] -= gain
        self.covariance = identity@covariance@identity.T+gain@np.diag(self.measurement)@gain.T
        self.covariance = (self.covariance+self.covariance.T)/2
        self.mean[6:10] /= np.linalg.norm(self.mean[6:10])
        if not self.enabled:
            self.mean[16:] = 0.
        return self.mean[16:].copy()


def thrust_polytope(spec):
    """Eqs. 5/6, conservatively using measured asymmetric travel.

    The paper's symmetric delta_max is the smaller absolute travel each way.
    Its rectangular pyramid is inscribed in the maximum-thrust sphere.
    """
    travel = np.minimum(np.abs(np.asarray(spec['gimbal_min'], float)),
                        np.asarray(spec['gimbal_max'], float))
    # Inner bounds x/z and outer bounds y/z in our frame. The true sequential
    # ring map is enforced by the shared downstream allocation/physical plant.
    slopes = np.tan(travel)
    upper = spec['thrust_max']/math.sqrt(1+float(slopes@slopes))
    a = np.array([[1., 0., -slopes[0]], [-1., 0., -slopes[0]],
                  [0., 1., -slopes[1]], [0., -1., -slopes[1]],
                  [0., 0., 1.], [0., 0., -1.]])
    b = np.array([0., 0., 0., 0., upper, -spec['thrust_min']])
    return a, b


class SpannaglMPC:
    """Full 16-state nonlinear offset-free outer MPC, with common inner PID.

    command returns q/thrust, not direct actuator commands. q_sp extraction at
    an explicitly configured predicted stage is an undocumented-interface port
    choice. It must be selected on development data, never test outcomes.
    """
    def __init__(self, spec, config=None):
        self.spec = spec
        self.config = dict(config or {})
        self.dt = .04
        self.N = int(self.config.get('N', 25))
        self.lookahead = float(self.config.get('lookahead', .12))
        self.lookahead_index = min(self.N, max(1, round(self.lookahead/self.dt)))
        self.filter = ContinuousDiscreteOffsetFilter(spec, self.config)
        self.diagnostics = {'total_solves': 0, 'solver_failures': 0, 'status': 'initialized'}
        self.warm = None
        self.last = None
        self.elapsed = math.inf
        self._build()

    def _build(self):
        n = self.N
        x, u = ca.SX.sym('X', 16, n+1), ca.SX.sym('U', 3, n)
        par = ca.SX.sym('p', 31)  # x0 16 + offset9 + p/v reference6
        initial, offset, reference = par[:16], par[16:25], par[25:31]
        rhs = symbolic_dynamics(self.spec)
        qposition = np.asarray(self.config.get('q_position', [12., 12., 20.]))
        qvelocity = np.asarray(self.config.get('q_velocity', [4., 4., 6.]))
        qomega = float(self.config.get('q_omega', .15))
        qthrust = float(self.config.get('q_thrust', .02))
        rcontrol = float(self.config.get('r_control', .02))
        qterminal = float(self.config.get('q_terminal', 60.))
        # Physical equilibrium signs: cross(T,rG)+I*dalpha=0. The paper's
        # printed Eq9 plus signs conflict with Eq2/10 on one axis. Here the
        # torque cancellation is solved explicitly after our frame transform.
        desired_torque = -ca.DM(self.spec['inertia'])@offset[6:9]
        equilibrium_z = self.spec['mass']*(self.spec['gravity']-offset[5])
        pivot = self.spec.get('pivot_offset', [0., 0., -self.spec['lever_arm']])
        equilibrium = ca.vertcat((-desired_torque[1]-pivot[0]*equilibrium_z)/self.spec['lever_arm'],
                                 (desired_torque[0]-pivot[1]*equilibrium_z)/self.spec['lever_arm'],
                                 equilibrium_z)
        objective = 0
        constraints = [x[:, 0]-initial]
        lower, upper = [0.]*16, [0.]*16
        a, b = thrust_polytope(self.spec)
        for k in range(n):
            pos, vel = x[:3, k]-reference[:3], x[3:6, k]+offset[:3]-reference[3:6]
            objective += ca.dot(ca.DM(qposition)*pos, pos)+ca.dot(ca.DM(qvelocity)*vel, vel)
            objective += qomega*ca.sumsqr(x[10:12, k])
            objective += qthrust*ca.sumsqr(x[13:16, k]-equilibrium)+rcontrol*ca.sumsqr(u[:, k]-equilibrium)
            constraints.append(x[:, k+1]-rk4_step(rhs, x[:, k], u[:, k], offset, self.dt))
            lower.extend([0.]*16); upper.extend([0.]*16)
            constraints.append(ca.DM(a)@u[:, k])
            lower.extend([-np.inf]*6); upper.extend(b.tolist())
        objective += qterminal*ca.sumsqr(x[:3, n]-reference[:3])
        decision = ca.vertcat(ca.vec(x), ca.vec(u))
        options = {'print_time': False, 'ipopt.print_level': 0, 'ipopt.sb': 'yes',
                   'ipopt.max_iter': int(self.config.get('max_iter', 60)),
                   'ipopt.tol': 1e-5, 'ipopt.acceptable_tol': 2e-4,
                   'ipopt.warm_start_init_point': 'yes'}
        self.solver = ca.nlpsol('spannagl_mpc', 'ipopt', {'x': decision, 'p': par,
                                  'f': objective, 'g': ca.vertcat(*constraints)}, options)
        self.bounds = (np.asarray(lower), np.asarray(upper))
        self.state_size = 16*(n+1)
        self.constraint_function = ca.Function('spannagl_constraints', [decision, par], [ca.vertcat(*constraints)])
        self.rhs = rhs

    def reset(self, state, command):
        self.filter.reset(state, command)
        self.warm = None
        self.elapsed = math.inf
        self.last = {'q': np.asarray(state[6:10], float).copy(), 'thrust': float(command[2]),
                     'u_body': body_thrust(command)}

    def observe(self, previous, current, command, dt):
        return self.filter.update(previous, current, command, dt)

    def synchronize(self, state, command):
        """Align the handover fallback with the final observed prefix sample.

        Warming the estimator does not execute MPC commands. Therefore its
        initial fallback must be advanced explicitly to the handover time,
        without erasing the causally estimated thrust, offsets or covariance.
        Call once after the measured prefix, before the first candidate solve.
        """
        self.last = {'q': np.asarray(state[6:10], float).copy(),
                     'thrust': float(command[2]), 'u_body': body_thrust(command)}
        self.warm = None
        self.elapsed = math.inf

    def set_previous(self, command):
        """Synchronize applied thrust without replacing an optimized q target."""
        if self.last is not None:
            self.last['thrust'] = float(command[2])
            self.last['u_body'] = body_thrust(command)

    def command(self, state, reference, dt):
        self.elapsed += float(dt)
        if self.last is not None and self.elapsed < self.dt-1e-9:
            return {key: value.copy() if isinstance(value, np.ndarray) else value for key, value in self.last.items()}
        self.elapsed = 0.
        if self.filter.mean is None:
            self.reset(state, [0., 0., self.spec['mass']*self.spec['gravity'], 0.])
        initial = np.r_[np.asarray(state, float), self.filter.mean[13:16]]
        offset = self.filter.mean[16:].copy()
        parameters = np.r_[initial, offset, np.asarray(reference, float)[:6]]
        if self.warm is None:
            states = np.tile(initial[:, None], (1, self.N+1))
            controls = np.tile(np.array([0., 0., self.spec['mass']*self.spec['gravity']])[:, None], (1, self.N))
            guess = np.r_[states.ravel(order='F'), controls.ravel(order='F')]
        else:
            states = self.warm[:self.state_size].reshape(16, self.N+1, order='F')
            controls = self.warm[self.state_size:].reshape(3, self.N, order='F')
            states = np.column_stack((initial, states[:, 2:], states[:, -1]))
            controls = np.column_stack((controls[:, 1:], controls[:, -1]))
            guess = np.r_[states.ravel(order='F'), controls.ravel(order='F')]
        started = time.perf_counter()
        self.diagnostics['total_solves'] += 1
        try:
            result = self.solver(x0=guess, p=parameters, lbg=self.bounds[0], ubg=self.bounds[1])
            stats = self.solver.stats()
            solution = np.asarray(result['x']).ravel()
            residual = np.asarray(self.constraint_function(solution, parameters)).ravel()
            violation = float(max(np.max(self.bounds[0]-residual), np.max(residual-self.bounds[1]), 0.))
            accepted = bool(stats['success']) and np.isfinite(solution).all() and violation < 5e-4
            self.diagnostics.update(status=stats['return_status'], iterations=int(stats['iter_count']), constraint_violation=violation)
            if accepted:
                self.warm = solution
                states = solution[:self.state_size].reshape(16, self.N+1, order='F')
                controls = solution[self.state_size:].reshape(3, self.N, order='F')
                q = states[6:10, self.lookahead_index].copy()
                q /= np.linalg.norm(q)
                self.last = {'q': q, 'thrust': float(controls[2, 0]), 'u_body': controls[:, 0].copy()}
            else:
                self.diagnostics['solver_failures'] += 1
        except RuntimeError as exc:
            self.diagnostics['solver_failures'] += 1
            self.diagnostics['status'] = str(exc).splitlines()[-1]
        self.diagnostics['solve_ms'] = 1000*(time.perf_counter()-started)
        self.diagnostics['offset'] = offset.tolist()
        return {key: value.copy() if isinstance(value, np.ndarray) else value for key, value in self.last.items()}


def solve_guidance(spec, initial_position, initial_velocity, final_position,
                   final_velocity=None, *, phase='descent', config=None):
    """Eq1 free-final-time point-mass guidance, 30 nodes, forward Euler.

    This is nonlinear programming, not lossless SOCP. The original positive
    lower thrust bound and free time remain. `phase='transfer'` removes both
    ascent/descent cones and is a separately labelled horizontal-test port.
    """
    cfg = dict(config or {})
    n = int(cfg.get('nodes', 30))
    p0, v0, pf = map(lambda a: np.asarray(a, float), (initial_position, initial_velocity, final_position))
    vf = np.zeros(3) if final_velocity is None else np.asarray(final_velocity, float)
    position, velocity = ca.SX.sym('p', 3, n), ca.SX.sym('v', 3, n)
    thrust, rate = ca.SX.sym('T', 3, n), ca.SX.sym('r', 3, n-1)
    slack, tf = ca.SX.sym('eta', n-1), ca.SX.sym('tf')
    h = tf/(n-1)
    objective = 0
    cons = [position[:, 0]-p0, velocity[:, 0]-v0]
    lower, upper = [0.]*6, [0.]*6
    ptol, vtol = float(cfg.get('position_tolerance', .02)), float(cfg.get('velocity_tolerance', .02))
    cons += [ca.sumsqr(position[:, -1]-pf), ca.sumsqr(velocity[:, -1]-vf)]
    lower += [-np.inf, -np.inf]; upper += [ptol**2, vtol**2]
    cone = math.tan(math.radians(float(cfg.get('glideslope_deg', 10.))))
    tiltcos = math.cos(math.radians(float(cfg.get('tilt_deg', 8.))))
    speed = float(cfg.get('speed_max', .5))
    gravity = ca.DM([0., 0., -spec['gravity']])
    for k in range(n):
        mag = ca.sqrt(ca.sumsqr(thrust[:, k])+1e-12)
        cons += [mag, thrust[2, k]-tiltcos*mag]
        lower += [spec['thrust_min'], 0.]; upper += [spec['thrust_max'], np.inf]
        if phase in ('ascent', 'descent') and not ((phase == 'ascent' and k == 0) or (phase == 'descent' and k == n-1)):
            displacement = position[:, k]-(p0 if phase == 'ascent' else position[:, -1])
            # Squaring with the axial sign constraint is exactly equivalent
            # to the cone, and avoids an undefined norm derivative at its apex.
            cons += [displacement[2], displacement[2]**2-cone**2*ca.sumsqr(displacement[:2])]
            lower += [0., 0.]; upper += [np.inf, np.inf]
        if k == n-1:
            continue
        objective += h*(mag+float(cfg.get('rate_weight', .01))*ca.sumsqr(rate[:, k])+float(cfg.get('slack_weight', 100.))*slack[k]**2)
        cons += [position[:, k+1]-position[:, k]-h*velocity[:, k],
                 velocity[:, k+1]-velocity[:, k]-h*(thrust[:, k]/spec['mass']+gravity),
                 thrust[:, k+1]-thrust[:, k]-h*rate[:, k]]
        lower += [0.]*9; upper += [0.]*9
        cons += [ca.sumsqr(rate[:, k]), ca.sumsqr(velocity[:, k])-(speed+slack[k])**2, slack[k]]
        lower += [0., -np.inf, 0.]; upper += [float(cfg.get('thrust_rate_max', 12.))**2, 0., np.inf]
    decision = ca.vertcat(ca.vec(position), ca.vec(velocity), ca.vec(thrust), ca.vec(rate), slack, tf)
    options = {'print_time':False, 'ipopt.print_level':0, 'ipopt.sb':'yes', 'ipopt.max_iter':500, 'ipopt.tol':1e-6}
    solver = ca.nlpsol('spannagl_guidance', 'ipopt', {'x':decision, 'f':objective, 'g':ca.vertcat(*cons)}, options)
    seed_time = max(2., float(np.linalg.norm(pf-p0))/speed*1.5)
    guess = np.r_[np.linspace(p0, pf, n).T.ravel(order='F'),
                  np.zeros(3*n), np.tile([0., 0., spec['mass']*spec['gravity']], n),
                  np.zeros(3*(n-1)+n-1), seed_time]
    lbx, ubx = np.full(guess.size, -np.inf), np.full(guess.size, np.inf)
    lbx[-1], ubx[-1] = cfg.get('min_time', .5), cfg.get('max_time', 20.)
    started = time.perf_counter()
    result = solver(x0=guess, lbg=lower, ubg=upper, lbx=lbx, ubx=ubx)
    values = np.asarray(result['x']).ravel(); statistics = solver.stats()
    constraints = np.asarray(result['g']).ravel()
    violation = float(max(np.max(np.asarray(lower)-constraints), np.max(constraints-np.asarray(upper)), 0.))
    return dict(success=bool(statistics['success']) and violation<1e-4, status=statistics['return_status'],
                duration=float(values[-1]), position=values[:3*n].reshape(n,3), velocity=values[3*n:6*n].reshape(n,3),
                thrust=values[6*n:9*n].reshape(n,3), slack=values[12*n-3:-1],
                objective=float(result['f']), constraint_violation=violation,
                solve_ms=1000*(time.perf_counter()-started), phase=phase,
                source='Spannagl Eq1; IPOPT replacement; unspecified weights/limits adapted')
