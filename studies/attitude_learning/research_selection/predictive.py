"""Research-only soft-state and finite-delay-scenario convex attitude MPC.

Commands are common to all models and stay inside calibrated command bounds.
Predicted ring angle/rate bounds have explicit normalized nonnegative slacks;
therefore a successful solve does NOT certify physical constraint satisfaction.
The delay grid is an empirical scenario bank, not a robust/chance guarantee.
Only attitude/gyro, voltage and past commands enter actuator state estimates.
"""
from __future__ import annotations

import copy
import math
import time

import numpy as np
import osqp
from scipy import sparse

from studies.attitude_learning.adaptive_setups.mpc import (
    AttitudeMPC, DEFAULTS as MPC_DEFAULTS, continuous_model, delay_model,
    prediction_matrices,
)
from studies.attitude_learning.flight_domain.actuator_integration import RecordingObserver

KINDS = ('mpc_soft', 'mpc_scenario')
EXTRA_DEFAULTS = dict(slack_linear_weight=10., slack_quadratic_weight=1.,
                      scenario_gimbal_delays_s=(.020, .035, .050))


def soft_state_qp(hessian, gradient, command_lower, command_upper,
                  predicted_map, predicted_free, state_lower, state_upper,
                  state_scale, *, linear_penalty=10., quadratic_penalty=1.):
    """QP [u,s] with hard commands and -s <= scaled violation <= s.

    The objective is u'Hu + 2 g'u + lambda1 sum(s) + lambda2 s's.
    A slack is shared by the lower/upper bounds of each predicted quantity.
    No upper slack limit is imposed; input feasibility remains independent of
    an already unavoidable state excursion during the dead time.
    """
    hessian, gradient = np.asarray(hessian), np.asarray(gradient)
    command_lower, command_upper = np.asarray(command_lower), np.asarray(command_upper)
    state_scale = np.asarray(state_scale)
    if (np.any(command_lower > command_upper) or np.any(state_scale <= 0)
            or linear_penalty <= 0 or quadratic_penalty < 0):
        raise ValueError('Invalid soft constraint bounds, scaling or penalties')
    nu, ns = len(gradient), len(predicted_free)
    matrix = sparse.csc_matrix(np.asarray(predicted_map)/state_scale[:, None])
    identity = sparse.eye(ns, format='csc')
    A = sparse.vstack((
        sparse.hstack((sparse.eye(nu), sparse.csc_matrix((nu, ns)))),
        sparse.hstack((matrix, -identity)),
        sparse.hstack((-matrix, -identity)),
        sparse.hstack((sparse.csc_matrix((ns, nu)), identity)),
    ), format='csc')
    lower = np.r_[command_lower, np.full(2*ns, -np.inf), np.zeros(ns)]
    upper = np.r_[command_upper, (state_upper-predicted_free)/state_scale,
                  (predicted_free-state_lower)/state_scale, np.full(ns, np.inf)]
    P = sparse.block_diag((2*(.5*(hessian+hessian.T)+1e-9*np.eye(nu)),
                           2*quadratic_penalty*identity), format='csc')
    return P, np.r_[2*gradient, np.full(ns, linear_penalty)], A, lower, upper


class SoftScenarioMPC(AttitudeMPC):
    def __init__(self, attitude, kind, config=None, warmup_s=0.):
        if kind not in KINDS:
            raise ValueError(kind)
        config = dict(config or {})
        unknown = set(config)-set(MPC_DEFAULTS)-set(EXTRA_DEFAULTS)
        if unknown:
            raise ValueError(f'Unknown predictive configuration: {unknown}')
        extra = dict(EXTRA_DEFAULTS, **{k:v for k,v in config.items() if k in EXTRA_DEFAULTS})
        super().__init__(attitude, 'mpc_offset',
                         {k:v for k,v in config.items() if k in MPC_DEFAULTS}, warmup_s)
        self.kind = kind
        self.config.update(extra)
        delays = extra['scenario_gimbal_delays_s'] if kind == 'mpc_scenario' else ()
        if (not np.isfinite(extra['slack_linear_weight']) or extra['slack_linear_weight'] <= 0
                or not np.isfinite(extra['slack_quadratic_weight'])
                or extra['slack_quadratic_weight'] < 0
                or (kind == 'mpc_scenario' and not delays)):
            raise ValueError('Positive finite slack penalty and nonempty scenario grid required')
        self.scenario_observers = []
        for delay in delays:
            if not np.isfinite(delay) or delay < 0:
                raise ValueError('Finite nonnegative gimbal delay required')
            params = copy.deepcopy(self.p)
            params.gimbal_deadtime_s = float(delay)
            self.scenario_observers.append(RecordingObserver(params, **self.observer.config))
        self._scenario_diagnostics = []
        self._soft_solution = None

    def _observe_scenarios(self, q, omega, dt, previous, thrust, voltage):
        self._scenario_diagnostics = [observer.observe(q, omega, dt, previous,
            thrust=thrust, voltage=voltage) for observer in self.scenario_observers]

    def update(self, q, omega, pitch_des, yaw_des, T_des, dt, roll_des=0.,
               roll_hold=True, hold_integrators=False, tilt_offset=(0., 0.)):
        self._observe_scenarios(q, omega, dt, self._previous, T_des, self.voltage)
        return super().update(q, omega, pitch_des, yaw_des, T_des, dt, roll_des,
                              roll_hold, hold_integrators, tilt_offset)

    def prime_history(self, rows, observed_states, previous_allocation):
        """Replay prefix-only observations/commands; never access latent rings.

        State arrays may contain simulator fields, but only q[6:10] and gyro
        [10:13] are read. Each scenario has its own causal actuator model.
        """
        from studies.attitude_learning.measured import observed_allocation
        previous = copy.deepcopy(previous_allocation)
        elapsed = 0.
        for row, state in zip(rows.itertuples(), observed_states):
            dt = float(row.dt_s)
            q, omega = np.asarray(state)[6:10], np.asarray(state)[10:13]
            self.set_context(thrust=float(row.thrust_N), voltage=float(row.battery_V))
            self._observe_scenarios(q, omega, dt, previous, self.thrust, self.voltage)
            diagnostic = self.observer.observe(q, omega, dt, previous,
                                                thrust=self.thrust, voltage=self.voltage)
            self.eso.update(omega, diagnostic['interval_nominal_acceleration'], dt)
            previous = observed_allocation({'p':self.p}, row)
            self._history.append((elapsed, np.asarray(previous.delta_cmd).copy()))
            elapsed += dt
        self._previous = copy.deepcopy(previous)
        self._last_command = np.asarray(previous.delta_cmd).copy()
        self.inner.last_alloc = copy.deepcopy(previous)
        self.time = elapsed
        self._diagnostics['prime_actual_actuator_state_supplied'] = False
        self._diagnostics['prime_observer_bank_size'] = 1+len(self.scenario_observers)

    def solve(self, q, omega, reference, roll, diagnostic):
        started = time.perf_counter()
        cfg, dt = self.config, self.config['prediction_dt_s']
        steps = round(cfg['horizon_s']/dt)
        block = round(cfg['solve_period_s']/dt)
        if steps < 2 or block < 1 or abs(block*dt-cfg['solve_period_s']) > 1e-10:
            raise ValueError('Invalid prediction/solve grid')
        models = (list(zip(self.scenario_observers, self._scenario_diagnostics))
                  if self.scenario_observers else [(self.observer, diagnostic)])
        if len(models) != (len(self.scenario_observers) or 1):
            raise ValueError('Scenario observers must receive causal samples before solve')
        references = self._references(q, np.asarray(reference), steps, dt, roll)
        scale = math.radians(7.)
        maps, frees, lower_states, upper_states, state_scales = [], [], [], [], []
        hessian = gradient = None
        trims, equilibrium_residuals, delays = [], [], []
        for observer, sample in models:
            thrust = max(float(sample['estimated_thrust']), 1e-3)
            torque = float(sample['estimated_torque'])
            Ac, Bc, Ec, effectiveness = continuous_model(observer.p, observer.inertia, thrust, torque)
            delay = observer.delay+observer.p.gimbal_deadtime_s
            A, B, E, queue = delay_model(Ac, Bc, Ec, dt, delay)
            F, G, D = prediction_matrices(A, B, steps, block)
            n, nu = len(A), G.shape[-1]
            cg = np.cross((self.p.dx, self.p.dy, 0.), (0., 0., thrust))
            drift = np.linalg.solve(observer.inertia, cg+np.array((0., 0., torque))
                                     -np.cross(omega, observer.inertia@omega))[:2]
            # A single causal nominal ESO is shared across scenarios. Letting
            # each model choose an independent bias could hide delay error.
            drift += self.eso.disturbance
            trim_unbounded = np.linalg.solve(effectiveness, -drift)
            trim = np.clip(trim_unbounded, self.p.delta_min, self.p.delta_max)
            state = np.r_[np.zeros(2), np.asarray(omega)[:2], sample['estimated_rings'],
                sample['estimated_ring_rates'], np.concatenate([
                    self._past_command(self.time-(queue-j)*dt) for j in range(queue)])]
            free = np.einsum('kij,j->ki', F, state)+np.einsum('kij,j->ki', D, E@drift)
            target = np.tile(np.r_[np.zeros(4), trim, np.zeros(2), np.tile(trim, queue)], (steps, 1))
            target[:, :2] = references
            weights = np.r_[np.full(2, 1/math.radians(5.)**2), np.full(2, .1),
                np.full(2, .01/scale**2), .005/np.square(self.p.delta_rate_max), np.zeros(2*queue)]
            W = np.tile(weights, (steps, 1))
            W[-1] *= 10.
            flat, w, error = G.reshape(steps*n, -1), W.ravel(), (free-target).ravel()
            R = cfg['effort_weight']/scale**2
            H = flat.T@(w[:, None]*flat)+R*np.eye(nu)
            g = flat.T@(w*error)-R*np.tile(trim, nu//2)
            hessian = H/len(models) if hessian is None else hessian+H/len(models)
            gradient = g/len(models) if gradient is None else gradient+g/len(models)
            maps.append(G[:, 4:8, :].reshape(steps*4, -1))
            frees.append(free[:, 4:8].ravel())
            lower_states.append(np.tile(np.r_[self.p.delta_min, -np.asarray(self.p.delta_rate_max)], steps))
            upper_states.append(np.tile(np.r_[self.p.delta_max, self.p.delta_rate_max], steps))
            state_scales.append(np.tile(np.r_[np.full(2, scale), self.p.delta_rate_max], steps))
            trims.append(trim)
            equilibrium_residuals.append(effectiveness@trim+drift)
            delays.append(delay)
        difference = np.eye(nu)
        for k in range(1, nu//2):
            difference[2*k:2*k+2, 2*k-2:2*k] = -np.eye(2)
        offset = np.r_[self._last_command, np.zeros(nu-2)]
        slew = .02/scale**2
        hessian += slew*difference.T@difference
        gradient -= slew*difference.T@offset
        lower = np.tile(self.p.delta_min, nu//2)
        upper = np.tile(self.p.delta_max, nu//2)
        if self._handoff_start is None:
            self._handoff_start = self.time
        fraction = min(1., max(0., (self.time-self._handoff_start)/cfg['transfer_s']))
        allowance = (np.asarray(self.p.delta_max)-np.asarray(self.p.delta_min))*fraction
        lower[:2] = np.maximum(lower[:2], self._last_command-allowance)
        upper[:2] = np.minimum(upper[:2], self._last_command+allowance)
        predicted_map, predicted_free = np.vstack(maps), np.concatenate(frees)
        state_lower, state_upper = np.concatenate(lower_states), np.concatenate(upper_states)
        state_scale = np.concatenate(state_scales)
        P, cost, constraints, lo, hi = soft_state_qp(hessian, gradient, lower, upper,
            predicted_map, predicted_free, state_lower, state_upper, state_scale,
            linear_penalty=cfg['slack_linear_weight']/len(models),
            quadratic_penalty=cfg['slack_quadratic_weight']/len(models))
        solver = osqp.OSQP()
        solver.setup(P=P, q=cost, A=constraints, l=lo, u=hi, verbose=False,
            eps_abs=1e-5, eps_rel=1e-4, max_iter=1500, polishing=False,
            adaptive_rho_interval=50)
        if self._soft_solution is not None and len(self._soft_solution) == len(cost):
            # Previous feasible decisions are only a numerical warm start.
            solver.warm_start(x=self._soft_solution)
        answer = solver.solve(raise_error=False)
        self.solves += 1
        residual = math.inf
        if answer.x is not None and np.isfinite(answer.x).all():
            values = constraints@answer.x
            residual = float(max(0., np.max(lo-values), np.max(values-hi)))
        success = answer.info.status_val in (1, 2) and residual < 2e-4
        self._diagnostics.update(mpc_solve_status=answer.info.status,
            mpc_solve_ms=(time.perf_counter()-started)*1000, mpc_constraint_residual=residual,
            mpc_solve_count=self.solves, mpc_handoff_fraction=fraction,
            mpc_reference_preview=self.provider is not None,
            mpc_scenario_delays_s=np.asarray(delays), mpc_scenario_count=len(models),
            mpc_finite_grid_certificate=False, mpc_physical_state_constraints_hard=False,
            mpc_command_constraints_hard=True, mpc_command_slew_hard=False,
            mpc_equilibrium_ring_rad=np.asarray(trims),
            mpc_equilibrium_residual_rad_s2=np.asarray(equilibrium_residuals),
            mpc_offset_acceleration=self.eso.disturbance.copy(),
            mpc_slack_max_normalized=math.nan, mpc_predicted_violation_max_normalized=math.nan,
            mpc_prediction_violation_count=0, mpc_solver_iterations=int(answer.info.iter),
            mpc_solver_iteration_cap=1500)
        if not success:
            self.failures += 1
            return None
        self._soft_solution = answer.x.copy()
        self._solution = answer.x[:nu].copy()
        prediction = predicted_free+predicted_map@answer.x[:nu]
        violation = np.maximum(0., np.maximum(state_lower-prediction, prediction-state_upper))/state_scale
        physical = violation.reshape(len(models), steps, 4)*state_scale.reshape(len(models), steps, 4)
        self._diagnostics.update(mpc_slack_max_normalized=float(np.max(answer.x[nu:])),
            mpc_slack_sum_normalized=float(np.sum(np.maximum(answer.x[nu:], 0.))),
            mpc_predicted_violation_max_normalized=float(np.max(violation)),
            mpc_prediction_violation_count=int(np.count_nonzero(violation > 1e-5)),
            mpc_predicted_angle_excess_rad=float(np.max(physical[:, :, :2])),
            mpc_predicted_rate_excess_rad_s=float(np.max(physical[:, :, 2:])))
        # The equality is represented in the QP; enforce exact floating-point
        # continuity at its first move after checking the solve residual.
        return self._last_command.copy() if fraction == 0. else np.clip(answer.x[:2], self.p.delta_min, self.p.delta_max)


def make_controller(attitude, kind='mpc_soft', config=None, *, warmup_s=0.):
    return SoftScenarioMPC(attitude, kind, config, warmup_s)
