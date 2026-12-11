"""Bounded six-axis residual augmentation around the existing lateral controller."""

from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from .residual_model import Online, WINDOW
from .residual_model import Nominal, acceleration_residual, cross, motor_map
from tvc_control.control.mathx import quat_to_rotmat, thrust_axis
from .allocation import allocated_body_moment


def acceleration_command(model, command):
    """Commanded specific force and angular control effect in body axes."""
    thrust, torque = motor_map(model.p, command[2:])
    axis = np.asarray(thrust_axis(command[:2]))
    force = thrust * axis
    moment = cross(model.lever, force) + torque * axis
    return np.r_[force/model.p.m, model.inverse@moment]


class Allocator:
    """Preserve the baseline's lateral angular demand, then minimize remaining error."""

    def __init__(self, observer, config):
        self.model = observer
        self.span = np.r_[np.radians(config["ring_trust_deg"]), config["motor_trust"]]
        self.weights = np.asarray(config["secondary_weights"])
        self.regularization = config["regularization"]
        self.attitude_tolerance = config["lateral_tolerance_rad_s2"]
        self.lower = np.r_[observer.p.delta_min, 0., 0.]
        self.upper = np.r_[observer.p.delta_max, observer.limit, observer.limit]

    def correct(self, base, q, residual, thrust_max, thrust_min=None, translation_axes=None):
        original = acceleration_command(self.model, base)
        perturbation = np.diag(self.span * .02)
        matrix = np.column_stack([
            (acceleration_command(self.model, base+du) -
             acceleration_command(self.model, base-du)) / .04
            for du in perturbation
        ])
        # Normalized input coordinates. By construction the two free
        # coordinates do not change predicted body-x/body-y acceleration.
        _, singular, frame = np.linalg.svd(matrix[3:5])
        if singular[-1] < 1e-6:
            return base
        null = frame[2:].T
        rotation = np.asarray(quat_to_rotmat(q))
        remaining = np.vstack((rotation@matrix[:3], matrix[5]))
        desired = -np.r_[rotation@residual[:3], residual[5]]
        if translation_axes is not None:
            desired[:3] *= translation_axes
        a = self.weights[:,None] * (remaining@null)
        x = np.linalg.solve(a.T@a + self.regularization*np.eye(2),
                            a.T@(self.weights*desired))
        normal = null@x
        normal /= max(1., float(np.max(np.abs(normal))))
        change = normal*self.span
        if np.max(np.abs(change)) < 1e-8:
            return base
        room = np.where(change>=0, self.upper-base, base-self.lower)
        use = np.abs(change)>1e-12
        factor = max(0., min(1., float(np.min(room[use]/np.abs(change[use])))))
        if not factor:
            return base
        p = self.model.p
        start_force, start_torque = motor_map(p, base[2:])
        torque_max = np.inf if p.tau_p_max is None else max(p.tau_p_max, abs(start_torque))
        thrust_max = max(thrust_max, start_force)
        thrust_min = min(start_force, self.model.p.T_min if thrust_min is None else thrust_min)
        # Check the cubic motor surface and trigonometric wrench again on
        # every candidate, since the nullspace only holds to first order.
        for fraction in (1., .5, .25, .125):
            new = base+(fraction*factor)*change
            thrust, torque = motor_map(p, new[2:])
            drift = acceleration_command(self.model, new)[3:5]-original[3:5]
            if (thrust_min-1e-9 <= thrust <= thrust_max+1e-9 and abs(torque) <= torque_max+1e-9 and
                    np.linalg.norm(drift) <= self.attitude_tolerance):
                return new
        return base


class CombinedESO:
    """Put learned prediction in the ESO model and add only the remaining disturbance."""

    def __init__(self, existing, owner, limit):
        self.source = existing
        self.owner = owner
        self.limit = limit
        self.previous = np.zeros(2)
        self.disturbance = np.zeros(2)

    @property
    def rate(self):
        return self.source.rate

    @rate.setter
    def rate(self, value):
        self.source.rate = value

    def reset(self):
        self.source.reset()
        self.previous.fill(0.)
        self.disturbance.fill(0.)

    def update(self, rate, nominal, dt):
        self.source.update(rate, nominal+self.previous, dt)
        self.previous = self.owner.filtered[3:5].copy()
        self.disturbance = np.clip(self.previous+self.source.disturbance, -self.limit, self.limit)


class Augmentation:
    def __init__(self, controller, settings, initial, head, scale, online, config, voltage,
                 motor_limit, four, lateral=True):
        initial = np.asarray(initial, dtype=float)
        self.controller = controller
        self.head = head
        self.scale = np.asarray(scale)
        self.voltage = voltage
        self.model = Nominal(controller.p, settings, motor_limit)
        self.model.chain.gimbal.delta[:] = initial[:2]
        self.model.last_command = initial.copy()
        self.model.applied_motors = initial[2:].copy()
        self.model.active = (initial[:2], *motor_map(controller.p,initial[2:]))
        self.model.chain.motor.T, self.model.chain.motor.tau_p = self.model.active[1:]
        self.allocator = Allocator(self.model,config) if four else None
        self.filtered = np.zeros(6)
        self.secondary_bias = np.zeros(6)
        self.washout = config["secondary_washout_s"]
        self.decay = 2*np.pi*settings.eso_bandwidth_hz
        self.transfer = config["transfer_s"]
        self.bound = np.asarray(config["residual_limit"])
        self.previous_state = None
        self.previous_base = None
        self.previous_matrix = None
        dimension = {"adaptive_physics":len(head.coeff) if head.coeff is not None else 0,
                     "adaptive_residual":12, "adaptive_bias":6}.get(head.kind,0)
        self.learner = Online(dimension,self.scale,head.range(dimension),*online) if online else None
        self.elapsed = 0.
        self.integrated = np.zeros((2,6))
        self.design = np.zeros((6,dimension))
        self.change = np.zeros(4)
        self.batch_valid = np.ones(6, dtype=bool)
        self.previous_valid = np.ones(6, dtype=bool)
        if lateral:
            attitude = controller.attitude
            attitude.eso = CombinedESO(attitude.eso, self, settings.eso_limit_rad_s2)

    def observe(self, estimate, t, dt, *, enabled=True, validity=None):
        now = np.r_[estimate.pos_i, estimate.vel_i, estimate.quat, estimate.omega_b]
        valid_axes = np.ones(6, dtype=bool) if validity is None else np.asarray(validity, dtype=bool)
        valid_axes = valid_axes & enabled & np.isfinite(np.r_[now[3:6], now[10:]])
        if self.previous_state is not None:
            nominal = self.model.advance(self.previous_state,dt)
            if self.learner is not None:
                label = acceleration_residual(self.previous_state,now,dt,nominal)
                self.batch_valid &= valid_axes & self.previous_valid & np.isfinite(label)
                self.elapsed += dt
                self.integrated[0] += self.previous_base * dt
                self.integrated[1] += label * dt
                self.design += self.previous_matrix * dt
                if self.elapsed >= WINDOW-1e-9:
                    valid = self.batch_valid & np.isfinite(self.integrated[1])
                    prior, target = self.integrated/self.elapsed
                    self.learner.observe(prior,self.design/self.elapsed,target,valid,self.elapsed)
                    self.elapsed = 0.
                    self.integrated.fill(0.)
                    self.design.fill(0.)
                    self.batch_valid.fill(True)
        raw, physics = self.model.features(now,estimate.pos_i[2],self.voltage,dt)
        base, design = self.head.evaluate(raw,physics)
        base, design = self.head.adaptive_terms(base,design,self.scale)
        residual = base if self.learner is None else base+design@self.learner.theta
        correction = (np.clip(residual,-self.bound,self.bound)*min(1.,t/self.transfer)
                      if enabled else np.zeros(6))
        self.filtered += -np.expm1(-dt*self.decay)*(correction-self.filtered)
        # Existing position and altitude integrators already trim steady error.
        # Use the secondary allocation for fluctuations about that trim.
        self.secondary_bias += -np.expm1(-dt/self.washout)*(self.filtered-self.secondary_bias)
        self.previous_state, self.previous_base, self.previous_matrix = now,base,design
        self.previous_valid = valid_axes

    def apply(self, command, estimate, thrust_max, thrust_min=None, translation_axes=None):
        base = np.r_[command.gimbal_inner_rad,command.gimbal_outer_rad,
                     np.clip((command.motor_a,command.motor_b),0.,self.model.limit)]
        sent = base if self.allocator is None else self.allocator.correct(
            base,estimate.quat,self.filtered-self.secondary_bias,thrust_max,
            thrust_min, translation_axes)
        self.model.record(sent)
        self.change = sent-base
        if not np.any(self.change):
            return command
        rings = tuple(sent[:2])
        thrust, torque = motor_map(self.model.p,sent[2:])
        # The candidate attitude sensor continues observing commands actually
        # sent after the second allocation. Replace rather than duplicate.
        inner = self.controller.attitude
        inner.model.history.pop()
        inner.model.pending.pop()
        inner.model.record(SimpleNamespace(delta_cmd=rings,u_a=sent[2],u_b=sent[3],
                                           T_cmd=thrust,tau_p=torque))
        self.controller._delta_cmd = rings
        allocation = inner.last_alloc
        allocation.delta_cmd = rings
        allocation.u_a, allocation.u_b = sent[2:]
        allocation.T_cmd, allocation.tau_p = thrust, torque
        allocation.achieved_moment = allocated_body_moment(rings, thrust, torque, self.model.p)
        at_ring_limit = (np.any(np.abs(sent[:2]-self.allocator.lower[:2])<=1e-7) or
                         np.any(np.abs(sent[:2]-self.allocator.upper[:2])<=1e-7))
        at_motor_limit = np.any(sent[2:] >= self.model.limit-1e-7)
        allocation.gimbal_saturated |= bool(at_ring_limit)
        allocation.thrust_saturated |= bool(at_motor_limit or thrust >= thrust_max-1e-7)
        return replace(command,gimbal_inner_rad=sent[0],gimbal_outer_rad=sent[1],
                       motor_a=sent[2],motor_b=sent[3],thrust_n=thrust,tau_p_nm=torque,
                       sat_gimbal=allocation.gimbal_saturated,
                       sat_thrust=command.sat_thrust or allocation.thrust_saturated)

    def diagnostics(self):
        return dict(inner_adjust_deg=np.degrees(self.change[0]),
                    outer_adjust_deg=np.degrees(self.change[1]),
                    motor_a_adjust=self.change[2], motor_b_adjust=self.change[3],
                    adaptive_updates=self.learner.updates if self.learner else 0)
