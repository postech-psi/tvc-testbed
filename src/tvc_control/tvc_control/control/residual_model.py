"""Six-axis, command-history-based nominal model shared by replay and simulation."""

from collections import deque
from dataclasses import dataclass
from scipy.spatial.distance import cdist
import math

import numpy as np

from tvc_control.control.mathx import quat_to_rotmat, thrust_axis
from tvc_control.physics.actuators import ActuatorChain


AXES = ("a_x", "a_y", "a_z", "alpha_x", "alpha_y", "alpha_z")
FEATURES = (
    "wx", "wy", "wz", "inner", "outer", "inner_rate", "outer_rate",
    "inner_pending", "outer_pending", "thrust_over_weight", "voltage", "alpha_x", "alpha_y",
    "motor_a", "motor_b", "motor_a_pending", "motor_b_pending", "prop_torque",
    "velocity_body_x", "velocity_body_y", "velocity_body_z", "up_body_x", "up_body_y",
    "up_body_z", "height", "ax_nom", "ay_nom", "az_nom", "alpha_z",
)
LATERAL = (0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12)
PARAMETERS = (
    "collective_effectiveness", "voltage_slope", "lever_effectiveness", "cg_x", "cg_y",
    "reaction_torque", "inertia_x", "inertia_y", "inertia_z", "inner_reaction",
    "outer_reaction", "inner_effectiveness", "outer_effectiveness",
    "effective_delay", "quadratic_drag", "near_ground_thrust",
    *tuple(f"bias_{axis}" for axis in AXES),
)


def inertia(p):
    return np.array(((p.Ix, p.Ixy, p.Ixz), (p.Ixy, p.Iy, p.Iyz), (p.Ixz, p.Iyz, p.Iz)))


def motor_map(p, motors):
    surface = p.surface
    if max(motors) <= 0.:
        return 0., 0.
    pwm = surface.pwm_min + (surface.pwm_max - surface.pwm_min) * np.asarray(motors)
    thrust, torque = surface.forward_norm(*((pwm - surface.offset) / surface.scale))
    return max(0., thrust), torque


def axis_jacobian(rings):
    inner, outer = rings
    si, ci = math.sin(inner), math.cos(inner)
    so, co = math.sin(outer), math.cos(outer)
    return np.array(((ci, 0.), (so*si, -co*ci), (-co*si, -so*ci)))


def cross(a, b):
    ax, ay, az = a
    bx, by, bz = b
    return np.array((ay*bz-az*by, az*bx-ax*bz, ax*by-ay*bx))


class Nominal:
    """Advance only previously issued commands and retain their modeled actuator state."""

    def __init__(self, params, settings, motor_limit):
        self.p = params
        self.chain = ActuatorChain(params, motor_tau_s=settings.motor_tau_s)
        self.step = settings.actuator_step_s
        self.delay = settings.transport_delay_s
        self.limit = motor_limit
        self.i = inertia(params)
        self.inverse = np.linalg.inv(self.i)
        self.lever = np.array((params.dx, params.dy, -params.L))
        self.rx = np.array((1., 0., 0.))
        self.ry = np.array((0., 1., 0.))
        self.rz = np.array((0., 0., 1.))
        self.position = 0.
        self.clock = 0.
        self.queue = deque()
        self.last_command = np.zeros(4)
        self.applied_motors = np.zeros(2)
        self.active = (np.zeros(2), 0., 0.)
        self.chain.motor.T = 0.
        self.prop_only = np.zeros(6)

    def record(self, command):
        u = np.asarray(command, dtype=float).copy()
        u[2:] = np.clip(u[2:], 0., self.limit)
        self.last_command = u
        self.queue.append((self.position + self.delay, (u[:2], *motor_map(self.p, u[2:])), u[2:]))

    def motor_state(self):
        return float(self.chain.motor.T), float(self.chain.motor.tau_p)

    def advance(self, previous, dt):
        """Nominal acceleration averaged over the just-ended interval in its start frame."""
        self.position += dt
        ring_force = np.zeros(3)
        ring_torque = np.zeros(3)
        reaction = np.zeros(2)
        count = 0
        while self.clock + self.step <= self.position + 1e-10:
            while self.queue and self.queue[0][0] <= self.clock + 1e-10:
                _, self.active, self.applied_motors = self.queue.popleft()
            delta, thrust, torque = self.chain.update(*self.active, self.step)
            axis = np.asarray(thrust_axis(delta))
            ring_force += thrust * axis
            ring_torque += torque * axis
            reaction += self.chain.gimbal.accel
            self.clock += self.step
            count += 1
        if count:
            ring_force /= count
            ring_torque /= count
            reaction /= count
        else:
            axis = np.asarray(thrust_axis(self.chain.gimbal.delta))
            thrust, torque = self.motor_state()
            ring_force, ring_torque = thrust * axis, torque * axis
            reaction = self.chain.gimbal.accel
        j1, j2 = self.p.delta_reaction_inertia
        moment = cross(self.lever, ring_force) + ring_torque - np.r_[j2*reaction[1], j1*reaction[0], 0.]
        omega = previous[10:]
        rotation = np.asarray(quat_to_rotmat(previous[6:10]))
        return np.r_[ring_force/self.p.m - self.p.g*rotation[2],
                     self.inverse @ (moment - cross(omega, self.i @ omega))]

    def features(self, state, height, voltage, dt):
        """Current state and effective-parameter derivatives for the next interval."""
        p = self.p
        delta, rate, acceleration = self.chain.gimbal.delta, self.chain.gimbal.rate, self.chain.gimbal.accel
        t, tau = self.motor_state()
        axis = np.asarray(thrust_axis(delta))
        f = t * axis
        m_force = cross(self.lever, f)
        m_torque = tau * axis
        j1, j2 = p.delta_reaction_inertia
        omega = state[10:]
        reaction = np.array((-j2*acceleration[1], -j1*acceleration[0], 0.))
        alpha = self.inverse @ (m_force + m_torque + reaction - cross(omega, self.i @ omega))
        rotation = np.asarray(quat_to_rotmat(state[6:10]))
        up = rotation[2]
        velocity = rotation.T @ state[3:6]
        linear = f/p.m - p.g*up
        prop_only = np.r_[f/p.m, self.inverse @ (m_force + m_torque)]
        lag = -0.010 * (prop_only - self.prop_only) / dt
        self.prop_only = prop_only
        raw = np.r_[omega, delta, rate, self.last_command[:2] - delta, t/(p.m*p.g), voltage,
                    alpha[:2], self.last_command[2:], self.last_command[2:] - self.applied_motors,
                    tau, velocity, up, height, linear, alpha[2]]

        phi = np.zeros((6, len(PARAMETERS)))
        phi[:, 0] = .15 * np.r_[f/p.m, self.inverse @ m_force]
        phi[:, 1] = .08 * (voltage - 12.) * np.r_[f/p.m, self.inverse @ m_force]
        phi[3:, 2] = .22 * (self.inverse @ cross(-p.L*self.rz, f))
        phi[3:, 3] = .006 * (self.inverse @ cross(self.rx, f))
        phi[3:, 4] = .006 * (self.inverse @ cross(self.ry, f))
        phi[3:, 5] = .40 * (self.inverse @ m_torque)
        for j, unit in enumerate((self.rx, self.ry, self.rz)):
            own = self.i[j, j] * unit
            phi[3:, 6+j] = -.20 * (self.inverse @ (own*alpha[j] + cross(omega, own*omega[j])))
        phi[3:, 9] = .40 * (self.inverse @ np.array((0., reaction[1], 0.)))
        phi[3:, 10] = .40 * (self.inverse @ np.array((reaction[0], 0., 0.)))
        for j, derivative in enumerate(axis_jacobian(delta).T):
            d_force = t * derivative
            d_moment = cross(self.lever, d_force) + tau * derivative
            phi[:, 11+j] = .20 * delta[j] * np.r_[d_force/p.m, self.inverse @ d_moment]
        phi[:, 13] = lag
        phi[:3, 14] = -.25 * np.linalg.norm(velocity) * velocity
        phi[:3, 15] = .12 * math.exp(-max(height, 0.)/.20) * f/p.m
        phi[:, 16:] = np.diag((.30, .30, .70, 1.8, 1.8, 4.0))
        return raw, phi


def acceleration_residual(previous, now, dt, nominal):
    rotation = np.asarray(quat_to_rotmat(previous[6:10]))
    return np.r_[rotation.T @ (now[3:6] - previous[3:6]),
                 now[10:] - previous[10:]] / dt - nominal


WINDOW = .10

@dataclass(frozen=True)
class ResidualModel:
    centre: np.ndarray
    scale: np.ndarray
    centres: np.ndarray
    length_scale: float
    clip: float
    weights: np.ndarray

    def basis(self, raw):
        scaled = np.clip((np.atleast_2d(raw) - self.centre) / self.scale, -self.clip, self.clip)
        if len(self.centres) == 0:
            return np.column_stack((np.ones(len(scaled)), scaled))
        distance = cdist(scaled, self.centres, "sqeuclidean")
        kernels = np.exp(-0.5 * distance / self.length_scale**2)
        return np.column_stack((np.ones(len(scaled)), scaled, kernels))

@dataclass(frozen=True)
class Head:
    kind: str
    model: ResidualModel | None = None
    coeff: np.ndarray | None = None
    feature_indices: tuple[int, ...] | None = None

    def evaluate(self, raw, physical):
        if self.kind in ("physics", "adaptive_physics"):
            centre = physical @ self.coeff
            return centre, physical if self.kind == "adaptive_physics" else physical[..., :0]
        shape = raw.shape[:-1] + (6,)
        if self.model is None:
            return np.zeros(shape), np.empty((*shape, 0))
        indices = self.feature_indices
        if indices is None:
            indices = LATERAL if self.kind == "lateral" else slice(None)
        data = raw[..., indices]
        base = (self.model.basis(data) @ self.model.weights).reshape(shape)
        return base, np.empty((*shape, 0))

    def adaptive_terms(self, base, design, scale):
        if self.kind == "adaptive_residual":
            # Adapt only six offsets and six scale factors around the fitted head.
            bias = np.broadcast_to(np.diag(scale), (*base.shape[:-1], 6, 6))
            gain = np.eye(6) * base[..., None]
            design = np.concatenate((bias, gain), axis=-1)
        elif self.kind == "adaptive_bias":
            design = np.broadcast_to(np.diag(scale), (*base.shape[:-1], 6, 6))
        return base, design

    def range(self, dimension):
        if self.kind == "adaptive_physics":
            return (-1. - self.coeff, 1. - self.coeff)
        if self.kind == "adaptive_residual":
            span = np.r_[np.full(6, 1.0), np.full(6, .65)]
        else:
            span = np.full(dimension, 2.)
        return -span, span

class Online:
    """Causal, regularized block least squares with bounded coefficient shifts."""

    def __init__(self, dimension, scale, limits, memory, strength):
        self.scale = np.asarray(scale)
        self.limits = limits
        self.memory = memory
        self.prior = np.eye(dimension) * strength
        self.reset()

    def reset(self):
        self.theta = np.zeros(len(self.prior))
        self.gram = np.zeros_like(self.prior)
        self.rhs = self.theta.copy()
        self.updates = 0

    def observe(self, base, matrix, target, valid, dt):
        if not len(self.theta) or not np.any(valid):
            return
        phi = matrix[valid] / self.scale[valid, None]
        displacement = (target[valid] - base[valid]) / self.scale[valid]
        prediction = phi @ self.theta
        bounded = prediction + np.clip(displacement - prediction, -3., 3.)
        decay = np.exp(-dt / self.memory)
        self.gram = decay*self.gram + phi.T @ phi / len(phi)
        self.rhs = decay*self.rhs + phi.T @ bounded / len(phi)
        self.theta = np.clip(np.linalg.solve(self.gram + self.prior, self.rhs), *self.limits)
        self.updates += 1

def restore(record):
    values = record.get("model")
    model = None
    if values:
        model = ResidualModel(**{k:np.asarray(v) if k in ("centre","scale","centres","weights") else v
                                 for k,v in values.items()})
    coeff = record.get("coeff")
    return Head(record["kind"],model,np.asarray(coeff) if coeff is not None else None)
