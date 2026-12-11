"""TVC uncertainty estimation for L1 augmentation and predictive control."""
from collections import deque
import math
from types import SimpleNamespace

import numpy as np
from scipy.linalg import cho_factor, cho_solve

from . import engine as e
from .benchmark import DT
from studies.attitude_learning.adaptive_setups.mpc import AttitudeMPC
from studies.attitude_learning.controllers import inertia_tensor
from tvc_control.control.mathx import quat_to_rotmat, thrust_axis


def wrench_map(params, q, rings, thrust):
    """Derivative of [world acceleration, body angular acceleration] wrt T, rings, tau."""
    d1, d2 = rings
    si, ci, so, co = np.sin(d1), np.cos(d1), np.sin(d2), np.cos(d2)
    direction = np.asarray(thrust_axis(rings))
    df = np.column_stack([direction, thrust*np.array([ci, so*si, -co*si]),
                          thrust*np.array([0., -co*ci, -so*ci]), np.zeros(3)])
    moment = np.cross(np.array([params.dx, params.dy, -params.L]), df.T).T
    moment[:, 3] = direction
    return np.vstack([np.asarray(quat_to_rotmat(q))@df/params.m,
                      np.linalg.solve(inertia_tensor(params), moment)])


class DelayedObserver:
    """Estimate actuator state using commands sent to the nominal flight plant."""
    def __init__(self, case, state):
        self.p = case['p']
        self.chain = e.base.make_chain(self.p, case['ctx']['vehicle'])
        self.delay = case['delay']
        self.voltage = case['voltage']
        self.previous = case['previous'].copy()
        rings, thrust, torque = self.map(self.previous)
        self.chain.gimbal.delta = np.asarray(rings).copy()
        self.chain.gimbal._pending = [np.asarray(rings).copy()
                                    for _ in range(round(self.p.gimbal_deadtime_s/.002))]
        self.chain.motor.T, self.chain.motor.tau_p = thrust, torque
        self.queue = deque([(-1., (rings, thrust, torque))])
        self.state = state.copy()
        self.advance_count = 0

    def map(self, command):
        allocation = e.allocation(self.p, command)
        return e.mapped_command(self.p, (allocation.u_a, allocation.u_b),
                                command[:2], self.voltage, .9)

    def observe(self, x, issued, t):
        if not t:
            self.state = x.copy()
            return np.zeros(6)
        nxt = e.base.advance(self.state, self.chain, self.queue, t-DT, DT, self.map(issued),
                             self.delay, self.p)
        self.state = x.copy()
        self.advance_count += 1
        return np.r_[nxt[3:6]-x[3:6], nxt[10:13]-x[10:13]] / DT


class L1TVC:
    """Six-state predictor, piecewise-constant adaptation, matched-channel filter."""
    def __init__(self, case, state, enabled=True):
        self.observer = DelayedObserver(case, state)
        self.enabled = enabled
        self.limit = case['spec']['thrust_max']
        self.p = case['p']
        self.error = np.zeros(6)
        self.h = np.zeros(6)
        self.filtered = np.zeros(4)
        self.decay = math.exp(-24.*DT)
        self.phi = -math.expm1(-24.*DT)/24.
        self.blend = -math.expm1(-2.*math.pi*.8*DT)
        self.diagnostics = {}
        self.updates = 0

    def command(self, x, target, baseline, issued, proxy, t):
        innovation = self.observer.observe(x, issued, t)
        if t:
            self.error = self.decay*self.error + self.phi*(self.h+innovation)
            self.h = np.clip(-self.decay*self.error/self.phi, -8., 8.)
        chain = self.observer.chain
        matrix = wrench_map(self.p, x[6:10], chain.gimbal.delta, max(chain.motor.T, 1.))
        # Form the matched subspace in acceleration coordinates normalized to
        # comparable vertical/rotational scales. The orthogonal residual is
        # estimated but cannot be removed by an independent TVC input.
        scale = np.array([1., 1., 1., .25, .25, .25])
        u, _, _ = np.linalg.svd(scale[:, None]*matrix, full_matrices=True)
        sigma = np.linalg.solve(np.column_stack([scale[:, None]*matrix, u[:, 4:]]), scale*self.h)
        self.filtered += self.blend*(sigma[:4]-self.filtered)
        correction = np.clip(self.filtered, [-1.1, -.065, -.065, -.011], [1.1, .065, .065, .011])
        ordered = correction[[1, 2, 0, 3]]
        if self.enabled and t:
            self.updates += 1
        self.diagnostics = dict(adaptive_updates=self.updates, unmatched_norm=float(np.linalg.norm(sigma[4:])))
        return baseline - ordered if self.enabled else baseline


FEATURES = [0, 1, 4, 5, 6, 7, 8, 9]


class GaussianResidual:
    """Exact two-output GP on a fixed sparse subset, with analytic mean gradient."""
    def __init__(self, x, y):
        self.scale = np.maximum(x.std(axis=0), .04)
        self.x = x/self.scale
        self.mean = y.mean(axis=0)
        self.amplitude = max(float(np.mean(np.var(y, axis=0))), .04)
        self.length = 2.
        kernel = self.kernel(self.x, self.x)
        self.factor = cho_factor(kernel + .10*self.amplitude*np.eye(len(x)), lower=True)
        self.weights = cho_solve(self.factor, y-self.mean)

    def kernel(self, a, b):
        distance = np.sum((a[..., None, :]-b)**2, axis=-1)
        return self.amplitude*np.exp(-distance/(2.*self.length**2))

    def predict(self, x):
        z = np.asarray(x)/self.scale
        k = self.kernel(z, self.x)
        centered = k@self.weights
        gradient = ((k[:, None]*(self.x-z)/(self.length**2*self.scale)).T@self.weights).T
        variance = max(0., self.amplitude-float(k@cho_solve(self.factor,k)))
        return self.mean+centered, gradient, math.sqrt(variance)

    @classmethod
    def train(cls, paths):
        import pandas as pd
        blocks = [pd.read_csv(path).iloc[5::15] for path in paths]
        frame = pd.concat(blocks, ignore_index=True)
        frame = frame.iloc[np.linspace(0, len(frame)-1, 96, dtype=int)]
        x = frame[[f'diag_feature_vector_{i}' for i in FEATURES]].to_numpy()
        y = frame[[f'diag_raw_residual_label_{i}' for i in range(2)]].to_numpy()
        return cls(x, np.clip(y,-8.,8.))


class GPMPC(AttitudeMPC):
    """GP mean and tangent enter the actual constrained horizon prediction."""
    def __init__(self, attitude, gp):
        super().__init__(attitude, 'mpc_offset', {'effort_weight': .2}, 0.)
        self.gp = gp
        self.compute_latency_s = .01

    def prediction_residual(self, state, diagnostic):
        features = self.observer.previous_features[FEATURES]
        value, gradient, std = self.gp.predict(features)
        # Attenuate poorly supported predictions. Mean GP and ESO share one
        # additive budget. No probabilistic constraint guarantee is claimed.
        gate = np.clip(1.-std/np.sqrt(self.gp.amplitude), 0., 1.)
        jacobian = np.zeros((2, len(state)))
        jacobian[:, 2:8] = np.clip(gradient[:, :6], -12., 12.) * gate*.55
        self._diagnostics['gp_std'] = std
        return gate*.55*np.clip(value-self.eso.disturbance, -3., 3.), jacobian
