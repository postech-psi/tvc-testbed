"""Causal vertical mass estimators and offline residual fitting."""
import numpy as np
from scipy.optimize import least_squares


FEATURE_SCALES = np.array([.12, 2., .25, 1.])


class MassEstimate:
    """Estimate effective vertical mass from modeled thrust and vertical motion."""
    def __init__(self, gravity, nominal_mass, mode='rls', weights=None):
        self.gravity = gravity
        self.nominal_mass = nominal_mass
        self.mode = mode
        self.weights = weights
        self.thrust = None
        self.previous_speed = None
        self.accel = 0.
        self.inverse = 1./nominal_mass
        self.covariance = .002
        self.samples = 0
        self.filtered = nominal_mass

    def observe(self, thrust, speed):
        if self.previous_speed is not None:
            alpha = .01 / (.18 + .01)
            self.accel += alpha*((speed-self.previous_speed)/.01-self.accel)
            self.thrust += alpha*(thrust-self.thrust)
            if self.thrust > .45*self.gravity*self.nominal_mass:
                # Normalized scalar RLS with bounded covariance and memory.
                value = self.thrust
                gain = self.covariance*value/(.998 + value*value*self.covariance)
                self.inverse = float(np.clip(self.inverse + gain*(self.gravity+self.accel-value*self.inverse),
                                             1./(1.20*self.nominal_mass), 1./(.85*self.nominal_mass)))
                self.covariance = float(np.clip((self.covariance-gain*value*self.covariance)/.998, 1e-7, .01))
        else:
            self.thrust = thrust
        self.previous_speed = speed
        self.samples += 1

    def features(self, prior):
        return np.array([1./self.inverse-prior, self.accel, self.previous_speed,
                         self.thrust-self.gravity*prior])

    def mass(self, prior):
        if self.samples < 35:
            return prior
        if self.mode == 'rls':
            target = 1./self.inverse
        else:
            features = self.features(prior)/FEATURE_SCALES
            target = prior + predict(self.weights, features, self.mode)
        target = np.clip(target, .85*self.nominal_mass, 1.20*self.nominal_mass)
        step = np.clip(.035*(target-self.filtered), -.001, .001)
        self.filtered += step
        return self.filtered


def predict(weights, features, mode):
    if mode == 'linear':
        return features @ weights[:4] + weights[4]
    hidden = np.tanh(features @ weights[:20].reshape(4, 5) + weights[20:25])
    return hidden @ weights[25:30] + weights[30]


def fit(traces, nominal_mass, gravity, label):
    """Train on completed training episodes. Features use past/current samples."""
    x, y = [], []
    for trace in traces:
        estimate = MassEstimate(gravity, nominal_mass)
        for i, row in enumerate(trace.itertuples()):
            estimate.observe(row.thrust_proxy_N, row.vz)
            if i >= 35 and i % 10 == 0:
                prior = row.initial_assumed_mass_kg
                x.append(estimate.features(prior)/FEATURE_SCALES)
                y.append(getattr(row, label)-prior)
    x, y = np.asarray(x), np.asarray(y)
    ridge = .10
    linear = np.column_stack([x, np.ones(len(x))])
    w_linear = np.linalg.solve(linear.T @ linear + ridge*np.eye(5), linear.T @ y)
    initial = np.random.default_rng(82).normal(0., .15, 31)
    w_neural = least_squares(lambda w: np.r_[predict(w, x, 'neural')-y, np.sqrt(ridge)*w],
                             initial, max_nfev=55).x
    return {'linear': w_linear, 'neural': w_neural}
