"""Causal residual compensation for the existing hover LQR, for offline use."""

from dataclasses import dataclass, replace
import math

import numpy as np
from scipy.cluster.vq import kmeans2
from scipy.spatial.distance import cdist
from tvc_control.control.residual_model import ResidualModel

from tvc_control.control.actuator_observer import RateESO


FILTERED_ADAPTIVE = "LQR + filtered adaptive residual + ESO"
FILTERED_FROZEN = "LQR + filtered frozen residual + ESO"
METHODS = (
    "LQR only", "LQR + ESO", "LQR + adaptive bias", "LQR + frozen residual",
    "LQR + adaptive residual", "LQR + frozen residual + ESO", FILTERED_ADAPTIVE, FILTERED_FROZEN,
)
SIGNALS = (
    "wx", "wy", "ring_inner", "ring_outer", "ring_rate_inner", "ring_rate_outer",
    "pending_inner", "pending_outer", "thrust_over_weight", "voltage", "nominal_ax", "nominal_ay",
)


def features(observer, rate, nominal, voltage):
    """The input is available before the next gimbal command is issued."""
    ring = observer.chain.gimbal
    return np.r_[rate[:2], ring.delta, ring.rate,
                 np.asarray(observer.past_rings(0.)) - ring.delta,
                 observer.chain.motor.T / (observer.p.m * observer.p.g),
                 voltage, nominal]




def basis_from_training(raw, count, clip):
    """Use a finite Gaussian-kernel basis with centres fitted on training rows."""
    centre = raw.mean(axis=0)
    scale = raw.std(axis=0)
    scale[scale < 1e-6] = 1.0
    scaled = np.clip((raw - centre) / scale, -clip, clip)
    if count:
        centres, _ = kmeans2(scaled, count, minit="++", seed=18, iter=25, missing="raise")
        spacing = cdist(centres, centres)
        np.fill_diagonal(spacing, np.inf)
        width = max(0.5, float(np.median(spacing.min(axis=1))))
    else:
        centres, width = np.empty((0, raw.shape[1])), 1.0
    return ResidualModel(centre, scale, centres, width, clip,
                         np.zeros((1 + raw.shape[1] + count, 2)))


def fit_residual(basis, design, targets, sample_weights, ridge):
    """Ridge regression on integrated causal features and rate increments."""
    weighted_design = design * sample_weights[:, None]
    precision = ridge * np.eye(design.shape[1])
    precision[0, 0] = 1e-8  # allow the intercept to describe a steady bias
    weights = np.linalg.solve(design.T @ weighted_design + precision, weighted_design.T @ targets)
    return replace(basis, weights=weights)


class OnlineWeights:
    """Exponentially weighted last-layer regression anchored to an offline prior."""

    def __init__(self, prior, memory_s, strength, window_s, innovation_clip):
        self.prior = prior
        self.memory_s = memory_s
        self.precision = np.eye(len(prior)) * strength
        self.window_s = window_s
        self.innovation_clip = innovation_clip
        self.reset()

    def reset(self):
        self.weights = self.prior.copy()
        self.information = np.zeros_like(self.precision)
        self.cross = np.zeros_like(self.prior)
        self.feature_integral = np.zeros(len(self.prior))
        self.residual_increment = np.zeros(2)
        self.elapsed = 0.

    def observe(self, basis, rate_increment, dt):
        self.feature_integral += basis * dt
        self.residual_increment += rate_increment
        self.elapsed += dt
        if self.elapsed + 1e-10 < self.window_s:
            return

        phi = self.feature_integral / self.elapsed
        measured = self.residual_increment / self.elapsed
        forecast = phi @ self.weights
        # Bound an individual innovation rather than overwriting the instrument
        # or the held-out label with the compensation bound.
        target = forecast + np.clip(measured - forecast, -self.innovation_clip, self.innovation_clip)
        decay = math.exp(-self.elapsed / self.memory_s)
        self.information = decay * self.information + np.outer(phi, phi)
        self.cross = decay * self.cross + np.outer(phi, target - phi @ self.prior)
        self.weights = self.prior + np.linalg.solve(self.precision + self.information, self.cross)
        self.feature_integral.fill(0.)
        self.residual_increment.fill(0.)
        self.elapsed = 0.


class Compensation:
    """Implements the narrow RateESO interface used by CandidateAttitudeController.

    The flight replay and simulated feedback call the same advance() method.
    The next-interval prediction is formed after processing the interval that
    just ended. Simulation supplies a nominal actuator observer, never plant truth.
    """

    def __init__(self, method, candidate_settings, study, fit=None, bias=None, online=None, observer=None):
        if method not in METHODS:
            raise ValueError(f"Unknown comparison: {method}")
        self.method = method
        self.fit = fit
        self.observer = observer
        self.voltage = None
        self.limit = candidate_settings.eso_limit_rad_s2
        self.eso = (RateESO(candidate_settings.eso_bandwidth_hz, self.limit)
                    if method.endswith("ESO") else None)
        self.filter_rate = (2.0 * math.pi * candidate_settings.eso_bandwidth_hz
                            if method in (FILTERED_ADAPTIVE, FILTERED_FROZEN) else None)
        self.uses_features = "residual" in method
        self.uses_bias = method == "LQR + adaptive bias"
        self.learning = None
        if online is not None and (self.uses_bias or method in ("LQR + adaptive residual", FILTERED_ADAPTIVE)):
            prior = np.asarray(bias).reshape(1, 2) if self.uses_bias else fit.weights
            self.learning = OnlineWeights(prior, **online,
                                          window_s=study["update_window_s"],
                                          innovation_clip=study["innovation_clip_rad_s2"])
        self.reset()

    def reset(self):
        self.rate = None
        self.previous_basis = None
        self.previous_prediction = np.zeros(2)
        self.disturbance = np.zeros(2)
        if self.eso is not None:
            self.eso.reset()
        if self.learning is not None:
            self.learning.reset()

    def advance(self, rate, nominal, dt, raw):
        rate = np.asarray(rate[:2])
        if self.rate is None:
            self.reset()
        elif self.learning is not None:
            self.learning.observe(self.previous_basis, rate - self.rate - dt * nominal, dt)

        if self.eso is not None:
            self.eso.update(rate, nominal + self.previous_prediction, dt)
        basis = self.fit.basis(raw)[0] if self.uses_features else np.ones(1)
        if self.learning is not None:
            prediction = basis @ self.learning.weights
        elif self.uses_features:
            prediction = basis @ self.fit.weights
        else:
            prediction = np.zeros(2)
        prediction = np.clip(prediction, -self.limit, self.limit)
        if self.filter_rate is not None:
            # Avoid feeding high-frequency ring and rate estimates directly back into trim.
            alpha = -math.expm1(-self.filter_rate * dt)
            prediction = self.previous_prediction + alpha * (prediction - self.previous_prediction)
        self.previous_prediction = prediction
        estimate = self.previous_prediction if self.eso is None else self.previous_prediction + self.eso.disturbance
        self.disturbance = np.clip(estimate, -self.limit, self.limit)
        self.previous_basis = basis
        self.rate = rate

    def update(self, rate, nominal, dt):
        raw = features(self.observer, rate, nominal, self.voltage) if self.uses_features else None
        self.advance(rate, nominal, dt, raw)
