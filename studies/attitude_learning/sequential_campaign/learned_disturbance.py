"""Offline nonlinear residual-model baselines with causal flight signals."""
import json
import math

import numpy as np

from . import engine as e
from studies.attitude_learning.flight_domain.effective_allocation import EffectiveAllocationController
from studies.attitude_learning.flight_domain.learning import FilterState
from studies.attitude_learning.flight_domain.controllers import bounded


FEATURES = [0, 1, 4, 5, 6, 7, 8, 9]


class ResidualModel:
    def __init__(self, centers, weights, scale, mode):
        self.centers = np.asarray(centers)
        self.weights = np.asarray(weights)
        self.scale = np.asarray(scale)
        self.mode = mode

    def features(self, x):
        z = np.asarray(x)/self.scale
        if self.mode == 'linear':
            return np.concatenate([np.ones((*z.shape[:-1], 1)), z], axis=-1)
        distance = np.sum((z[..., None, :]-self.centers)**2, axis=-1)
        return np.exp(-.5*distance)

    def predict(self, x):
        features = self.features(x)
        estimate = features@self.weights
        if self.mode == 'kernel':
            support = np.max(features)
            estimate *= np.clip((support-.15)/.45, 0., 1.)
        return np.clip(estimate, -2., 2.)

    @classmethod
    def load(cls, path):
        return cls(**json.loads(path.read_text()))


class ResidualController(EffectiveAllocationController):
    """Use a fixed learned prediction in the same bounded ESO bias channel."""
    def __init__(self, attitude, model):
        super().__init__(attitude, 'dob', config={'dob_bandwidth_hz': .5, 'motor_limit': .9},
                         variant='no_reaction_ff')
        self.model = model

    def observe(self, *args, **kwargs):
        diagnostic = super().observe(*args, **kwargs)
        features = diagnostic['current_features']
        # Select causal actuator/gyro coordinates. The live ESO remains a
        # fallback through the same shared bias output, not a second integrator.
        predicted = self.model.predict(features[FEATURES])
        diagnostic['predicted_residual'] = .55*diagnostic['predicted_residual'] + .45*predicted
        return diagnostic


class FilteredAdaptiveController(EffectiveAllocationController):
    """L1-inspired fast residual update and separate slow control filter."""
    def __init__(self, attitude):
        super().__init__(attitude, 'dob', config={'dob_bandwidth_hz': .5, 'motor_limit': .9},
                         variant='no_reaction_ff')
        self.estimate = np.zeros(2)
        self.filtered = np.zeros(2)

    def observe(self, *args, **kwargs):
        diagnostic = super().observe(*args, **kwargs)
        dt = float(args[2])
        if diagnostic['label_valid'] and not diagnostic['adaptation_frozen']:
            fast = 1.-math.exp(-2.*math.pi*5.*dt)
            slow = 1.-math.exp(-2.*math.pi*.7*dt)
            self.estimate += fast*(bounded(diagnostic['raw_residual_label'])-self.estimate)
            self.filtered += slow*(self.estimate-self.filtered)
        diagnostic['predicted_residual'] = self.filtered.copy()
        return diagnostic


def train(mode, path):
    """Train on earlier synthetic development tasks, excluding new trial traces."""
    folder = e.ROOT/'out/attitude_learning/flight_domain/training'
    import pandas as pd
    frames = [pd.read_csv(folder/f'train_{index:02d}.csv') for index in range(18)]
    train_frames, validation = frames[:14], frames[14:]
    keys = [f'diag_feature_vector_{i}' for i in FEATURES]
    x = np.concatenate([frame[keys].to_numpy() for frame in train_frames])
    scale = np.maximum(x.std(axis=0), .035)
    rng = np.random.default_rng(923)
    centers = x[rng.choice(len(x), 64, replace=False)]/scale if mode == 'kernel' else np.empty((0, len(FEATURES)))
    model = ResidualModel(centers, [], scale, mode)
    def pairs(frames):
        x, y = [], []
        for frame in frames:
            raw = model.features(frame[keys].to_numpy())
            filt = FilterState(raw.shape[1], 5.)
            phi = np.array([filt.update(row, .01) for row in raw])
            valid = frame.diag_label_valid.astype(bool).to_numpy()
            x.append(phi[valid][::4])
            y.append(frame[['diag_residual_label_0','diag_residual_label_1']].to_numpy()[valid][::4])
        return np.concatenate(x), np.concatenate(y)
    X, Y = pairs(train_frames)
    VX, VY = pairs(validation)
    normal = X.T@X
    alpha = 1. if mode == 'linear' else .25
    weights = np.linalg.solve(normal + alpha*np.eye(X.shape[1]), X.T@Y)
    e.dump(path, dict(centers=centers.tolist(), weights=weights.tolist(), scale=scale.tolist(), mode=mode))
    return dict(heldout_rmse_rad_s2=float(np.sqrt(np.mean((VX@weights-VY)**2))),
                zero_rmse_rad_s2=float(np.sqrt(np.mean(VY**2))), training_tasks=14, validation_tasks=4)
