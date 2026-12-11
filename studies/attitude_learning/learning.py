"""Small, task-level learned residual features for offline controller research.

This is a paper-inspired episodic representation learner, not a reproduction of
Neural-Fly/LINDI and not reinforcement learning. Each TRAINING task contributes a
chronological support (first 60%) ridge-head fit and a remaining-query loss. The
encoder is optimized against the mean task query loss. No test-task argument or
plant-truth label is accepted. Runtime adaptation is a bounded causal linear head.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np


FEATURE_NAMES = (
    'omega_body_x_rad_s', 'omega_body_y_rad_s', 'omega_body_z_rad_s',
    'estimated_thrust_over_weight', 'estimated_inner_rad', 'estimated_outer_rad',
    'estimated_inner_rate_rad_s', 'estimated_outer_rate_rad_s',
    'battery_over_11p1_minus_one', 'commanded_thrust_over_weight',
    'world_up_body_x', 'world_up_body_y',
)
FEATURE_DIM = len(FEATURE_NAMES)
SCHEMA = 'causal_attitude_residual_features_v1'


def physical_features(x):
    """Fixed physical basis; inputs are observations or own command estimates."""
    x = np.asarray(x, dtype=float)
    if x.shape != (FEATURE_DIM,) or not np.isfinite(x).all():
        raise ValueError('Expected 12 finite causal features')
    w = x[:3]
    return np.array([1., *w, x[3], x[3]*x[4], x[3]*x[5],
                     x[6], x[7], x[8], x[9]-x[3], x[10], x[11],
                     w[0]*abs(w[0]), w[1]*abs(w[1])])


class LearnedRepresentation:
    """Frozen encoder; only the separate runtime linear head changes online."""

    def __init__(self, document):
        if document.get('schema') != SCHEMA:
            raise ValueError('Unknown representation schema')
        if document.get('feature_names') != list(FEATURE_NAMES):
            raise ValueError('Feature order mismatch')
        self.document = document
        self.mean = np.asarray(document['input_mean'], dtype=float)
        self.scale = np.asarray(document['input_scale'], dtype=float)
        self.encoder = np.asarray(document['encoder'], dtype=float)
        self.bias = np.asarray(document['encoder_bias'], dtype=float)
        if (self.mean.shape != (FEATURE_DIM,) or self.scale.shape != (FEATURE_DIM,)
                or self.encoder.ndim != 2 or self.encoder.shape[1] != FEATURE_DIM
                or self.bias.shape != (self.encoder.shape[0],)
                or np.any(self.scale <= 0)
                or not all(np.isfinite(a).all() for a in
                           (self.mean, self.scale, self.encoder, self.bias))):
            raise ValueError('Invalid representation parameters')

    @classmethod
    def from_json(cls, path):
        return cls(json.loads(Path(path).read_text(encoding='utf-8')))

    def __call__(self, x):
        z = self.linear_features(x)[1:]
        # A linear skip basis preserves simple residuals; learned nonlinear
        # channels add task-adaptive structure rather than replacing that basis.
        return np.r_[1., z, np.tanh(self.encoder @ z + self.bias)]

    def linear_features(self, x):
        """Matched normalizer ablation: no learned/nonlinear channels."""
        x = np.asarray(x, dtype=float)
        if x.shape != (FEATURE_DIM,) or not np.isfinite(x).all():
            raise ValueError('Expected 12 finite causal features')
        z = np.clip((x-self.mean)/self.scale, -8., 8.)
        return np.r_[1., z]


class OnlineHead:
    """Projected recursive least squares, prediction before observation update.

    Initial covariance corresponds to ridge=4. Frozen intervals do not learn or
    forget. A 0.02/s leak and coefficient/output projection limit long-run drift;
    those bounds are research assumptions, not qualified flight settings.
    """

    def __init__(self, dimension, ridge=4., leak_per_s=.02,
                 weight_limit=12., prediction_limit=6.):
        self.dimension = int(dimension)
        self.ridge = float(ridge)
        self.leak_per_s = float(leak_per_s)
        self.weight_limit = float(weight_limit)
        self.prediction_limit = float(prediction_limit)
        if self.dimension < 1 or self.ridge <= 0:
            raise ValueError('Invalid head dimensions/ridge')
        self.reset()

    def reset(self):
        self.weights = np.zeros((self.dimension, 2))
        self.covariance = np.eye(self.dimension)/self.ridge
        self.updates = 0

    def predict(self, features):
        prediction = np.asarray(features) @ self.weights
        norm = float(np.linalg.norm(prediction))
        return prediction * min(1., self.prediction_limit/max(norm, 1e-12))

    def update(self, features, label, dt, *, frozen=False):
        if frozen or not np.isfinite(dt) or dt <= 0:
            return False
        phi, y = np.asarray(features, dtype=float), np.asarray(label, dtype=float)
        if (phi.shape != (self.dimension,) or y.shape != (2,)
                or not np.isfinite(phi).all() or not np.isfinite(y).all()):
            raise ValueError('Nonfinite or wrong-shaped online sample')
        # Per-second weighting prevents a higher sample rate from learning faster.
        weight = min(float(dt)/.01, 10.)
        v = self.covariance @ phi
        gain = v/(1./weight + phi @ v)
        self.weights *= np.exp(-self.leak_per_s*dt)
        self.weights += np.outer(gain, y-phi @ self.weights)
        self.covariance -= np.outer(gain, v)
        self.covariance = .5*(self.covariance+self.covariance.T)
        norm = float(np.linalg.norm(self.weights))
        self.weights *= min(1., self.weight_limit/max(norm, 1e-12))
        self.updates += 1
        return True

    def tracking_update(self, features, rate_error, dt, *, frozen=False, gamma=1.):
        """Error-driven adaptive integral, without an acceleration/residual label.

        The sign is negative because the learned residual is subtracted from
        requested acceleration. This duplicates part of the existing I action;
        it is an explicit research comparison, not an identified disturbance.
        """
        if frozen or not np.isfinite(dt) or dt <= 0:
            return False
        phi, error = np.asarray(features, dtype=float), np.asarray(rate_error, dtype=float)
        if (phi.shape != (self.dimension,) or error.shape != (2,)
                or not np.isfinite(phi).all() or not np.isfinite(error).all()):
            raise ValueError('Invalid tracking sample')
        self.weights *= np.exp(-self.leak_per_s*dt)
        self.weights -= gamma*dt*np.outer(phi,error)/(1.+phi @ phi)
        norm = float(np.linalg.norm(self.weights))
        self.weights *= min(1.,self.weight_limit/max(norm,1e-12))
        self.updates += 1
        return True


def _prepare_tasks(tasks):
    ids, prepared, support = [], [], []
    for task in tasks:
        name = str(task['id'])
        if name in ids:
            raise ValueError('Training task IDs must be unique')
        # Prevent accidental evaluation ingestion when a split is supplied.
        if task.get('split', 'training') not in ('train', 'training'):
            raise ValueError('Only training tasks may enter representation fitting')
        x, y = np.asarray(task['X'], dtype=float), np.asarray(task['Y'], dtype=float)
        if (x.ndim != 2 or x.shape[1] != FEATURE_DIM or y.shape != (len(x), 2)
                or len(x) < 10 or not np.isfinite(x).all() or not np.isfinite(y).all()):
            raise ValueError('Each task needs >=10 finite chronological X[12], Y[2] rows')
        cut = int(.6*len(x))
        prepared.append((name, x, y, cut))
        support.append(x[:cut]); ids.append(name)
    if len(ids) < 2:
        raise ValueError('Task-level representation learning requires at least two tasks')
    common = np.concatenate(support)
    return prepared, common.mean(axis=0), np.maximum(common.std(axis=0), .05)


def train_representation(tasks, path, seed=20261107, *, iterations=60, hidden=6):
    """Fit once on provided training tasks, save frozen JSON, return its document.

    Encoder optimization uses deterministic two-sided SPSA with Adam. Every
    objective evaluation refits each task's ridge head on that task's earlier
    support only, then scores its later query. The small search is declared in
    advance; no heldout-domain score can select an encoder or stopping time.
    Existing output paths are refused to preserve the fitted artifact.
    """
    path = Path(path)
    if path.exists():
        raise FileExistsError('Refuse to replace a frozen learned representation')
    prepared, mean, scale = _prepare_tasks(tasks)
    if iterations < 0 or hidden < 1:
        raise ValueError('Invalid encoder size/iteration count')
    normalized = [(name, np.clip((x-mean)/scale, -8., 8.), y, cut)
                  for name, x, y, cut in prepared]
    rng = np.random.default_rng(seed)
    theta = np.r_[rng.normal(0., .25, (hidden, FEATURE_DIM)).ravel(), np.zeros(hidden)]
    initial_theta = theta.copy()
    ridge = 4.

    def objective(value):
        encoder = value[:hidden*FEATURE_DIM].reshape(hidden, FEATURE_DIM)
        bias = value[hidden*FEATURE_DIM:]
        losses = []
        for _, z, y, cut in normalized:
            phi = np.column_stack((np.ones(len(z)), z, np.tanh(z @ encoder.T+bias)))
            a, b = phi[:cut], y[:cut]
            head = np.linalg.solve(a.T @ a+ridge*np.eye(phi.shape[1]), a.T @ b)
            losses.append(float(np.mean((phi[cut:] @ head-y[cut:])**2)))
        return float(np.mean(losses))

    initial = objective(theta)
    best, best_loss = theta.copy(), initial
    moment, second = np.zeros_like(theta), np.zeros_like(theta)
    history = [dict(iteration=0, query_mse_rad2_s4=initial, best_query_mse_rad2_s4=initial)]
    for i in range(1, iterations+1):
        direction = rng.choice((-1., 1.), len(theta))
        perturbation = .025/(i**.101)
        gradient = ((objective(theta+perturbation*direction)-
                     objective(theta-perturbation*direction))/(2*perturbation))*direction
        gradient = np.clip(gradient, -5., 5.)
        moment = .9*moment+.1*gradient
        second = .999*second+.001*gradient**2
        theta -= .015*(moment/(1-.9**i))/(np.sqrt(second/(1-.999**i))+1e-8)
        theta = np.clip(theta, -2., 2.)
        loss = objective(theta)
        if loss < best_loss:
            best, best_loss = theta.copy(), loss
        history.append(dict(iteration=i, query_mse_rad2_s4=loss, best_query_mse_rad2_s4=best_loss))
    task_records = []
    for name, x, y, cut in prepared:
        digest = hashlib.sha256(x.astype('<f8').tobytes()+y.astype('<f8').tobytes()).hexdigest()
        task_records.append(dict(id=name, rows=len(x), support=[0, cut], query=[cut, len(x)], sha256=digest))
    document = dict(schema=SCHEMA, feature_names=list(FEATURE_NAMES),
        method='Paper-inspired task-level support/query representation with ridge heads; no RL or plant truth',
        input_mean=mean.tolist(), input_scale=scale.tolist(),
        encoder=best[:hidden*FEATURE_DIM].reshape(hidden, FEATURE_DIM).tolist(),
        encoder_bias=best[hidden*FEATURE_DIM:].tolist(), seed=int(seed), iterations=int(iterations),
        initial_encoder=initial_theta[:hidden*FEATURE_DIM].reshape(hidden, FEATURE_DIM).tolist(),
        initial_encoder_bias=initial_theta[hidden*FEATURE_DIM:].tolist(),
        task_split='Chronological first60% support, remaining40% query; no random row CV',
        normalizer_fit='Training-task support rows only', training_tasks=task_records,
        ridge=ridge, online_head='Causal projected RLS with same ridge; additional .02/s leak',
        initial_query_mse_rad2_s4=initial, final_query_mse_rad2_s4=best_loss, meta_history=history,
        heldout_tasks_accessed=False, production_changes=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document, indent=2, allow_nan=False)+'\n', encoding='utf-8', newline='\n')
    return document
