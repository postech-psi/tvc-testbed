"""Small norm-optimal, prior-trial-only attitude reference learner.

Independent NumPy implementation of the lifted quadratic ILC principle; see
Schoellig, Mueller & D'Andrea (2012), DOI 10.1007/s10514-012-9283-2.
This is NOT their full iteration-domain Kalman filter/constrained optimizer.
The plant, PID/ESO feedback and nominal feedforward remain the caller's job.

Units: errors/reference offsets and coefficients are radians. S maps a
coefficient increment to an output increment, so e_next = e - S @ delta_w
for error e = desired - output. Time/axis ordering is axis-major throughout.
"""
from __future__ import annotations

import numpy as np


def stack_axes(values):
    """(N,2) -> (2N,), axis 0 samples followed by axis 1 samples."""
    value = np.asarray(values, dtype=float)
    if value.ndim != 2 or value.shape[1] != 2 or not np.isfinite(value).all():
        raise ValueError('Expected finite (N, 2) lateral-axis samples')
    return value.T.reshape(-1).copy()


def unstack_axes(values):
    """(2N,) -> (N,2), inverse of stack_axes."""
    value = np.asarray(values, dtype=float)
    if value.ndim != 1 or len(value) % 2 or not np.isfinite(value).all():
        raise ValueError('Expected a finite even-length axis-major vector')
    return value.reshape(2, -1).T.copy()


def make_basis(times):
    """Return (2N,8), two enveloped sine/cosine harmonics per axis.

    The maneuver time grid includes both endpoints. Every column has zero
    trapezoidal time mean, zero endpoints and zero continuous endpoint slope.
    Unit max amplitude per column makes coefficients interpretable in radians.
    Warmup/tail zeros are appended by the caller, not learned here.
    """
    t = np.asarray(times, dtype=float)
    if t.ndim != 1 or len(t) < 9 or not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError('At least nine finite, strictly increasing times required')
    s = (t - t[0]) / (t[-1] - t[0])
    envelope = np.sin(np.pi * s)**2
    envelope[[0, -1]] = 0.
    weights = np.empty(len(t))
    weights[0], weights[-1] = (t[1] - t[0]) / 2, (t[-1] - t[-2]) / 2
    weights[1:-1] = (t[2:] - t[:-2]) / 2
    columns = []
    for harmonic in (1, 2):
        for wave in (np.sin, np.cos):
            column = envelope * wave(2 * np.pi * harmonic * s)
            column -= envelope * (weights @ column) / (weights @ envelope)
            column /= np.max(np.abs(column))
            columns.append(column)
    one_axis = np.column_stack(columns)
    if np.linalg.matrix_rank(one_axis) != 4:
        raise ValueError('Time grid does not resolve the four independent basis columns')
    basis = np.zeros((2 * len(t), 8))
    basis[:len(t), :4] = one_axis
    basis[len(t):, 4:] = one_axis
    return basis


def regularization_scale(sensitivity):
    """mean diag(S.T @ S), for caller-selected dimensionless lambda/beta.

    The learner accepts absolute weights. Example: scale=regularization_scale(S);
    lambda_=lambda_ratio*scale; beta=beta_ratio*scale. This preserves the same
    gain prior when sample count or output units rescale the data objective.
    A zero sensitivity cannot support learning and is rejected.
    """
    s = np.asarray(sensitivity, dtype=float)
    if s.ndim != 2 or not s.size or not np.isfinite(s).all():
        raise ValueError('Expected a nonempty finite sensitivity matrix')
    scale = float(np.sum(s * s) / s.shape[1])
    if scale <= np.finfo(float).tiny:
        raise ValueError('Zero sensitivity cannot identify a learning update')
    return scale


def project_coefficients(coefficients, basis, max_offset_deg=2.):
    """Radial projection preserving smoothness/zero DC; not a constrained QP.

    Both nominal-model feedforward and learned reference corrections must use
    this same projection. The bound is per-axis over the supplied time grid.
    It is not a continuous-time certificate between samples.
    """
    w, b = np.asarray(coefficients, dtype=float), np.asarray(basis, dtype=float)
    if w.ndim != 1 or b.ndim != 2 or b.shape[1] != len(w):
        raise ValueError('Coefficient/basis dimensions do not agree')
    if not np.isfinite(w).all() or not np.isfinite(b).all() or not np.isfinite(max_offset_deg) or max_offset_deg <= 0:
        raise ValueError('Finite coefficients/basis and a positive finite bound required')
    peak = float(np.max(np.abs(b @ w)))
    ratio = min(1., np.radians(max_offset_deg) / peak) if peak else 1.
    return w.copy() * ratio


class NormOptimalILC:
    """One low-dimensional update after each fully completed prior trial.

    Minimize ||e-S dw||² + lambda_||w+dw||² + beta||dw||²,
    then relax by eta and apply the shared radial amplitude projection.
    lambda_/beta are absolute quadratic weights, not silently normalized.
    No current/future sample update exists. completed=True is required evidence
    from the runner, with strictly increasing trial IDs and full error vectors.
    """

    def __init__(self, sensitivity, basis, *, lambda_, beta, eta=.6,
                 max_offset_deg=2., initial_coefficients=None):
        self.S = np.array(sensitivity, dtype=float, copy=True)
        self.basis = np.array(basis, dtype=float, copy=True)
        if (self.S.ndim != 2 or self.basis.ndim != 2 or self.S.shape != self.basis.shape
                or self.S.shape[1] != 8 or self.S.shape[0] % 2
                or not np.isfinite(self.S).all() or not np.isfinite(self.basis).all()):
            raise ValueError('Sensitivity and basis must be finite equal-shape (2N,8) arrays')
        regularization_scale(self.S)
        if (not np.isfinite([lambda_, beta, eta, max_offset_deg]).all()
                or lambda_ < 0 or beta < 0 or lambda_ + beta <= 0
                or not 0 < eta <= 1 or max_offset_deg <= 0):
            raise ValueError('Nonnegative regularization, positive sum/bound and 0 < eta <= 1 required')
        self.lambda_, self.beta, self.eta = float(lambda_), float(beta), float(eta)
        self.max_offset_deg = float(max_offset_deg)
        initial = np.zeros(8) if initial_coefficients is None else initial_coefficients
        self._coefficients = project_coefficients(initial, self.basis, self.max_offset_deg)
        self._normal = self.S.T @ self.S + (self.lambda_ + self.beta) * np.eye(8)
        self._last_trial_id = -1
        self._frozen = False
        self.history = []
        self.S.setflags(write=False)
        self.basis.setflags(write=False)

    @property
    def coefficients(self):
        return self._coefficients.copy()

    @property
    def frozen(self):
        return self._frozen

    def offsets(self):
        """Fixed (N,2) reference offsets for the next entire trial."""
        return unstack_axes(self.basis @ self._coefficients)

    def update(self, error, *, trial_id, completed, coefficients_used=None):
        """Consume only a completed trial generated with the current weights.

        Optional coefficients_used catches stale/wrong-trial records. No
        modification occurs on a rejected update. Freeze before final scoring.
        """
        if self._frozen:
            raise RuntimeError('Evaluation coefficients are frozen')
        if completed is not True:
            raise ValueError('Only a fully completed prior trial may update ILC')
        if isinstance(trial_id, bool) or not isinstance(trial_id, (int, np.integer)) or trial_id <= self._last_trial_id:
            raise ValueError('Completed trial IDs must be nonnegative and strictly increasing')
        e = np.asarray(error, dtype=float)
        if e.shape != (self.S.shape[0],) or not np.isfinite(e).all():
            raise ValueError('Full finite axis-major trial error required')
        if coefficients_used is not None:
            used = np.asarray(coefficients_used, dtype=float)
            if used.shape != (8,) or not np.array_equal(used, self._coefficients):
                raise ValueError('Error must come from the supplied current coefficient trial')
        before = self._coefficients.copy()
        delta = np.linalg.solve(self._normal, self.S.T @ e - self.lambda_ * before)
        candidate = before + self.eta * delta
        after = project_coefficients(candidate, self.basis, self.max_offset_deg)
        applied_delta = after - before
        predicted = e - self.S @ applied_delta
        record = dict(trial_id=int(trial_id), coefficients_before=before.tolist(),
                      coefficients_after=after.tolist(), unconstrained_delta=delta.tolist(),
                      applied_delta=applied_delta.tolist(), projected=bool(np.any(after != candidate)),
                      observed_error_rms_rad=float(np.sqrt(np.mean(e**2))),
                      predicted_error_rms_rad=float(np.sqrt(np.mean(predicted**2))),
                      objective_before=float(e @ e + self.lambda_ * (before @ before)),
                      objective_after=float(predicted @ predicted + self.lambda_ * (after @ after)
                                            + self.beta * (applied_delta @ applied_delta)))
        self._coefficients = after
        self._last_trial_id = int(trial_id)
        self.history.append(record)
        return dict(record)

    def freeze(self):
        """Permanently prohibit learning; return copied final coefficients."""
        self._frozen = True
        return self.coefficients
