"""Research-only constrained finite-scenario mean-cost ILC.

This is a convex QP in eight coefficients. It is not worst-case tube learning,
a nonlinear stability proof, or an actuator-state constraint certificate.
Only fully completed past measured-error trials may update the learner.
"""
from __future__ import annotations

import numpy as np
import osqp
from scipy import sparse

from studies.attitude_learning.adaptive_setups.ilc import unstack_axes


class ConstrainedILC:
    def __init__(self, sensitivities, basis, *, lambda_, beta, eta=.35,
                 max_offset_deg=2., initial_coefficients=None,
                 command_models=(), command_limits=None):
        self.models = np.asarray(sensitivities, dtype=float).copy()
        if self.models.ndim == 2:
            self.models = self.models[None, ...]
        self.basis = np.asarray(basis, dtype=float).copy()
        if (self.models.ndim != 3 or self.basis.ndim != 2
                or self.models.shape[1:] != self.basis.shape
                or self.basis.shape[1] != 8 or self.basis.shape[0] % 2
                or not np.isfinite(self.models).all() or not np.isfinite(self.basis).all()):
            raise ValueError('Expected finite scenario matrices (M,2N,8) and basis (2N,8)')
        if not np.isfinite([lambda_, beta, eta, max_offset_deg]).all() or min(lambda_, beta) < 0 or lambda_+beta <= 0 or not 0 < eta <= 1 or max_offset_deg <= 0:
            raise ValueError('Invalid regularization, relaxation or reference bound')
        self.lambda_, self.beta, self.eta = float(lambda_), float(beta), float(eta)
        self._coefficients = np.zeros(8) if initial_coefficients is None else np.asarray(initial_coefficients, dtype=float).copy()
        if self._coefficients.shape != (8,) or not np.isfinite(self._coefficients).all():
            raise ValueError('Invalid initial coefficients')
        bound = np.radians(max_offset_deg)
        rows = [self.basis]; lower = [np.full(len(self.basis), -bound)]; upper = [np.full(len(self.basis), bound)]
        for zero, sensitivity in command_models:
            zero, sensitivity = np.asarray(zero), np.asarray(sensitivity)
            if zero.shape != (len(self.basis),) or sensitivity.shape != self.basis.shape or command_limits is None:
                raise ValueError('Command-model dimensions or limits missing')
            lo, hi = map(np.asarray, command_limits)
            if lo.shape != zero.shape or hi.shape != zero.shape or not np.all(lo < hi):
                raise ValueError('Command limits must be full axis-major vectors')
            if not all(np.isfinite(x).all() for x in (zero, sensitivity, lo, hi)):
                raise ValueError('Command model must be finite')
            rows.append(sensitivity); lower.append(lo-zero); upper.append(hi-zero)
        self.A = np.vstack(rows); self.lower = np.concatenate(lower); self.upper = np.concatenate(upper)
        if self.violation(self._coefficients) > 1e-9:
            raise ValueError('Initial coefficients must already be feasible')
        self.normal = np.mean([s.T@s for s in self.models], axis=0) + (lambda_+beta)*np.eye(8)
        self._solver = osqp.OSQP()
        self._solver.setup(P=sparse.csc_matrix(np.triu(2*self.normal)), q=np.zeros(8),
            A=sparse.csc_matrix(self.A), l=self.lower, u=self.upper, verbose=False,
            eps_abs=1e-8, eps_rel=1e-8, max_iter=10000, polishing=True,
            adaptive_rho_interval=25)
        self._last_trial_id = -1; self._frozen = False; self.history = []

    @property
    def coefficients(self):
        return self._coefficients.copy()

    def offsets(self):
        return unstack_axes(self.basis@self._coefficients)

    def violation(self, coefficients):
        value = self.A@coefficients
        return float(max(np.max(self.lower-value), np.max(value-self.upper), 0.))

    def objective(self, error, coefficients, before):
        delta = coefficients-before
        return float(np.mean([np.sum((error-s@delta)**2) for s in self.models])
                     + self.lambda_*np.sum(coefficients**2)+self.beta*np.sum(delta**2))

    def update(self, error, *, trial_id, completed, coefficients_used=None):
        if self._frozen:
            raise RuntimeError('Query weights are frozen')
        if completed is not True or isinstance(trial_id, bool) or not isinstance(trial_id, (int,np.integer)) or trial_id <= self._last_trial_id:
            raise ValueError('Only strictly ordered complete past trials can update')
        e = np.asarray(error, dtype=float)
        if e.shape != (len(self.basis),) or not np.isfinite(e).all():
            raise ValueError('Full finite error vector required')
        if coefficients_used is not None and not np.array_equal(coefficients_used,self._coefficients):
            raise ValueError('Stale error/weight correspondence')
        before = self._coefficients.copy()
        # J = mean ||e-S_j(w-before)||² + lambda||w||² + beta||w-before||².
        rhs = np.mean([s.T@(e+s@before) for s in self.models],axis=0)+self.beta*before
        self._solver.update(q=-2*rhs)
        self._solver.warm_start(x=before)
        result = self._solver.solve(raise_error=False)
        candidate = result.x
        accepted = (result.info.status in ('solved','solved inaccurate') and candidate is not None
                    and np.isfinite(candidate).all() and self.violation(candidate) <= 2e-7)
        optimum = candidate.copy() if accepted else before.copy()
        after = before+self.eta*(optimum-before)
        self._coefficients = after; self._last_trial_id = int(trial_id)
        record = dict(trial_id=int(trial_id), solver_status=result.info.status, accepted=bool(accepted),
            coefficients_before=before.tolist(), qp_coefficients=optimum.tolist(), coefficients_after=after.tolist(),
            objective_before=self.objective(e,before,before), objective_qp=self.objective(e,optimum,before),
            objective_applied=self.objective(e,after,before), constraint_violation=self.violation(after),
            scenario_count=len(self.models), solve_time_ms=float(result.info.run_time*1000))
        self.history.append(record)
        return record

    def freeze(self):
        self._frozen = True
        return self.coefficients
