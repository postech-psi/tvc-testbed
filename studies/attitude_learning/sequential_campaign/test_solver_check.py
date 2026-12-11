from types import SimpleNamespace
import numpy as np
from .solver_check import SameQPReference


def test_iteration_cap_fallback_solves_the_same_bounded_convex_objective():
    learner=SameQPReference(2*np.eye(8),np.eye(8),bound=.15,relaxation=.35)
    class IterationCap:
        def update(self,**kwargs):pass
        def warm_start(self,**kwargs):pass
        def solve(self,**kwargs):
            return SimpleNamespace(x=None,info=SimpleNamespace(status='maximum iterations reached',run_time=.001))
    learner.solver=IterationCap()
    record=learner.update(np.full(8,.5),trial_id=0,completed=True,coefficients_used=np.zeros(8))
    # Unconstrained optimum 1/5.24 exceeds.15; each constrained optimum is.15.
    np.testing.assert_allclose(learner.coefficients,.35*.15,atol=1e-8)
    assert record['accepted'] and record['same_objective'] and record['same_constraints']
    assert record['original_osqp_status']=='maximum iterations reached'
    assert record is learner.history[0]
