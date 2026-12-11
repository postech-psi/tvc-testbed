"""Post-hoc same-QP backend correction; preserve original D results.

No objective, regularization, constraint, learning gain, support/query split or
plant setting is changed. A failed OSQP iterate is re-solved with Clarabel.
The new outputs remain a post-hoc numerical diagnostic, not a blind new test.
"""
import json
import numpy as np
import cvxpy as cp
from . import engine as e
from . import learning_guidance as lg
from .orchestrate import lock,archive_lock
from .stages import check_sources


class SameQPReference(lg.AccelerationILC):
    def update(self,error,*,trial_id,completed,coefficients_used):
        record=super().update(error,trial_id=trial_id,completed=completed,coefficients_used=coefficients_used)
        if record['accepted']:return record
        before=np.asarray(coefficients_used,float)
        rhs=self.S.T@(np.asarray(error,float)+self.S@before)+self.beta*before
        w=cp.Variable(8)
        problem=cp.Problem(cp.Minimize(cp.quad_form(w,cp.psd_wrap(self.normal))-2*rhs@w),
                           [self.B@w<=self.bound,self.B@w>=-self.bound])
        problem.solve(solver='CLARABEL',tol_gap_abs=1e-9,tol_feas=1e-9,tol_gap_rel=1e-9,max_iter=200)
        candidate=w.value
        violation=np.inf if candidate is None else float(max(np.abs(self.B@candidate).max()-self.bound,0.))
        accepted=bool(problem.status in ['optimal','optimal_inaccurate'] and candidate is not None and np.isfinite(candidate).all() and violation<=2e-7)
        if accepted:self._coefficients=before+self.relaxation*(candidate-before)
        record.update(original_osqp_status=record['status'],status='clarabel_'+problem.status,accepted=accepted,
            coefficients_after=self.coefficients.tolist(),constraint_violation=violation if np.isfinite(violation) else None,
            reference_backend='CLARABEL',same_objective=True,same_constraints=True)
        return record


def main():
    if not (e.OUT/'E/stage_completed.json').exists():raise RuntimeError('Complete primary A-E sequence first')
    phase='D_bounded_solver_check'
    hashes=lock('D');hashes[__file__.replace(str(e.ROOT)+'\\','').replace('\\','/')]=e.sha(__file__)
    archive_lock(phase,hashes)
    e.dump(e.OUT/phase/'declaration.json',dict(status='Post-hoc numerical same-QP correction after completed A-E',
        reason='Original D12updates included5 OSQP iteration caps; every QP has feasiblezero coefficients',
        changed='Backend fallback only; exactsameobjective/constraints/regularization/support/query, no query-derived selection',
        original_D_metrics_sha256=e.sha(e.OUT/'D/metrics.csv')))
    gains=json.loads((e.OUT/'A/selection.json').read_text())['method']['gains']
    lg.stage_d(e.run,e.LIMITS[0],gains,e.MODELS,e.OUT/phase,learner_type=SameQPReference)
    check_sources(hashes)
    e.dump(e.OUT/phase/'stage_completed.json',dict(source_guard=True,posthoc=True))


if __name__=='__main__':main()
