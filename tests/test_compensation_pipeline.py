"""Scientific comparison checks for the retrospective compensation follow-up."""
import numpy as np
import pandas as pd

from studies.attitude_learning.compensation_review import (
    flatten_diagnostic, event_summary, first_command_delta, jobs, METHODS, MODEL_NAMES)


def test_same_measured_origins_and_eight_method_factorial():
    assert len(jobs())==9
    assert len(METHODS)==8
    assert len(MODEL_NAMES)==3
    assert len(jobs())*len(METHODS)*len(MODEL_NAMES)==216
    assert {j['run'] for j in jobs()}=={'U135','U139'}
    assert {j['group'] for j in jobs()}=={'primary','early_sensitivity','stress'}


def test_correlated_origins_do_not_overweight_one_physical_push():
    rows=[]
    for event,origins,error in [('push_a',[1.,2.],10.),('push_b',[3.],2.)]:
        for origin in origins:
            rows.append(dict(version='corrected',group='early',run='U139',event=event,
                origin=origin,model='baseline',method='baseline',stop_reason='window_end',
                penalized_mean_error_deg=error,saturation_fraction=0.))
    summary=event_summary(pd.DataFrame(rows))
    assert summary.penalized_error_deg.iloc[0]==6.
    assert summary.events.iloc[0]==2


def test_jump_is_same_state_vector_difference_not_the_last_recorded_command():
    baseline=pd.DataFrame(dict(gimbal_inner_deg=[1.,2.],gimbal_outer_deg=[2.,4.]))
    corrected=baseline.copy()
    assert first_command_delta(corrected,baseline)==0.
    corrected.loc[0,['gimbal_inner_deg','gimbal_outer_deg']]=[4.,6.]
    assert first_command_delta(corrected,baseline)==5.


def test_diagnostics_keep_vectors_but_not_arbitrary_state_objects():
    row=flatten_diagnostic(dict(active=True,bias=np.array([1.,-2.]),
                                unrelated={'state':'hidden'},label='ignored'))
    assert row=={'diag_active':True,'diag_bias_0':1.,'diag_bias_1':-2.}
