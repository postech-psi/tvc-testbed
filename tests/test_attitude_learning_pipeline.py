"""Research-specific split and censoring checks, not flight qualification."""
import copy

import numpy as np
import pandas as pd

from studies.attitude_learning.benchmark import tasks,score,TaskWrench,reference


def test_whole_task_training_holdout_split():
    train,test=tasks()
    assert len(train)==18 and len(test)==26
    assert not ({x['id'] for x in train} & {x['id'] for x in test})
    assert len({x['id'] for x in train+test})==44
    assert all(x['split']=='training' for x in train)
    assert all(x['split'] in ('heldout','stress') for x in test)
    assert not any(x['servo_delay_s']==.05 for x in train)
    assert any(x['servo_delay_s']==.05 for x in test)


def test_short_failure_cannot_win_by_having_little_integral():
    task=tasks()[1][0]
    def trace(end,stop):
        t=np.arange(0,end+.001,.01)
        df=pd.DataFrame(dict(t_s=t,error_deg=np.ones(len(t)),tilt_deg=np.ones(len(t)),
            wx_dps=np.zeros(len(t)),wy_dps=np.zeros(len(t)),sat_gimbal=np.zeros(len(t))))
        df.attrs.update(method='baseline',stop_reason=stop,controller_update_p50_ms=0.,controller_update_p99_ms=0.)
        return df
    good=score(trace(10.,'window_end'),task)
    failed=score(trace(3.2,'tilt45_domain'),task)
    assert good['penalized_mean_error_deg']<2.
    assert failed['penalized_mean_error_deg']>40.
    assert failed['failure']
    before_push=score(trace(2.,'tilt45_domain'),task)
    assert before_push['penalized_mean_error_deg']==45.


def test_task_reference_and_disturbance_are_repeatable_and_not_method_dependent():
    task=tasks()[1][0];clone=copy.deepcopy(task)
    for t in (0.,2.99,3.05,3.2,6.,9.):
        assert np.array_equal(reference(t,task),reference(t,clone))
        assert TaskWrench(task).wrench(t)==TaskWrench(clone).wrench(t)
    assert TaskWrench(task).wrench(3.05)!=TaskWrench(task).wrench(2.99)


def test_native_sample_tail_is_not_a_failed_recovery():
    from studies.attitude_learning.measured import penalized_error
    df=pd.DataFrame({'arm_s':[88.,89.,90.994], 'target_pointing_error_deg':[1.,1.,1.]})
    assert abs(penalized_error(df,3.,'window_end')-1.)<1e-12
    assert penalized_error(df,3.,'tilt45_domain')>1.
