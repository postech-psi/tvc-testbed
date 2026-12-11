import copy
import numpy as np
import pytest
from . import engine as e
from .vertical_ff import AltitudeFeedforward
from .tasks import smooth_transfer,reference


def controller():
    ctx=e.archive.static_context()
    return e.TvcController(ctx['p'],e.base.load_gains('fast_plus',e.base.RUN/'settings/gains.yaml')).altitude


def test_zero_feedforward_exactly_preserves_archived_altitude_pid():
    ordinary=controller();wrapped=AltitudeFeedforward(copy.deepcopy(ordinary),lambda t:0.)
    for k in range(200):
        values=dict(z=.8+.05*np.sin(k*.03),vz=.02*np.cos(k*.03),q=(1.,0.,0.,0.),
            delta=(.02,-.03),z_des=.9,dt=.01,thrust_min=9.,thrust_max=14.)
        assert wrapped.update(**values)==pytest.approx(ordinary.update(**values),abs=1e-12)
        assert vars(wrapped.pid_vz)==vars(ordinary.pid_vz)
        assert wrapped.thrust_saturated==ordinary.thrust_saturated


def test_feedforward_is_added_once_before_the_same_slew_bounds():
    c=controller();m=c.p.m;g=c.p.g
    wrapper=AltitudeFeedforward(c,lambda t:.3)
    actual=wrapper.update(1.,0.,(1.,0.,0.,0.),(0.,0.),1.,.01,thrust_min=0.,thrust_max=20.)
    assert actual==pytest.approx(m*(g+.3))
    c=controller();wrapper=AltitudeFeedforward(c,lambda t:-2.)
    actual=wrapper.update(1.,0.,(1.,0.,0.,0.),(0.,0.),1.,.01,thrust_min=11.4,thrust_max=11.6)
    assert 11.4<=actual<=11.6


def test_closed_vertical_descent_retains_feedback_authority_with_feedforward():
    c=controller();path=smooth_transfer([0,0,2.],[0,0,.2],move_s=8.)
    wrapper=AltitudeFeedforward(c,lambda t:reference(path,t)['acceleration'][2])
    z=2.;v=0.;last=c.p.m*c.p.g;minimum=z
    for t in np.arange(0,12.,.01):
        target=reference(path,t)['position'][2]
        T=wrapper.update(z,v,(1.,0.,0.,0.),(0.,0.),target,.01,vz_limits=(-.2,.25),
            thrust_min=last-.08,thrust_max=min(1.5*c.p.m*c.p.g,last+.08))
        v+=.01*(T/c.p.m-c.p.g);z+=.01*v;last=T;minimum=min(minimum,z)
    assert minimum>.1
    assert abs(z-.2)<.1


