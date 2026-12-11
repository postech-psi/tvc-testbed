"""Meaningful equation/interface checks for the research-only port."""
import math
import numpy as np
import casadi as ca

from .common import thrust_axis
from .spannagl import (SpannaglMPC, ContinuousDiscreteOffsetFilter, body_thrust,
                       symbolic_dynamics, thrust_polytope, solve_guidance)


def specification():
    return dict(mass=1.1733, gravity=9.81, inertia=[[.03395,.000606218,0.],[.000606218,.03465,0.],[0.,0.,.00609]],
                lever_arm=.097, thrust_min=0., thrust_max=1.25*1.1733*9.81,
                gimbal_min=[-.1218,-.12], gimbal_max=[.1127,.12], motor_tau=.08)


def hover():
    state = np.zeros(13); state[2]=.8; state[6]=1.
    return state


def test_frame_and_gimbal_mapping():
    for inner, outer in [(.1,-.08),(-.11,.07),(0.,0.)]:
        actual = body_thrust([inner,outer,12.,0.])
        expected = 12.*np.array(thrust_axis(ca.DM([inner,outer]))).ravel()
        np.testing.assert_allclose(actual,expected,atol=1e-13)


def test_hover_and_physical_lateral_moment():
    spec=specification(); rhs=symbolic_dynamics(spec); force=np.array([.7,-.4,spec['mass']*spec['gravity']])
    x=np.r_[hover(),[0.,0.,spec['mass']*spec['gravity']]]
    np.testing.assert_allclose(np.array(rhs(x,x[13:],np.zeros(9))).ravel(),0.,atol=1e-13)
    x[13:]=force
    derivative=np.array(rhs(x,force,np.zeros(9))).ravel()
    np.testing.assert_allclose(np.asarray(spec['inertia'])@derivative[10:13],np.cross([0,0,-spec['lever_arm']],force),atol=1e-13)
    spec['pivot_offset']=[.003,-.002,-spec['lever_arm']]
    derivative=np.array(symbolic_dynamics(spec)(x,force,np.zeros(9))).ravel()
    np.testing.assert_allclose(np.asarray(spec['inertia'])@derivative[10:13],np.cross(spec['pivot_offset'],force),atol=1e-13)


def test_polytope_all_corners_within_ring_and_total_limits():
    spec=specification();a,b=thrust_polytope(spec)
    angles=np.minimum(-np.array(spec['gimbal_min']),np.array(spec['gimbal_max']))
    for sx in [-1,1]:
        for sy in [-1,1]:
            force=b[4]*np.array([sx*math.tan(angles[0]),sy*math.tan(angles[1]),1.])
            assert np.max(a@force-b)<1e-12
            assert np.linalg.norm(force)<=spec['thrust_max']+1e-12
            inner=math.asin(force[0]/np.linalg.norm(force))
            outer=math.atan2(-force[1],force[2])
            assert abs(inner)<=angles[0]+1e-12
            assert abs(outer)<=angles[1]+1e-12


def test_offset_filter_stationary_no_spurious_bias_or_covariance_loss():
    spec=specification(); state=hover();command=[0,0,spec['mass']*spec['gravity'],0.]
    filter=ContinuousDiscreteOffsetFilter(spec);filter.reset(state,command)
    for _ in range(100):filter.update(state,state,command,.01)
    np.testing.assert_allclose(filter.mean[16:],0.,atol=1e-10)
    assert np.linalg.eigvalsh(filter.covariance).min()>0
    assert np.isclose(np.linalg.norm(filter.mean[6:10]),1.)


def test_mpc_hover_and_sample_hold():
    spec=specification();state=hover();c=SpannaglMPC(spec,{'N':10})
    c.reset(state,[0,0,spec['mass']*spec['gravity'],0.])
    output=c.command(state,state,.01)
    assert c.diagnostics['solver_failures']==0
    np.testing.assert_allclose(output['q'],[1.,0.,0.,0.],atol=1e-6)
    assert abs(output['thrust']-spec['mass']*spec['gravity'])<.001
    changed=state.copy();changed[0]=.3
    held=c.command(changed,state,.01)
    assert c.diagnostics['total_solves']==1
    np.testing.assert_equal(held['q'],output['q'])


def test_handover_synchronization_preserves_warmed_observer():
    spec=specification();state=hover();c=SpannaglMPC(spec,{'N':10})
    c.reset(state,[0,0,spec['mass']*spec['gravity'],0.])
    c.filter.mean[16:]=np.arange(9)*.01
    old_mean=c.filter.mean.copy();old_covariance=c.filter.covariance.copy()
    state[6:10]=[math.cos(.03),math.sin(.03),0.,0.]
    applied=np.array([.02,-.01,12.,.001])
    c.synchronize(state,applied)
    np.testing.assert_equal(c.last['q'],state[6:10])
    np.testing.assert_equal(c.last['u_body'],body_thrust(applied))
    assert c.last['thrust']==12.
    np.testing.assert_equal(c.filter.mean,old_mean)
    np.testing.assert_equal(c.filter.covariance,old_covariance)
    c.set_previous([0.,0.,11.,0.])
    np.testing.assert_equal(c.last['q'],state[6:10])
    assert c.last['thrust']==11.


def test_guidance_terminal_and_euler_dynamics():
    spec=specification();result=solve_guidance(spec,[0,0,1.5],[0,0,0],[.5,0,.3])
    assert result['success'],result['status']
    assert np.linalg.norm(result['position'][-1]-[.5,0,.3])<=.02001
    assert np.linalg.norm(result['velocity'][-1])<=.02001
    step=result['duration']/29
    np.testing.assert_allclose(np.diff(result['position'],axis=0),step*result['velocity'][:-1],atol=1e-6)
    np.testing.assert_allclose(np.diff(result['velocity'],axis=0),step*(result['thrust'][:-1]/spec['mass']+[0.,0.,-spec['gravity']]),atol=1e-6)
