"""Numerical invariants for the independent Linsen formulation."""
import numpy as np
import casadi as ca

from .linsen import cgl, tracking_error, LinsenController, LinsenEKF


def spec():
    # Deliberately a toy plant, not a second copy of flight calibration.
    return dict(mass=1.,gravity=9.81,inertia=np.diag([.03,.035,.006]),
        lever_arm=.1,gimbal_min=[-.12,-.12],gimbal_max=[.12,.12],
        gimbal_rate=[4.,4.],motor_min=.1,motor_max=.9,thrust_min=0.,
        thrust_max=12.5,torque_max=.04,
        thrust_coeffs=[8.,5.,5.,0.,0.,0.,0.,0.,0.,0.],
        torque_coeffs=[0.,.2,-.2,0.,0.,0.,0.,0.,0.,0.])


def state():
    return np.r_[0.,0.,.8,np.zeros(3),1.,np.zeros(6)]


def test_cgl_polynomial_derivative_and_integral():
    nodes,D,w = cgl(6)
    assert nodes[0] == 0 and nodes[-1] == 1
    for power in range(7):
        truth = np.zeros(7) if power == 0 else power*nodes**(power-1)
        np.testing.assert_allclose(D@nodes**power,truth,atol=2e-13)
        np.testing.assert_allclose(w@nodes**power,1./(power+1),atol=1e-13)
    assert np.all(w>0)


def test_quaternion_tilt_cost_and_double_cover():
    x=state();ref=state();x[6]=np.cos(.05);x[7]=np.sin(.05)
    e=np.asarray(tracking_error(ca.DM(x),ca.DM(ref))).ravel()
    assert abs(e[6]-.5*np.sin(.1))<1e-13
    x[6:10]*=-1
    np.testing.assert_allclose(np.asarray(tracking_error(ca.DM(x),ca.DM(ref))).ravel(),e)


def test_hover_feasibility_care_and_invariants():
    s=spec();c=LinsenController(s);x=state();u=np.array([0.,0.,9.81,0.])
    c.reset(x,u);actual=c.command(x,x,.02)
    assert c.diagnostics['success']
    assert c.diagnostics['constraint_violation']<2e-4
    np.testing.assert_allclose(actual,u,atol=2e-4)
    assert np.linalg.eigvalsh(c.terminal).min()>0
    assert c.last_solution.shape == (133,)


def test_observer_nominal_no_oracle_and_quaternion_sign():
    s=spec();o=LinsenEKF(s);x=state();u=np.array([0.,0.,9.81,0.])
    o.reset(x)
    for k in range(15):
        observed=x.copy()
        if k%2:observed[6:10]*=-1
        o.observe(x,observed,u,.01)
    np.testing.assert_allclose(o.parameters,[1.,1.,0.,0.,0.,0.,0.,0.],atol=1e-11)
    assert np.linalg.eigvalsh(o.P).min()>-1e-14


def test_first_control_rate_limit_and_bounded_individual_motors():
    s=spec();c=LinsenController(s);x=state();ref=x.copy()
    x[6]=np.cos(.04);x[7]=np.sin(.04)
    previous=np.array([0.,0.,9.81,0.]);c.reset(x,previous)
    actual=c.command(x,ref,.01)
    assert c.diagnostics['success']
    assert np.all(np.abs(actual[:2]-previous[:2])<=np.asarray(s['gimbal_rate'])*.01+1e-6)
    assert s['thrust_min']<=actual[2]<=s['thrust_max']+1e-6
    assert abs(actual[3])<=s['torque_max']+1e-6


def test_prefix_command_sync_preserves_observer():
    c=LinsenController(spec());x=state();c.reset(x,[0.,0.,9.81,0.])
    c.observe(x,x,[0.,0.,9.81,0.],.01)
    covariance=c.observer.P.copy();params=c.observer.parameters.copy()
    applied=np.array([.01,-.02,9.6,.002]);c.set_previous(applied)
    np.testing.assert_array_equal(c.previous,applied)
    np.testing.assert_array_equal(c.observer.P,covariance)
    np.testing.assert_array_equal(c.observer.parameters,params)
    assert c.observer.updates==1
