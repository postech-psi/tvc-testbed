"""Independent physical parity checks for the new predictor extension."""
import copy
import numpy as np
import casadi as ca
import pytest

from studies.attitude_learning.paper_reproduction.bootstrap import static_context,base
from studies.attitude_learning.paper_reproduction.common import make_spec,motor_map
from .predictive import voltage_motor_map,physical_step,delayed_transition,CommandObserver,ActuatorAwareNMPC


@pytest.fixture(scope='module')
def spec():
    result=make_spec(static_context());result.update(voltage=10.3,motor_max=1.,
        servo_natural_hz=[12.3,10.3],servo_damping=[.13,.40],reaction_inertia=[.00070,.00071])
    return result


def test_symbolic_voltage_grid_matches_existing_correction_in_expanded_domain(spec):
    u=ca.SX.sym('u',2);f=ca.Function('test_voltage',[u],[ca.vertcat(*voltage_motor_map(u[0],u[1],spec))])
    rng=np.random.default_rng(41)
    points=np.r_[rng.uniform(.5,1.,(20,2)),[[.9,.9],[1.,1.],[.75,.8]]]
    for a,b in points:
        mapped,tau=np.asarray(motor_map(a,b,spec)).ravel()
        expected=base.VOLTAGE.thrust(mapped,1000+1000*a,1000+1000*b,spec['voltage'],anchor='grid')
        actual=np.asarray(f([a,b])).ravel()
        np.testing.assert_allclose(actual,[expected,tau],atol=2e-12)


def test_small_step_matches_archived_actuator_then_body_order(spec):
    ctx=static_context();p=copy.deepcopy(ctx['p']);p.gimbal_deadtime_s=0.
    chain=base.make_chain(p,ctx['vehicle'])
    chain.gimbal.delta=np.array([.02,-.03]);chain.gimbal.rate=np.array([.01,-.02])
    chain.motor.T=10.5;chain.motor.tau_p=.004
    x=np.r_[.1,-.1,.8,.1,-.05,.03,.99,.02,-.04,.02,.3,-.2,.1]
    x[6:10]/=np.linalg.norm(x[6:10])
    z=np.r_[x,chain.gimbal.delta,chain.gimbal.rate,chain.motor.T,chain.motor.tau_p]
    ring=np.array([.08,-.06]);motors=[.82,.79];h=.002;bias=np.array([.1,-.2,.03,.001,-.002,.003])
    mapped,tau=np.asarray(motor_map(*motors,spec)).ravel()
    delivered=base.VOLTAGE.thrust(mapped,1820,1790,spec['voltage'],anchor='grid')
    delta,thrust,torque=chain.update(ring,delivered,tau,h)
    env=base.ConstantWrench(bias[:3],bias[3:])
    expected=base.rk4_step(base.dynamics,0.,x,h,thrust,delta,p,torque,env,chain.gimbal.accel)
    expected[6:10]=base.quat_normalize(expected[6:10])
    actual=np.asarray(physical_step(spec)(z,ring,motors,bias,h)).ravel()
    np.testing.assert_allclose(actual,np.r_[expected,delta,chain.gimbal.rate,thrust,torque],atol=1e-12)


def test_predicted_ring_cannot_exceed_rate_or_angle_stop(spec):
    step=physical_step(spec);x=np.r_[np.zeros(2),.8,np.zeros(3),1.,np.zeros(6)]
    z=np.r_[x,[spec['gimbal_max'][0]-.001,0.],[6.,0.],11.,0.]
    actual=np.asarray(step(z,spec['gimbal_max'],[.8,.8],np.zeros(6),.002)).ravel()
    assert np.all(actual[13:15]<=np.array(spec['gimbal_max'])+1e-14)
    assert np.all(actual[13:15]>=np.array(spec['gimbal_min'])-1e-14)
    assert np.all(np.abs(actual[15:17])<=np.array(spec['gimbal_rate'])+1e-14)


def test_delayed_prediction_has_separate_ring_and_motor_delay(spec):
    dt=.02;transition,count=delayed_transition(spec,dt)
    x=np.r_[np.zeros(2),.8,np.zeros(3),1.,np.zeros(6)]
    motors=np.array([.76,.76]);delivered=np.asarray(voltage_motor_map(*motors,spec)).ravel()
    z=np.r_[x,np.zeros(4),delivered]
    previous=np.r_[0.,0.,motors];past=np.tile(previous[:,None],(1,count))
    new=np.array([.05,-.04,.85,.85])
    first=np.asarray(transition(z,new,past,np.zeros(6))).ravel()
    np.testing.assert_allclose(first[13:17],0.,atol=1e-13)
    assert first[17]>z[17]
    history=np.column_stack([new,past[:,:-1]])
    second=np.asarray(transition(first,new,history,np.zeros(6))).ravel()
    np.testing.assert_allclose(second[13:17],0.,atol=1e-13)
    history=np.column_stack([new,history[:,:-1]])
    third=np.asarray(transition(second,new,history,np.zeros(6))).ravel()
    assert third[13]>0. and third[14]<0.


def test_command_observer_keeps_private_latent_state_and_has_no_oracle_wrench(spec):
    observer=CommandObserver(spec,{'wrench_observer':False})
    x=np.r_[np.zeros(2),.8,np.zeros(3),1.,np.zeros(6)];u=np.array([.01,-.02,12.,0.])
    observer.reset(x,u)
    before=observer.state.copy();supplied=x.copy();supplied[0]+=.001
    observer.update(x,supplied,u,.01)
    assert observer.updates==1 and observer.time==pytest.approx(.01)
    np.testing.assert_allclose(observer.state[:13],supplied)
    np.testing.assert_allclose(observer.bias,0.)
    assert not np.shares_memory(observer.state,supplied)
    assert np.isfinite(observer.state).all()


def test_rti_first_update_is_feasible_cost_decreasing_and_respects_actual_interval(spec):
    controller=ActuatorAwareNMPC(spec,{'solver':'rti'})
    x=np.r_[np.zeros(2),.8,np.zeros(3),1.,np.zeros(6)];u=np.array([0.,0.,11.51,0.])
    controller.reset(x,u)
    command=controller.command(x,x,.01)
    diagnostic=controller.diagnostics
    assert diagnostic['accepted_feasible_iterate']
    assert diagnostic['failures']==0
    assert diagnostic['objective_after']<=diagnostic['objective_before']+1e-5
    assert diagnostic['constraint_violation']<5e-4
    assert np.all(np.abs(command[:2]-u[:2])<=np.asarray(spec['gimbal_rate'])*.01+1e-5)
    assert spec['thrust_min']-1e-4<=command[2]<=spec['thrust_max']+1e-4
    assert abs(command[3])<=spec['torque_max']+1e-4
    # Before the next40ms solve, the same applied command is held.
    controller.set_previous(command)
    np.testing.assert_array_equal(controller.command(x,x,.01),command)
    assert controller.solves==1


def test_rti_condensed_rollout_sensitivities_match_finite_difference(spec):
    controller=ActuatorAwareNMPC(spec,{'solver':'rti','N':3})
    x=np.r_[np.zeros(2),.8,np.zeros(3),1.,np.zeros(6)];u=np.array([.01,-.015,11.51,0.])
    controller.reset(x,u);state=controller.observer.state.copy()
    last=np.r_[u[:2],controller.observer.motor_command(u)]
    controls=np.tile(last[:,None],(1,controller.moves))
    past=np.tile(last[:,None],(1,controller.queue_count));bias=np.zeros(6)
    z,sens,residual,jac=controller._rti_rollout(state,controls,past,bias,x,last,derivatives=True)
    epsilon=1e-6
    for index in [0,2,5,10]:
        delta=np.zeros(4*controller.moves);delta[index]=epsilon
        plus=controls+delta.reshape(4,controller.moves,order='F')
        minus=controls-delta.reshape(4,controller.moves,order='F')
        zp,_,rp,_=controller._rti_rollout(state,plus,past,bias,x,last,derivatives=False)
        zm,_,rm,_=controller._rti_rollout(state,minus,past,bias,x,last,derivatives=False)
        np.testing.assert_allclose(sens[:,:,index],(zp-zm)/(2*epsilon),atol=2e-6,rtol=2e-5)
        np.testing.assert_allclose(jac[:,index],(rp-rm)/(2*epsilon),atol=2e-6,rtol=2e-5)
