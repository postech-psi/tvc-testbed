"""Causal research wrappers, genuine task splits, and unchanged flown control."""
import copy
from dataclasses import replace
import json
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/tvc_control'))
sys.path.insert(0, str(ROOT))
from tvc_control.config import load_gains, load_vehicle_params
from tvc_control.control.allocation import Allocation
from tvc_control.control.experimental import ExperimentalAttitudeController
from tvc_control.control.mathx import euler_to_quat
from tvc_control.physics.rigidbody import dynamics
from studies.attitude_learning.controllers import CausalObserver, make_controller
from studies.attitude_learning.learning import (
    FEATURE_DIM, LearnedRepresentation, OnlineHead, train_representation,
)


@pytest.fixture
def attitude():
    return ExperimentalAttitudeController(load_vehicle_params(), load_gains(), integral_limit_rad_s2=3.)


def sample(k):
    q = euler_to_quat(.03*np.sin(.11*k), -.02*np.cos(.08*k), .01*k)
    omega = (.04*np.cos(.11*k), .02*np.sin(.08*k), .01)
    return q, omega


def warm(attitude, n=20):
    for k in range(n):
        q, omega = sample(k)
        attitude.update(q, omega, .02, -.01, 12., .01, roll_hold=False)


def test_baseline_observer_is_bit_identical_and_preserves_existing_memory(attitude):
    warm(attitude)
    reference = copy.deepcopy(attitude)
    wrapper = make_controller(attitude, 'baseline')
    initial = copy.deepcopy(vars(attitude.pid_pitch_rate))
    for k in range(20, 80):
        q, omega = sample(k)
        wrapper.set_context(thrust=12., voltage=10.7, dt=.01)
        expected = reference.update(q, omega, .02, -.01, 12., .01, roll_hold=False)
        actual = wrapper.update(q, omega, .02, -.01, 12., .01, roll_hold=False)
        assert actual == expected
        assert vars(wrapper.last_alloc) == vars(reference.last_alloc)
        assert vars(wrapper.pid_pitch_rate) == vars(reference.pid_pitch_rate)
        assert vars(wrapper.lowpass_x) == vars(reference.lowpass_x)
    assert vars(attitude.pid_pitch_rate) == initial
    assert wrapper.diagnostics['label_valid']
    assert wrapper.diagnostics['feature_vector'].shape == (12,)
    assert wrapper.diagnostics['residual_label'].shape == (2,)
    assert wrapper.head.updates == 0


def test_observer_warming_does_not_replay_or_reset_pid_history(attitude):
    warm(attitude)
    wrapper = make_controller(attitude, 'adaptive_physical')
    before_pid = copy.deepcopy(vars(wrapper.pid_pitch_rate))
    before_filter = copy.deepcopy(vars(wrapper.lowpass_y))
    command = copy.deepcopy(attitude.last_alloc)
    for k in range(100):
        q, omega = sample(k)
        wrapper.set_context(thrust=12., voltage=10.7)
        wrapper.observe(q, omega, .01, previous_allocation=command)
    wrapper.set_previous_allocation(command)
    assert vars(wrapper.pid_pitch_rate) == before_pid
    assert vars(wrapper.lowpass_y) == before_filter
    assert wrapper.observer.time == pytest.approx(.99)
    assert wrapper.head.updates > 0


def test_derivative_and_nominal_filter_are_matched_and_label_uses_past_features(attitude):
    p = replace(attitude.p, surface=None, dx=0., dy=0., Ixy=0., Ixz=0., Iyz=0.)
    observer = CausalObserver(p, transport_delay_s=0., cutoff_hz=5.)
    alloc = Allocation(T_cmd=12.)
    first = observer.observe((1.,0.,0.,0.), (0.,0.,0.), .01, alloc, thrust=12.)
    assert not first['label_valid']
    second = observer.observe((1.,0.,0.,0.), (.02,0.,0.), .01, alloc, thrust=13.)
    alpha = -np.expm1(-2*np.pi*5*.01)
    assert second['measured_acceleration_filtered'][0] == pytest.approx(2*alpha)
    np.testing.assert_array_equal(second['feature_vector'], first['current_features'])
    assert second['current_features'][9] != second['feature_vector'][9]
    np.testing.assert_allclose(second['residual_label'],
        (second['measured_acceleration_filtered']-second['nominal_acceleration_filtered'])[:2])


def test_nominal_torque_axes_and_full_inertia_match_existing_rigidbody(attitude):
    observer = CausalObserver(attitude.p)
    observer.chain.motor.T = 12.
    observer.chain.motor.tau_p = .011
    observer.chain.gimbal.delta[:] = (.03, -.04)
    observer.chain.gimbal.accel[:] = (.6, -.3)
    omega = np.array((.2, -.3, .1))
    state = np.r_[np.zeros(6), 1., 0., 0., 0., omega]
    expected = dynamics(0., state, 12., (.03,-.04), attitude.p, .011,
                        delta_accel=(.6,-.3))[10:13]
    np.testing.assert_allclose(observer.nominal_acceleration(omega), expected, atol=1e-12, rtol=0.)


def test_observer_clips_motor_command_and_recomputes_both_force_and_torque(attitude):
    observer = CausalObserver(attitude.p, motor_limit=.9)
    allocation = Allocation(delta_cmd=(.01,.02), u_a=.99, u_b=.65, T_cmd=999., tau_p=999.)
    rings, thrust, torque = observer.command(allocation)
    expected = attitude.p.surface.forward_norm(.8, .3)
    assert rings == allocation.delta_cmd
    np.testing.assert_allclose((thrust, torque), expected, rtol=0, atol=1e-12)
    assert allocation.T_cmd == 999. and allocation.u_a == .99


def test_command_transport_is_causal_and_does_not_use_next_command(attitude):
    p = replace(attitude.p, surface=None, gimbal_deadtime_s=0., gimbal_axes=None)
    observer = CausalObserver(p, transport_delay_s=.03)
    straight = Allocation(delta_cmd=(0.,0.), T_cmd=12.)
    changed = Allocation(delta_cmd=(.05,0.), T_cmd=12.)
    observer.observe((1.,0.,0.,0.), (0.,0.,0.), .01, straight, thrust=12.)
    for _ in range(5):
        observer.observe((1.,0.,0.,0.), (0.,0.,0.), .01, straight, thrust=12.)
    for _ in range(3):
        d = observer.observe((1.,0.,0.,0.), (0.,0.,0.), .01, changed, thrust=12.)
        assert d['estimated_rings'][0] == 0.
    d = observer.observe((1.,0.,0.,0.), (0.,0.,0.), .01, changed, thrust=12.)
    assert d['estimated_rings'][0] > 0.


@pytest.mark.parametrize('kind', ['adaptive_physical','sensorless_indi'])
def test_same_past_observations_yield_same_prefix_despite_later_changes(attitude, kind):
    left, right = make_controller(attitude,kind), make_controller(attitude,kind)
    outputs = []
    for k in range(40):
        q, omega = sample(k)
        a = left.update(q, omega, 0., 0., 12., .01, roll_hold=False)
        b = right.update(q, omega, 0., 0., 12., .01, roll_hold=False)
        assert a == b
        np.testing.assert_array_equal(left.head.weights, right.head.weights)
        outputs.append(a)
    before = copy.deepcopy(outputs)
    right.update((1.,0.,0.,0.), (10.,-9.,0.), 0.,0.,12.,.01,roll_hold=False)
    assert outputs == before
    with pytest.raises(TypeError):
        left.observe((1.,0.,0.,0.), (0.,0.,0.), .01, true_ring_angle=(1.,1.))


def test_saturation_freezes_adaptive_head_without_erasing_integral(attitude):
    wrapper = make_controller(attitude, 'adaptive_physical')
    wrapper.pid_pitch_rate.integral = .12
    saturated = Allocation(T_cmd=12., gimbal_saturated=True)
    for k in range(10):
        q, omega = sample(k)
        wrapper.observe(q, omega, .01, previous_allocation=saturated)
    assert wrapper.head.updates == 0
    assert wrapper.pid_pitch_rate.integral == .12
    assert wrapper.diagnostics['adaptation_frozen']
    saturated.gimbal_saturated = False
    wrapper.observe(*sample(11), .01, previous_allocation=saturated)
    assert wrapper.head.updates == 1


def test_online_head_is_bounded_causal_and_frozen_memory_is_exact():
    head = OnlineHead(3, weight_limit=2., prediction_limit=.5)
    for _ in range(50):
        head.update(np.ones(3), np.array([1e6,-1e6]), .01)
    assert np.linalg.norm(head.weights) <= 2.+1e-12
    assert np.linalg.norm(head.predict(np.ones(3))) <= .5+1e-12
    old = copy.deepcopy((head.weights,head.covariance,head.updates))
    assert not head.update(np.ones(3), np.zeros(2), .01, frozen=True)
    np.testing.assert_array_equal(old[0],head.weights)
    np.testing.assert_array_equal(old[1],head.covariance)
    assert old[2] == head.updates


def training_tasks():
    rng = np.random.default_rng(21)
    result=[]
    for task in range(3):
        x=rng.normal(0,.2,(30,FEATURE_DIM))
        y=np.column_stack((np.sin(3*x[:,0])+task*.1, x[:,1]*x[:,2]-.1*task))
        result.append(dict(id=f'train{task}',X=x,Y=y))
    return result


def test_meta_representation_uses_chronological_tasks_and_support_only_normalizer(tmp_path):
    tasks=training_tasks()
    document=train_representation(tasks,tmp_path/'one.json',seed=2,iterations=3)
    expected=np.concatenate([t['X'][:18] for t in tasks])
    np.testing.assert_allclose(document['input_mean'],expected.mean(axis=0),rtol=0,atol=0)
    assert all(t['support']==[0,18] and t['query']==[18,30] for t in document['training_tasks'])
    assert document['final_query_mse_rad2_s4'] <= document['initial_query_mse_rad2_s4']
    assert document['heldout_tasks_accessed'] is False
    assert len(document['meta_history'])==4
    assert not np.allclose(document['encoder'],0.)
    with pytest.raises(FileExistsError):
        train_representation(tasks,tmp_path/'one.json',iterations=0)


def test_meta_training_is_deterministic_and_rejects_heldout_task_ingestion(tmp_path):
    tasks=training_tasks()
    a=train_representation(tasks,tmp_path/'a.json',seed=2,iterations=2)
    b=train_representation(copy.deepcopy(tasks),tmp_path/'b.json',seed=2,iterations=2)
    assert a==b
    tasks[0]['split']='heldout'
    with pytest.raises(ValueError,match='Only training'):
        train_representation(tasks,tmp_path/'bad.json',iterations=0)


def test_query_cannot_change_normalizer_and_frozen_representation_never_adapts(attitude,tmp_path):
    tasks=training_tasks()
    a=train_representation(tasks,tmp_path/'a.json',iterations=0)
    for task in tasks:
        task['X'][18:]+=1000.
    b=train_representation(tasks,tmp_path/'b.json',iterations=0)
    assert a['input_mean']==b['input_mean'] and a['input_scale']==b['input_scale']
    for kind in ('learned_residual','learned_indi'):
        wrapper=make_controller(attitude,kind,tmp_path/'a.json')
        encoder=wrapper.representation.encoder.copy()
        for k in range(30):
            wrapper.update(*sample(k),0.,0.,12.,.01,roll_hold=False)
        np.testing.assert_array_equal(encoder,wrapper.representation.encoder)
        assert wrapper.head.updates > 0
        assert np.isfinite(wrapper.diagnostics['applied_residual']).all()
    broken=json.loads((tmp_path/'a.json').read_text())
    broken['feature_names'].reverse()
    with pytest.raises(ValueError,match='order mismatch'):
        LearnedRepresentation(broken)


def test_tracking_adaptation_uses_current_rate_error_not_derivative_residual(attitude):
    left=make_controller(attitude,'adaptive_tracking')
    right=make_controller(attitude,'adaptive_tracking')
    command=Allocation(T_cmd=12.)
    for wrapper in (left,right):
        wrapper.observe((1.,0.,0.,0.),(0.,0.,0.),.01,previous_allocation=command)
        wrapper.set_context(reference=(.03,-.02),thrust=12.)
    right.observer.previous_omega=np.array((1.,-2.,0.))
    a=left.observe((1.,0.,0.,0.),(.01,0.,0.),.01,previous_allocation=command)
    b=right.observe((1.,0.,0.,0.),(.01,0.,0.),.01,previous_allocation=command)
    assert not np.allclose(a['residual_label'],b['residual_label'])
    np.testing.assert_array_equal(left.head.weights,right.head.weights)
    assert a['tracking_rate_error'][0] > 0
    assert a['predicted_residual'][0] < 0  # subtracting it increases desired acceleration


def test_linear_ablation_has_identical_normalization_ridge_and_no_nonlinear_channels(attitude,tmp_path):
    path=tmp_path/'representation.json'
    document=train_representation(training_tasks(),path,iterations=1)
    linear=make_controller(attitude,'adaptive_linear',path)
    learned=make_controller(attitude,'learned_residual',path)
    x=np.arange(FEATURE_DIM)/10.
    np.testing.assert_array_equal(linear.basis(x),learned.basis(x)[:13])
    assert linear.head.dimension==13 and learned.head.dimension==19
    assert linear.head.ridge==learned.head.ridge==document['ridge']
    assert len(document['initial_encoder'])==6
    assert document['initial_encoder_bias']==[0.]*6


def test_posthoc_linear_indi_shares_exact_hybrid_filter_and_head_with_zero_nonlinear_channels(attitude,tmp_path):
    path=tmp_path/'zero_encoder.json'
    document=train_representation(training_tasks(),tmp_path/'trained.json',iterations=0)
    document['encoder']=np.zeros((6,FEATURE_DIM)).tolist()
    document['encoder_bias']=[0.]*6
    path.write_text(json.dumps(document),encoding='utf-8',newline='\n')
    linear=make_controller(attitude,'linear_indi',path)
    learned=make_controller(attitude,'learned_indi',path)
    assert linear.head.dimension==13 and learned.head.dimension==19
    for k in range(75):
        q,omega=sample(k)
        # Identical recorded command prefixes prevent plant feedback from
        # confounding the algorithm comparison. The last six features are zero.
        allocation=Allocation(T_cmd=12.,delta_cmd=(.01,-.02),gimbal_saturated=(k%7==0))
        for wrapper in (linear,learned):
            wrapper.set_context(thrust=12.,voltage=10.7)
            wrapper.observe(q,omega,.01,previous_allocation=allocation,allow_adaptation=k%11!=0)
        np.testing.assert_allclose(linear.head.weights,learned.head.weights[:13],rtol=0,atol=1e-12)
        for key in ('predicted_residual','innovation','applied_residual'):
            np.testing.assert_allclose(linear.diagnostics[key],learned.diagnostics[key],rtol=0,atol=1e-12)
        assert linear.diagnostics['adaptation_frozen']==learned.diagnostics['adaptation_frozen']
    assert np.linalg.norm(linear.diagnostics['innovation'])>0.
    assert linear.head.ridge==learned.head.ridge==4.


def test_actual_bridge_motor_clip_also_freezes_learning(attitude):
    wrapper=make_controller(attitude,'adaptive_physical')
    allocation=Allocation(T_cmd=12.,u_a=.91,u_b=.8)
    for k in range(3):
        wrapper.observe(*sample(k),.01,previous_allocation=allocation)
    assert wrapper.head.updates==0
    assert wrapper.diagnostics['estimated_motor_command_clipped']


def test_heldout_representation_head_never_fits_query_labels(tmp_path):
    # Zero support labels force every ridge head to zero; nonzero future query
    # labels must remain prediction error, not leak into an adapted query head.
    from studies.attitude_learning.representation_check import score_task
    document=train_representation(training_tasks(),tmp_path/'representation.json',iterations=0)
    x=np.random.default_rng(72).normal(0,.1,(30,FEATURE_DIM))
    y=np.zeros((30,2));y[18:]=10.
    row=score_task(dict(id='heldout_probe',group='test'),x,y,document)
    assert row['support_rows']==[0,18] and row['query_rows']==[18,30]
    for value in row['methods'].values():
        assert value['query_mse_rad2_s4']==pytest.approx(100.)


def test_invalid_dt_does_not_advance_observer_memory(attitude):
    observer=CausalObserver(attitude.p)
    observer.observe((1.,0.,0.,0.),(0.,0.,0.),.01,Allocation(),thrust=0.)
    old=observer.previous_omega.copy()
    for bad in (0.,-.1,float('nan'),.3):
        with pytest.raises(ValueError):
            observer.observe((1.,0.,0.,0.),(1.,0.,0.),bad,Allocation(),thrust=0.)
    np.testing.assert_array_equal(old,observer.previous_omega)
    assert observer.time==0.
