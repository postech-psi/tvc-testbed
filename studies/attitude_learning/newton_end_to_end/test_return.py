"""Regression checks for return training and the learned braking interface."""

import copy
import math

import numpy as np
import pandas as pd
import torch

from .braking_inner import BatchedInner, TARGET_SLEW, TILT_CAP, lean_target
from .rate100 import training_templates
from .return_evaluate import measure
from .return_training import recovery_potential, recovery_reward
from .task import DT, MotorMap
from tvc_control.control.allocation import motor_setpoint
from tvc_control.control.mathx import euler_to_quat


def test_reward_keeps_penalizing_large_drift_and_outward_speed():
    error = torch.tensor([[1.,0.,0.], [3.,0.,0.], [20.,0.,0.], [3.,0.,0.], [3.,0.,0.], [0.,0.,0.]])
    velocity = torch.tensor([[1.,0.,0.], [1.,0.,0.], [1.,0.,0.], [2.,0.,0.], [-2.,0.,0.], [0.,0.,0.]])
    before = recovery_potential(error[:, :2], velocity[:, :2])
    flags = torch.zeros(6, dtype=torch.bool)
    zeros = torch.zeros(6)
    reward, returned = recovery_reward(error, velocity, zeros, torch.zeros((6,3)), torch.zeros((6,4)),
                                       before, flags, flags, zeros)
    assert reward[2] < reward[1] < reward[0] < reward[5]
    assert reward[3] < reward[1] and reward[3] < reward[4]
    assert returned.tolist() == [False]*5 + [True]


def test_early_exit_pays_for_remaining_time():
    error = torch.tensor([[1., 0., 0.]]).expand(3, -1)
    velocity = torch.tensor([[2., 0., 0.]]).expand(3, -1)
    potential = recovery_potential(error[:, :2], velocity[:, :2])
    zero = torch.zeros(3)
    reward, _ = recovery_reward(error, velocity, zero, torch.zeros((3, 3)), torch.zeros((3, 4)),
                                potential, torch.tensor([True, True, False]), torch.zeros(3, dtype=torch.bool),
                                torch.tensor([5., 2., 5.]))
    assert reward[0] < 500*reward[2]
    assert reward[0] < reward[1]-3*42


def test_braking_target_opposes_motion_and_respects_bounds():
    axes = torch.eye(2)
    zero = torch.zeros_like(axes)
    targets = lean_target(zero, axes, zero, zero)
    assert targets[0,1] < 0. and targets[1,0] > 0.
    assert torch.all(targets.norm(dim=-1) <= TARGET_SLEW*DT + 1e-7)
    for _ in range(80):
        targets = lean_target(10.*axes, axes, zero, targets)
    assert torch.all(targets.norm(dim=-1) <= TILT_CAP + 1e-7)


class ScalarEnvironment:
    device = 'cpu'
    num_envs = 1
    tensor = staticmethod(lambda v: torch.as_tensor(np.asarray(v), dtype=torch.float64))
    zeros = staticmethod(lambda *s: torch.zeros(s, dtype=torch.float64))

    def __init__(self, p):
        self.maps = MotorMap(p, 'cpu')
        self.maps.coeff = self.maps.coeff.double()


def test_batched_braking_uses_archived_feedback_and_allocator():
    original = training_templates()[0]
    case = copy.deepcopy(original, {id(original['ctx']):original['ctx']})
    inner = case['inner']
    height = case['flight'].controller.altitude
    env = ScalarEnvironment(case['p'])
    batch = BatchedInner(env)
    batch.reset(torch.tensor([0]), torch.tensor([0]))
    x = case['x'].copy()
    x[6:10] = euler_to_quat(.03, -.025, .11)
    x[10:13] = [.12, -.09, .035]
    target = x[:3].copy()
    previous = case['previous'][:2].copy()
    thrust = case['previous'][2]
    for k in range(10):
        action = env.tensor([[.18*math.sin(k/8), -.17]])
        issued, _, _ = batch.command(env.tensor(x[None,:]), env.tensor(target[None,:]), action, env.tensor(previous[None,:]))
        thrust = height.update(x[2],x[5],tuple(x[6:10]),tuple(previous),target[2],DT,
                               vz_limits=(-batch.profile.descend_mps,batch.profile.climb_mps),
                               thrust_max=min(batch.cap,thrust+batch.thrust_step),thrust_min=thrust-batch.thrust_step)
        rings = inner.update(tuple(x[6:10]),tuple(x[10:13]),*batch.lean[0].tolist(),thrust,DT,roll_hold=False)
        motors = np.clip(motor_setpoint(thrust,inner.last_alloc.tau_p,case['p'])[:2],0.,.9)
        np.testing.assert_allclose(issued[0].numpy(), np.r_[motors,rings], atol=3e-4, rtol=0.)
        previous = np.asarray(rings)


def test_survival_with_large_drift_gets_no_return_credit():
    t = np.arange(101)*DT
    frame = pd.DataFrame(dict(time_s=t, xy_m=18., speed_mps=2., height_error_m=0., vz_mps=0.,
                              clearance_m=.6, tilt_deg=7., gimbal_limit=False, thrust_limit=False))
    result = measure(frame,'window_end',0.,{'duration':1.})
    assert result['complete'] and not result['bounded_return'] and not result['settled']
    assert result['recovery_cost'] > 50.
