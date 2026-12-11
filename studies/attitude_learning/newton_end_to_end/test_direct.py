"""Check direct command semantics and the batched simulator against replay."""

import math

import numpy as np
import pytest
import torch

from .batch import QUEUE, NewtonTvc, rotate_inverse, template_data
from .task import DirectRecovery, MotorMap, engine
from studies.attitude_learning.rl_recovery.campaign import scenarios
from studies.attitude_learning.rl_recovery.newton_backend import NewtonAdvance


def test_command_order_and_authority():
    mapping = MotorMap(engine.archive.static_context()['p'], 'cpu')
    actions = torch.cat((.10 * torch.eye(4), 2. * torch.rand((2000, 4), generator=torch.Generator().manual_seed(78)) - 1.))
    voltages = torch.full((len(actions),), 10.6)
    issued, wrench, thrust, _ = mapping.decode(actions, voltages)
    zero, _, _, _ = mapping.decode(torch.zeros(4), torch.tensor(10.6))
    change = issued[:4] - zero
    assert (change.diag() > 0.).all()
    assert change.count_nonzero() == 4
    assert (issued[:, :2] >= 0.).all() and (issued[:, :2] <= .9).all()
    assert (issued[:, 2:] >= mapping.low).all() and (issued[:, 2:] <= mapping.high).all()
    assert thrust.max() <= mapping.thrust_cap + 1e-5
    assert wrench[:, 1].abs().max() <= mapping.torque_cap + 1e-6
    for command, delivered in zip(issued[::39], wrench[::39], strict=True):
        _, force, torque = engine.mapped_command(mapping.p, command[:2].tolist(), command[2:].tolist(), 10.6, .9)
        torch.testing.assert_close(delivered, torch.tensor([force, torque]), atol=7e-6, rtol=0.)


def test_direct_policy_bypasses_flight_controller(monkeypatch):
    from tvc_control.control.flight import FlightController

    task = DirectRecovery(scenarios()[0], None)
    obs, _ = task.reset()
    assert obs.shape == (32,)
    def forbidden(*args, **kwargs):
        pytest.fail('The direct action reached the flight controller')
    monkeypatch.setattr(FlightController, 'step', forbidden)
    task.step(np.array([.1, -.2, .25, -.3]))
    end = task.trace[-1]
    assert (end['motor_a'], end['motor_b']) == task.previous_motors
    assert end['inner_deg'] > 0. > end['outer_deg']


@pytest.mark.skipif(not torch.cuda.is_available(), reason='Newton batch test requires CUDA')
def test_batched_gpu_matches_reference_with_delay_and_push():
    batch = NewtonTvc(3, 12)
    p = engine.archive.static_context()['p']
    sample = dict(scenarios()[0], noise=0., push_n=2.4, push_start=.12, push_duration=.22,
                  extra_delay_s=.022, attitude_scale=.7, height=1.2)
    reference = DirectRecovery(sample, NewtonAdvance(p))
    reference.reset()
    case = reference.case
    snapshot = template_data(case)
    q = batch.tensor(case['x'][[7, 8, 9, 6]])
    inverse = torch.cat((-q[:3], q[3:]))
    batch.pose[0] = torch.cat((batch.tensor(case['x'][:3]), q))
    batch.twist[0] = torch.cat((batch.tensor(case['x'][3:6]), rotate_inverse(inverse, batch.tensor(case['x'][10:13]))))
    batch.state[0] = batch.tensor(snapshot['state'])
    batch.voltage[0] = reference.voltage
    batch.noise[0] = 0.
    batch.target[0] = batch.tensor(reference.target)
    batch.history[0] = batch.tensor(snapshot['history'])
    batch.thrust_scale[0] = reference.thrust_scale
    batch.transport[0] = batch.tensor(snapshot['transport'])
    rings = batch.tensor(snapshot['rings'])
    batch.rings[0] = rings[0]
    batch.rings[0, QUEUE-len(rings):] = rings
    disturbance = reference.disturbance
    batch.settings[0] = batch.tensor([*disturbance.force, *disturbance.moment, *disturbance.push_force,
                                    disturbance.start-case['origin'], disturbance.duration, disturbance.push_arm,
                                    reference.plant.L, len(rings), sample['servo_scale']])
    for step in range(11):
        action = np.array([.1*math.sin(step), -.09*math.cos(step), -.48+.10*math.sin(step), .20*math.cos(step)])
        ref_obs, _, ended, _, _ = reference.step(action)
        observation, _, dones, _ = batch.step(batch.tensor(np.tile(action, (3, 1))))
        assert not ended and not dones[0].item()
        np.testing.assert_allclose(batch._state()[0].cpu().numpy(), reference.x, atol=.0025, rtol=0.)
        np.testing.assert_allclose(observation['policy'][0].cpu().numpy(), ref_obs, atol=.004, rtol=0.)
