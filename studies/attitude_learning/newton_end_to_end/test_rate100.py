"""Verify 100 Hz command cadence, physical delay, and independent splits."""

import numpy as np
import pytest
import torch

from .batch import QUEUE, rotate_inverse, template_data
from .rate100 import Direct100, HISTORY_OFFSETS, Newton100, dense_prefix, fresh_scenarios
from .run import engine
from studies.attitude_learning.rl_recovery.campaign import scenarios
from studies.attitude_learning.rl_recovery.newton_backend import NewtonAdvance


def test_fresh_splits_reproducible_and_distinct():
    validation = list(fresh_scenarios(1929101, 'validation'))
    test = list(fresh_scenarios(71232401, 'test'))
    assert validation == list(fresh_scenarios(1929101, 'validation'))
    assert len(validation) == 20 and len(test) == 40
    assert not {c['noise_seed'] for c in validation} & {c['noise_seed'] for c in test}
    assert max(c['push_n'] for c in test) > 4.5


@pytest.mark.skipif(not torch.cuda.is_available(), reason='Newton batch check uses CUDA')
def test_100hz_gpu_matches_reference_commands_and_delayed_motion():
    batch = Newton100(3)
    case = dict(scenarios()[0], noise=0., push_n=1.7, push_start=.12, push_duration=.17,
                extra_delay_s=.024, attitude_scale=.7, height=1.2)
    replay = Direct100(case, NewtonAdvance(engine.archive.static_context()['p']))
    first, _ = replay.reset()
    snapshot = template_data(replay.case)
    q = batch.tensor(replay.x[[7, 8, 9, 6]])
    inverse = torch.cat((-q[:3], q[3:]))
    batch.pose[0] = torch.cat((batch.tensor(replay.x[:3]), q))
    batch.twist[0] = torch.cat((batch.tensor(replay.x[3:6]), rotate_inverse(inverse, batch.tensor(replay.x[10:13]))))
    batch.state[0] = batch.tensor(snapshot['state'])
    batch.voltage[0] = replay.voltage
    batch.noise[0] = 0.
    batch.target[0] = batch.tensor(replay.target)
    batch.history_dense[0] = batch.tensor(dense_prefix(replay.case))
    batch.thrust_scale[0] = replay.thrust_scale
    batch.transport[0] = batch.tensor(snapshot['transport'])
    rings = batch.tensor(snapshot['rings'])
    batch.rings[0] = rings[0]
    batch.rings[0, QUEUE-len(rings):] = rings
    push = replay.disturbance
    batch.settings[0] = batch.tensor([*push.force, *push.moment, *push.push_force, push.start-replay.case['origin'],
                                      push.duration, push.push_arm, replay.plant.L, len(rings), case['servo_scale']])
    np.testing.assert_allclose(batch.get_observations()['policy'][0].cpu(), first, atol=2e-6, rtol=0.)
    for k in range(33):
        action = np.array([.08*np.sin(k/3), -.09*np.cos(k/5), -.50+.06*np.sin(k/6), .16*np.cos(k/5)])
        observed, _, ended, _, _ = replay.step(action)
        values, _, dones, _ = batch.step(batch.tensor(np.tile(action, (3, 1))))
        assert not ended and not dones[0].item()
        assert replay.tick == k+1
        np.testing.assert_allclose(batch._state()[0].cpu().numpy(), replay.x, atol=.0025, rtol=0.)
        np.testing.assert_allclose(values['policy'][0].cpu().numpy(), observed, atol=.005, rtol=0.)
    assert tuple(HISTORY_OFFSETS) == (0, 4, 8, 12)
