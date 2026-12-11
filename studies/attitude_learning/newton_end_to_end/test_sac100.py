"""Check replay alignment, SAC action likelihood and CUDA graph learning."""

import torch
import pytest

from .sac100 import Actor, Replay, SAC, log_probability
from .task import OBS_SIZE


def test_replay_wrap_keeps_aligned_observations_and_terminal_mask():
    replay = Replay(8, 'cpu')
    for step in (0, 5):
        marker = torch.arange(step, step+5, dtype=torch.float32)
        replay.add(marker[:, None].repeat(1, OBS_SIZE), marker[:, None].repeat(1, 4) + 50,
                   marker + 100, marker[:, None].repeat(1, OBS_SIZE) + 1, marker.remainder(2).bool())
    obs, act, next_obs, reward, done = replay.sample(128)
    assert obs[:, 0].min() >= 2 and obs[:, 0].max() <= 9
    torch.testing.assert_close(next_obs, obs+1)
    torch.testing.assert_close(act[:, 0], obs[:, 0]+50)
    torch.testing.assert_close(reward, obs[:, 0]+100)
    torch.testing.assert_close(done, obs[:, 0].remainder(2))


def test_squashed_log_density_matches_distribution():
    mean = torch.tensor([.3, -.6, .2, .9], dtype=torch.float64)
    log_std = torch.tensor([-.8, -.9, -.6, -.3], dtype=torch.float64)
    samples = torch.tensor([[.6, -.7, .0, .8], [.2, .2, -.8, .1]], dtype=torch.float64)
    raw = mean + samples * log_std.exp()
    distribution = torch.distributions.TransformedDistribution(torch.distributions.Normal(mean, log_std.exp()),
                                                                torch.distributions.TanhTransform())
    torch.testing.assert_close(log_probability(raw, samples, log_std), distribution.log_prob(raw.tanh()).sum(-1))


@pytest.mark.skipif(not torch.cuda.is_available(), reason='SAC update uses CUDA')
def test_cuda_graph_updates_actor_critic_and_entropy():
    torch.manual_seed(5)
    replay = Replay(4096)
    x = torch.randn((4096, OBS_SIZE), device='cuda:0')
    act = torch.randn((4096, 4), device='cuda:0').tanh()
    replay.add(x, act, -x[:, 0].square(), .9*x, x[:, 0] < -1.)
    learner = SAC(Actor().cuda(), replay)
    learner.capture()
    with torch.no_grad():
        actor = next(learner.actor.parameters()).clone()
        critic = next(learner.critic.parameters()).clone()
        alpha = learner.log_alpha.clone()
    for _ in range(4):
        learner.graph.replay()
    assert torch.isfinite(learner.metrics).all()
    assert not torch.equal(actor, next(learner.actor.parameters()))
    assert not torch.equal(critic, next(learner.critic.parameters()))
    assert not torch.equal(alpha, learner.log_alpha)
