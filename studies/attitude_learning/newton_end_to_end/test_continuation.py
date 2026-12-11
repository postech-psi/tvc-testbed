"""Check the resumed task and the starting actor on the Newton device."""

import pytest
import torch
from rsl_rl.runners import OnPolicyRunner

from .continuation import RecoveryCurriculum, START, TRAIN_SEED, read
from .run import CONFIG


@pytest.mark.skipif(not torch.cuda.is_available(), reason='Continuation uses CUDA Newton')
def test_continuation_starts_from_original_actor_and_runs_new_curriculum():
    import copy

    torch.set_float32_matmul_precision('highest')
    torch.manual_seed(TRAIN_SEED)
    env = RecoveryCurriculum(64, TRAIN_SEED)
    assert ((env.voltage >= 10.28) & (env.voltage <= 11.75)).all()
    assert ((env.settings[:, 13] >= 15) & (env.settings[:, 13] <= 36)).all()
    assert env.settings[:, 6:9].norm(dim=-1).max() > 2.
    runner = OnPolicyRunner(env, copy.deepcopy(CONFIG), device=env.device)
    runner.load(str(START / read(START / 'complete.json')['training_checkpoint']),
                load_cfg={'actor': True}, map_location=env.device)
    runner.alg.eval_mode()
    original = torch.jit.load(str(START / 'actor.pt'), map_location='cpu').eval()
    with torch.inference_mode():
        observation = env.get_observations()
        actor = runner.alg.get_policy()
        actions = actor(observation)
        torch.testing.assert_close(actions.cpu(), original(observation['policy'].cpu()), rtol=2e-5, atol=2e-5)
        next_observation, reward, ended, extras = env.step(actions)
    assert next_observation['policy'].shape == (64, 32)
    assert torch.isfinite(next_observation['policy']).all()
    assert torch.isfinite(reward).all()
    assert ended.shape == extras['time_outs'].shape == (64,)
    assert env.total_decisions == 64
