"""export.py writes a policy file whose plain numpy forward pass matches the trained policy."""

import numpy as np
import pytest
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from export import export, load_policy, policy_act
from rover_env import OBS_SIZE, RoverEnv
from train import PPO_SETTINGS


@pytest.fixture(scope="module")
def trained(tmp_path_factory):
    env = VecNormalize(DummyVecEnv([lambda: RoverEnv(seeds=[3], randomize=False)]), clip_obs=10.0)
    model = PPO("MlpPolicy", env, device="cpu", seed=1, **PPO_SETTINGS)
    rng = np.random.default_rng(0)
    # Normalization statistics that are not the identity, so folding them in is tested.
    env.obs_rms.mean = rng.normal(0, 2, OBS_SIZE)
    env.obs_rms.var = rng.uniform(0.1, 5, OBS_SIZE)
    path = tmp_path_factory.mktemp("policy") / "policy.txt"
    export(model, env, path)
    return model, env, path


def test_file_starts_with_the_format_line(trained):
    _, _, path = trained
    assert path.read_text().splitlines()[0] == "mlp 1"


def test_forward_pass_matches_the_policy(trained):
    model, env, path = trained
    policy = load_policy(path)
    rng = np.random.default_rng(1)
    raw = rng.normal(0, 3, (100, OBS_SIZE)).astype(np.float32)
    raw[:5] *= 50  # far outside the statistics: the clip at ±10 must match too
    expected, _ = model.predict(env.normalize_obs(raw), deterministic=True)
    got = np.array([policy_act(policy, o) for o in raw])
    np.testing.assert_allclose(got, expected, atol=1e-5)
    assert np.all(np.abs(got) <= 1.0)
