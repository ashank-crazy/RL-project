import numpy as np
import pytest

elements = pytest.importorskip("elements")

from tb3_dreamer.env.embodied_env import TB3Embodied  # noqa: E402


def test_embodied_contract():
    env = TB3Embodied("mock", config="configs/env/mock.yaml", seed=0)
    for key in ("reward", "is_first", "is_last", "is_terminal"):
        assert key in env.obs_space
    assert "reset" in env.act_space and "action" in env.act_space

    obs = env.step({"action": np.zeros(2, np.float32), "reset": True})
    assert obs["is_first"] and not obs["is_last"]
    for key, space in env.obs_space.items():
        assert key in obs, key
        assert np.asarray(obs[key]).shape == space.shape, key
    for _ in range(50):
        obs = env.step({"action": env.act_space["action"].sample(), "reset": False})
        if obs["is_last"]:
            obs = env.step({"action": np.zeros(2, np.float32), "reset": True})
            assert obs["is_first"]
    env.close()
