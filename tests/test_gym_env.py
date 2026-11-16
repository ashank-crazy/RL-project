import math

import numpy as np
from gymnasium.utils.env_checker import check_env

from tb3_dreamer.env.core import wrap_angle
from tb3_dreamer.env.gym_env import TurtleBot3NavEnv


def test_check_env_passes():
    env = TurtleBot3NavEnv("configs/env/mock.yaml", seed=0)
    check_env(env, skip_render_check=True)
    env.close()


def test_random_rollouts_terminate():
    env = TurtleBot3NavEnv("configs/env/mock.yaml", seed=1)
    for _ in range(3):
        obs, info = env.reset()
        assert env.observation_space.contains(obs)
        steps = 0
        done = False
        while not done:
            obs, r, term, trunc, info = env.step(env.action_space.sample())
            assert env.observation_space.contains(obs)
            assert np.isfinite(r)
            steps += 1
            done = term or trunc
        assert steps <= env.task.max_steps
    env.close()


def go_to_goal(env, max_episodes=10):
    """Scripted P-controller: proves the env is solvable and the goal geometry is consistent."""
    successes = 0
    for _ in range(max_episodes):
        obs, info = env.reset()
        done = False
        while not done:
            heading = info["heading"]
            v = 1.0 if abs(heading) < 0.4 else -1.0
            w = float(np.clip(2.0 * heading / env.task.w_max, -1, 1))
            obs, r, term, trunc, info = env.step(np.array([v, w], np.float32))
            done = term or trunc
        successes += int(info["success"])
    return successes / max_episodes


def test_scripted_controller_reaches_goal():
    env = TurtleBot3NavEnv("configs/env/mock.yaml", seed=2, overrides={"mock.obstacles": []})
    assert go_to_goal(env) >= 0.9
    env.close()


def test_fixed_start_and_goal_options():
    env = TurtleBot3NavEnv("configs/env/mock.yaml", seed=3)
    obs, info = env.reset(options={"start": [0.5, -0.5, math.pi / 2], "goal": [0.5, 1.0]})
    assert np.allclose(info["pose"], [0.5, -0.5, math.pi / 2])
    assert np.allclose(info["goal"], [0.5, 1.0])
    assert np.isclose(wrap_angle(info["heading"]), 0.0, atol=1e-6)
    env.close()
