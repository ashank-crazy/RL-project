"""DreamerV3 (embodied) adapter for TurtleBot3NavEnv.

Task names are `tb3_<backend-or-alias>`:
    tb3_mock    -> mock backend
    tb3_gazebo  -> remote backend (robot server in gazebo mode)
    tb3_real    -> remote backend (robot server in real mode)
The env config path comes from `env.tb3.config` in configs/dreamer.yaml.
"""

from __future__ import annotations

import sys

from tb3_dreamer import ROOT

# `embodied` is not a pip package; it lives inside the dreamerv3 submodule.
_DV3 = ROOT / "third_party" / "dreamerv3"
if str(_DV3) not in sys.path:
    sys.path.insert(0, str(_DV3))

import elements  # noqa: E402
import embodied  # noqa: E402
import numpy as np  # noqa: E402

from tb3_dreamer.env.gym_env import TurtleBot3NavEnv  # noqa: E402

_BACKEND_FOR_TASK = {"mock": "mock", "gazebo": "remote", "real": "remote", "remote": "remote"}


class TB3Embodied(embodied.Env):
    def __init__(self, task: str = "mock", config: str = "configs/env/mock.yaml", seed: int = 0, overrides=None):
        backend = _BACKEND_FOR_TASK.get(task, task)
        self._env = TurtleBot3NavEnv(config=config, backend=backend, overrides=overrides, seed=seed)
        self._done = True
        self._last_info = {}

    @property
    def env(self) -> TurtleBot3NavEnv:
        return self._env

    @property
    def obs_space(self):
        shapes = self._env.task.obs_shapes
        return {
            "lidar": elements.Space(np.float32, shapes["lidar"], 0.0, 1.0),
            "goal": elements.Space(np.float32, shapes["goal"], -1.0, 1.0),
            "vel": elements.Space(np.float32, shapes["vel"], -1.0, 1.0),
            "reward": elements.Space(np.float32),
            "is_first": elements.Space(bool),
            "is_last": elements.Space(bool),
            "is_terminal": elements.Space(bool),
            "log/dist": elements.Space(np.float32),
            "log/success": elements.Space(np.float32),
            "log/collision": elements.Space(np.float32),
            "log/safety_stop": elements.Space(np.float32),
        }

    @property
    def act_space(self):
        return {
            "action": elements.Space(np.float32, (2,), -1.0, 1.0),
            "reset": elements.Space(bool),
        }

    def step(self, action):
        if action["reset"] or self._done:
            obs, info = self._env.reset()
            self._done = False
            return self._pack(obs, 0.0, info, is_first=True)
        obs, reward, terminated, truncated, info = self._env.step(np.asarray(action["action"], np.float32))
        self._done = bool(terminated or truncated)
        return self._pack(obs, reward, info, is_last=self._done, is_terminal=bool(terminated))

    def _pack(self, obs, reward, info, is_first=False, is_last=False, is_terminal=False):
        return {
            "lidar": np.asarray(obs["lidar"], np.float32),
            "goal": np.asarray(obs["goal"], np.float32),
            "vel": np.asarray(obs["vel"], np.float32),
            "reward": np.float32(reward),
            "is_first": is_first,
            "is_last": is_last,
            "is_terminal": is_terminal,
            "log/dist": np.float32(info.get("dist", 0.0)),
            "log/success": np.float32(info.get("success", False)),
            "log/collision": np.float32(info.get("collision", False)),
            "log/safety_stop": np.float32(info.get("safety_stop", False)),
        }

    def render(self):
        return self._env.render()

    def close(self):
        self._env.close()
