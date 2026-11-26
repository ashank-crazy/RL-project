"""Model-free baseline: Stable-Baselines3 SAC on TurtleBot3NavEnv."""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np

from tb3_dreamer.config import load_config
from tb3_dreamer.env.gym_env import TurtleBot3NavEnv
from tb3_dreamer.utils.run import make_logdir, save_run_meta


def evaluate(model, env, episodes: int = 10, deterministic: bool = True) -> dict:
    returns, successes, collisions, lengths = [], [], [], []
    for _ in range(episodes):
        obs, info = env.reset()
        done, total = False, 0.0
        while not done:
            action, _ = model.predict(obs, deterministic=deterministic)
            obs, r, terminated, truncated, info = env.step(action)
            total += r
            done = terminated or truncated
        returns.append(total)
        successes.append(float(info.get("success", False)))
        collisions.append(float(info.get("collision", False)))
        lengths.append(info.get("steps", 0))
    return {
        "return": float(np.mean(returns)),
        "success_rate": float(np.mean(successes)),
        "collision_rate": float(np.mean(collisions)),
        "length": float(np.mean(lengths)),
    }


def train_sac(
    env_config: str = "configs/env/mock.yaml",
    sac_config: str = "configs/sac.yaml",
    backend: str | None = None,
    env_overrides=None,
    total_steps: int | None = None,
    logdir: str | Path | None = None,
    name: str = "sac",
    seed: int = 0,
    device: str = "auto",
):
    from stable_baselines3 import SAC
    from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
    from stable_baselines3.common.monitor import Monitor

    env_cfg = load_config(env_config, env_overrides)
    if backend:
        env_cfg["backend"] = backend
    sac_cfg = load_config(sac_config)
    total_steps = int(total_steps or sac_cfg["total_steps"])

    logdir = Path(logdir) if logdir else make_logdir(f"{name}_{env_cfg['backend']}")
    logdir.mkdir(parents=True, exist_ok=True)
    save_run_meta(logdir, {"env": env_cfg, "sac": sac_cfg, "total_steps": total_steps, "seed": seed})

    env = Monitor(TurtleBot3NavEnv(env_cfg, seed=seed), str(logdir / "monitor"), info_keywords=("success", "collision"))
    # Evaluation shares the robot in sim/real, so evaluate on the same env between training episodes.
    eval_env = env.env

    class EvalLogger(BaseCallback):
        """Evaluates every `every` steps on the training env (there is one robot).

        Evaluation leaves that env with a finished episode, which SB3 does not know about: stepping it
        again raises "call reset() before step()". So the evaluation waits for a training episode to
        end, runs before the next training step, and then restarts the training episode."""

        def __init__(self, every: int, episodes: int):
            super().__init__()
            self.every, self.episodes = every, episodes
            self.next_eval = every
            self.due = False
            self.path = logdir / "eval.csv"
            self._wrote_header = False

        def _on_step(self) -> bool:
            if self.every > 0 and self.num_timesteps >= self.next_eval and self.locals["dones"].any():
                self.due = True
            return True

        def _on_rollout_start(self) -> None:
            if not self.due:
                return
            self.due = False
            self.next_eval = (self.num_timesteps // self.every + 1) * self.every
            stats = {"step": self.num_timesteps, **evaluate(self.model, eval_env, self.episodes)}
            # SAC reads _last_obs for its next action; give it a fresh training episode.
            self.model._last_obs = self.training_env.reset()
            with open(self.path, "a", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=list(stats))
                if not self._wrote_header:
                    writer.writeheader()
                    self._wrote_header = True
                writer.writerow(stats)
            print(f"[eval] {stats}")

    kwargs = dict(sac_cfg["sac"])
    if isinstance(kwargs.get("train_freq"), list):   # YAML [1, episode] -> SB3's (1, "episode")
        kwargs["train_freq"] = tuple(kwargs["train_freq"])
    model = SAC("MultiInputPolicy", env, verbose=1, seed=seed, device=device, **kwargs)
    callbacks = [
        CheckpointCallback(save_freq=int(sac_cfg.get("checkpoint_every", 20000)), save_path=str(logdir / "ckpt"), name_prefix="sac"),
        EvalLogger(int(sac_cfg.get("eval_every", 0)), int(sac_cfg.get("eval_episodes", 5))),
    ]
    try:
        model.learn(total_timesteps=total_steps, callback=callbacks, log_interval=10)
    finally:
        model.save(str(logdir / "final"))
        env.close()
    return logdir
