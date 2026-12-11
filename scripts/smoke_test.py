#!/usr/bin/env python
"""Exercise an env backend without any learning: random policy and a scripted go-to-goal controller.

    python scripts/smoke_test.py                                   # mock
    python scripts/smoke_test.py --env configs/env/gazebo.yaml     # through the robot server
    python scripts/smoke_test.py --env configs/env/real.yaml --episodes 2 --no-random

Prints success rate, collision rate, steps/s and, for the mock, saves a top-down GIF frame strip.
"""

import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tb3_dreamer.env.gym_env import TurtleBot3NavEnv  # noqa: E402


def run(env, policy, episodes, label):
    successes, collisions, steps, t0 = 0, 0, 0, time.time()
    for ep in range(episodes):
        obs, info = env.reset()
        done = False
        while not done:
            obs, r, term, trunc, info = env.step(policy(obs, info))
            steps += 1
            done = term or trunc
        successes += int(info["success"])
        collisions += int(info["collision"])
        why = (f" (nearest return {info['min_range']:.2f} m at {info['min_range_deg']:+.0f} deg, 0 = front, + = left)"
               if info["collision"] else "")
        print(f"  [{label}] episode {ep + 1}: steps={info['steps']} success={info['success']} "
              f"collision={info['collision']} final_dist={info['dist']:.2f}{why}")
    dt = time.time() - t0
    print(f"[{label}] success {successes}/{episodes}, collisions {collisions}/{episodes}, "
          f"{steps / max(dt, 1e-9):.0f} steps/s")


def scripted(obs, info):
    heading = info["heading"]
    v = 1.0 if abs(heading) < 0.4 else -1.0
    w = float(np.clip(2.0 * heading / 1.5, -1, 1))
    return np.array([v, w], np.float32)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--env", default="configs/env/mock.yaml")
    p.add_argument("--backend", default=None)
    p.add_argument("--episodes", type=int, default=5)
    p.add_argument("--no-random", action="store_true")
    p.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE")
    a = p.parse_args()

    env = TurtleBot3NavEnv(a.env, backend=a.backend, overrides=a.set, seed=0)
    print("backend:", env.cfg["backend"], "| obs:", {k: v.shape for k, v in env.observation_space.spaces.items()})
    try:
        if not a.no_random:
            run(env, lambda obs, info: env.action_space.sample(), a.episodes, "random")
        run(env, scripted, a.episodes, "scripted")
    finally:
        env.close()


if __name__ == "__main__":
    main()
