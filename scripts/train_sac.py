#!/usr/bin/env python
"""Train the SAC baseline.

    python scripts/train_sac.py --env configs/env/mock.yaml --steps 200000
    python scripts/train_sac.py --env configs/env/gazebo.yaml --name sac_gazebo
    python scripts/train_sac.py --env configs/env/mock.yaml --set task.max_steps=500 mock.obstacles='[[0.8,0.8,0.4,0.4]]'
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tb3_dreamer.agents.sac import train_sac  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--env", default="configs/env/mock.yaml")
    p.add_argument("--sac", default="configs/sac.yaml")
    p.add_argument("--backend", default=None, help="override backend: mock | remote")
    p.add_argument("--steps", type=int, default=None)
    p.add_argument("--logdir", default=None, help="default: runs/<timestamp>_<name>_<backend>")
    p.add_argument("--name", default="sac")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--device", default="auto")
    p.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE", help="env config overrides")
    a = p.parse_args()
    logdir = train_sac(
        env_config=a.env, sac_config=a.sac, backend=a.backend, env_overrides=a.set,
        total_steps=a.steps, logdir=a.logdir, name=a.name, seed=a.seed, device=a.device)
    print("saved to", logdir)


if __name__ == "__main__":
    main()
