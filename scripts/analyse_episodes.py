#!/usr/bin/env python
"""Per-episode post-mortem of a real-robot Dreamer run from its replay files (runs/<run>/replay/*.npz).

    python scripts/analyse_episodes.py runs/20261201_dreamer_course_finetune2 --env configs/env/real_course.yaml

For each episode: the goal (read from the goal features of the first step: every real episode starts on the start
mark facing +x), whether it is one of the demo goals (task.goal.focus.goals), how it ended, and for failures where
the robot was and what the lidar saw at the end. The pose is rebuilt from the logged commands (heading) and the
goal features (position): rough, a few centimetres to a decimetre, but enough to tell a box from a person.
"""

import argparse
import glob
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tb3_dreamer.config import load_config  # noqa: E402
from tb3_dreamer.env.reach import box_distance  # noqa: E402


def episodes(run):
    keys = ("lidar", "goal", "vel", "reward", "is_first", "is_last", "is_terminal")
    data = {k: [] for k in keys}
    for f in sorted(glob.glob(str(Path(run) / "replay" / "*.npz"))):
        d = np.load(f)
        for k in keys:
            data[k].append(d[k])
    data = {k: np.concatenate(v) for k, v in data.items()}
    starts = np.nonzero(data["is_first"])[0]
    for a, b in zip(starts, list(starts[1:]) + [len(data["is_first"])]):
        ep = {k: v[a:b] for k, v in data.items()}
        if ep["is_last"].any():
            end = int(np.nonzero(ep["is_last"])[0][0]) + 1
            yield {k: v[:end] for k, v in ep.items()}, True
        else:
            yield ep, False   # cut off by the end of the run


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("run")
    p.add_argument("--env", default="configs/env/real_course.yaml")
    p.add_argument("--dt", type=float, default=0.12, help="seconds per step on the robot")
    a = p.parse_args()
    cfg = load_config(a.env)
    t, c, o = cfg["task"], cfg["control"], cfg["obs"]
    norm, rmax = float(o["goal_dist_norm"]), float(o["lidar_max_range"])
    n_bins = int(o["lidar_bins"])
    demo = (t["goal"].get("focus") or {}).get("goals") or t["goal"].get("sequence") or []
    boxes = t.get("obstacles") or []
    lidar_x = -0.064

    for i, (ep, complete) in enumerate(episodes(a.run), 1):
        g0 = ep["goal"][0]
        gd = g0[0] * norm
        goal = np.array([gd * g0[1], gd * g0[2]])
        k = min(range(len(demo)), key=lambda j: np.hypot(*(goal - demo[j]))) if demo else None
        name = f"demo goal {k + 1}" if k is not None and np.hypot(*(goal - demo[k])) < 0.16 else "random goal"
        n = len(ep["reward"]) - 1
        if not complete:
            end = "cut off (run ended)"
        elif ep["reward"][-1] > 5:
            end = "reached"
        elif ep["is_terminal"][-1]:
            end = "collision / out of bounds"
        else:
            end = "timed out"
        line = f"ep {i:2d}  goal ({goal[0]:+.2f}, {goal[1]:+.2f})  {name:12s} {end:26s} {n:3d} steps"
        if end == "reached":
            print(line)
            continue
        # heading from the commanded turn rates, position from the goal features
        th = 0.0
        for vel in ep["vel"][1:]:
            th += float(vel[1]) * float(c["w_max"]) * a.dt
        gl = ep["goal"][-1]
        dist, h = gl[0] * norm, math.atan2(gl[2], gl[1])
        pos = goal - dist * np.array([math.cos(th + h), math.sin(th + h)])
        bins = ep["lidar"][-1] * rmax
        j = int(np.argmin(bins))
        ang = math.radians((j - n_bins // 2) * 360.0 / n_bins)
        lid = pos + lidar_x * np.array([math.cos(th), math.sin(th)])
        hit = lid + bins[j] * np.array([math.cos(th + ang), math.sin(th + ang)])
        what = "a box" if box_distance(hit[0], hit[1], boxes) < 0.15 else "NOT a box (person / object?)"
        oob = not (t["bounds"][0] <= pos[0] <= t["bounds"][1] and t["bounds"][2] <= pos[1] <= t["bounds"][3])
        print(line + f"\n      end near ({pos[0]:+.2f}, {pos[1]:+.2f}), heading {math.degrees(th):+.0f} deg, "
              f"{dist:.2f} m from the goal; nearest return {bins[j]:.2f} m at {math.degrees(ang):+.0f} deg "
              f"-> at ({hit[0]:+.2f}, {hit[1]:+.2f}): {what}" + ("; robot out of bounds" if oob else ""))


if __name__ == "__main__":
    main()
