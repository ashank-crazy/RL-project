"""Gymnasium environment for TurtleBot3 goal reaching. Backend chosen by config."""

from __future__ import annotations

import math
import warnings
from pathlib import Path
from typing import Mapping

import gymnasium as gym
import numpy as np

from tb3_dreamer.config import load_config
from tb3_dreamer.env.bridge import RobotBridge, make_bridge
from tb3_dreamer.env.core import NavTask
from tb3_dreamer.env.reach import ReachMap


class TurtleBot3NavEnv(gym.Env):
    """obs: Dict(lidar, goal, vel); action: Box(-1, 1, (2,)). See core.py for semantics."""

    metadata = {"render_modes": ["rgb_array"], "render_fps": 10}

    def __init__(
        self,
        config: str | Path | Mapping = "configs/env/mock.yaml",
        backend: str | None = None,
        overrides=None,
        bridge: RobotBridge | None = None,
        seed: int | None = None,
        render_mode: str | None = None,
    ):
        self.cfg = load_config(config, overrides)
        if backend is not None:
            self.cfg["backend"] = backend
        self.render_mode = render_mode
        self.task = NavTask(self.cfg)
        self.bridge = bridge if bridge is not None else make_bridge(self.cfg, seed=seed)

        shapes = self.task.obs_shapes
        self.observation_space = gym.spaces.Dict({
            "lidar": gym.spaces.Box(0.0, 1.0, shapes["lidar"], np.float32),
            "goal": gym.spaces.Box(-1.0, 1.0, shapes["goal"], np.float32),
            "vel": gym.spaces.Box(-1.0, 1.0, shapes["vel"], np.float32),
        })
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), np.float32)

        self._front_min = math.inf
        self._stale = False
        self._needs_reset = True
        self.episode_count = 0
        self._reach_cache = {}      # ReachMap per start position (task.goal.require_path)
        self._warned_goals = set()
        self._last_pose = None      # where the last episode left the robot: the drive back starts there
        if seed is not None:
            super().reset(seed=seed)

    # ----- sampling -----------------------------------------------------
    def _clear_of_obstacles(self, x, y, clearance):
        """True if (x, y) is at least `clearance` m from every box in task.obstacles ([cx, cy, w, h] each).
        The agent never sees this list (it only has the lidar); it keeps goals and starts away from the boxes."""
        for cx, cy, w, h in self.cfg["task"].get("obstacles") or []:
            dx = max(abs(x - cx) - w / 2.0, 0.0)
            dy = max(abs(y - cy) - h / 2.0, 0.0)
            if math.hypot(dx, dy) < clearance:
                return False
        return True

    def _sample_start(self):
        s = self.cfg["task"]["start"]
        pose = list(s.get("pose", [0.0, 0.0, 0.0]))
        box = s.get("box")
        if box:
            for _ in range(100):
                x = self.np_random.uniform(box[0], box[1])
                y = self.np_random.uniform(box[2], box[3])
                if self.bridge.is_free(x, y) and self._clear_of_obstacles(x, y, float(s.get("obstacle_clearance", 0.0))):
                    pose[0], pose[1] = x, y
                    break
        if s.get("random_yaw", False):
            pose[2] = self.np_random.uniform(-math.pi, math.pi)
        return pose

    def _reach_map(self, start):
        """ReachMap from this start if task.goal.require_path is set and there are boxes, else None (cached)."""
        t = self.cfg["task"]
        g, boxes = t["goal"], t.get("obstacles") or []
        if not g.get("require_path") or not boxes:
            return None
        key = (round(float(start[0]), 2), round(float(start[1]), 2))
        cache = self._reach_cache
        if key not in cache:
            bounds = t.get("bounds")
            if bounds is None:
                b = g["box"]
                bounds = [b[0] - 1.0, b[1] + 1.0, b[2] - 1.0, b[3] + 1.0]
            if len(cache) >= 64:
                cache.clear()
            cache[key] = ReachMap(bounds, boxes, float(g.get("path_clearance", t["collision_dist"])), start[:2])
        return cache[key]

    def return_route(self, start, pose=None):
        """Waypoints for driving back to `start` from `pose` (default: where the last episode ended) around the
        boxes in task.obstacles, for a robot server that drives back (task.reset_route, accepts_via). [] when the
        straight line is clear, None when it does not apply."""
        t = self.cfg["task"]
        pose = self._last_pose if pose is None else pose
        if not t.get("reset_route") or not getattr(self.bridge, "accepts_via", False) or pose is None:
            return None
        reach = self._reach_map(start)
        if reach is None:
            return None
        return [list(w) for w in reach.path_from(pose[0], pose[1])[:-1]]

    def _sample_goal(self, start):
        g = self.cfg["task"]["goal"]
        if g.get("fixed") is not None:
            return list(g["fixed"])
        reach = self._reach_map(start)
        radius = float(self.cfg["task"]["goal_radius"])
        if g.get("sequence"):   # demo mode: visit these goals in order, one per episode
            seq = g["sequence"]
            goal = [float(v) for v in seq[self.episode_count % len(seq)]]
            if reach is not None and tuple(goal) not in self._warned_goals \
                    and not reach.reachable(goal[0], goal[1], radius):
                self._warned_goals.add(tuple(goal))
                warnings.warn(f"goal {goal} of task.goal.sequence cannot be reached from the start without a "
                              "collision (boxes and bounds); see scripts/plot_course.py")
            return goal
        box = g["box"]
        min_dist = float(g.get("min_dist", 0.0))
        clearance = float(g.get("obstacle_clearance", 0.0))
        focus = g.get("focus") or {}
        if focus.get("goals") and self.np_random.uniform() < float(focus.get("prob", 0.0)):
            # extra practice on chosen spots (e.g. the demo goals), each jittered by up to `jitter` m
            goals, jitter = focus["goals"], float(focus.get("jitter", 0.0))
            weights = np.asarray(focus.get("weights") or [1.0] * len(goals), dtype=float)
            if len(weights) != len(goals):
                raise ValueError("task.goal.focus.weights needs one weight per goal")
            for _ in range(50):
                gx, gy = goals[self.np_random.choice(len(goals), p=weights / weights.sum())]
                x = float(gx) + self.np_random.uniform(-jitter, jitter)
                y = float(gy) + self.np_random.uniform(-jitter, jitter)
                if reach is not None and not reach.reachable(x, y, radius):
                    continue
                if self.bridge.is_free(x, y) and math.hypot(x - start[0], y - start[1]) >= min_dist:
                    return [x, y]
        best = None
        for _ in range(200):
            x = self.np_random.uniform(box[0], box[1])
            y = self.np_random.uniform(box[2], box[3])
            if not self.bridge.is_free(x, y) or not self._clear_of_obstacles(x, y, clearance):
                continue
            if reach is not None and not reach.reachable(x, y, radius):
                continue
            best = [x, y]
            if math.hypot(x - start[0], y - start[1]) >= min_dist:
                return best
        return best if best is not None else [box[1], box[3]]

    # ----- gym API ------------------------------------------------------
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.bridge.seed(seed)
        self.task.lidar.rng = self.np_random   # lidar dropout follows the env's seed
        options = options or {}
        start = options.get("start") or self._sample_start()
        goal = options.get("goal") or self._sample_goal(start)
        via = self.return_route(start)
        raw = self.bridge.reset(start, goal, via=via) if via else self.bridge.reset(start, goal)
        self._last_pose = None if raw.pose is None else list(raw.pose)
        obs, info = self.task.reset(raw, goal)
        self._front_min = info["front_min"]
        self._stale = bool(raw.stale)
        self._needs_reset = False
        self.episode_count += 1
        return obs, info

    def step(self, action):
        if self._needs_reset:
            raise RuntimeError("call reset() before step()")
        v, w = self.task.action_to_cmd(action)
        v, w, flagged = self.task.safety_filter(v, w, self._front_min, self._stale)
        raw = self.bridge.step(v, w)
        self._last_pose = None if raw.pose is None else list(raw.pose)
        obs, reward, terminated, truncated, info = self.task.step(raw, (v, w))
        info["safety_stop"] = flagged
        info["cmd"] = (v, w)
        self._front_min = info["front_min"]
        self._stale = bool(raw.stale)
        if terminated or truncated:
            self.bridge.stop()
            self._needs_reset = True
        return obs, reward, terminated, truncated, info

    def render(self):
        return self.bridge.render(self.task.goal)

    def close(self):
        self.bridge.close()
