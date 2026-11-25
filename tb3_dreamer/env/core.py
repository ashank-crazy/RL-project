"""Pure task logic for TurtleBot3 goal-reaching navigation.

No ROS and no simulator in here. A RobotBridge hands us a RawObs (lidar scan,
pose, velocity) and NavTask turns it into the agent observation, the reward and
the termination flags. The same code runs against the 2D mock, Gazebo and the
real robot, which is what keeps sim and real behind one interface.

Observation (all float32):
    lidar: (n_bins,) in [0, 1]   min-pooled ranges / max_range, bin n_bins//2 faces forward,
                                 bins increase counter-clockwise (ROS convention)
    goal:  (3,)  [dist / goal_dist_norm clipped to 1, cos(heading error), sin(heading error)]
    vel:   (2,)  last commanded (v, w), normalised to [-1, 1]
Action: (2,) in [-1, 1] -> v in [v_min, v_max], w in [-w_max, w_max].
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class RawObs:
    """What a backend knows about the robot at one instant."""

    t: float
    ranges: np.ndarray          # (N,) metres; inf / nan / 0 are treated as "no return"
    angle_min: float            # angle of beam 0 in the robot frame (0 = forward), rad
    angle_inc: float            # rad between consecutive beams (positive = counter-clockwise)
    pose: np.ndarray            # (3,) x, y, yaw in the world/odom frame
    vel: np.ndarray = field(default_factory=lambda: np.zeros(2, np.float32))  # measured (v, w)
    collision: bool = False     # ground-truth contact if the backend has one
    stale: bool = False         # backend thinks its sensor data is too old to act on

    @classmethod
    def from_dict(cls, d: dict) -> "RawObs":
        return cls(
            t=float(d["t"]),
            ranges=np.asarray(d["ranges"], dtype=np.float32),
            angle_min=float(d["angle_min"]),
            angle_inc=float(d["angle_inc"]),
            pose=np.asarray(d["pose"], dtype=np.float64),
            vel=np.asarray(d.get("vel", [0.0, 0.0]), dtype=np.float32),
            collision=bool(d.get("collision", False)),
            stale=bool(d.get("stale", False)),
        )

    def to_dict(self) -> dict:
        return dict(
            t=float(self.t),
            ranges=[float(x) for x in self.ranges],
            angle_min=float(self.angle_min),
            angle_inc=float(self.angle_inc),
            pose=[float(x) for x in self.pose],
            vel=[float(x) for x in self.vel],
            collision=bool(self.collision),
            stale=bool(self.stale),
        )


class LidarProcessor:
    """Cleans a scan and min-pools it into n_bins angular sectors, bin n_bins//2 facing forward."""

    def __init__(self, n_bins: int, max_range: float, min_range: float, front_cone_deg: float,
                 dropout: float = 0.0):
        self.n_bins = int(n_bins)
        self.max_range = float(max_range)
        self.min_range = float(min_range)
        self.front_half_angle = math.radians(front_cone_deg) / 2
        # Fraction of beams randomly turned into "no return", so the simulator looks more like the lab's LDS-02,
        # where about 25-30% of readings are NaN. 0 = off. gym_env points `rng` at the env's seeded generator.
        self.dropout = float(dropout)
        self.rng = np.random.default_rng()
        self._cache_key = None
        self._bin_index = None
        self._front_mask = None
        self._angles = None
        self.last_min_deg = float("nan")   # direction of the nearest valid return in the last scan (0 = front, + = left)

    def _index(self, n: int, angle_min: float, angle_inc: float):
        key = (n, round(angle_min, 6), round(angle_inc, 8))
        if key != self._cache_key:
            angles = wrap_angle(angle_min + angle_inc * np.arange(n))
            sector = 2 * math.pi / self.n_bins
            # bin k covers [-pi + k*sector - sector/2, -pi + k*sector + sector/2); angle 0 -> bin n_bins//2
            self._bin_index = (np.floor((angles + math.pi + sector / 2) / sector).astype(int)) % self.n_bins
            self._front_mask = np.abs(angles) <= self.front_half_angle
            self._angles = angles
            self._cache_key = key
        return self._bin_index, self._front_mask

    def __call__(self, raw: RawObs):
        """Return (bins in [0, 1], min range in metres, min range in the front cone in metres)."""
        r = np.asarray(raw.ranges, dtype=np.float32)
        if self.dropout > 0.0:
            r = r.copy()
            r[self.rng.random(len(r)) < self.dropout] = np.nan
        valid = np.isfinite(r) & (r >= self.min_range)
        r = np.where(valid, r, self.max_range)
        r = np.minimum(r, self.max_range)
        idx, front = self._index(len(r), raw.angle_min, raw.angle_inc)
        bins = np.full(self.n_bins, self.max_range, dtype=np.float32)
        np.minimum.at(bins, idx, r)
        front_min = float(r[front].min()) if front.any() else self.max_range
        i_min = int(np.argmin(r))
        self.last_min_deg = math.degrees(float(self._angles[i_min])) if r[i_min] < self.max_range else float("nan")
        return bins / self.max_range, float(r[i_min]), front_min


def goal_features(pose, goal, dist_norm: float):
    """Return (distance, heading error, feature vector) of `goal` relative to `pose`."""
    dx = float(goal[0] - pose[0])
    dy = float(goal[1] - pose[1])
    dist = math.hypot(dx, dy)
    heading = wrap_angle(math.atan2(dy, dx) - float(pose[2]))
    feats = np.array([min(dist / dist_norm, 1.0), math.cos(heading), math.sin(heading)], dtype=np.float32)
    return dist, heading, feats


class NavTask:
    """Reward, termination and observation construction for goal reaching."""

    def __init__(self, cfg: dict):
        self.cfg = cfg
        c = cfg["control"]
        self.dt = float(c["dt"])
        self.v_min = float(c.get("v_min", 0.0))
        self.v_max = float(c["v_max"])
        self.w_max = float(c["w_max"])
        o = cfg["obs"]
        s = cfg.get("safety", {})
        self.lidar = LidarProcessor(
            o["lidar_bins"], o["lidar_max_range"], o["lidar_min_range"], s.get("front_cone_deg", 60),
            dropout=o.get("lidar_dropout", 0.0))
        self.goal_dist_norm = float(o["goal_dist_norm"])
        t = cfg["task"]
        self.goal_radius = float(t["goal_radius"])
        self.collision_dist = float(t["collision_dist"])
        self.max_steps = int(t["max_steps"])
        b = t.get("bounds")   # [xmin, xmax, ymin, ymax]: leaving this box ends the episode like a collision
        self.bounds = None if b is None else [float(x) for x in b]
        self.rw = {k: float(v) for k, v in t["reward"].items()}
        self.stop_dist = float(s.get("stop_dist", 0.0))
        self.stale_stop = bool(s.get("stale_stop", True))

        self.goal = np.zeros(2)
        self.steps = 0
        self.prev_dist = 0.0
        self.prev_cmd = (0.0, 0.0)

    # ----- spaces -------------------------------------------------------
    @property
    def obs_shapes(self) -> dict:
        return {"lidar": (self.lidar.n_bins,), "goal": (3,), "vel": (2,)}

    # ----- actions ------------------------------------------------------
    def action_to_cmd(self, action) -> tuple[float, float]:
        a = np.clip(np.asarray(action, dtype=np.float64).reshape(2), -1.0, 1.0)
        v = self.v_min + (a[0] + 1.0) / 2.0 * (self.v_max - self.v_min)
        w = a[1] * self.w_max
        return float(v), float(w)

    def cmd_to_normalised(self, v: float, w: float) -> np.ndarray:
        span = self.v_max - self.v_min
        v_n = 2.0 * (v - self.v_min) / span - 1.0 if span > 0 else 0.0
        w_n = w / self.w_max if self.w_max > 0 else 0.0
        return np.clip(np.array([v_n, w_n], dtype=np.float32), -1.0, 1.0)

    def safety_filter(self, v: float, w: float, front_min: float, stale: bool) -> tuple[float, float, bool]:
        """Client-side safety: never drive forward into something closer than stop_dist."""
        if stale and self.stale_stop:
            return 0.0, 0.0, True
        if v > 0.0 and front_min < self.stop_dist:
            return 0.0, w, True
        return v, w, False

    # ----- observations -------------------------------------------------
    def observe(self, raw: RawObs):
        bins, min_range, front_min = self.lidar(raw)
        dist, heading, gf = goal_features(raw.pose, self.goal, self.goal_dist_norm)
        obs = {
            "lidar": bins.astype(np.float32),
            "goal": gf,
            "vel": self.cmd_to_normalised(*self.prev_cmd),
        }
        info = {
            "dist": dist,
            "heading": heading,
            "min_range": min_range,
            "min_range_deg": self.lidar.last_min_deg,   # where the nearest return is: explains collisions
            "front_min": front_min,
            "pose": np.asarray(raw.pose, dtype=np.float64).copy(),
            "goal": self.goal.copy(),
            "stale": bool(raw.stale),
        }
        return obs, info

    # ----- episode ------------------------------------------------------
    def reset(self, raw: RawObs, goal):
        self.goal = np.asarray(goal, dtype=np.float64).reshape(2)
        self.steps = 0
        self.prev_cmd = (0.0, 0.0)
        obs, info = self.observe(raw)
        self.prev_dist = info["dist"]
        info.update(steps=0, success=False, collision=False)
        return obs, info

    def step(self, raw: RawObs, cmd: tuple[float, float]):
        self.steps += 1
        self.prev_cmd = (float(cmd[0]), float(cmd[1]))
        obs, info = self.observe(raw)
        dist = info["dist"]
        collided = bool(raw.collision) or info["min_range"] < self.collision_dist
        x, y = float(raw.pose[0]), float(raw.pose[1])
        out = self.bounds is not None and not (
            self.bounds[0] <= x <= self.bounds[1] and self.bounds[2] <= y <= self.bounds[3])
        reached = dist < self.goal_radius and not out

        reward = (
            self.rw.get("progress", 0.0) * (self.prev_dist - dist)
            + self.rw.get("dist", 0.0) * (-dist)
            + self.rw.get("step", 0.0)
            + self.rw.get("heading", 0.0) * math.cos(info["heading"])
        )
        if reached:
            reward += self.rw.get("goal", 0.0)
        if collided or out:
            reward += self.rw.get("collision", 0.0)

        terminated = reached or collided or out
        truncated = (not terminated) and self.steps >= self.max_steps
        self.prev_dist = dist
        info.update(steps=self.steps, success=reached, collision=collided, out_of_bounds=out)
        return obs, float(reward), terminated, truncated, info
