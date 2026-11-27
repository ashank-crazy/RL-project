"""2D kinematic stand-in for the TurtleBot3: unicycle dynamics in a walled arena with lidar raycasting.

Not a physics simulator. It exists so the task logic, the agents and the
training scripts can be exercised anywhere in milliseconds, before Gazebo or
the real robot are involved. Geometry matches ros2_ws/.../worlds/arena.world.
"""

from __future__ import annotations

import math

import numpy as np

from tb3_dreamer.env.bridge import RobotBridge
from tb3_dreamer.env.core import RawObs, wrap_angle


def _box_segments(cx, cy, w, h):
    x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def raycast(origin, dirs, segs, max_range):
    """Distance along each unit direction in `dirs` (N, 2) to the nearest of `segs` (M, 4)."""
    a = segs[:, :2]
    e = segs[:, 2:] - a                      # (M, 2) segment vectors
    ao = a - origin                          # (M, 2)
    denom = dirs[:, None, 0] * e[None, :, 1] - dirs[:, None, 1] * e[None, :, 0]   # (N, M) = d x e
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (ao[None, :, 0] * e[None, :, 1] - ao[None, :, 1] * e[None, :, 0]) / denom
        s = (ao[None, :, 0] * dirs[:, None, 1] - ao[None, :, 1] * dirs[:, None, 0]) / denom
    hit = (np.abs(denom) > 1e-12) & (t >= 0.0) & (s >= 0.0) & (s <= 1.0)
    t = np.where(hit, t, np.inf)
    return np.minimum(t.min(axis=1), max_range)


def point_segment_distance(p, segs):
    """Min distance from point p (2,) to each segment in segs (M, 4)."""
    a = segs[:, :2]
    b = segs[:, 2:]
    ab = b - a
    ap = p - a
    denom = np.maximum((ab * ab).sum(axis=1), 1e-12)
    u = np.clip((ap * ab).sum(axis=1) / denom, 0.0, 1.0)
    closest = a + u[:, None] * ab
    return np.linalg.norm(p - closest, axis=1)


class MockBridge(RobotBridge):
    def __init__(self, cfg: dict, seed: int | None = None):
        m = cfg.get("mock", {})
        self.dt = float(cfg["control"]["dt"])
        self.arena_w, self.arena_h = (float(x) for x in m.get("arena", [4.0, 4.0]))
        # mock.obstacles, or else the task's course boxes, so the mock can stand in for the Gazebo course
        obstacles = m.get("obstacles") or cfg.get("task", {}).get("obstacles") or []
        self.obstacles = [tuple(float(x) for x in o) for o in obstacles]
        self.robot_radius = float(m.get("robot_radius", 0.17))
        self.n_beams = int(m.get("n_beams", 360))
        self.max_range = float(cfg["obs"]["lidar_max_range"])
        self.noise = float(m.get("lidar_noise", 0.0))
        self.vel_lag = float(m.get("vel_lag", 0.0))
        self.substeps = max(1, int(m.get("substeps", 4)))
        self.rng = np.random.default_rng(seed)

        segs = _box_segments(0.0, 0.0, self.arena_w, self.arena_h)
        for cx, cy, w, h in self.obstacles:
            segs += _box_segments(cx, cy, w, h)
        self.segs = np.asarray(segs, dtype=np.float64)
        self.angle_inc = 2 * math.pi / self.n_beams
        self._beam_angles = self.angle_inc * np.arange(self.n_beams)

        self.t = 0.0
        self.pose = np.zeros(3)
        self.vel = np.zeros(2)
        self.goal = None
        self.collision = False

    # ----- RobotBridge --------------------------------------------------
    def reset(self, start_pose, goal_xy) -> RawObs:
        self.pose = np.asarray(start_pose if start_pose is not None else [0.0, 0.0, 0.0], dtype=np.float64).copy()
        self.goal = None if goal_xy is None else np.asarray(goal_xy, dtype=np.float64).copy()
        self.vel[:] = 0.0
        self.collision = self._in_collision(self.pose[:2])
        return self._observe()

    def step(self, v: float, w: float) -> RawObs:
        h = self.dt / self.substeps
        cmd = np.array([v, w], dtype=np.float64)
        self.collision = False
        for _ in range(self.substeps):
            if self.vel_lag > 0.0:
                alpha = min(1.0, h / self.vel_lag)
                self.vel += alpha * (cmd - self.vel)
            else:
                self.vel = cmd.copy()
            new = self.pose.copy()
            new[2] = wrap_angle(new[2] + self.vel[1] * h)
            new[0] += self.vel[0] * math.cos(new[2]) * h
            new[1] += self.vel[0] * math.sin(new[2]) * h
            if self._in_collision(new[:2]):
                self.collision = True
                self.pose[2] = new[2]        # rotation still happens, translation is blocked
                self.vel[0] = 0.0
                break
            self.pose = new
        self.t += self.dt
        return self._observe()

    def stop(self) -> None:
        self.vel[:] = 0.0

    def seed(self, seed: int | None) -> None:
        self.rng = np.random.default_rng(seed)

    def is_free(self, x: float, y: float) -> bool:
        margin = self.robot_radius + 0.05
        if abs(x) > self.arena_w / 2 - margin or abs(y) > self.arena_h / 2 - margin:
            return False
        for cx, cy, w, h in self.obstacles:
            if abs(x - cx) < w / 2 + margin and abs(y - cy) < h / 2 + margin:
                return False
        return True

    def render(self, goal_xy=None, size: int = 96) -> np.ndarray:
        """Top-down uint8 RGB image: walls grey, obstacles dark, robot blue, goal green."""
        img = np.full((size, size, 3), 255, dtype=np.uint8)
        sx = size / self.arena_w
        sy = size / self.arena_h

        def to_px(x, y):
            return int((x + self.arena_w / 2) * sx), int((self.arena_h / 2 - y) * sy)

        img[0, :] = img[-1, :] = img[:, 0] = img[:, -1] = 80
        for cx, cy, w, h in self.obstacles:
            x0, y0 = to_px(cx - w / 2, cy + h / 2)
            x1, y1 = to_px(cx + w / 2, cy - h / 2)
            img[max(y0, 0):min(y1, size), max(x0, 0):min(x1, size)] = 60
        goal = self.goal if goal_xy is None else goal_xy
        if goal is not None:
            gx, gy = to_px(goal[0], goal[1])
            r = max(1, int(0.25 * sx))
            img[max(gy - r, 0):gy + r, max(gx - r, 0):gx + r] = (40, 180, 40)
        rx, ry = to_px(self.pose[0], self.pose[1])
        r = max(1, int(self.robot_radius * sx))
        img[max(ry - r, 0):ry + r, max(rx - r, 0):rx + r] = (40, 80, 220)
        hx, hy = to_px(self.pose[0] + 0.3 * math.cos(self.pose[2]), self.pose[1] + 0.3 * math.sin(self.pose[2]))
        img[max(hy - 1, 0):hy + 2, max(hx - 1, 0):hx + 2] = (220, 40, 40)
        return img

    # ----- internals ----------------------------------------------------
    def _in_collision(self, xy) -> bool:
        return bool(point_segment_distance(np.asarray(xy, dtype=np.float64), self.segs).min() < self.robot_radius)

    def _observe(self) -> RawObs:
        angles = self.pose[2] + self._beam_angles
        dirs = np.stack([np.cos(angles), np.sin(angles)], axis=1)
        ranges = raycast(self.pose[:2], dirs, self.segs, self.max_range)
        if self.noise > 0.0:
            ranges = ranges + self.rng.normal(0.0, self.noise, size=ranges.shape)
        return RawObs(
            t=self.t,
            ranges=ranges.astype(np.float32),
            angle_min=0.0,
            angle_inc=self.angle_inc,
            pose=self.pose.copy(),
            vel=self.vel.astype(np.float32),
            collision=self.collision,
            stale=False,
        )
