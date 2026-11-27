"""Which goals can be reached at all: free space around the course boxes, flood-filled from the start.

An episode ends as a collision when the lidar sees something closer than task.collision_dist or the robot leaves
task.bounds. So the robot's centre can only go where it stays `clearance` metres from every box ([cx, cy, sx, sy]
in task.obstacles) and inside the bounds. A goal is reachable when a point of that space, connected to the start,
lies within the goal radius of it. Two boxes and the bounds can wall off a pocket; goals there are wasted
episodes (docs/results.md, "Obstacle course").
"""

from __future__ import annotations

from collections import deque

import numpy as np


def box_distance(x, y, boxes):
    """Distance from points (x, y) to the nearest box, 0 inside a box (inf with no boxes)."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    d = np.full(np.broadcast(x, y).shape, np.inf)
    for cx, cy, sx, sy in boxes:
        dx = np.maximum(np.abs(x - cx) - sx / 2.0, 0.0)
        dy = np.maximum(np.abs(y - cy) - sy / 2.0, 0.0)
        d = np.minimum(d, np.hypot(dx, dy))
    return d


class ReachMap:
    """Free space within `bounds` ([xmin, xmax, ymin, ymax]) at least `clearance` from every box, and the part of
    it connected to `start` (8-connected grid of `res` metres)."""

    def __init__(self, bounds, boxes, clearance, start, res=0.02):
        self.res = float(res)
        self.xs = np.arange(bounds[0], bounds[1] + self.res / 2, self.res)
        self.ys = np.arange(bounds[2], bounds[3] + self.res / 2, self.res)
        self.X, self.Y = np.meshgrid(self.xs, self.ys)   # [row = y, col = x]
        self.free = box_distance(self.X, self.Y, boxes) >= clearance
        self.seen = np.zeros_like(self.free)
        i0, j0 = self._cell(start[0], start[1])
        self.start_free = bool(self.free[i0, j0])
        if not self.start_free:   # start inside the keep-out (or off the grid): nothing to go on, allow everything
            self.seen[:] = True
            return
        q = deque([(i0, j0)])
        self.seen[i0, j0] = True
        n, m = self.free.shape
        while q:
            i, j = q.popleft()
            for a in (i - 1, i, i + 1):
                for b in (j - 1, j, j + 1):
                    if 0 <= a < n and 0 <= b < m and self.free[a, b] and not self.seen[a, b]:
                        self.seen[a, b] = True
                        q.append((a, b))

    def _cell(self, x, y):
        i = int(round((y - self.ys[0]) / self.res))
        j = int(round((x - self.xs[0]) / self.res))
        return min(max(i, 0), len(self.ys) - 1), min(max(j, 0), len(self.xs) - 1)

    def reachable(self, x, y, radius):
        """True if some reachable point lies within `radius` of (x, y)."""
        k = int(np.ceil(radius / self.res)) + 1
        i, j = self._cell(x, y)
        sl = (slice(max(i - k, 0), i + k + 1), slice(max(j - k, 0), j + k + 1))
        near = np.hypot(self.X[sl] - x, self.Y[sl] - y) < radius
        return bool(np.any(self.seen[sl] & near))
