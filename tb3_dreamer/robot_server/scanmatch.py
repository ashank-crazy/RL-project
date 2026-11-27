"""Lidar scan matching that keeps the session origin fixed on the floor. numpy only, Python 3.10 syntax.

Wheel odometry drifts. In the first real learning run (2026-11-27, ~80 drive-back resets), the spot the robot
returned to drifted on the floor, the training area slid toward real objects, and episodes ended in collisions.
The real-robot reset (resets.py) now keeps the lidar scans taken when the session started (the robot on its start
mark, the room static) as a reference, matches the scan after each drive-back against them (ICP), and when the
match is good and odometry is off, moves the session origin so that the pose reads what the lidar says.
"""

import math

import numpy as np


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def relative_pose(origin, pose):
    """`pose` expressed in the frame of `origin`; both are (x, y, yaw) in the same frame."""
    ox, oy, oyaw = origin
    dx, dy = pose[0] - ox, pose[1] - oy
    c, s = math.cos(oyaw), math.sin(oyaw)
    return (c * dx + s * dy, -s * dx + c * dy, wrap_angle(pose[2] - oyaw))


def origin_for(raw, true):
    """The origin O (in the raw odometry frame) for which relative_pose(O, raw) == true."""
    oyaw = wrap_angle(raw[2] - true[2])
    c, s = math.cos(oyaw), math.sin(oyaw)
    return (raw[0] - (c * true[0] - s * true[1]), raw[1] - (s * true[0] + c * true[1]), oyaw)


def scan_points(ranges, angle_min, angle_inc, min_range=0.25, max_range=6.0, lidar_x=0.0):
    """Valid lidar returns as (N, 2) points in the robot frame (the lidar sits lidar_x ahead of the centre)."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r >= min_range) & (r <= max_range)
    return np.stack([r[ok] * np.cos(a[ok]) + lidar_x, r[ok] * np.sin(a[ok])], axis=1)


def transform(points, pose):
    """Robot-frame points to the frame in which the robot is at `pose`."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return points @ np.array([[c, s], [-s, c]]) + np.array([pose[0], pose[1]])


def thin(points, cell=0.03):
    """One point per `cell` x `cell` square, to keep the reference small."""
    if len(points) == 0:
        return points
    keys = np.floor(points / cell).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(first)]


def icp(src, ref, init, iters=60, max_dist=(0.6, 0.12), trim=0.8):
    """Rigid 2D point-to-point ICP: the pose that maps robot-frame `src` onto `ref`, starting from `init`.

    Correspondences farther than a shrinking gate (max_dist[0] -> max_dist[1]) are ignored, and only the
    closest `trim` fraction of the rest is used, so people and other moving things do not drag the fit.
    Returns (pose, inlier fraction, mean inlier distance), with inliers within 0.1 m after convergence."""
    pose = np.array(init, dtype=np.float64)
    gate = max_dist[0]
    for _ in range(iters):
        moved = transform(src, pose)
        d2 = ((moved[:, None, :] - ref[None, :, :]) ** 2).sum(axis=2)
        j = d2.argmin(axis=1)
        d = np.sqrt(d2[np.arange(len(moved)), j])
        keep = d < gate
        if keep.sum() < 10:
            break
        keep &= d <= np.quantile(d[keep], trim)
        a, b = moved[keep], ref[j[keep]]
        ca, cb = a.mean(axis=0), b.mean(axis=0)
        h = (a - ca).T @ (b - cb)
        dth = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
        c, s = math.cos(dth), math.sin(dth)
        rot = np.array([[c, -s], [s, c]])
        t = cb - rot @ ca
        pose[:2] = rot @ pose[:2] + t
        pose[2] = wrap_angle(pose[2] + dth)
        gate = max(max_dist[1], gate * 0.85)
        if abs(dth) < 1e-6 and np.hypot(*t) < 1e-6 and gate <= max_dist[1]:
            break
    moved = transform(src, pose)
    d = np.sqrt(((moved[:, None, :] - ref[None, :, :]) ** 2).sum(axis=2).min(axis=1))
    inl = d < 0.1
    frac = float(inl.mean()) if len(d) else 0.0
    resid = float(d[inl].mean()) if inl.any() else float("inf")
    return (float(pose[0]), float(pose[1]), float(pose[2])), frac, resid


class ReAnchor:
    """Reference scans from the session start, and the check that decides whether to trust a match."""

    def __init__(self, cfg):
        self.lidar_x = float(cfg.get("lidar_x", 0.0))
        self.min_range = float(cfg.get("min_range", 0.25))
        self.max_range = float(cfg.get("max_range", 6.0))
        self.min_points = int(cfg.get("min_points", 40))
        self.min_inlier_frac = float(cfg.get("min_inlier_frac", 0.5))
        self.max_residual = float(cfg.get("max_residual", 0.05))
        self.max_correction_m = float(cfg.get("max_correction_m", 0.6))
        self.max_correction_rad = math.radians(float(cfg.get("max_correction_deg", 30.0)))
        self.min_correction_m = float(cfg.get("min_correction_m", 0.02))
        self.min_correction_rad = math.radians(float(cfg.get("min_correction_deg", 1.5)))
        self.ref = None

    def points(self, scan):
        return scan_points(scan["ranges"], scan["angle_min"], scan["angle_inc"],
                           self.min_range, self.max_range, self.lidar_x)

    def add_reference(self, scan, pose):
        """Add one scan taken at `pose` (session frame) to the reference."""
        pts = transform(self.points(scan), pose)
        self.ref = thin(pts if self.ref is None else np.vstack([self.ref, pts]))

    def estimate(self, scan, odom_pose):
        """Match `scan` against the reference, starting from the odometry pose. Returns a dict with ok, apply
        (ok and the correction is worth making), pose, the correction (dx, dy, dyaw) and the fit quality."""
        src = self.points(scan)
        out = {"ok": False, "apply": False, "pose": tuple(odom_pose), "n": len(src), "reason": ""}
        if self.ref is None or len(self.ref) < self.min_points:
            out["reason"] = "no reference scan"
            return out
        if len(src) < self.min_points:
            out["reason"] = "only %d lidar points" % len(src)
            return out
        pose, frac, resid = icp(src, self.ref, odom_pose)
        dx, dy = pose[0] - odom_pose[0], pose[1] - odom_pose[1]
        dyaw = wrap_angle(pose[2] - odom_pose[2])
        out.update(pose=pose, frac=frac, resid=resid, correction=(dx, dy, dyaw))
        if frac < self.min_inlier_frac or resid > self.max_residual:
            out["reason"] = "poor match (%.0f%% inliers, %.3f m)" % (100 * frac, resid)
        elif math.hypot(dx, dy) > self.max_correction_m or abs(dyaw) > self.max_correction_rad:
            out["reason"] = "implausible correction (%.2f m, %.0f deg)" % (math.hypot(dx, dy), math.degrees(dyaw))
        else:
            out["ok"] = True
            out["apply"] = math.hypot(dx, dy) >= self.min_correction_m or abs(dyaw) >= self.min_correction_rad
        return out
