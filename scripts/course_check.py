#!/usr/bin/env python
"""Check the robot's placement on the obstacle course with its lidar, without moving it (zero-velocity steps only).

Run it right after starting the robot server with the robot on its start mark, motors off:

    python scripts/course_check.py --host 192.168.0.174            # laptop on the team router
    TB3_REMOTE_HOST=127.0.0.1 python scripts/course_check.py       # GPU box, through the tunnel

It prints where each box's near face is, measured from the robot's wheel axle, and compares it with
configs/env/course_layout.yaml. A box 2-3 cm off is fine. If box 1 reads off to one side and box 2 shifted
forward or back, the robot is turned (2026-12-01: 7 deg read as 6 cm on box 1); turn it to face the middle of box 1
and restart the server, which takes the start pose and its re-anchor reference when it starts.
"""

import argparse
import math
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tb3_dreamer.config import load_config  # noqa: E402
from tb3_dreamer.env.remote import RemoteBridge  # noqa: E402

LIDAR_X = -0.064   # lidar behind the wheel axle


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--env", default="configs/env/real_course.yaml")
    p.add_argument("--host", default=None)
    p.add_argument("--port", type=int, default=None)
    p.add_argument("--scans", type=int, default=15)
    a = p.parse_args()
    if a.host:
        os.environ["TB3_REMOTE_HOST"] = a.host
    if a.port:
        os.environ["TB3_REMOTE_PORT"] = str(a.port)
    cfg = load_config(a.env)
    t, min_range = cfg["task"], float(cfg["obs"]["lidar_min_range"])
    bridge = RemoteBridge(cfg)
    pts = []
    try:
        for _ in range(a.scans):
            raw = bridge.step(0.0, 0.0)
            r = np.asarray(raw.ranges, dtype=float)
            ang = raw.angle_min + raw.angle_inc * np.arange(len(r))
            ok = np.isfinite(r) & (r > min_range) & (r < 3.5)
            pts.append(np.stack([ang[ok], r[ok]], 1))
    finally:
        bridge.close()
    pts = np.concatenate(pts)
    x = LIDAR_X + pts[:, 1] * np.cos(pts[:, 0])
    y = pts[:, 1] * np.sin(pts[:, 0])
    print("pose: %s (should be 0, 0, 0: the server starts the session here)" % np.round(raw.pose, 3))
    names = ["box 1 (ahead)", "box 2 (left)"]
    used = np.zeros(len(x), bool)
    for i, (cx, cy, sx, sy) in enumerate(t["obstacles"]):
        m = (np.abs(x - cx) < sx / 2 + 0.15) & (np.abs(y - cy) < sy / 2 + 0.15)
        used |= m
        name = names[i] if i < len(names) else f"box {i + 1}"
        if not m.any():
            print(f"{name}: NOT SEEN near ({cx:+.2f}, {cy:+.2f})")
            continue
        if abs(cx) >= abs(cy):   # the face towards the robot is the one at the smaller |x|
            face, want = np.sign(cx) * np.abs(x[m]).min(), cx - np.sign(cx) * sx / 2
            span, wspan = (y[m].min(), y[m].max()), (cy - sy / 2, cy + sy / 2)
            print(f"{name}: face {face:+.2f} m ahead (layout {want:+.2f}); sideways {span[0]:+.2f}..{span[1]:+.2f} "
                  f"(layout {wspan[0]:+.2f}..{wspan[1]:+.2f})")
        else:
            face, want = np.sign(cy) * np.abs(y[m]).min(), cy - np.sign(cy) * sy / 2
            span, wspan = (x[m].min(), x[m].max()), (cx - sx / 2, cx + sx / 2)
            print(f"{name}: face {face:+.2f} m to the side (layout {want:+.2f}); along x {span[0]:+.2f}..{span[1]:+.2f} "
                  f"(layout {wspan[0]:+.2f}..{wspan[1]:+.2f})")
    b = t["bounds"]
    inside = (x > b[0] - 0.3) & (x < b[1] + 0.3) & (y > b[2] - 0.3) & (y < b[3] + 0.3) & ~used
    print(f"other returns within 0.3 m of the area (people, chairs, ...): {int(inside.sum())} of {len(x)}")
    for px, py in sorted({(round(float(u), 1), round(float(v), 1)) for u, v in zip(x[inside], y[inside])})[:10]:
        print(f"   something near x {px:+.1f}, y {py:+.1f}")
    ahead = np.abs(y) < 0.3
    print("first return straight ahead beyond box 1: %.2f m" % x[ahead & (x > 0.8)].min() if (ahead & (x > 0.8)).any()
          else "nothing straight ahead beyond box 1 within 3.5 m")
    print("nearest return behind: %.2f m" % (-x[(x < 0) & (np.abs(y) < 0.5)].max())
          if ((x < 0) & (np.abs(y) < 0.5)).any() else "nothing behind within 3.5 m")


if __name__ == "__main__":
    main()
