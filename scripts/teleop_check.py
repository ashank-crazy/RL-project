#!/usr/bin/env python
"""First thing to run against a new robot server: drive a short pattern and print what comes back.

    python scripts/teleop_check.py --host 127.0.0.1 --port 5555

Checks: connection, scan size/angles, pose updates, that forward motion increases x in the robot
frame, and that stop() works. Does not use the task or any learning code.
"""

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tb3_dreamer.env.remote import RemoteBridge  # noqa: E402


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=5555)
    p.add_argument("--v", type=float, default=0.10)
    p.add_argument("--w", type=float, default=0.6)
    p.add_argument("--seconds", type=float, default=3.0)
    p.add_argument("--no-reset", action="store_true", help="skip reset (e.g. real robot, manual placement)")
    p.add_argument("--no-motion", action="store_true",
                   help="link check only: send zero velocity, print what comes back, never drive")
    a = p.parse_args()
    if a.no_motion:
        a.no_reset = True

    bridge = RemoteBridge({"remote": {"host": a.host, "port": a.port, "timeout_s": 60}})
    print("server info:", bridge.info)
    dt = float(bridge.info.get("control_dt", 0.1))

    raw = bridge.step(0.0, 0.0) if a.no_reset else bridge.reset([0.0, 0.0, 0.0], [1.0, 0.0])
    n = len(raw.ranges)
    print(f"scan: {n} beams, angle_min={raw.angle_min:.3f}, angle_inc={raw.angle_inc:.4f} "
          f"(covers {math.degrees(raw.angle_inc * n):.0f} deg), stale={raw.stale}")
    finite = np.isfinite(raw.ranges) & (raw.ranges > 0.05)
    print(f"ranges: valid {finite.sum()}/{n}, min {raw.ranges[finite].min():.2f} m, "
          f"front beam {raw.ranges[0]:.2f} m")
    p0 = raw.pose.copy()
    print("pose:", np.round(p0, 3))

    if a.no_motion:
        n_steps = 20
        t0 = time.monotonic()
        stale = 0
        for _ in range(n_steps):
            raw = bridge.step(0.0, 0.0)
            stale += int(raw.stale)
        per_step = (time.monotonic() - t0) / n_steps
        print(f"{n_steps} zero-velocity steps: {per_step * 1000:.0f} ms per step (control_dt {dt * 1000:.0f} ms), "
              f"stale {stale}/{n_steps}")
        bridge.close()
        print("OK (no motion)")
        return

    print(f"driving forward at {a.v} m/s for {a.seconds}s ...")
    for _ in range(int(a.seconds / dt)):
        raw = bridge.step(a.v, 0.0)
    moved = raw.pose[:2] - p0[:2]
    forward = moved @ np.array([math.cos(p0[2]), math.sin(p0[2])])
    print(f"pose: {np.round(raw.pose, 3)}  moved {forward:.2f} m along heading "
          f"(expected ~{a.v * a.seconds:.2f})")

    print(f"turning at {a.w} rad/s for {a.seconds}s ...")
    yaw0 = raw.pose[2]
    for _ in range(int(a.seconds / dt)):
        raw = bridge.step(0.0, a.w)
    turned = (raw.pose[2] - yaw0 + math.pi) % (2 * math.pi) - math.pi
    print(f"yaw changed by {turned:.2f} rad (expected ~{a.w * a.seconds:.2f})")

    bridge.stop()
    time.sleep(0.5)
    raw = bridge.step(0.0, 0.0)
    print("measured vel after stop:", np.round(raw.vel, 3))
    bridge.close()
    print("OK")


if __name__ == "__main__":
    main()
