"""Drive the robot back to its start pose through the robot server.

It is the same reset the robot server runs between episodes: on the real robot (or `mode: real` in Gazebo) it
drives back to the start within auto_reset.pos_tol, re-anchors odometry on the lidar and drives home again if
that moved the pose; in Gazebo mode it teleports. Used at the end of a demo (`--run.home_at_end True`) and by
scripts/go_home.py.
"""

from __future__ import annotations

from tb3_dreamer.config import load_config
from tb3_dreamer.env.reach import ReachMap
from tb3_dreamer.env.remote import RemoteBridge


def go_home(config, overrides=None, bridge=None):
    """Reset the robot to task.start.pose of the env `config`; returns the pose the server reports afterwards."""
    cfg = load_config(config, overrides)
    if cfg.get("backend") != "remote":
        raise ValueError(f"go_home needs the remote backend (a robot server), not {cfg.get('backend')!r}")
    t = cfg["task"]
    start = [float(v) for v in (t["start"].get("pose") or [0.0, 0.0, 0.0])]
    bridge = bridge if bridge is not None else RemoteBridge(cfg)
    try:
        via = None
        if t.get("reset_route") and t.get("obstacles"):
            # where the robot is now (a zero-velocity step), then a way back round the boxes
            pose = bridge.step(0.0, 0.0).pose
            clearance = float(t["goal"].get("path_clearance", t["collision_dist"]))
            via = ReachMap(t["bounds"], t["obstacles"], clearance, start[:2]).path_from(pose[0], pose[1])[:-1]
        raw = bridge.reset(start, None, via=via) if via else bridge.reset(start, None)
    finally:
        bridge.close()
    return [float(v) for v in raw.pose]
