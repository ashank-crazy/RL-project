"""Drive the robot back to its start pose through the robot server.

It is the same reset the robot server runs between episodes: on the real robot (or `mode: real` in Gazebo) it
drives back to the start within auto_reset.pos_tol, re-anchors odometry on the lidar and drives home again if
that moved the pose; in Gazebo mode it teleports. Used at the end of a demo (`--run.home_at_end True`) and by
scripts/go_home.py.
"""

from __future__ import annotations

from tb3_dreamer.config import load_config
from tb3_dreamer.env.remote import RemoteBridge


def go_home(config, overrides=None, bridge=None):
    """Reset the robot to task.start.pose of the env `config`; returns the pose the server reports afterwards."""
    cfg = load_config(config, overrides)
    if cfg.get("backend") != "remote":
        raise ValueError(f"go_home needs the remote backend (a robot server), not {cfg.get('backend')!r}")
    start = [float(v) for v in (cfg["task"]["start"].get("pose") or [0.0, 0.0, 0.0])]
    bridge = bridge if bridge is not None else RemoteBridge(cfg)
    try:
        raw = bridge.reset(start, None)
    finally:
        bridge.close()
    return [float(v) for v in raw.pose]
