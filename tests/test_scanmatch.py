"""Lidar re-anchoring (scan matching) against scans from the mock's raycaster. No ROS needed."""

import math

import numpy as np

from tb3_dreamer.config import load_config
from tb3_dreamer.env.mock import MockBridge
from tb3_dreamer.robot_server.scanmatch import ReAnchor, origin_for, relative_pose

COURSE = [[0.6, 0.0, 0.3, 0.3], [0.0, 0.6, 0.3, 0.3]]
CFG = {"min_range": 0.25, "max_range": 6.0, "min_inlier_frac": 0.5, "max_residual": 0.05,
       "max_correction_m": 0.6, "max_correction_deg": 30, "min_correction_m": 0.02, "min_correction_deg": 1.5}


def room_scan(pose, seed=0, dropout=0.3, person=False):
    """A lidar scan at `pose` in the 4 m mock arena with the course boxes, LDS-02-like: noise and missing beams."""
    cfg = load_config("configs/env/mock.yaml", {"mock.obstacles": COURSE, "mock.lidar_noise": 0.01})
    bridge = MockBridge(cfg, seed=seed)
    raw = bridge.reset(list(pose), [1.5, 1.5])
    r = np.asarray(raw.ranges, dtype=np.float64).copy()
    rng = np.random.default_rng(seed)
    r[rng.random(len(r)) < dropout] = np.nan
    if person:                       # someone standing 0.6 m away, filling a 30 deg sector
        n = len(r)
        r[int(n * 0.30):int(n * 0.30) + n // 12] = 0.6
    return {"ranges": r, "angle_min": raw.angle_min, "angle_inc": raw.angle_inc}


def reanchor_with_reference():
    ra = ReAnchor(CFG)
    for s in range(3):
        ra.add_reference(room_scan((0.0, 0.0, 0.0), seed=s), (0.0, 0.0, 0.0))
    return ra


def test_origin_for_inverts_relative_pose():
    raw, true = (1.3, -0.4, 2.0), (0.2, 0.1, -0.3)
    assert np.allclose(relative_pose(origin_for(raw, true), raw), true)


def test_recovers_drift_from_odometry():
    ra = reanchor_with_reference()
    true = (0.18, -0.12, math.radians(9))
    est = ra.estimate(room_scan(true, seed=7), odom_pose=(0.0, 0.0, 0.0))   # odometry thinks it is home
    assert est["ok"] and est["apply"], est
    assert math.hypot(est["pose"][0] - true[0], est["pose"][1] - true[1]) < 0.02
    assert abs(est["pose"][2] - true[2]) < math.radians(1.0)


def test_small_error_is_left_alone_and_a_person_does_not_spoil_the_fit():
    ra = reanchor_with_reference()
    est = ra.estimate(room_scan((0.005, 0.0, 0.0), seed=9, person=True), odom_pose=(0.0, 0.0, 0.0))
    assert est["ok"] and not est["apply"], est


def test_rejects_a_scan_that_does_not_match():
    ra = reanchor_with_reference()
    rng = np.random.default_rng(3)
    junk = {"ranges": rng.uniform(0.3, 3.0, 360), "angle_min": 0.0, "angle_inc": 2 * math.pi / 360}
    est = ra.estimate(junk, odom_pose=(0.0, 0.0, 0.0))
    assert not est["ok"] and "match" in est["reason"]
