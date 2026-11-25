import math

import numpy as np
import pytest

from tb3_dreamer.config import load_config
from tb3_dreamer.env.core import LidarProcessor, NavTask, RawObs, goal_features


def make_raw(ranges, pose=(0.0, 0.0, 0.0), n=None, collision=False, stale=False):
    ranges = np.asarray(ranges, dtype=np.float32)
    return RawObs(t=0.0, ranges=ranges, angle_min=0.0, angle_inc=2 * math.pi / len(ranges),
                  pose=np.asarray(pose, dtype=float), collision=collision, stale=stale)


def test_lidar_binning_front_centre_and_min_pool():
    proc = LidarProcessor(n_bins=36, max_range=3.5, min_range=0.12, front_cone_deg=60)
    ranges = np.full(360, 3.5, np.float32)
    ranges[0] = 1.0            # straight ahead
    ranges[90] = 0.5           # 90 deg CCW (left)
    ranges[359] = 0.8          # just right of forward, same bin as beam 0
    ranges[200] = np.inf       # no return -> max range
    ranges[201] = 0.0          # invalid -> max range
    bins, min_r, front_min = proc(make_raw(ranges))
    assert bins.shape == (36,)
    assert np.isclose(bins[18], 0.8 / 3.5)           # forward bin, min-pooled
    assert np.isclose(bins[27], 0.5 / 3.5)           # +90 deg -> bin 18 + 9
    assert np.isclose(min_r, 0.5)
    assert np.isclose(front_min, 0.8)
    assert np.isclose(bins[2], 1.0)                  # beams 200/201 (-160 deg) -> bin 2; inf/0 are not obstacles


def test_lidar_binning_lds02_scan():
    # Shape of an LDS-02 scan on the lab robot: ~220-244 beams (varies per scan) from ~0 to 2*pi, about 30%
    # NaN, and the driver reports range_min 0 / range_max 100, so validity comes from our config.
    n, angle_min, angle_inc = 244, 0.013, 0.02572
    ranges = np.full(n, 2.0, np.float32)
    ranges[::3] = np.nan                     # no return
    ranges[1] = 0.6                          # ~0.05 rad left of forward
    ranges[n - 1] = 0.4                      # ~0.03 rad right of forward (angle ~6.27 rad wraps to ~-0.03)
    ranges[61] = 0.05                        # below min_range: not an obstacle
    raw = RawObs(t=0.0, ranges=ranges, angle_min=angle_min, angle_inc=angle_inc, pose=np.zeros(3))
    proc = LidarProcessor(n_bins=36, max_range=3.5, min_range=0.12, front_cone_deg=70)
    bins, min_r, front_min = proc(raw)
    assert bins.shape == (36,) and np.all(np.isfinite(bins))
    assert np.isclose(bins[18], 0.4 / 3.5)   # both near-forward beams land in the forward bin
    assert np.isclose(front_min, 0.4)
    assert np.isclose(min_r, 0.4)
    assert abs(proc.last_min_deg - math.degrees(angle_min + (n - 1) * angle_inc - 2 * math.pi)) < 1e-3
    assert np.all(bins <= 1.0)


def test_lidar_dropout():
    ranges = np.full(360, 1.0, np.float32)
    off = LidarProcessor(n_bins=36, max_range=3.5, min_range=0.12, front_cone_deg=60)
    bins, min_r, _ = off(make_raw(ranges))
    assert np.allclose(bins, 1.0 / 3.5) and np.isclose(min_r, 1.0)
    full = LidarProcessor(n_bins=36, max_range=3.5, min_range=0.12, front_cone_deg=60, dropout=1.0)
    bins, min_r, _ = full(make_raw(ranges))
    assert np.allclose(bins, 1.0) and np.isclose(min_r, 3.5)         # every beam dropped: nothing seen
    assert np.all(ranges == 1.0)                                       # the input scan is not modified
    part = LidarProcessor(n_bins=360, max_range=3.5, min_range=0.12, front_cone_deg=60, dropout=0.3)
    part.rng = np.random.default_rng(0)
    bins, _, _ = part(make_raw(ranges))
    assert 0.2 < np.mean(bins == 1.0) < 0.4                            # about 30% of 1-beam bins lost


def test_goal_features():
    dist, heading, f = goal_features([0.0, 0.0, 0.0], [1.0, 1.0], 4.0)
    assert np.isclose(dist, math.sqrt(2))
    assert np.isclose(heading, math.pi / 4)
    assert np.allclose(f, [math.sqrt(2) / 4, math.cos(math.pi / 4), math.sin(math.pi / 4)])
    _, heading, _ = goal_features([0.0, 0.0, math.pi], [1.0, 0.0], 4.0)
    assert np.isclose(abs(heading), math.pi)


@pytest.fixture
def task():
    return NavTask(load_config("configs/env/mock.yaml"))


def test_action_mapping(task):
    assert task.action_to_cmd([-1, 0]) == (0.0, 0.0)
    v, w = task.action_to_cmd([1, 1])
    assert np.isclose(v, task.v_max) and np.isclose(w, task.w_max)
    v, w = task.action_to_cmd([5, -5])   # clipped
    assert np.isclose(v, task.v_max) and np.isclose(w, -task.w_max)
    assert np.allclose(task.cmd_to_normalised(task.v_max, -task.w_max), [1.0, -1.0])


def test_progress_reward_and_goal_bonus(task):
    far = np.full(360, 3.5)
    obs, info = task.reset(make_raw(far, pose=(0, 0, 0)), goal=[1.0, 0.0])
    assert obs["lidar"].shape == (36,) and obs["goal"].shape == (3,) and obs["vel"].shape == (2,)
    obs, r, term, trunc, info = task.step(make_raw(far, pose=(0.2, 0, 0)), (0.2, 0.0))
    assert r > 0 and not term and not trunc
    assert np.isclose(r, 5.0 * 0.2 - 0.01)
    obs, r, term, trunc, info = task.step(make_raw(far, pose=(0.9, 0, 0)), (0.2, 0.0))
    assert term and info["success"] and r > 5.0


def test_collision_terminates_with_penalty(task):
    far = np.full(360, 3.5)
    task.reset(make_raw(far), goal=[1.0, 1.0])
    close = far.copy()
    close[5] = 0.15   # below collision_dist (0.18) but a valid reading (>= min_range 0.12)
    obs, r, term, trunc, info = task.step(make_raw(close), (0.2, 0.0))
    assert term and info["collision"] and r < -5.0
    task.reset(make_raw(far), goal=[1.0, 1.0])
    obs, r, term, trunc, info = task.step(make_raw(far, collision=True), (0.2, 0.0))
    assert term and info["collision"]


def test_out_of_bounds_ends_episode():
    task = NavTask(load_config("configs/env/mock.yaml", {"task.bounds": [-0.5, 0.5, -0.5, 0.5]}))
    far = np.full(360, 3.5)
    task.reset(make_raw(far), goal=[0.45, 0.45])
    obs, r, term, trunc, info = task.step(make_raw(far, pose=(0.3, 0.0, 0.0)), (0.2, 0.0))
    assert not term and not info["out_of_bounds"]
    # within goal_radius of the goal, but outside the bounds: a failure, not a success
    obs, r, term, trunc, info = task.step(make_raw(far, pose=(0.3, 0.6, 0.0)), (0.2, 0.0))
    assert term and info["out_of_bounds"] and not info["success"] and r < -5.0


def test_truncation_at_max_steps(task):
    far = np.full(360, 3.5)
    task.reset(make_raw(far), goal=[1.5, 1.5])
    for i in range(task.max_steps):
        obs, r, term, trunc, info = task.step(make_raw(far), (0.0, 0.0))
        assert not term
    assert trunc and info["steps"] == task.max_steps


def test_safety_filter(task):
    assert task.safety_filter(0.2, 0.5, front_min=0.1, stale=False) == (0.0, 0.5, True)
    assert task.safety_filter(0.2, 0.5, front_min=1.0, stale=False) == (0.2, 0.5, False)
    assert task.safety_filter(0.2, 0.5, front_min=1.0, stale=True) == (0.0, 0.0, True)
