import math

import numpy as np
import pytest

from tb3_dreamer.config import load_config
from tb3_dreamer.env.mock import MockBridge, raycast


@pytest.fixture
def cfg():
    return load_config("configs/env/mock.yaml", {"mock.lidar_noise": 0.0, "mock.vel_lag": 0.0})


def test_raycast_square_room():
    segs = np.array([(-2, -2, 2, -2), (2, -2, 2, 2), (2, 2, -2, 2), (-2, 2, -2, -2)], dtype=float)
    dirs = np.array([[1, 0], [0, 1], [-1, 0], [0, -1], [math.cos(math.pi / 4), math.sin(math.pi / 4)]])
    d = raycast(np.array([0.0, 0.0]), dirs, segs, 10.0)
    assert np.allclose(d[:4], 2.0)
    assert np.isclose(d[4], 2 * math.sqrt(2))
    d = raycast(np.array([1.0, 0.5]), dirs[:4], segs, 10.0)
    assert np.allclose(d, [1.0, 1.5, 3.0, 2.5])


def test_lidar_geometry_at_origin(cfg):
    b = MockBridge(cfg, seed=0)
    raw = b.reset([0.0, 0.0, 0.0], [1.0, 1.0])
    n = len(raw.ranges)
    assert n == cfg["mock"]["n_beams"]
    assert np.isclose(raw.ranges[0], 2.0)              # forward: east wall
    assert np.isclose(raw.ranges[n // 4], 2.0)         # left (CCW 90 deg): north wall
    assert np.isclose(raw.ranges[n // 2], 2.0)         # behind
    assert np.isclose(raw.ranges[n // 8], 2 * math.sqrt(2), atol=0.05)
    assert not raw.collision


def test_drive_into_wall_sets_collision(cfg):
    b = MockBridge(cfg, seed=0)
    b.reset([1.5, 0.0, 0.0], [0.0, 0.0])
    raw = None
    for _ in range(100):
        raw = b.step(0.2, 0.0)
        if raw.collision:
            break
    assert raw.collision
    assert raw.pose[0] < 2.0 - cfg["mock"]["robot_radius"] + 1e-6
    assert raw.ranges[0] >= 0.0


def test_rotation_in_place(cfg):
    b = MockBridge(cfg, seed=0)
    b.reset([0.0, 0.0, 0.0], [1.0, 0.0])
    for _ in range(10):
        raw = b.step(0.0, 1.0)
    assert np.isclose(raw.pose[2], 1.0, atol=1e-6)
    assert np.allclose(raw.pose[:2], 0.0)


def test_is_free_respects_walls_and_obstacles(cfg):
    cfg["mock"]["obstacles"] = [[1.0, 1.0, 0.5, 0.5]]
    b = MockBridge(cfg, seed=0)
    assert b.is_free(0.0, 0.0)
    assert not b.is_free(1.95, 0.0)
    assert not b.is_free(1.0, 1.0)
    assert b.is_free(-1.0, -1.0)


def test_render_shape(cfg):
    b = MockBridge(cfg, seed=0)
    b.reset([0.0, 0.0, 0.0], [1.0, 1.0])
    img = b.render()
    assert img.shape == (96, 96, 3) and img.dtype == np.uint8
