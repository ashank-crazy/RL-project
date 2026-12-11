"""go_home: one reset to the config's start pose through the robot server, then stop. No ROS needed."""

import math

import pytest

from tb3_dreamer.config import load_config
from tb3_dreamer.env.home import go_home
from test_remote import FakeServer


def test_go_home_resets_to_the_start_pose_then_stops(monkeypatch):
    server = FakeServer(load_config("configs/env/mock.yaml", {"mock.lidar_noise": 0.0}))
    seen = []
    reset = server.bridge.reset

    def record(start, goal):
        seen.append((start, goal))
        return reset(start, goal)

    server.bridge.reset = record
    server.start()
    monkeypatch.setenv("TB3_REMOTE_HOST", "127.0.0.1")
    monkeypatch.setenv("TB3_REMOTE_PORT", str(server.port))
    x, y, yaw = go_home("configs/env/real_course.yaml")
    assert seen == [([0.0, 0.0, 0.0], None)]
    # the course plans a way back round the boxes: it reads the pose first (a zero-velocity step)
    assert server.requests == ["info", "step", "reset", "stop"]
    assert math.hypot(x, y) < 1e-6 and abs(yaw) < 1e-6


def test_go_home_needs_a_robot_server():
    with pytest.raises(ValueError):
        go_home("configs/env/mock.yaml")
