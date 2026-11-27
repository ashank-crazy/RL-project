"""The obstacle course: config inheritance, goals clear of the boxes, the demo goal sequence. Mock backend only."""

import math

from tb3_dreamer.config import load_config
from tb3_dreamer.env.gym_env import TurtleBot3NavEnv


def box_gap(x, y, box):
    cx, cy, w, h = box
    return math.hypot(max(abs(x - cx) - w / 2, 0.0), max(abs(y - cy) - h / 2, 0.0))


def test_course_configs_inherit_task_and_layout():
    layout = load_config("configs/env/course_layout.yaml")["task"]
    for name, parent in (("gazebo_course", "gazebo"), ("real_course", "real")):
        cfg = load_config(f"configs/env/{name}.yaml")
        base = load_config(f"configs/env/{parent}.yaml")
        assert "base" not in cfg
        assert cfg["task"]["obstacles"] == layout["obstacles"]
        assert cfg["task"]["bounds"] == layout["bounds"]
        assert cfg["task"]["goal"]["box"] == layout["goal"]["box"]
        # everything else comes from the parent: speeds, lidar, rewards, the remote endpoint, start pose
        assert cfg["control"] == base["control"] and cfg["obs"] == base["obs"]
        assert cfg["remote"] == base["remote"] and cfg["task"]["reward"] == base["task"]["reward"]
        assert cfg["task"]["start"] == base["task"]["start"]


def test_course_goals_stay_clear_of_the_boxes():
    cfg = load_config("configs/env/mock.yaml", {
        "task.obstacles": [[0.6, 0.0, 0.3, 0.3], [0.0, 0.6, 0.3, 0.3]],
        "task.goal": {"fixed": None, "box": [-0.8, 0.8, -0.8, 0.8], "min_dist": 0.55, "obstacle_clearance": 0.4},
        "task.start": {"pose": [0.0, 0.0, 0.0], "box": None, "random_yaw": True},
        "task.bounds": [-1.0, 1.0, -1.0, 1.0]})
    env = TurtleBot3NavEnv(cfg, seed=0)
    assert len(env.bridge.obstacles) == 2      # the mock takes the course boxes when mock.obstacles is empty
    for _ in range(40):
        _, info = env.reset()
        gx, gy = info["goal"]
        assert all(box_gap(gx, gy, b) >= 0.4 for b in cfg["task"]["obstacles"])
        assert math.hypot(gx, gy) >= 0.55
    env.close()


def test_demo_goal_sequence_cycles():
    seq = [[0.5, -0.5], [-0.6, 0.0], [0.7, 0.6]]
    env = TurtleBot3NavEnv("configs/env/mock.yaml", seed=0, overrides={"task.goal.sequence": seq})
    goals = [list(env.reset()[1]["goal"]) for _ in range(5)]
    assert goals == [seq[0], seq[1], seq[2], seq[0], seq[1]]
    env.close()
