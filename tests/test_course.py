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


COURSE_BOXES = [[0.6, 0.0, 0.3, 0.3], [0.0, 0.6, 0.3, 0.3]]


def course_mock_cfg(require_path):
    return load_config("configs/env/mock.yaml", {
        "task.obstacles": COURSE_BOXES,
        "task.goal": {"fixed": None, "box": [-0.8, 0.8, -0.8, 0.8], "min_dist": 0.55, "obstacle_clearance": 0.4,
                      "require_path": require_path, "path_clearance": 0.4},
        "task.start": {"pose": [0.0, 0.0, 0.0], "box": None, "random_yaw": True},
        "task.bounds": [-1.0, 1.0, -1.0, 1.0]})


def test_reach_map_walls_off_the_pocket_between_the_boxes():
    from tb3_dreamer.env.reach import ReachMap
    for clearance in (0.35, 0.4):
        reach = ReachMap([-1.0, 1.0, -1.0, 1.0], COURSE_BOXES, clearance, (0.0, 0.0))
        assert reach.start_free
        assert not reach.reachable(0.55, 0.60, 0.2)   # the old demo goal 1: gap too narrow, way round out of bounds
        assert not reach.reachable(0.85, 0.85, 0.2)
        for goal in ((0.8, -0.6), (-0.6, 0.65), (-0.6, -0.6), (0.0, -0.75)):
            assert reach.reachable(*goal, 0.2), goal
    open_area = ReachMap([-1.0, 1.0, -1.0, 1.0], [], 0.35, (0.0, 0.0))
    assert open_area.reachable(0.55, 0.60, 0.2) and open_area.reachable(0.9, 0.9, 0.2)


def test_sampler_skips_walled_off_goals_only_when_asked():
    in_pocket = {}
    for require_path in (False, True):
        env = TurtleBot3NavEnv(course_mock_cfg(require_path), seed=0)
        goals = [env.reset()[1]["goal"] for _ in range(300)]
        in_pocket[require_path] = sum(1 for gx, gy in goals if gx > 0.45 and gy > 0.45)
        env.close()
    assert in_pocket[False] > 0     # ~7 % of draws without the check
    assert in_pocket[True] == 0


def test_demo_goals_can_be_reached():
    from tb3_dreamer.env.reach import ReachMap
    for name in ("gazebo_course_demo", "real_course_demo"):
        t = load_config(f"configs/env/{name}.yaml")["task"]
        assert t["goal"]["require_path"]
        reach = ReachMap(t["bounds"], t["obstacles"], t["goal"]["path_clearance"], t["start"]["pose"][:2])
        for goal in t["goal"]["sequence"]:
            assert reach.reachable(goal[0], goal[1], t["goal_radius"]), (name, goal)


def test_unreachable_sequence_goal_warns_once():
    import pytest
    cfg = course_mock_cfg(True)
    cfg["task"]["goal"]["sequence"] = [[0.55, 0.60], [-0.6, -0.6]]
    env = TurtleBot3NavEnv(cfg, seed=0)
    with pytest.warns(UserWarning, match="cannot be reached"):
        env.reset()
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        env.reset()
        env.reset()    # the same unreachable goal again: no second warning
    env.close()
