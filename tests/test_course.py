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
        remote = dict(cfg["remote"])
        assert remote.pop("timeout_s") == 180.0        # resets round the boxes take longer
        assert remote == {k: v for k, v in base["remote"].items() if k != "timeout_s"}
        assert cfg["task"]["reward"] == base["task"]["reward"]
        start = dict(cfg["task"]["start"])
        if name == "gazebo_course":   # the Gazebo course jitters the start by up to 3 cm, like the robot's resets
            assert start.pop("box") == [-0.03, 0.03, -0.03, 0.03]
            start["box"] = base["task"]["start"]["box"]
        assert start == base["task"]["start"]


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
    for name in ("gazebo_course_demo", "real_course_demo", "gazebo_course_demo4", "real_course_demo4"):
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


def test_course_layout_as_built_reaches_every_demo_goal_and_goal_5_needs_the_detour():
    from tb3_dreamer.env.reach import ReachMap
    t = load_config("configs/env/real_course_demo.yaml")["task"]
    seq = t["goal"]["sequence"]
    assert seq[-1] == [1.10, 0.00]                   # goal 5: straight ahead, behind box 1
    reach = ReachMap(t["bounds"], t["obstacles"], t["goal"]["path_clearance"], t["start"]["pose"][:2])
    assert all(reach.reachable(g[0], g[1], t["goal_radius"]) for g in seq)
    # with the old +-1.0 m bounds there is no way round box 1 to it
    old = ReachMap([-1.0, 1.0, -1.0, 1.0], t["obstacles"], t["goal"]["path_clearance"], (0.0, 0.0))
    assert not old.reachable(1.10, 0.00, t["goal_radius"])
    # the focus goals are the demo goals
    assert t["goal"]["focus"]["goals"] == seq


def test_focus_goals_are_drawn_near_the_chosen_spots():
    cfg = course_mock_cfg(True)
    spots = [[-0.6, 0.65], [0.8, -0.6]]
    cfg["task"]["goal"]["focus"] = {"prob": 1.0, "jitter": 0.1, "goals": spots}
    env = TurtleBot3NavEnv(cfg, seed=0)
    goals = [env.reset()[1]["goal"] for _ in range(60)]
    env.close()
    near = [min(max(abs(gx - sx), abs(gy - sy)) for sx, sy in spots) for gx, gy in goals]
    assert max(near) <= 0.1 + 1e-9
    assert {min(range(2), key=lambda i: abs(gx - spots[i][0])) for gx, _ in goals} == {0, 1}   # both spots used

    cfg["task"]["goal"]["focus"]["prob"] = 0.0      # off: the usual random goals
    env = TurtleBot3NavEnv(cfg, seed=0)
    goals = [env.reset()[1]["goal"] for _ in range(60)]
    env.close()
    assert sum(1 for gx, gy in goals if min(max(abs(gx - sx), abs(gy - sy)) for sx, sy in spots) <= 0.1) < 30


def test_focus_goals_that_no_path_reaches_are_skipped():
    cfg = course_mock_cfg(True)
    cfg["task"]["goal"]["focus"] = {"prob": 1.0, "jitter": 0.05, "goals": [[0.55, 0.60]]}   # walled off
    env = TurtleBot3NavEnv(cfg, seed=0)
    goals = [env.reset()[1]["goal"] for _ in range(20)]
    env.close()
    assert all(not (gx > 0.45 and gy > 0.45) for gx, gy in goals)   # fell back to random reachable goals


def _legs_clear(points, boxes, clearance):
    from tb3_dreamer.env.reach import box_distance
    for (ax, ay), (bx, by) in zip(points[:-1], points[1:]):
        for t in [i / 40 for i in range(41)]:
            if box_distance(ax + t * (bx - ax), ay + t * (by - ay), boxes) < clearance:
                return False
    return True


def test_way_back_from_behind_box_1_goes_round_it():
    from tb3_dreamer.env.reach import ReachMap
    t = load_config("configs/env/real_course.yaml")["task"]
    clearance = t["goal"]["path_clearance"]
    reach = ReachMap(t["bounds"], t["obstacles"], clearance, (0.0, 0.0))
    path = reach.path_from(1.10, 0.00)
    assert path[-1] == (0.0, 0.0) and len(path) >= 2          # waypoints, then the start
    assert min(y for _, y in path) < -0.5                     # round box 1 on its right side
    assert _legs_clear([(1.10, 0.00)] + path, t["obstacles"], clearance - 0.03)
    # from open floor the straight line is clear: no waypoints before the start
    assert reach.path_from(-0.60, -0.60) == [(0.0, 0.0)]
    # from closer to a box than the clearance (a collision): first to free space, then home
    path = reach.path_from(0.40, -0.25)
    assert _legs_clear(path, t["obstacles"], clearance - 0.03)


def test_env_sends_the_way_back_with_the_reset():
    from tb3_dreamer.env.mock import MockBridge

    class RoutedMock(MockBridge):
        accepts_via = True

        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.vias = []

        def reset(self, start_pose, goal_xy, via=None):
            self.vias.append(via)
            return super().reset(start_pose, goal_xy)

    cfg = course_mock_cfg(True)
    cfg["task"]["reset_route"] = True
    bridge = RoutedMock(cfg, seed=0)
    env = TurtleBot3NavEnv(cfg, bridge=bridge, seed=0)
    env.reset()
    assert bridge.vias == [None]                               # nothing to come back from yet
    env._last_pose = [1.0, -0.2, 0.0]                          # as if an episode ended behind box 1 (old layout)
    route = env.return_route([0.0, 0.0, 0.0])
    assert route and min(y for _, y in route) < -0.4
    env.reset(options={"start": [0.0, 0.0, 0.0]})
    assert bridge.vias[-1] == route
    cfg["task"]["reset_route"] = False                         # off: plain resets
    assert TurtleBot3NavEnv(cfg, bridge=RoutedMock(cfg, seed=0), seed=0).return_route([0, 0, 0]) is None
    env.close()


def test_focus_weights_pick_the_heavier_goal_more_often():
    cfg = course_mock_cfg(True)
    spots = [[-0.6, -0.6], [0.0, -0.75]]
    cfg["task"]["goal"]["focus"] = {"prob": 1.0, "jitter": 0.0, "goals": spots, "weights": [1, 4]}
    env = TurtleBot3NavEnv(cfg, seed=0)
    goals = [list(env.reset()[1]["goal"]) for _ in range(200)]
    env.close()
    heavy = sum(1 for g in goals if g == spots[1])
    assert 0.7 < heavy / len(goals) < 0.9                  # 4/5 expected
    assert t_course_focus_weights_match_goals()


def t_course_focus_weights_match_goals():
    f = load_config("configs/env/course_layout.yaml")["task"]["goal"]["focus"]
    return len(f["weights"]) == len(f["goals"])


def _without(cfg, *paths):
    import copy
    cfg = copy.deepcopy(cfg)
    cfg.pop("_source", None)
    for path in paths:
        d = cfg
        *head, last = path.split(".")
        for k in head:
            d = d[k]
        d.pop(last)
    return cfg


def test_four_goal_demo_is_the_demo_without_goal_3():
    for world in ("real", "gazebo"):
        five = load_config(f"configs/env/{world}_course_demo.yaml")
        four = load_config(f"configs/env/{world}_course_demo4.yaml")
        seq = five["task"]["goal"]["sequence"]
        assert seq[2] == [-0.70, 0.65]                     # goal 3, back-left past box 2
        assert four["task"]["goal"]["sequence"] == seq[:2] + seq[3:]
        assert _without(four, "task.goal.sequence") == _without(five, "task.goal.sequence")


def test_goal3_practice_puts_most_goals_at_goals_3_and_5():
    real, practice = load_config("configs/env/real_course.yaml"), load_config("configs/env/real_course_goal3.yaml")
    focus = practice["task"]["goal"]["focus"]
    assert focus["goals"][2] == [-0.70, 0.65] and len(focus["weights"]) == len(focus["goals"])
    # only the goal mix differs from the usual course fine-tune
    assert _without(practice, "task.goal.focus.prob", "task.goal.focus.weights") == \
        _without(real, "task.goal.focus.prob", "task.goal.focus.weights")
    # the Gazebo rehearsal starts like the robot: on the mark, facing +x
    sim = load_config("configs/env/gazebo_course_goal3.yaml")
    assert sim["task"]["start"] == real["task"]["start"]
    assert sim["task"]["goal"] == practice["task"]["goal"]

    t = practice["task"]
    cfg = load_config("configs/env/mock.yaml", {
        "task.obstacles": t["obstacles"], "task.bounds": t["bounds"], "task.goal": t["goal"],
        "task.start": {"pose": [0.0, 0.0, 0.0], "box": None, "random_yaw": False}})
    env = TurtleBot3NavEnv(cfg, seed=0)
    goals = [env.reset()[1]["goal"] for _ in range(400)]
    env.close()
    near3 = sum(1 for gx, gy in goals if abs(gx + 0.70) <= 0.1 + 1e-9 and abs(gy - 0.65) <= 0.1 + 1e-9)
    assert 0.36 < near3 / len(goals) < 0.54                 # 0.8 x 10/18 = 44 %, plus a few random goals there
    near5 = sum(1 for gx, gy in goals if abs(gx - 1.10) <= 0.1 + 1e-9 and abs(gy) <= 0.1 + 1e-9)
    assert 0.15 < near5 / len(goals) < 0.30                 # 0.8 x 5/18 = 22 %
