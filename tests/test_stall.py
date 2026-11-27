"""Stalled-motor detection in the robot server. No ROS needed."""

import tb3_dreamer.robot_server.server as server_mod
from tb3_dreamer.robot_server.server import RobotServer
from tb3_dreamer.robot_server.stall import StallDetector


class FakeNode:
    """Just enough of RobotNode for RobotServer._dispatch, with a clock that advances on sleep."""

    def __init__(self, responds=True):
        self.t, self.responds, self.cmd, self.stops = 0.0, responds, (0.0, 0.0), 0

    def command(self, v, w):
        self.cmd = (v, w)

    def stop(self):
        self.cmd = (0.0, 0.0)
        self.stops += 1

    def sleep(self, dt):
        self.t += dt

    def front_min(self, cone):
        return 3.0

    def observe(self, stale_after):
        vel = list(self.cmd) if self.responds else [0.0, 0.0]
        return {"t": self.t, "ranges": [], "angle_min": 0.0, "angle_inc": 0.0, "pose": [0.0, 0.0, 0.0],
                "vel": vel, "collision": False, "stale": False}

    def get_logger(self):
        return self

    def info(self, *a):
        pass

    error = warn = info


class FakeReset:
    def reset(self, start, goal):
        return {"reset": True}


def make_server(node, monkeypatch):
    monkeypatch.setattr(server_mod.time, "monotonic", lambda: node.t)
    cfg = {"control_dt": 0.1, "limits": {"v_max": 0.1, "w_max": 0.5},
           "stall": {"stall_s": 2.0, "min_cmd_v": 0.03, "min_cmd_w": 0.2, "moving_v": 0.01, "moving_w": 0.05}}
    return RobotServer(cfg, node, FakeReset())


def test_server_keeps_stepping_a_responsive_robot(monkeypatch):
    srv = make_server(FakeNode(responds=True), monkeypatch)
    assert all(srv._dispatch({"cmd": "step", "v": 0.1, "w": 0.2})["ok"] for _ in range(100))


def test_server_refuses_steps_once_the_motors_stop(monkeypatch):
    node = FakeNode(responds=False)
    srv = make_server(node, monkeypatch)
    replies = [srv._dispatch({"cmd": "step", "v": 0.1, "w": 0.0}) for _ in range(25)]
    assert all(r["ok"] for r in replies[:19])
    assert not replies[20]["ok"] and "no motion" in replies[20]["error"]
    assert node.cmd == (0.0, 0.0) and node.stops >= 1
    # latched: no more steps or resets until the server restarts; info reports the fault
    assert not srv._dispatch({"cmd": "reset", "start": None, "goal": None})["ok"]
    assert srv._dispatch({"cmd": "info"})["info"]["fault"]
    assert srv._dispatch({"cmd": "stop"})["ok"]


def run(det, steps, cmd, meas, stale=False, t0=0.0, dt=0.1):
    out = None
    for i in range(steps):
        r = det.update(t0 + i * dt, cmd, meas, stale)
        out = out or r
    return out


def test_moving_robot_never_fires():
    d = StallDetector(stall_s=2.0)
    assert run(d, 300, (0.10, 0.3), (0.09, 0.28)) is None


def test_torque_off_fires_after_stall_time():
    d = StallDetector(stall_s=2.0)
    assert run(d, 19, (0.10, 0.0), (0.0, 0.0)) is None           # 1.8 s: not yet
    assert "no motion" in d.update(2.0, (0.10, 0.0), (0.0, 0.0), False)


def test_turning_in_place_with_dead_motors_fires():
    d = StallDetector(stall_s=2.0)
    assert run(d, 25, (0.0, 0.5), (0.0, 0.0)) is not None


def test_zigzag_and_small_commands_do_not_fire():
    d = StallDetector(stall_s=2.0)
    # the measured turn rate passes through zero at each reversal; brief, so no stall
    for i in range(200):
        w = 0.5 if (i // 5) % 2 else -0.5
        meas_w = 0.0 if i % 5 == 0 else w * 0.8
        assert d.update(i * 0.1, (0.05, w), (0.04, meas_w), False) is None
    # commanding (almost) nothing while standing still is fine
    assert run(d, 100, (0.0, 0.05), (0.0, 0.0), t0=30.0) is None


def test_motion_or_reset_restarts_the_count():
    d = StallDetector(stall_s=2.0)
    run(d, 15, (0.10, 0.0), (0.0, 0.0))                         # 1.5 s stuck
    d.update(1.5, (0.10, 0.0), (0.08, 0.0), False)               # it moves
    assert run(d, 15, (0.10, 0.0), (0.0, 0.0), t0=1.6) is None   # another 1.5 s: still fine
    d.reset()
    assert run(d, 15, (0.10, 0.0), (0.0, 0.0), t0=3.2) is None


def test_stale_observations_fire():
    d = StallDetector(stall_s=2.0)
    assert run(d, 19, (0.10, 0.0), (0.0, 0.0), stale=True) is None
    assert "stale" in d.update(2.0, (0.10, 0.0), (0.0, 0.0), True)
