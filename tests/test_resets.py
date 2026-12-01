"""RealReset's drive back, with waypoints, on a kinematic stand-in for the ROS node. No ROS needed."""

import math

from tb3_dreamer.robot_server.resets import RealReset


class _Log:
    def __init__(self):
        self.lines = []

    def info(self, msg):
        self.lines.append(msg)

    warn = info


class KinematicNode:
    """Just enough of RobotNode: commands move a unicycle pose; no obstacles in sight."""

    def __init__(self, pose):
        self.p = list(pose)
        self.cmd = (0.0, 0.0)
        self.trace = [tuple(self.p)]
        self.log = _Log()

    def get_logger(self):
        return self.log

    def stop(self):
        self.cmd = (0.0, 0.0)

    def command(self, v, w):
        self.cmd = (v, w)

    def sleep(self, dt):
        v, w = self.cmd
        self.p[0] += v * dt * math.cos(self.p[2])
        self.p[1] += v * dt * math.sin(self.p[2])
        self.p[2] += w * dt
        self.trace.append(tuple(self.p))

    def pose(self):
        return tuple(self.p)

    def front_min(self, cone_deg):
        return math.inf

    def side_clearance(self):
        return math.inf, math.inf

    def observe(self, stale_after):
        return {"pose": list(self.p)}


def test_drive_back_passes_the_waypoints_then_stops_on_the_start():
    cfg = {"real": {"auto_reset": {"pos_tol": 0.03, "yaw_tol": 0.08, "via_tol": 0.10, "timeout_s": 120}},
           "control_dt": 0.1}
    node = KinematicNode([1.10, 0.0, math.pi])
    reset = RealReset(node, cfg)
    via = [[1.10, -0.60], [0.40, -0.60]]
    reset.reset([0.0, 0.0, 0.0], None, via=via)
    x, y, yaw = node.pose()
    assert math.hypot(x, y) < 0.03 and abs(math.atan2(math.sin(yaw), math.cos(yaw))) < 0.08
    for wx, wy in via:   # each waypoint was passed within via_tol
        assert min(math.hypot(px - wx, py - wy) for px, py, _ in node.trace) < 0.10 + 0.02
    assert any("via" in line for line in node.log.lines)
    # never near box 1's spot (0.48..0.61 ahead, +-0.18 sideways) on the way
    assert all(not (0.40 < px < 0.70 and abs(py) < 0.30) for px, py, _ in node.trace)


def test_drive_back_without_waypoints_is_unchanged():
    cfg = {"real": {"auto_reset": {"pos_tol": 0.03, "timeout_s": 60}}, "control_dt": 0.1}
    node = KinematicNode([-0.6, -0.6, 0.5])
    RealReset(node, cfg).reset([0.0, 0.0, 0.0], None)
    assert math.hypot(*node.pose()[:2]) < 0.03
