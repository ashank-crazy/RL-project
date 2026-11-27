"""ROS 2 node: sensor cache, velocity publisher with watchdog, sim-time aware sleeping."""

import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


from tb3_dreamer.robot_server.scanmatch import origin_for, relative_pose  # noqa: E402  (pure math, no ROS)


_POSE_TYPES = {
    "PoseStamped": PoseStamped,
    "PoseWithCovarianceStamped": PoseWithCovarianceStamped,
    "Odometry": Odometry,
}


class RobotNode(Node):
    def __init__(self, cfg):
        super().__init__(
            "tb3_rl_robot_server",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, bool(cfg.get("use_sim_time", False)))],
        )
        self.cfg = cfg
        topics = cfg["topics"]
        self._lock = threading.Lock()
        self._scan = None       # dict(ranges, angle_min, angle_inc, t)
        self._pose = None       # (x, y, yaw, t)
        self._raw = None        # last pose in the raw odometry frame, for re-anchoring
        self._odom_vel = (0.0, 0.0)
        self._pose_from_topic = bool(topics.get("pose"))
        # "session_start": poses are relative to where the robot was when the server started, so the task's
        # start pose (0, 0, 0) is wherever you put the robot before starting a session. On the shared robot,
        # /odom starts wherever the drivers booted and we must not reset it. "odom": raw odometry (Gazebo).
        self._origin_mode = str(cfg.get("pose_origin", "odom"))
        self._origin = None     # (x, y, yaw) in the raw frame

        self.create_subscription(LaserScan, topics["scan"], self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, topics["odom"], self._on_odom, 10)
        if self._pose_from_topic:
            msg_type = _POSE_TYPES[topics.get("pose_type", "PoseWithCovarianceStamped")]
            self.create_subscription(msg_type, topics["pose"], self._on_pose, 10)

        self._stamped = bool(cfg.get("cmd_vel_stamped", False))
        self._cmd_pub = self.create_publisher(TwistStamped if self._stamped else Twist, topics["cmd_vel"], 10)
        lim = cfg.get("limits", {})
        self._v_cap = float(lim.get("v_max", 0.26))
        self._w_cap = float(lim.get("w_max", 1.82))
        self._cmd = (0.0, 0.0)
        self._cmd_wall_time = 0.0
        self._cmd_timeout = float(cfg.get("cmd_timeout", 0.5))
        self._pub_timer = self.create_timer(1.0 / float(cfg.get("cmd_publish_hz", 20)), self._publish_cmd)

        self.get_logger().info(
            "subscribed scan=%s odom=%s pose=%s; publishing %s" % (
                topics["scan"], topics["odom"], topics.get("pose"), topics["cmd_vel"]))

    # ----- callbacks ----------------------------------------------------
    def _on_scan(self, msg):
        with self._lock:
            self._scan = dict(
                ranges=np.asarray(msg.ranges, dtype=np.float32),
                angle_min=float(msg.angle_min),
                angle_inc=float(msg.angle_increment),
                t=self.now(),
            )

    def _on_odom(self, msg):
        p = msg.pose.pose
        with self._lock:
            self._odom_vel = (float(msg.twist.twist.linear.x), float(msg.twist.twist.angular.z))
            if not self._pose_from_topic:
                self._set_pose(p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def _on_pose(self, msg):
        p = msg.pose.pose if hasattr(msg.pose, "pose") else msg.pose
        with self._lock:
            self._set_pose(p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def _set_pose(self, x, y, yaw):
        """Store a pose from the raw frame, relative to the session origin if configured. Caller holds the lock."""
        self._raw = (x, y, yaw)
        if self._origin_mode == "session_start":
            if self._origin is None:
                self._origin = (x, y, yaw)
                self.get_logger().info("pose origin: raw (%.3f, %.3f, %.3f) is (0, 0, 0) for this session" % self._origin)
            x, y, yaw = relative_pose(self._origin, (x, y, yaw))
        self._pose = (x, y, yaw, self.now())

    # ----- time ---------------------------------------------------------
    def now(self):
        """Seconds on the node clock (sim time when use_sim_time is set)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def sleep(self, dt, wall_timeout=None):
        """Sleep `dt` seconds of node time. Falls back to a wall-clock timeout if the clock stalls."""
        start = self.now()
        wall_deadline = time.monotonic() + (wall_timeout if wall_timeout is not None else max(5.0, 20 * dt))
        while self.now() - start < dt:
            if time.monotonic() > wall_deadline:
                self.get_logger().warn("clock stalled while sleeping %.3fs (is /clock published?)" % dt)
                return False
            time.sleep(min(0.002, dt / 10))
        return True

    # ----- commands -----------------------------------------------------
    def command(self, v, w):
        # Hard cap for every command, including auto-reset, which does not go through the server's clamp.
        v = max(-self._v_cap, min(self._v_cap, float(v)))
        w = max(-self._w_cap, min(self._w_cap, float(w)))
        with self._lock:
            self._cmd = (v, w)
            self._cmd_wall_time = time.monotonic()
        self._publish_cmd()

    def stop(self):
        self.command(0.0, 0.0)

    def _publish_cmd(self):
        with self._lock:
            v, w = self._cmd
            fresh = (time.monotonic() - self._cmd_wall_time) < self._cmd_timeout
        if not fresh:
            v, w = 0.0, 0.0
        if self._stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.twist.linear.x = v
            msg.twist.angular.z = w
        else:
            msg = Twist()
            msg.linear.x = v
            msg.angular.z = w
        self._cmd_pub.publish(msg)

    # ----- observations -------------------------------------------------
    def have_data(self):
        with self._lock:
            return self._scan is not None and self._pose is not None

    def wait_for_data(self, timeout):
        deadline = time.monotonic() + timeout
        while not self.have_data():
            if time.monotonic() > deadline:
                return False
            time.sleep(0.05)
        return True

    def wait_fresh(self, after_t, timeout):
        """Block until both scan and pose were received after node time `after_t`."""
        deadline = time.monotonic() + timeout
        while True:
            with self._lock:
                ok = (self._scan is not None and self._pose is not None
                      and self._scan["t"] > after_t and self._pose[3] > after_t)
            if ok:
                return True
            if time.monotonic() > deadline:
                return False
            time.sleep(0.01)

    def wait_new_scan(self, timeout):
        """Block until a scan newer than the latest one arrives."""
        with self._lock:
            t_last = self._scan["t"] if self._scan is not None else float("-inf")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if self._scan is not None and self._scan["t"] > t_last:
                    return True
            time.sleep(0.01)
        return False

    def pose(self):
        with self._lock:
            return None if self._pose is None else self._pose[:3]

    def set_pose(self, true_pose):
        """Re-anchor (pose_origin: session_start only): move the session origin so that the current pose reads
        `true_pose` from now on, e.g. where lidar scan matching says the robot is."""
        with self._lock:
            if self._origin_mode != "session_start" or getattr(self, "_raw", None) is None:
                return False
            self._origin = origin_for(self._raw, true_pose)
            x, y, yaw = relative_pose(self._origin, self._raw)
            self._pose = (x, y, yaw, self.now())
        return True

    def scan(self):
        with self._lock:
            return None if self._scan is None else dict(self._scan)

    def front_min(self, cone_deg, min_range=0.05):
        """Smallest valid range within +-cone_deg/2 of forward; inf if no scan yet."""
        s = self.scan()
        if s is None:
            return float("inf")
        r = s["ranges"]
        angles = wrap_angle(s["angle_min"] + s["angle_inc"] * np.arange(len(r)))
        mask = np.abs(angles) <= math.radians(cone_deg) / 2
        valid = mask & np.isfinite(r) & (r >= min_range)
        return float(r[valid].min()) if valid.any() else float("inf")

    def min_range(self, min_range=0.05):
        """Smallest valid range over the whole scan; inf if no scan yet."""
        s = self.scan()
        if s is None:
            return float("inf")
        r = s["ranges"]
        valid = np.isfinite(r) & (r >= min_range)
        return float(r[valid].min()) if valid.any() else float("inf")

    def side_clearance(self, min_range=0.05):
        """(left_min, right_min) over the +-(30..120) deg sectors, for obstacle avoidance."""
        s = self.scan()
        if s is None:
            return float("inf"), float("inf")
        r = s["ranges"]
        angles = wrap_angle(s["angle_min"] + s["angle_inc"] * np.arange(len(r)))
        valid = np.isfinite(r) & (r >= min_range)
        left = valid & (angles > math.radians(30)) & (angles < math.radians(120))
        right = valid & (angles < -math.radians(30)) & (angles > -math.radians(120))
        lm = float(r[left].min()) if left.any() else float("inf")
        rm = float(r[right].min()) if right.any() else float("inf")
        return lm, rm

    def observe(self, stale_after, collision=False):
        now = self.now()
        with self._lock:
            scan = self._scan
            pose = self._pose
            vel = self._odom_vel
        if scan is None or pose is None:
            return dict(t=now, ranges=[], angle_min=0.0, angle_inc=0.0, pose=[0.0, 0.0, 0.0],
                        vel=[0.0, 0.0], collision=bool(collision), stale=True)
        stale = (now - scan["t"] > stale_after) or (now - pose[3] > stale_after)
        ranges = np.nan_to_num(scan["ranges"], nan=0.0, posinf=1e9, neginf=0.0)
        return dict(
            t=now,
            ranges=[float(x) for x in ranges],
            angle_min=scan["angle_min"],
            angle_inc=scan["angle_inc"],
            pose=[float(pose[0]), float(pose[1]), float(pose[2])],
            vel=[float(vel[0]), float(vel[1])],
            collision=bool(collision),
            stale=bool(stale),
        )
