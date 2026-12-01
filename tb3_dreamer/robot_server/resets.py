"""Episode resets: teleport in Gazebo, or drive back to the start on the real robot."""

import math
import time

from tb3_dreamer.robot_server.scanmatch import ReAnchor, wrap_angle   # pure math: testable without ROS


class GazeboReset:
    """Teleports the robot and the goal marker with /gazebo/set_entity_state (libgazebo_ros_state)."""

    def __init__(self, node, cfg):
        from gazebo_msgs.srv import SetEntityState
        from std_srvs.srv import Empty

        self.node = node
        g = cfg.get("gazebo", {})
        self.robot_name = g.get("robot_name", "waffle_pi")
        self.goal_name = g.get("goal_name", "goal_marker")
        self.settle = float(g.get("settle_s", 0.3))
        self.skip_scans = int(g.get("skip_scans", 1))
        self.clear_dist = float(g.get("clear_dist", 0.20))
        self.max_extra_scans = int(g.get("max_extra_scans", 5))
        self.timeout = float(g.get("service_timeout_s", 5.0))
        self.stale_after = float(cfg.get("stale_s", 0.5))
        self._set_state = node.create_client(SetEntityState, g.get("set_state_service", "/gazebo/set_entity_state"))
        self._reset_world = node.create_client(Empty, g.get("reset_world_service", "/reset_world"))
        self._SetEntityState = SetEntityState
        self._Empty = Empty
        if not self._set_state.wait_for_service(timeout_sec=self.timeout):
            node.get_logger().warn(
                "%s not available: add libgazebo_ros_state.so to the world; falling back to /reset_world"
                % self._set_state.srv_name)

    def _call(self, client, request):
        if not client.service_is_ready():
            return None
        future = client.call_async(request)
        deadline = time.monotonic() + self.timeout
        while not future.done():
            if time.monotonic() > deadline:
                self.node.get_logger().warn("service %s timed out" % client.srv_name)
                return None
            time.sleep(0.005)
        return future.result()

    def set_pose(self, name, x, y, yaw, z=0.0):
        req = self._SetEntityState.Request()
        req.state.name = name
        req.state.pose.position.x = float(x)
        req.state.pose.position.y = float(y)
        req.state.pose.position.z = float(z)
        req.state.pose.orientation.z = math.sin(yaw / 2)
        req.state.pose.orientation.w = math.cos(yaw / 2)
        req.state.reference_frame = "world"
        res = self._call(self._set_state, req)
        return bool(res is not None and res.success)

    def reset(self, start, goal, via=None):
        # `via` (waypoints for driving back) does not apply: the robot is teleported
        node = self.node
        node.stop()
        t0 = node.now()
        start = list(start) if start is not None else [0.0, 0.0, 0.0]
        ok = self.set_pose(self.robot_name, start[0], start[1], start[2], z=0.01)
        if not ok:
            node.get_logger().warn("set_entity_state failed for %s; calling /reset_world" % self.robot_name)
            self._call(self._reset_world, self._Empty.Request())
        if goal is not None:
            self.set_pose(self.goal_name, goal[0], goal[1], 0.0)
        node.sleep(self.settle)
        node.stop()
        node.wait_fresh(t0 + self.settle, timeout=5.0)
        # Gazebo sometimes publishes one scan after a teleport with phantom returns at the lidar's minimum range
        # (~40 beams at 0.12-0.14 m, front-left), even after the settle time. It ended ~3% of training episodes
        # as a "collision" on their first step. The next scan is clean, so skip `skip_scans` scans, then wait
        # (up to max_extra_scans) while anything is closer than clear_dist, which no start pose should be.
        for _ in range(self.skip_scans):
            node.wait_new_scan(timeout=2.0)
        extra = 0
        while node.min_range() < self.clear_dist and extra < self.max_extra_scans:
            node.wait_new_scan(timeout=2.0)
            extra += 1
        if extra:
            node.get_logger().warn("reset: return at %.2f m after the teleport; waited %d more scan(s)%s" % (
                node.min_range(), extra, "" if node.min_range() >= self.clear_dist else ", still there"))
        return node.observe(self.stale_after)


class RealReset:
    """Drives the robot back to `start` with a simple controller, with lidar-based avoidance."""

    def __init__(self, node, cfg):
        self.node = node
        c = cfg.get("real", {}).get("auto_reset", {})
        self.mode = c.get("mode", "auto")
        self.v_cruise = float(c.get("v_cruise", 0.12))
        self.w_turn = float(c.get("w_turn", 0.8))
        self.k_heading = float(c.get("k_heading", 1.5))
        self.pos_tol = float(c.get("pos_tol", 0.10))
        self.via_tol = float(c.get("via_tol", 0.10))   # how close to pass each waypoint of `via`
        self.yaw_tol = float(c.get("yaw_tol", 0.15))
        self.timeout = float(c.get("timeout_s", 45.0))
        self.backup_dist = float(c.get("backup_dist", 0.30))
        self.backup_s = float(c.get("backup_s", 1.5))
        self.backup_v = float(c.get("backup_v", 0.08))
        self.avoid_dist = float(c.get("avoid_dist", 0.35))
        self.dt = float(cfg.get("control_dt", 0.1))
        self.front_cone = float(cfg.get("limits", {}).get("front_cone_deg", 60))
        self.stale_after = float(cfg.get("stale_s", 0.5))
        ra = cfg.get("real", {}).get("reanchor") or {}
        self.reanchor = ReAnchor(ra) if ra.get("enabled", False) else None
        self.ref_scans = int(ra.get("reference_scans", 3))
        # Gazebo tests only: add this much odometry error ([dx, dy, dyaw_deg]) after every drive-back
        self.drift_test = (cfg.get("testing") or {}).get("drift_per_reset")

    def session_started(self):
        """Called once the sensors are up, with the robot on its start mark: keep the lidar reference."""
        if self.reanchor is None:
            return
        node = self.node
        node.stop()
        for _ in range(self.ref_scans):
            node.wait_new_scan(timeout=2.0)
            scan, pose = node.scan(), node.pose()
            if scan is not None and pose is not None:
                self.reanchor.add_reference(scan, pose)
        n = 0 if self.reanchor.ref is None else len(self.reanchor.ref)
        node.get_logger().info("re-anchor: reference from %d scans at the start pose, %d points" % (self.ref_scans, n))

    def reset(self, start, goal, via=None):
        """Drive back to `start`. `via`, if given, is a list of [x, y] waypoints to pass on the way (the trainer
        plans them around obstacles it knows; this controller only turns away from what is straight ahead)."""
        node = self.node
        node.stop()
        if self.mode == "none":
            return node.observe(self.stale_after)
        if self.mode == "manual":
            print("\n=== Place the robot at start pose %s (goal %s) and press Enter ===" % (start, goal))
            input()
            return node.observe(self.stale_after)
        start = list(start) if start is not None else [0.0, 0.0, 0.0]
        deadline = time.monotonic() + self.timeout
        if node.front_min(self.front_cone) < self.backup_dist:
            self._backup()
        if via:
            node.get_logger().info("auto-reset: via %s" % ", ".join("(%.2f, %.2f)" % (w[0], w[1]) for w in via))
        for w in via or []:
            if not self._go_to(float(w[0]), float(w[1]), deadline, tol=self.via_tol):
                node.get_logger().warn("auto-reset: could not reach waypoint (%.2f, %.2f)" % (w[0], w[1]))
                break
        reached = self._go_to(start[0], start[1], deadline)
        if reached:
            self._face(start[2], deadline)
        else:
            node.get_logger().warn("auto-reset timed out before reaching the start pose")
        if self.drift_test:
            p = node.pose()
            dx, dy, dyaw = self.drift_test
            node.set_pose((p[0] + dx, p[1] + dy, p[2] + math.radians(dyaw)))
        if self.reanchor is not None and self.reanchor.ref is not None:
            # its own time budget: a long way back via waypoints may have used most of the first one
            self._reanchor(start, time.monotonic() + self.timeout)
        node.stop()
        node.sleep(0.3)
        return node.observe(self.stale_after)

    def _reanchor(self, start, deadline):
        """Match the lidar against the start reference; if odometry has drifted, correct it and drive home again."""
        node = self.node
        log = node.get_logger()
        for attempt in range(2):
            node.stop()
            node.sleep(0.3)
            node.wait_new_scan(timeout=1.0)
            scan, odom = node.scan(), node.pose()
            if scan is None or odom is None:
                return
            est = self.reanchor.estimate(scan, odom)
            if not est["ok"]:
                log.warn("re-anchor skipped: %s; keeping odometry" % est["reason"])
                return
            if not est["apply"]:
                return
            dx, dy, dyaw = est["correction"]
            node.set_pose(est["pose"])
            log.info("re-anchored: odometry was off by (%+.3f, %+.3f) m, %+.1f deg (%.0f%% inliers, %.3f m)"
                     % (dx, dy, math.degrees(dyaw), 100 * est["frac"], est["resid"]))
            if time.monotonic() > deadline or not self._go_to(start[0], start[1], deadline):
                log.warn("re-anchor: could not drive back to the corrected start pose")
                return
            self._face(start[2], deadline)

    # ----- behaviours ---------------------------------------------------
    def _backup(self):
        node = self.node
        node.get_logger().info("auto-reset: backing up")
        n = int(self.backup_s / self.dt)
        for _ in range(n):
            node.command(-self.backup_v, 0.0)
            node.sleep(self.dt)
        node.stop()

    def _go_to(self, gx, gy, deadline, tol=None):
        node = self.node
        tol = self.pos_tol if tol is None else tol
        node.get_logger().info("auto-reset: driving to (%.2f, %.2f)" % (gx, gy))
        while time.monotonic() < deadline:
            pose = node.pose()
            if pose is None:
                node.sleep(self.dt)
                continue
            x, y, yaw = pose
            dist = math.hypot(gx - x, gy - y)
            if dist < tol:
                node.stop()
                return True
            heading = wrap_angle(math.atan2(gy - y, gx - x) - yaw)
            front = node.front_min(self.front_cone)
            if front < self.avoid_dist:
                left, right = node.side_clearance()
                node.command(0.0, self.w_turn if left >= right else -self.w_turn)
            elif abs(heading) > 0.35:
                node.command(0.0, math.copysign(self.w_turn, heading))
            else:
                v = self.v_cruise * min(1.0, max(0.3, dist / 0.5))
                w = max(-self.w_turn, min(self.w_turn, self.k_heading * heading))
                node.command(v, w)
            node.sleep(self.dt)
        node.stop()
        return False

    def _face(self, target_yaw, deadline):
        node = self.node
        while time.monotonic() < deadline:
            pose = node.pose()
            if pose is None:
                node.sleep(self.dt)
                continue
            err = wrap_angle(target_yaw - pose[2])
            if abs(err) < self.yaw_tol:
                node.stop()
                return True
            node.command(0.0, math.copysign(min(self.w_turn, max(0.3, abs(err))), err))
            node.sleep(self.dt)
        node.stop()
        return False
