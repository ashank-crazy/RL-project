"""Notice when the robot stops responding to commands, so training stops instead of recording garbage.

On 2026-11-27 the TurtleBot3 motor driver lost the motors mid-episode (low battery under a jerky policy). The
platform restarted the driver with motor torque off, and the trainer kept stepping a robot that could not move:
every transition said "commanded, did not move". The robot server feeds this detector after every step; when it
fires, the server stops the robot and refuses further steps and resets until it is restarted.

Pure logic, no ROS, Python 3.10 syntax (runs in the robot server).
"""


class StallDetector:
    """Fires (returns a reason) when, for `stall_s` seconds in a row,
      - the observations are stale (no /odom or /scan: the driver is down), or
      - a real command is being sent but odometry shows no motion (torque off, motors not responding, stuck).
    Any step that moves, or that commands nothing, starts the count again. Call reset() after an episode reset."""

    def __init__(self, stall_s=2.0, min_cmd_v=0.03, min_cmd_w=0.2, moving_v=0.01, moving_w=0.05):
        self.stall_s = float(stall_s)
        self.min_cmd_v = float(min_cmd_v)
        self.min_cmd_w = float(min_cmd_w)
        self.moving_v = float(moving_v)
        self.moving_w = float(moving_w)
        self.reset()

    def reset(self):
        self.stuck_since = None
        self.stale_since = None

    def update(self, t, cmd, measured, stale):
        """t: monotonic seconds; cmd: (v, w) actually sent; measured: (v, w) from odometry; stale: bool."""
        if stale:
            self.stuck_since = None
            if self.stale_since is None:
                self.stale_since = t
            if t - self.stale_since >= self.stall_s:
                return ("observations stale for %.1fs: no /odom or /scan (is the TurtleBot3 driver running?)"
                        % (t - self.stale_since))
            return None
        self.stale_since = None
        commanded = abs(cmd[0]) >= self.min_cmd_v or abs(cmd[1]) >= self.min_cmd_w
        moving = abs(measured[0]) >= self.moving_v or abs(measured[1]) >= self.moving_w
        if commanded and not moving:
            if self.stuck_since is None:
                self.stuck_since = t
            if t - self.stuck_since >= self.stall_s:
                return ("commanded (%.2f m/s, %.2f rad/s) for %.1fs but odometry shows no motion "
                        "(motor torque off, motors not responding, or the robot is stuck)"
                        % (cmd[0], cmd[1], t - self.stuck_since))
            return None
        self.stuck_since = None
        return None
