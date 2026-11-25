"""Pi-side watchdog for the robot server: stops the robot if the server dies or goes silent.

    python3 -m tb3_dreamer.robot_server.watchdog --pid <server pid> --config configs/robot_server/real.yaml

The TurtleBot3 drivers keep executing the last /cmd_vel until a new one arrives (checked with kill -9 on the
lab robot), so a crashed or frozen server would leave the robot driving. This separate process watches the
server and stops the robot when
  - the server process is gone (crash, kill -9, out of memory): zero velocity, motor power off, then exit;
  - /cmd_vel has been quiet for longer than the timeout while the last command was non-zero (frozen server):
    zero velocity, then keep watching.
scripts/robot/pi_session.sh starts it next to the server. ROS is imported inside main() so the decision
logic can be tested without ROS. Python 3.10 syntax.
"""

import argparse
import time

STOP_EXIT = "exit"
STOP_STALE = "stale"


def pid_alive(pid):
    """True if the process exists and is not a zombie (Linux /proc)."""
    try:
        with open("/proc/%d/stat" % pid) as f:
            stat = f.read()
    except (FileNotFoundError, ProcessLookupError):
        return False
    state = stat.rsplit(")", 1)[1].split()[0]   # the field after "(command name)"
    return state not in ("Z", "X")


class WatchdogLogic:
    """Decides when to stop the robot. Times are monotonic seconds."""

    def __init__(self, timeout):
        self.timeout = float(timeout)
        self.last_msg_t = None
        self.moving = False   # the last /cmd_vel seen was non-zero

    def on_cmd(self, t, v, w):
        self.last_msg_t = t
        self.moving = abs(v) > 1e-6 or abs(w) > 1e-6

    def check(self, t, server_alive):
        """Return STOP_EXIT, STOP_STALE or None."""
        if not server_alive:
            return STOP_EXIT
        if self.moving and self.last_msg_t is not None and t - self.last_msg_t > self.timeout:
            self.moving = False   # our zero ends the motion: fire once per stall
            return STOP_STALE
        return None


def main(argv=None):
    parser = argparse.ArgumentParser(description="Stop the robot if the robot server dies or goes silent.")
    parser.add_argument("--pid", type=int, required=True, help="robot server process to watch")
    parser.add_argument("--config", default="configs/robot_server/real.yaml")
    parser.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE", help="same overrides as the server")
    parser.add_argument("--timeout", type=float, default=None, help="s of /cmd_vel silence (default: cmd_timeout)")
    parser.add_argument("--rate", type=float, default=50.0, help="check rate, Hz")
    args, ros_args = parser.parse_known_args(argv)

    import rclpy
    from geometry_msgs.msg import Twist, TwistStamped
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from std_srvs.srv import SetBool

    from tb3_dreamer.config import load_config

    cfg = load_config(args.config, args.set)
    topic = cfg["topics"]["cmd_vel"]
    stamped = bool(cfg.get("cmd_vel_stamped", False))
    timeout = args.timeout if args.timeout is not None else float(cfg.get("cmd_timeout", 0.5))
    logic = WatchdogLogic(timeout)

    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = Node("tb3_rl_watchdog")
    log = node.get_logger()
    msg_type = TwistStamped if stamped else Twist
    pub = node.create_publisher(msg_type, topic, 10)
    motor = node.create_client(SetBool, "/motor_power")

    def on_cmd(msg):
        tw = msg.twist if stamped else msg
        logic.on_cmd(time.monotonic(), tw.linear.x, tw.angular.z)

    node.create_subscription(msg_type, topic, on_cmd, 10)

    def publish_zero(times):
        for _ in range(times):
            msg = msg_type()
            if stamped:
                msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            time.sleep(0.02)

    log.info("watching robot server pid %d on %s; zero after %.2fs of silence while moving"
             % (args.pid, topic, timeout))
    period = 1.0 / float(args.rate)
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=period)
            action = logic.check(time.monotonic(), pid_alive(args.pid))
            if action == STOP_STALE:
                publish_zero(3)
                log.warn("no %s for %.2fs while moving: published zero velocity" % (topic, timeout))
            elif action == STOP_EXIT:
                publish_zero(5)
                log.warn("robot server (pid %d) is gone: published zero velocity" % args.pid)
                if motor.wait_for_service(timeout_sec=2.0):
                    future = motor.call_async(SetBool.Request(data=False))
                    rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
                    res = future.result()
                    log.info("motor power off: %s" % (res.success if res is not None else "no response"))
                else:
                    log.error("/motor_power is not available; motor power left as it is")
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
