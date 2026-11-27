"""Pi-side watchdog for the robot server: stops the robot if the server dies or goes silent.

    python3 -m tb3_dreamer.robot_server.watchdog --pid <server pid> --config configs/robot_server/real.yaml

The TurtleBot3 drivers keep executing the last /cmd_vel until a new one arrives (checked with kill -9 on the
lab robot), so a crashed or frozen server would leave the robot driving. This separate process watches the
server and stops the robot when
  - the server process is gone (crash, kill -9, out of memory): zero velocity, motor power off, then exit;
  - /cmd_vel has been quiet for longer than the timeout while the last command was non-zero (frozen server):
    zero velocity, then keep watching;
  - the battery has stayed below `battery.min_voltage` for `battery.below_for_s` (config): zero velocity, motor
    power off, and SIGINT to the server, which ends the session like `pi_session.sh stop` (the trainer then
    stops too; resume it later with the same --logdir). It also logs the voltage every minute.
scripts/robot/pi_session.sh starts it next to the server. ROS is imported inside main() so the decision
logic can be tested without ROS. Python 3.10 syntax.
"""

import argparse
import math
import os
import signal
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


class BatteryGuard:
    """Decides when the battery is too low to keep driving.

    The voltage sags while the motors accelerate, so it must stay below `min_voltage` for `below_for` seconds;
    any reading at or above it starts the count again. Readings below `absent_below` mean no battery is
    connected (on wired power the OpenCR reads ~0 V and the motors have no power), so they are ignored."""

    def __init__(self, min_voltage, below_for, absent_below=5.0):
        self.min_voltage = float(min_voltage)
        self.below_for = float(below_for)
        self.absent_below = float(absent_below)
        self.below_since = None
        self.tripped = False

    def update(self, t, voltage):
        """Feed one reading; return True once, when the battery has been low for long enough."""
        if self.tripped:
            return False
        ok = voltage is None or not math.isfinite(voltage) or voltage < self.absent_below \
            or voltage >= self.min_voltage
        if ok:
            self.below_since = None
            return False
        if self.below_since is None:
            self.below_since = t
        if t - self.below_since >= self.below_for:
            self.tripped = True
            return True
        return False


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
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import BatteryState
    from std_srvs.srv import SetBool

    from tb3_dreamer.config import load_config

    cfg = load_config(args.config, args.set)
    topic = cfg["topics"]["cmd_vel"]
    stamped = bool(cfg.get("cmd_vel_stamped", False))
    timeout = args.timeout if args.timeout is not None else float(cfg.get("cmd_timeout", 0.5))
    logic = WatchdogLogic(timeout)
    bcfg = cfg.get("battery") or {}
    guard = None
    if bcfg.get("min_voltage"):
        guard = BatteryGuard(bcfg["min_voltage"], bcfg.get("below_for_s", 10.0), bcfg.get("absent_below", 5.0))
    battery = {"v": None, "t": None, "low": None, "logged": 0.0, "warned": False}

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

    def on_battery(msg):
        now = time.monotonic()
        battery["v"], battery["t"] = float(msg.voltage), now
        if guard is not None and guard.update(now, battery["v"]):
            battery["low"] = battery["v"]

    if guard is not None:
        # sensor-data QoS (best effort) matches both reliable and best-effort publishers
        node.create_subscription(BatteryState, bcfg.get("topic", "/battery_state"), on_battery,
                                 qos_profile_sensor_data)

    def publish_zero(times):
        for _ in range(times):
            msg = msg_type()
            if stamped:
                msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            time.sleep(0.02)

    def motor_off():
        if motor.wait_for_service(timeout_sec=2.0):
            future = motor.call_async(SetBool.Request(data=False))
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
            res = future.result()
            log.info("motor power off: %s" % (res.success if res is not None else "no response"))
        else:
            log.error("/motor_power is not available; motor power left as it is")

    log.info("watching robot server pid %d on %s; zero after %.2fs of silence while moving"
             % (args.pid, topic, timeout))
    if guard is not None:
        log.info("battery guard: stop below %.2f V held for %.0fs (%s)"
                 % (guard.min_voltage, guard.below_for, bcfg.get("topic", "/battery_state")))
    period = 1.0 / float(args.rate)
    t_start = time.monotonic()
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=period)
            now = time.monotonic()
            if guard is not None:
                if battery["t"] is None and not battery["warned"] and now - t_start > 15.0:
                    battery["warned"] = True
                    log.warn("no battery messages after 15 s: battery guard inactive")
                if battery["v"] is not None and now - battery["logged"] >= 60.0:
                    battery["logged"] = now
                    log.info("battery %.2f V" % battery["v"])
                if battery["low"] is not None:
                    v, battery["low"] = battery["low"], None
                    publish_zero(5)
                    log.error("battery %.2f V, below %.2f V for %.0fs: stopping the robot server (pid %d)"
                              % (v, guard.min_voltage, guard.below_for, args.pid))
                    motor_off()
                    try:
                        os.kill(args.pid, signal.SIGINT)   # the server stops cleanly; STOP_EXIT follows
                    except ProcessLookupError:
                        pass
            action = logic.check(now, pid_alive(args.pid))
            if action == STOP_STALE:
                publish_zero(3)
                log.warn("no %s for %.2fs while moving: published zero velocity" % (topic, timeout))
            elif action == STOP_EXIT:
                publish_zero(5)
                log.warn("robot server (pid %d) is gone: published zero velocity" % args.pid)
                motor_off()
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
