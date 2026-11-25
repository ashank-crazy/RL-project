"""python3 -m tb3_dreamer.robot_server --config configs/robot_server/gazebo.yaml [--set key=value ...]"""

import argparse
import signal
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from tb3_dreamer.config import load_config
from tb3_dreamer.robot_server.node import RobotNode
from tb3_dreamer.robot_server.resets import GazeboReset, RealReset
from tb3_dreamer.robot_server.server import RobotServer
from tb3_dreamer.utils.run import save_run_meta


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, help="configs/robot_server/{gazebo,real}.yaml")
    parser.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE", help="dotted overrides")
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument("--logdir", default=None, help="save the effective config and git hash here")
    args, ros_args = parser.parse_known_args(argv)

    cfg = load_config(args.config, args.set)
    if args.port is not None:
        cfg["port"] = args.port
    if args.logdir:
        save_run_meta(args.logdir, cfg, {"overrides": args.set})

    # SIGTERM / SIGHUP (kill, closed terminal) take the same path as Ctrl-C, so the robot is stopped on exit.
    for name in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), _interrupt)

    # No rclpy signal handlers: rclpy's own SIGINT handler shuts the context down first, and then the
    # zero-velocity publish on the way out fails ("publisher's context is invalid").
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = RobotNode(cfg)
    # One executor thread is enough for short callbacks. With MultiThreadedExecutor(2), the control loop's
    # 0.1 s sleep took a median 227 ms and up to 1.3 s under Gazebo's message rates (GIL starvation);
    # single-threaded gives 101 ms.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    mode = cfg.get("mode", "real")
    resetter = GazeboReset(node, cfg) if mode == "gazebo" else RealReset(node, cfg)
    server = RobotServer(cfg, node, resetter)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):  # a few zeros, in case one is dropped on the way out
            try:
                node.stop()
            except Exception as e:  # keep shutting down even if a publish fails
                node.get_logger().error("zero-velocity publish failed on exit: %s" % e)
            time.sleep(0.05)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
