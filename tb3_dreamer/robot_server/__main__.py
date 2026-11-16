"""python3 -m tb3_dreamer.robot_server --config configs/robot_server/gazebo.yaml [--set key=value ...]"""

import argparse
import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor

from tb3_dreamer.config import load_config
from tb3_dreamer.robot_server.node import RobotNode
from tb3_dreamer.robot_server.resets import GazeboReset, RealReset
from tb3_dreamer.robot_server.server import RobotServer


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, help="configs/robot_server/{gazebo,real}.yaml")
    parser.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE", help="dotted overrides")
    parser.add_argument("--port", type=int, default=None)
    args, ros_args = parser.parse_known_args(argv)

    cfg = load_config(args.config, args.set)
    if args.port is not None:
        cfg["port"] = args.port

    rclpy.init(args=ros_args)
    node = RobotNode(cfg)
    executor = MultiThreadedExecutor(num_threads=2)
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
        node.stop()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
