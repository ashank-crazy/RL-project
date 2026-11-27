"""Spawn the course boxes of an env config (task.obstacles) into a running Gazebo, as static boxes.

    python3 scripts/sim/spawn_obstacles.py configs/env/gazebo_course.yaml

Runs inside the sim container with the system Python (rclpy, gazebo_msgs); in_container.sh calls it when
DD_SIM_OBSTACLES is set. Each box is [centre x, centre y, size x, size y] in metres, as in the env config, and
task.obstacle_height tall. Gazebo's world frame is the env frame: the robot spawns at the origin facing +x.
Python 3.10 syntax.
"""

import sys
import time

BOX_SDF = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
      <visual name="visual">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material><ambient>0.75 0.6 0.4 1</ambient><diffuse>0.8 0.65 0.45 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


def main(argv):
    import rclpy
    from gazebo_msgs.srv import SpawnEntity
    from rclpy.node import Node

    sys.path.insert(0, ".")
    from tb3_dreamer.config import load_config

    cfg = load_config(argv[1])
    boxes = cfg.get("task", {}).get("obstacles") or []
    height = float(cfg.get("task", {}).get("obstacle_height", 0.3))
    if not boxes:
        print("spawn_obstacles: no task.obstacles in %s; nothing to do" % argv[1])
        return 0
    rclpy.init()
    node = Node("tb3_rl_spawn_obstacles")
    client = node.create_client(SpawnEntity, "/spawn_entity")
    if not client.wait_for_service(timeout_sec=120.0):
        print("spawn_obstacles: /spawn_entity did not appear within 120 s", file=sys.stderr)
        return 1
    ok = 0
    for i, (cx, cy, sx, sy) in enumerate(boxes):
        req = SpawnEntity.Request()
        req.name = "course_box_%d" % i
        req.xml = BOX_SDF.format(name=req.name, sx=sx, sy=sy, sz=height)
        req.initial_pose.position.x = float(cx)
        req.initial_pose.position.y = float(cy)
        req.initial_pose.position.z = height / 2.0
        req.reference_frame = "world"
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
        res = future.result()
        good = res is not None and res.success
        ok += int(good)
        print("spawn_obstacles: %s at (%.2f, %.2f), %.2f x %.2f x %.2f m: %s"
              % (req.name, cx, cy, sx, sy, height, "ok" if good else (res.status_message if res else "no reply")))
        time.sleep(0.2)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok == len(boxes) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
