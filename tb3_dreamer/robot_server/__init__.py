"""ROS 2 side of the project: a TCP server that owns the robot.

Runs on the system Python that ships with ROS 2 (3.10 on Humble). Only
rclpy, numpy and pyyaml are needed. Python 3.10 syntax only in this package.

    source /opt/ros/humble/setup.bash
    python3 -m tb3_dreamer.robot_server --config configs/robot_server/gazebo.yaml
"""
