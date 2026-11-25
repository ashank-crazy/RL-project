#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /work/ros2_ws/install/setup.bash
export PYTHONPATH="/work:${PYTHONPATH:-}"
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-waffle_pi}"
export GAZEBO_MODEL_PATH="/work/ros2_ws/src/tb3_rl_bringup/models:${GAZEBO_MODEL_PATH:-}"
# `python3` must stay ROS's 3.10: ROS tools (spawn_entity.py, ros2 ...) run through `/usr/bin/env python3`,
# and rclpy has no 3.11 build. The RL venv (3.11) is /opt/venv/bin/python; use that path for the trainer.
export RL_PYTHON=/opt/venv/bin/python
exec "$@"
