#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /work/ros2_ws/install/setup.bash
export PYTHONPATH="/work:${PYTHONPATH:-}"
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-waffle_pi}"
export GAZEBO_MODEL_PATH="/work/ros2_ws/src/tb3_rl_bringup/models:${GAZEBO_MODEL_PATH:-}"
# RL venv first on PATH; `python3` stays the ROS system interpreter for the robot server.
export PATH="/opt/venv/bin:$PATH"
alias python=/opt/venv/bin/python
exec "$@"
