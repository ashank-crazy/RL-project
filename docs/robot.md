# Real robot: TurtleBot3 Waffle Pi "TW01"

Login details are in `.env.robot` at the repo root (gitignored, copy from `.env.robot.example`).
Never paste them into a commit, an issue or a chat log.

## First session checklist
1. Power on the robot, join the lab Wi-Fi, `ssh <user>@<robot-ip>` (values from `.env.robot`).
2. On the robot: `cat /etc/os-release; echo $ROS_DISTRO; echo $TURTLEBOT3_MODEL` and record the answers in CLAUDE.md
   (Environment section). Our code targets Humble; Jazzy only changes the Gazebo side.
3. On the robot: `ros2 launch turtlebot3_bringup robot.launch.py` and confirm `/scan`, `/odom`, `/cmd_vel` exist
   (`ros2 topic list` from the lab PC with the same `ROS_DOMAIN_ID`).
4. On whichever machine will run the robot server (robot itself, or the lab PC on the same network):
   `bash scripts/run_robot_server.sh real --set real.auto_reset.mode=manual`
5. From the GPU box: `python scripts/teleop_check.py --host <server-ip> --no-reset`. It drives 30 cm and turns.
   Keep a hand on the robot. Check the printed scan size (360 beams on LDS-01, 0 deg = forward, CCW).
6. Then `python scripts/smoke_test.py --env configs/env/real.yaml --episodes 2 --no-random` with manual resets.
7. Only once that works, switch to `real.auto_reset.mode=auto` and test auto-reset a few times before training.

## Where the pieces run
| piece | machine | python |
|---|---|---|
| ROS 2 drivers (`turtlebot3_bringup`) | robot RPi | system |
| robot server (`tb3_dreamer.robot_server`) | robot RPi or lab PC | system (needs rclpy, numpy, yaml) |
| trainer (`scripts/train_dreamer.py`) | GPU box | `.venv` (3.11) |

The trainer only needs TCP port 5555 reachable on the robot-server machine. If the GPU box is on another
network, run an SSH tunnel from the GPU box: `ssh -L 5555:localhost:5555 <user>@<robot-server-ip>` and set
`remote.host: 127.0.0.1` in `configs/env/real.yaml`.

## Safety
- The robot server zeroes `/cmd_vel` if no command arrives within `cmd_timeout` (0.5 s), on client disconnect,
  and on any handler error. The TurtleBot3 firmware also stops on cmd_vel timeout.
- Both the server (`limits.stop_dist`) and the trainer (`safety.stop_dist`) refuse forward motion when the front
  lidar cone sees something closer than the threshold. Leave both on.
- Keep `control.v_max` ≤ 0.15 m/s for the first real runs.

## Localization
Default is `/odom` (wheel odometry). It drifts over hours. Options, in order of effort:
1. Fixed start pose + short episodes + auto-reset driving back on odom (what we start with).
2. Map the arena once with `turtlebot3_cartographer`, then run `nav2` AMCL and set
   `topics.pose: /amcl_pose` in `configs/robot_server/real.yaml`.
3. Overhead camera with an AprilTag on the robot, publishing `geometry_msgs/PoseStamped`.
