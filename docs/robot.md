# Real robot: TurtleBot3 Waffle Pi

Login details are in `.env.robot` at the repo root (gitignored, copy from `.env.robot.example`).
Never paste them into a commit, an issue or a chat log. Prefer SSH keys.

## Shared robot: `wafflepi-anushk-03` (current)
We share this robot with another group, whose EventMonitor platform manages it. They agreed that we can use
their running drivers as long as we do not disturb their code or project. Only one group uses the robot at a time.

**Never change anything of theirs.** That covers `/opt/eventmonitor`, `/etc/eventmonitor`, their systemd services
and Docker containers, `~/.bashrc`, `~/turtlebot3_ws`, apt packages and the OpenCR firmware. Do not run
`scripts/robot/setup_sbc_humble.sh` on this card. Our code lives only in `~/DayDreamer/RL-project`.

What is on the robot (checked 2026-11-25):
- Ubuntu 22.04 and ROS 2 Humble. Log in by SSH key as `ubuntu@<ip>`. On our router the Pi is `192.168.0.173`
  over Ethernet and `192.168.0.174` over Wi-Fi.
- Their systemd service `eventmonitor-turtlebot3-bringup` starts the drivers (`turtlebot3_bringup robot.launch.py`,
  LDS-02 lidar via `ld08_driver`) at boot. Never start a second bringup: their drivers hold the OpenCR and lidar ports.
- The drivers run with `ROS_DOMAIN_ID=30`, `ROS_LOCALHOST_ONLY=1`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and
  `CYCLONEDDS_URI=file:///etc/eventmonitor/cyclonedds.xml`.
  - Nothing off the Pi can see these topics. So the robot server runs on the Pi, and the trainer connects to it over TCP.
  - `~/.bashrc` says domain 32, so a plain shell on the Pi sees no topics. `pi_session.sh` copies the settings
    from the running driver process instead.
- `/scan`: about 9.6 Hz, angles 0 to 2π counter-clockwise. **The beam count varies from scan to scan** (220–244
  seen), so never assume a fixed size. About 25–30% of readings are NaN. The message claims a range of 0–100 m,
  which is wrong; our configs set the limits.
- `/odom` runs at 20 Hz. `/cmd_vel` is `geometry_msgs/Twist`. Motor power is the `/motor_power` service
  (`std_srvs/SetBool`) and is normally off.

Running a session on the Pi:
```bash
cd ~/DayDreamer/RL-project && git pull
bash scripts/robot/pi_session.sh start            # server only, motors stay off (link test)
bash scripts/robot/pi_session.sh start --motors -- --set real.auto_reset.mode=manual
bash scripts/robot/pi_session.sh status           # server, /cmd_vel publishers, torque, OpenCR battery voltage
bash scripts/robot/pi_session.sh attach           # the server's terminal (manual resets wait for Enter there)
bash scripts/robot/pi_session.sh stop             # always at the end of a slot
```
`start` also runs a watchdog (`tb3_dreamer/robot_server/watchdog.py`) in its own tmux session, and refuses to go
on without it. If the server process dies, the watchdog publishes zero velocity, switches the motors off and exits.
If `/cmd_vel` goes quiet for `cmd_timeout` while the robot is moving, it publishes zero velocity.
`stop` shuts the server down; the watchdog then stops the robot and switches the motors off, which is how their
system leaves the robot. Each session writes `server.log`, `watchdog.log` and the effective config to
`runs/<date>_robot_server/` (gitignored).

How our session interacts with their system:
- While our server runs, their bridge sees a second `/cmd_vel` publisher. It reports a conflict and refuses to
  drive. This clears a few seconds after we stop.
- If their operator disarms or presses E-stop, their bridge switches motor power off, which also stops our robot.
  That is expected, since only one group drives at a time.

## First session checklist
1. Connect a charged battery and switch the OpenCR board on. `pi_session.sh status` should report about
   11–12.6 V; 0 V means the motors have no power.
2. On the Pi: `bash scripts/robot/pi_session.sh start` (motors off).
3. From the trainer machine: `python scripts/teleop_check.py --host <pi-ip> --no-motion`. This checks the link and
   the scan size and never drives.
4. Put the robot on a box with its wheels off the ground. Then `pi_session.sh stop`, then
   `pi_session.sh start --motors -- --set real.auto_reset.mode=manual`, then
   `python scripts/teleop_check.py --host <pi-ip> --no-reset`. It drives 30 cm and turns. With the wheels up,
   the turn shows about 0 rad: odometry takes yaw from the IMU, and the body does not rotate.
5. Still wheels-up: start a forward command and `kill -9` the server's python process. If the wheels keep
   spinning, the drivers hold the last command, so add a watchdog on the Pi before any floor test.
   Run `pi_session.sh stop` afterwards. **Result on 2026-11-25: the wheels kept spinning at full commanded
   speed after `kill -9`, so the drivers have no command timeout of their own.** With the Pi-side watchdog, the
   same test (wheels up, 0.05 m/s) passes. When the server was frozen (SIGSTOP), the wheels kept going for the
   0.5 s timeout and were stopped within 1 s. When it was killed, they were stopped within 0.5 s and the motors
   switched off.
6. On the floor in a clear area, check that the lidar stop fires with a box in front of the robot. Then run
   `python scripts/smoke_test.py --env configs/env/real.yaml --episodes 2 --no-random` with manual resets.
7. Only once that works, switch to `real.auto_reset.mode=auto` and test auto-reset a few times before training.

## Training from the GPU box
The robot sits behind the team router, so the GPU box (`rl-group3@192.168.3.215`) cannot reach it directly.
A laptop on the team router relays through a reverse SSH tunnel. Measured on 2026-11-25: 112 ms per step through
the tunnel (control_dt 100 ms), 3 ms more than direct.

1. On the Pi: `bash scripts/robot/pi_session.sh start --motors`.
2. On the laptop, kept open for the whole session:
   `ssh -N -o ServerAliveInterval=15 -o ExitOnForwardFailure=yes -R 5555:192.168.0.174:5555 rl-group3@192.168.3.215`
3. On the GPU box, inside tmux so that an SSH drop does not stop training:
   `cd ~/RL-project && TB3_REMOTE_HOST=127.0.0.1 CUDA_VISIBLE_DEVICES=0 .venv/bin/python scripts/train_dreamer.py
   --configs tb3 tb3_real --jax.prealloc False --logdir runs/<date>_dreamer_real`.
   Pass the same `--logdir` in the next session to resume. A checkpoint is saved every 2 min (`tb3_real`).
4. To finish: Ctrl-C the trainer, run `pi_session.sh stop`, then close the tunnel.

Open the tunnel only during sessions: while it is open, anyone logged in on the GPU box can connect to its port.
`--jax.prealloc False` and one GPU keep us from taking memory the other groups on that box need.

## Our own SD card (fallback)
Use this only on a microSD card of our own, never on the shared robot's card. ROBOTIS ships no pre-built Humble
image, so the setup is Ubuntu Server plus a setup script. Reflashing erases the card.

1. On a Mac/PC with the card in a reader, install Raspberry Pi Imager (`brew install --cask raspberry-pi-imager`,
   or download it from raspberrypi.com).
2. In Imager, choose device **Raspberry Pi 4**, then OS **Other general-purpose OS → Ubuntu → Ubuntu Server 22.04.x
   LTS (64-bit)** (server, not desktop; 22.04, not 24.04), then the SD card.
3. In the customisation step, set:
   - hostname `tw01`
   - a username and password of your choice (then put them in `.env.robot`)
   - the lab Wi-Fi SSID and password, country `IN` (WPA2-personal only; campus enterprise Wi-Fi will not work)
   - SSH on, with public-key authentication; paste each teammate's `~/.ssh/id_ed25519.pub`
4. Boot the Pi on the robot and wait about 3 min for first-boot setup. Then copy the script over with
   `rsync -av scripts/robot/setup_sbc_humble.sh <user>@<robot-ip>:~/`, and on the robot run
   `bash setup_sbc_humble.sh --lds LDS-02 --domain 43`. This takes about 45 min.
5. Run `sudo reboot`, then `ros2 launch turtlebot3_bringup robot.launch.py`. The OpenCR firmware lives on the
   board, not the SD card, and is shared with the other group, so do not use `--flash-opencr`.

The script keeps ROS traffic on the robot (`ROS_LOCALHOST_ONLY=1`) and sets a non-default `ROS_DOMAIN_ID`. Our
trainer talks to the robot server over TCP, so nothing off the robot needs DDS.

## Where the pieces run
| piece | machine | python |
|---|---|---|
| ROS 2 drivers (`turtlebot3_bringup`) | robot RPi (their service on the shared robot) | system |
| robot server (`tb3_dreamer.robot_server`) | robot RPi | system (needs rclpy, numpy, yaml) |
| trainer (`scripts/train_dreamer.py`) | GPU box | `.venv` (3.11) |

The trainer only needs TCP port 5555 reachable on the robot-server machine. If the GPU box is on another
network, run an SSH tunnel from the GPU box: `ssh -L 5555:localhost:5555 <user>@<robot-server-ip>` and set
`remote.host: 127.0.0.1` in `configs/env/real.yaml`.

## Safety
- The robot server zeroes `/cmd_vel` in three cases: no command arrives within `cmd_timeout` (0.5 s), the client
  disconnects, or a handler errors. It also stops the robot on Ctrl-C, SIGTERM and SIGHUP.
- The robot server cannot stop the robot after `kill -9`, and the drivers do not stop by themselves: they keep the
  last command (checked wheels-up on 2026-11-25). The Pi-side watchdog started by `pi_session.sh` covers this. It
  covers a server crash and a frozen server, but not the watchdog itself dying at the same time.
- If the OpenCR board starts up without battery power, it finds no motors: the wheel encoders read 0 and the wheels
  ignore commands. Switch the OpenCR off and on with the battery connected. That also reboots the Pi.
- Both the server (`limits.stop_dist`) and the trainer (`safety.stop_dist`) refuse forward motion when the front
  lidar cone sees something closer than the threshold. Leave both on.
- `limits.v_max` and `limits.w_max` in `configs/robot_server/real.yaml` cap every command, auto-reset included. For
  first runs they are 0.10 m/s and 0.5 rad/s. Auto-reset's back-up move does not check behind the robot.

## Localization
Default is `/odom` (wheel odometry). It drifts over hours. Options, in order of effort:
1. Fixed start pose + short episodes + auto-reset driving back on odom (what we start with).
2. Map the arena once with `turtlebot3_cartographer`, then run `nav2` AMCL and set
   `topics.pose: /amcl_pose` in `configs/robot_server/real.yaml`.
3. Overhead camera with an AprilTag on the robot, publishing `geometry_msgs/PoseStamped`.
