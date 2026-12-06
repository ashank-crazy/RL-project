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
  Since 2026-12-04 the services are called `meridian-turtlebot3-bringup` and `meridian-turtlebot3-bridge`, and a
  supervisor restarts the driver if it dies (with motor torque off and odometry back at zero).
- The drivers run with `ROS_DOMAIN_ID=30`, `ROS_LOCALHOST_ONLY=1`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and
  `CYCLONEDDS_URI=file:///etc/eventmonitor/cyclonedds.xml`. Since 2026-12-04 they use Fast DDS instead, on
  127.0.0.1 only (`/etc/meridian/fastdds-loopback.xml`). `pi_session.sh` gives our processes a Fast DDS profile
  of our own (`runs/fastdds_loopback_peers.xml`); see "Problems seen on 2026-12-06" for why.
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

Problems seen on 2026-12-06 (all with the robot on its mark; `pi_session.sh status` shows torque, battery, encoders):
- **The wheels never moved after a boot.** The server stopped with `robot not responding` on the first step.
  `/sensor_state` said torque on, but both raw wheel encoders read 0, and odometry had not changed since the
  driver started. A wheel motor reports its position even when still, so 0/0 means the motors were not answering
  the board. Switching the robot off and on fixed it (encoders 3043/3459 afterwards). `status` now flags 0/0.
- **The heading drifted 3.5 deg/min with the robot standing still.** The driver calibrates the gyro for 5 s when it
  starts (about a minute after power-on, and again whenever their supervisor restarts it), and odometry takes its
  heading from the gyro. Someone had handled the robot during that calibration. Keep the robot still on its
  mark until `journalctl -u meridian-turtlebot3-bringup` shows `Calibration End`. Drift also spoils the
  re-anchor match (49% inliers that day). After a still boot the drift was 0.
- **After the reboot our server got no data.** It saw the topics but received no `/scan`, `/odom` or battery,
  and the `/motor_power` call failed. On loopback there is no multicast, so Fast DDS finds peers only through
  unicast to participant slots 0-3. The driver had come up in slot 6 and our server in slot 8, so they never met.
  `pi_session.sh` now announces our processes to slots 0-31 (`fastdds_loopback_peers.xml`, written at start).
- **The driver crashed on a low battery.** At 11.06-11.10 V, 12 s into the goal-3 test, it logged `There is no
  status packet!`, then `stack smashing detected`, and died; their supervisor restarted it with torque off and
  odometry at zero. Same failure as 2026-11-27 at 11.2 V. After such a crash, put the robot back on its mark by
  hand (`go_home.py` cannot: odometry restarted) and restart our session. Drive on a charged battery. The
  watchdog's cutoff is now 11.3 V (was 11.0 V), so a session ends before the battery gets there.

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

## Learning runs on the robot
The Gazebo model to start from is `runs/20261126_dreamer_gazebo_pretrain` on the GPU box (368k steps, 97-99 %
success in Gazebo). In Gazebo, Dreamer from scratch reached 90 % success after ~6.6k steps (about 12 min of
driving; `docs/figures/gazebo_seeds_*`).

**Before.** Charge the battery, connect it, then switch the OpenCR off and on (it finds the motors only if it
boots on battery). Clear at least 1.5 m x 1.5 m of hard floor (not the mat), and put the robot in the middle,
facing +x of the area. Mark that start pose (position and heading) with tape: every session must start with the
robot on it, because the robot server takes its lidar reference there (see "Odometry drift" below). Someone stays
at the OpenCR switch. Sync the Pi from the laptop:
`git push ssh://ubuntu@192.168.0.174/home/ubuntu/DayDreamer/RL-project robot/shared-pi-bringup:refs/remotes/origin/robot/shared-pi-bringup`,
then on the Pi `git merge --ff-only origin/robot/shared-pi-bringup`.

**Session.** Steps 1-2 of "Training from the GPU box". `runs/<session>/watchdog.log` on the Pi must show
`battery guard: stop below 11.30 V` and then `battery ... V` once a minute. Then, on the GPU box in tmux, with
`R="TB3_REMOTE_HOST=127.0.0.1 CUDA_VISIBLE_DEVICES=0"` and `D=".venv/bin/python scripts/train_dreamer.py
--configs tb3 tb3_real --jax.prealloc False"`, in this order:

| Run | Command (after `env $R $D`) | Time |
|---|---|---|
| 1. Zero-shot: the Gazebo policy, no learning | `--script eval_only --run.from_checkpoint runs/20261126_dreamer_gazebo_pretrain --run.steps 800 --logdir runs/<date>_real_zeroshot` | ~5 min |
| 2. Dreamer from scratch (the demo) | `--run.steps 10000 --logdir runs/<date>_dreamer_real_scratch` | 30-45 min |
| 3. Fine-tune from Gazebo | `--run.from_checkpoint runs/20261126_dreamer_gazebo_pretrain --run.steps 5000 --logdir runs/<date>_dreamer_real_finetune` | 15-30 min |

Each run stops itself at `--run.steps` (training runs after their next checkpoint, at most ~4 min later); Ctrl-C
also works. If the trainer stops with `robot not responding`, the robot server saw 2 s of commanded motion with
no odometry motion, or 2 s without `/odom` or `/scan` (the motor driver died or restarted with torque off), and
refuses further steps so that no fake experience is recorded. Check the battery, run `pi_session.sh stop`, then
`start --motors`, and rerun the same command with the same `--logdir`. Keep the robot server running between runs, so (0, 0) stays the same spot. If the battery stays
below 11.3 V for 10 s, the watchdog stops the robot, switches the motors off and ends the session; after
charging, start the session again and rerun the same command with the same `--logdir` to resume (checkpoints
every 2 min). Film runs 2 and 3, the clumsy start as well as the end.

**Odometry drift.** Wheel odometry drifts. In run 2 on 2026-11-27, after ~25 min of drive-back resets the robot's
start had moved on the floor, the training area slid toward real objects, collisions went from ~2 in 32 episodes
to ~32 in the next 81 and success stalled at ~65%. The robot server now re-anchors (`real.reanchor` in
`configs/robot_server/real.yaml`): when the session starts it keeps three lidar scans at the start pose as a
reference, and after every drive-back it matches the scan against them; if odometry is off by more than 2 cm or
1.5 deg it corrects the pose and drives home again (`re-anchored: odometry was off by ...` in the server log;
`re-anchor skipped: ...` means the match was not trusted). So: start each session with the robot on its tape
mark and nobody moving within a couple of metres for the first seconds, and keep furniture where it was. In
Gazebo with 5 cm / 3 cm / 2 deg of odometry error added per reset, the robot's true position after a reset grew
to 25 cm off within 6 resets without re-anchoring and stayed within the reset's own 6 cm tolerance with it.

**Zigzag.** DreamerV3 samples every action from its policy (also in eval_only), and nothing penalises wiggling,
so the robot zigzags towards goals while learning; the drive-back resets are scripted and run straight. For a
demo of a trained policy, add `--run.policy_mean True` to an `--script eval_only` command: it acts with the
policy's mean action instead of a sample. In Gazebo with the open-area model it reached 21 of 21 goals in 53.6
steps on average, against 19 of 19 in 60.3 steps with sampling (Gazebo's ideal motors hide most of the zigzag;
expect a bigger difference on the robot).

Rehearsed in Gazebo on 2026-11-27 with the robot server in real mode
(`DD_SIM_SERVER_CONFIG=configs/robot_server/real.yaml bash scripts/sim/podman_sim.sh up`, drive-back resets,
then the same commands with `TB3_REMOTE_PORT=5556`): run 1 reached the goal in 15 of 15 episodes; run 3 loaded the
Gazebo weights, reached the goal in 32 of 32 episodes from the first one, started training once ~1k steps were
in the replay buffer, saved checkpoints in its own logdir and stopped itself; 115 ms per step. Rerunning run 3's
command with the same logdir resumed it from its own checkpoint (agent and logger) and continued counting
steps. Training (runs 2 and 3) only starts after about 1k steps (~3-4 min with resets), so the first minutes of
run 2 are random driving. The battery cutoff was tested in the container with a fake `/battery_state` of 10.8 V:
it tripped after 10 s, stopped the watched process and exited (Gazebo has no `/motor_power`; the Pi does).

### Results, 2026-11-27 (open area, Dreamer from scratch, `runs/20261127_dreamer_real_scratch`)
| Part | Steps | Episodes | Reached goal | Steps to goal |
|---|---|---|---|---|
| Run 2, first battery (odometry only) | 0-10.1k | 113 | 3/15 at first, ~10/15 from ~4k steps, then stuck there (drift) | ~100-116 late on |
| Run 2 resumed with lidar re-anchoring | 10.1k-14.8k | 73 | 71/73 (97%) | median 60 |
| Demo of the trained policy (`--run.policy_mean True`, `runs/20261127_real_demo_mean`) | - | 22 | 20/22; both misses were a person stepping in front on purpose | 48 (median 42) |

Re-anchoring corrected odometry 42 times (1-3 cm, 1-3 deg each) and never rejected a match; no reset timeouts or
stall stops. Learning took ~30 min of robot time to ~65% (drift-limited) and ~1 h 20 min in all to 97%.
Figure: `docs/figures/real_run2.{png,pdf}` (`python scripts/plot_real_run.py`), numbers in `real_run2_summary.csv`;
what it shows and how to use it in the report: [results.md](results.md).

### Obstacle course (after the open-area runs)

**Current procedure (2026-12-02).** Results are in [results.md](results.md#4-real-obstacle-course-2026-12-01).

**The course.** It is in `configs/env/course_layout.yaml`, as built and measured:
- two 35 x 13 x 25 cm boxes;
- box 1's front face 0.49 m ahead of the start;
- box 2's inner face 0.57 m to the left;
- the area from 1.3 m behind the start to 1.6 m ahead, and 1 m to each side;
- five demo goals taped in `configs/env/real_course_demo.yaml`, goal 5 straight behind box 1.

**Battery.** Use a full battery (about 12.4 V) for each block of driving. It drains about 0.5 V an hour even with the motors off, and swapping it restarts the Pi.

**Each session:**
1. **Place and start.** Put the robot on the start mark (wheel axle on the cross, facing the middle of box 1). Then run `pi_session.sh start`, motors off.
2. **Check the placement** with the lidar: `python scripts/course_check.py --host <pi>`.
   - The box faces should read within about 3 cm of the layout.
   - If box 1 reads off to one side, the robot is turned. Turn it, then stop and start the server again: it takes the start pose and its re-anchor reference when it starts.
3. **Motors and tunnel.** Run `pi_session.sh motors on` and open the tunnel.

   The commands in steps 4 and 5 run on the GPU box in tmux, after
   `env TB3_REMOTE_HOST=127.0.0.1 CUDA_VISIBLE_DEVICES=<free GPU> .venv/bin/python scripts/train_dreamer.py --configs tb3 tb3_real_course --jax.prealloc False`.
4. **Battery 1: the demo, filmed.** Two rounds of goals 1, 2, 4 and 5 (goal 3 still fails on the robot), with the afternoon model, ending on the mark:
   `--script eval_only --env.tb3.config configs/env/real_course_demo4.yaml --run.from_checkpoint runs/20261201_dreamer_course_finetune2 --run.policy_mean True --run.episodes 8 --run.home_at_end True --run.steps 1e5 --logdir runs/<date>_course_demo4`
   - `--run.episodes` counts whole episodes: keep it a multiple of 4, so each round is complete.
   - Rehearsed in Gazebo on 2026-12-02 (`20261202_course_demo4_rehearsal`): goals 1, 2 and 4 every time (6 of 6), and the robot ended 2.4 cm from the mark. **Goal 5 failed 2 of 2:** the route passed box 1's front-right corner at exactly the 0.35 m collision distance.
   - On the robot this model reached goal 5 6 of 8 times while training (sampled actions), and both misses were at that same corner. The mean action has not been tried there.
   - Goal 5 comes last in each round, so a miss doesn't spoil the round. If it misses both times, the video still has goals 1, 2 and 4 twice.
5. **Battery 2: goal 3, starting from the Gazebo model.**
   - **Why this model.** In Gazebo on 2026-12-02 the afternoon model (`finetune2`) reached goal 3 0 of 8 times, while the Gazebo model it started from (`20261201_dreamer_gazebo_course3`) reached it 4 of 4 with the current layout. So the robot fine-tune lost goal 3. Its first 4.2k steps ran on the old layout, where heading back-left ended in a collision with box 2 or by leaving the area at x = -1.0.
   1. **Test the Gazebo model on goal 3, no learning** (about 5 min):
      `--script eval_only --env.tb3.config configs/env/real_course_demo_goal3.yaml --run.from_checkpoint runs/20261201_dreamer_gazebo_course3 --run.policy_mean True --run.episodes 3 --run.home_at_end True --run.steps 1e5 --logdir runs/<date>_goal3_test_course3`
      - If it reaches goal 3, that points to the old layout rather than the real motors as the cause of the robot's goal-3 failures. Either result is worth a line in the report.
   2. **Goal-3 practice** from the same model, with 44 % of the goals at goal 3 and 22 % at goal 5 (`configs/env/goal3_practice.yaml`; the usual course fine-tune gives them 25 % and 18 %):
      `--env.tb3.config configs/env/real_course_goal3.yaml --run.from_checkpoint runs/20261201_dreamer_gazebo_course3 --run.steps 6000 --logdir runs/<date>_dreamer_course_goal3`
   3. **Check.** `python scripts/analyse_episodes.py runs/<date>_dreamer_course_goal3` on the GPU box lists every goal-3 and goal-5 try. If the robot reached goal 3 in most of its last tries, run one round of all five goals with the new model: the demo command with `configs/env/real_course_demo.yaml`, `--run.episodes 5` and `--run.from_checkpoint runs/<date>_dreamer_course_goal3`. Otherwise goal 3 stays "works in simulation".
   - Rehearsed in Gazebo on 2026-12-02 from `finetune2` (`20261202_goal3_practice_rehearsal`, 2.5k steps): it trained, saved its checkpoint and stopped itself at `--run.steps`, and the routed returns worked.
   - For a fine-tune on the usual goal mix (60 % demo goals), leave out `--env.tb3.config`.
6. **Home and analysis.**
   - `scripts/go_home.py` drives the robot back to the mark at any time, for example after a training run that stopped part-way through an episode.
   - `scripts/analyse_episodes.py` on the GPU box lists every episode's goal and outcome from the run's replay files.

The older procedure, for the nominal course of 2026-11-27, follows.

**The nominal course.** Two cardboard boxes in a 2 m x 2 m area: box 1 centred 0.6 m straight ahead of the start, box 2 0.6 m to its left, both about 30 x 30 cm and at least 20 cm tall. The Gazebo twin is pretrained in `runs/20261127_dreamer_gazebo_course` on the GPU box.
- 100k steps: 50 % success at 7k steps, 80 % at 13k, 90 % at 34k, then about 90 %.
- A straight-to-goal controller gets 50 %.

Same session steps as above, with `--configs tb3 tb3_real_course`:

| Run | Command (after `env $R $D`, with `tb3_real_course` in place of `tb3_real`) |
|---|---|
| Zero-shot | `--script eval_only --run.from_checkpoint runs/20261127_dreamer_gazebo_course --run.steps 800 --logdir runs/<date>_course_zeroshot` |
| Fine-tune | `--run.from_checkpoint runs/20261127_dreamer_gazebo_course --run.steps 6000 --logdir runs/<date>_dreamer_course_finetune` |
| Demo (tape the 4 goals in `configs/env/real_course_demo.yaml`) | `--script eval_only --run.policy_mean True --env.tb3.config configs/env/real_course_demo.yaml --run.from_checkpoint runs/<date>_dreamer_course_finetune --run.steps 2000 --logdir runs/<date>_course_demo` |

For the "it adapts" demo, after fine-tuning move a box into the robot's usual path and rerun the fine-tune
command with the same logdir and a higher `--run.steps`.

Checked in Gazebo (2026-11-27): the lidar sees the boxes at 0.50 m (ahead) and 0.44 m (left) from the start; a
straight-to-goal controller reaches only 15 of 30 random goals (the rest hit a box), so the course needs learning;
with the real-mode server (drive-back resets), 21 of 21 resets got back to the start, including from next to a box.

Demo rehearsals in Gazebo (`gazebo_course_demo.yaml`, drive-back resets; details in
[results.md](results.md#3-obstacle-course-in-gazebo), map in `docs/figures/course_map.png`):
- **Rehearsal 1** (2026-11-27) showed that the old goal 1 (0.55, 0.60) can't be reached: the boxes and the bounds
  wall it off. It is now (0.00, -0.75), and random course goals in that pocket are skipped (`task.goal.require_path`).
- **Rehearsal 2** (2026-11-28) reached 17 of 18 goals with the mean action and 16 of 16 with sampled actions. That
  was only after the reset tolerance went from 6 cm to 3 cm (`auto_reset.pos_tol`).

**The start is tight on the course.** Tape it carefully and check that the robot returns to it within ~3 cm.
- **Why:** the start is 0.45 m from both boxes and the lidar sits 6.4 cm behind the centre, so turning on the spot
  clears box 1 by only 3.6 cm.
- **What happened at 6 cm:** a reset that stopped 4 cm towards box 1 turned every later episode into a lidar
  "collision" within ~40 steps.
- **On the floor:** if the robot can't get back within 3 cm, move both boxes out to 0.65 m.
- **The way back from goal 2** passes within ~0.18 m of box 1's corner (lidar distance), so watch that reset.
- **Sync the Pi before the next session**, since the reset tolerance lives in `configs/robot_server/real.yaml` and
  the Pi still has 6 cm.

First real zero-shot run (2026-11-27, stand-in battery at 11.2 V, `runs/20261127_real_zeroshot` on the GPU box):
the Gazebo policy reached the goal in 4 of 5 episodes, but zigzagged left and right the whole time and needed
75-125 steps (~50 in Gazebo): the real motors respond with a lag that Gazebo does not have, so the policy
over-corrects its heading. One episode ended after 9 steps on a lidar return under 0.35 m (keep people more than
0.5 m away, in every direction). In the sixth, the motor driver lost the motors ("There is no status packet!",
probably the low battery sagging under the jerky load); the platform restarted it with torque off, and the
trainer kept stepping a robot that could not move. The robot server now stops the session when that happens
(`stall:` in `configs/robot_server/real.yaml`). Run the learning runs on a full battery.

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
