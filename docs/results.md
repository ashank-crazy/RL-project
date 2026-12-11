# Results

Everything we have measured so far, the figures for the report, and what each one means. Last updated 2026-12-06.

**Where things are.**
- Figures (PNG for slides, PDF for the report) and the numbers behind them (`*_summary.csv`) are in `docs/figures/`.
- The per-episode logs of every run reported here are in `docs/data/runs/<run>/`, one folder per run.
  - Dreamer runs: `scores.jsonl`, the end step and return of each episode.
  - SAC runs: `monitor.monitor.csv` and `eval.csv`.
  - Every run also has its `config.yaml` and `git_hash.txt`.
- Checkpoints and full logs are too big for git. They stay on the GPU box in `~/RL-project/runs/<same name>`.
- Videos of the robot are not in git (`*.mp4` is ignored). Keep them in the team drive, named after the run they show.

**Definitions used throughout.**
- **Step:** one 0.1 s velocity command. On the real robot a step takes about 0.12 s, because of the Wi-Fi round trip.
- **Steps to goal:** the number of actions in an episode that reached the goal.
- **Success:** the episode ended at the goal.
  - Dreamer's `scores.jsonl` stores only the return. So an episode counts as a success when its return is above 5: the goal gives +10 and a collision -10, so returns split cleanly.
  - On SAC's logs this rule agrees with the logged success flag on every episode.
- **Episode end:** the goal is reached (within 0.20 m), or a collision happens, or 300 steps pass. A collision is a lidar return under 0.35 m or leaving the area's bounds.

## Headline numbers

| What | Result | Figure / run |
|---|---|---|
| Gazebo, open area: steps to 90 % success | **Dreamer 6.6k, SAC 22.3k (3.4x fewer)**, mean of 3 seeds each | `gazebo_seeds_*` |
| Gazebo, open area: success once trained | Dreamer 97-100 %, SAC 97-100 % (after 20k steps) | `gazebo_seeds_summary.csv` |
| Real robot, Gazebo policy with no real training (zero-shot) | 4 of 5 goals; it zigzags and needs ~100 steps (~50 in Gazebo) | `20261127_real_zeroshot` |
| Real robot, Dreamer from scratch | 50 % over the first 10.1k steps (limited by odometry drift); then **97 % (71 of 73)** with lidar re-anchoring; 14.8k steps in all | `real_run2` |
| Real robot, the trained policy acting with its mean action | **20 of 20 goals** (2 more were blocked by a person on purpose); median 42 steps, against 68 while training | `real_run2` |
| Gazebo, obstacle course | 90 % at 34k steps (open area: 6.6k); 90.4 % over the last 50k steps, an estimated 97 % of the goals that can be reached | `gazebo_course`, `course_map` |
| Gazebo rehearsal of the course demo | first try: goal 1 can't be reached and goal 2 collided 4 of 4; after the fixes, **17 of 18** goals with the mean action and **16 of 16** sampled | `course_map` |
| Real obstacle course, fine-tuned from Gazebo | morning: zero-shot 3 of 4, fine-tune 85 % over the last 20, demo 8 of 10 (goal 3 0 of 2) | `real_course_finetune1` |
| Real course as built, with goal 5 behind box 1 | Gazebo rehearsal **15 of 15**; on the robot goal 5 **6 of 9**, goals 1, 2, 4 9 of 11, **goal 3 region 1 of 8** | `real_course_finetune2`, `course_map_rehearsal4` |
| Real course, the filmed 4-goal demo (2026-12-06) | **8 of 8 goals** (goals 1, 2, 4 and 5, twice), no collisions, mean action; it ended 2.4 cm from the mark | `20261206_course_demo4` |
| Real course, goal 3 with the Gazebo course model | 1 of 3 (one timeout, one collision); 4 of 4 in Gazebo | `20261206_goal3_test_course3` |

## 1. Gazebo, open area: Dreamer against SAC

![success rate](figures/gazebo_seeds_success.png)

**Figures.**
- `gazebo_seeds_success`: success over the last 50 episodes against environment steps. The line is the mean of the 3 seeds; the band spans them.
- `gazebo_seeds_steps`: the steps each seed needed to reach 50, 80 and 90 % success.
- `gazebo_seeds_return`: episode return.

**Runs:** `20261126_dreamer_gazebo_s{0,1,2}` and `20261126_sac_gazebo_s{0,1,2}`.

**Setup.** The same task as on the real robot:
- 1.4 m x 1.4 m area, goals within ±0.5 m and at least 0.45 m away;
- 36 lidar bins, with 30 % of beams dropped like the LDS-02 drops them;
- random start heading.

Dreamer used the DreamerV3 parallel script: acting and training run asynchronously, as in the paper, with a train ratio of 512. SAC (Stable-Baselines3) ran one gradient step per environment step, done in a batch at the end of each episode. Per-step updates on the shared GPU box stretched the 0.1 s control step to 0.16-0.20 s.

| Seed | Dreamer: 50 / 80 / 90 % at step | SAC: 50 / 80 / 90 % at step | Success after 20k: Dreamer / SAC |
|---|---|---|---|
| 0 | 4.8k / 6.0k / 6.4k | 16.4k / 18.3k / 18.7k | 98.9 % / 98.9 % |
| 1 | 5.5k / 6.3k / 6.6k | 16.5k / 19.1k / 20.0k | 97.2 % / 99.6 % |
| 2 | 5.7k / 6.5k / 6.8k | 17.3k / 23.0k / 28.3k | 99.6 % / 97.1 % |

**What it shows.** Both methods end up equally good, but Dreamer gets there 3.4 times faster in environment steps. That is the paper's central claim: a world model makes online learning sample-efficient enough for a real robot. 6.6k steps is about 11 minutes of driving.

**For the report.** This is the sim result and the model-free comparison: the paper also compares Dreamer with model-free baselines on its robots. Use `gazebo_seeds_success` as the main panel and `gazebo_seeds_steps` as the compact version for slides.

## 2. Real robot, open area

### Zero-shot transfer (`20261127_real_zeroshot`)
The open-area Gazebo model (`20261126_dreamer_gazebo_pretrain`: 368k steps, 98 % over its last 100 episodes) ran on the robot with no learning.
- **Result:** it reached 4 of 5 goals, but zigzagged the whole way and needed 75-125 steps (about 50 in Gazebo).
- **Why:** the real motors lag, and Gazebo's don't, so the policy over-corrects its heading.
- **The 6th episode:** the motor driver lost the motors on a sagging battery, so the robot couldn't move. That episode is a time-out, not a policy failure. The robot server now stops the session when this happens.

There is no figure; the numbers are enough for one sentence in the report. Its point is the sim-to-real gap: the Gazebo policy transfers, but poorly. Learning on the robot fixes that.

### Dreamer from scratch on the robot (`20261127_dreamer_real_scratch`)

![real run 2](figures/real_run2.png)

**Figure:** `real_run2`.
- **Top:** success over the last 20 episodes.
- **Bottom:** steps to goal of each successful episode (dots), with their rolling median.
- **Grey:** the same task in Gazebo, 3 seeds.
- **Vertical line:** where lidar re-anchoring was switched on (the run was resumed from its own checkpoint).
- **Diamonds:** the demo run of the trained policy, afterwards.

| Part | Steps | Episodes | Reached goal | Median steps to goal |
|---|---|---|---|---|
| Wheel odometry only | 0-10.1k | 113 | 50 % | 99 |
| With lidar re-anchoring | 10.1k-14.8k | 73 | 97 % (71) | 60 |
| Demo, mean action (`20261127_real_demo_mean`) | - | 22 | 20; the other 2 were a person stepping in front on purpose | 42 (mean 48) |

**What it shows.** Dreamer learns goal-reaching on the real TurtleBot3 from scratch, with no simulator in the loop: the DayDreamer result on our robot.

**Why the first part plateaued.** It levelled off at about 50 % because of the robot's position estimate, not because learning failed.
- After about 25 minutes of drive-back resets, wheel odometry had drifted: the robot's true start slid away from where it thought it was.
- The training area moved toward real objects, and collisions went from about 2 in 32 episodes to about 32 in the next 81.
- **The fix:** the robot server matches the lidar scan against reference scans taken at the start, and corrects the pose after every reset. It made 42 corrections of 1-3 cm and 1-3°, and rejected none.
- **The result:** with the same network, success went to 97 % and steps to goal fell from about 100 to 60.

**Cost on the robot.** 14.8k steps is about 30 minutes of commands. With resets and a battery change it was about 1 h 20 min on the floor.

**Testing the re-anchoring in Gazebo.** We added 5 cm, 3 cm and 2° of odometry error per reset:
- without re-anchoring, the true start was 25 cm off within 6 resets;
- with it, the error stayed within the reset's own 6 cm tolerance.

The server logs of this test are on the GPU box, in `runs/drifttest_{on,off}.log`.

**For the report.** This is the main figure. Tell it as two parts:
1. It learns.
2. Drift then became the limit; re-anchoring removed it.

Odometry drift is one of the known risks in our plan (CLAUDE.md, "Known risks") for long runs without external localization, so this is a finding, not a flaw.

### Demo mode: the mean action
**What we saw.** While learning, the robot zigzags: DreamerV3 samples every action from its policy, for exploration, and nothing penalises wiggling. `--run.policy_mean True` (eval only) acts with the mean action instead.

**Results:**
- **Gazebo** (`20261127_policymean_test_{mean,sampled}`): 21 of 21 goals in 53.6 steps on average, against 19 of 19 in 60.3 with sampling.
- **Real robot:** a median of 42 steps against 68 over the last 30 training episodes. The robot drives in straight lines.

**For the demo.** Show training with sampled actions; its zigzag is exploration, so say so. Show the finished policy with the mean action.

## 3. Obstacle course in Gazebo

### Learning the course (`20261127_dreamer_gazebo_course`)

![course learning](figures/gazebo_course.png)

**Figure:** `gazebo_course`. Same layout as `real_run2`, over 50 episodes.
- **Blue:** the course.
- **Grey:** the open-area seeds from section 1.

**The course.** Two 30 cm boxes stand in a 2 m x 2 m area, 0.6 m ahead of the start and 0.6 m to its left (`configs/env/course_layout.yaml`). The start heading is random.
- A controller that drives straight at the goal reaches only 50 %; the rest hit a box.
- **Dreamer** reached 50 % at 7.1k steps, 80 % at 13.2k and 90 % at 34.1k. Over the last 50k steps it reached 90.4 % (4.0 % time-outs, 5.6 % collisions), with a median of 95 steps to goal.
- **Steps to goal are not comparable with the open area:** these goals are farther away (up to ±0.8 m) and need detours.

**Most of the remaining failures are goals that can't be reached.**
- 6.8 % of the goals the training sampler drew were in a pocket that the boxes and the area's edges wall off (next section). No policy can reach those.
- If all of them failed, the policy reaches about 97 % of the goals that can be reached (90.4 / 93.2). This is an estimate: the logs don't record each episode's goal.
- Since 2026-11-28 the sampler skips walled-off goals (`task.goal.require_path`, see below). This model was trained before that.

### Where the robot can go, and the demo rehearsals

![course map](figures/course_map.png)

**Figure:** `course_map`, a top view of the course, drawn by `scripts/plot_course.py`.
- **Light grey:** everywhere within 0.35 m of a box. The lidar would end the episode there.
- **Hatched:** free floor that the robot can't get to from the start without a collision.
- **Numbered goals:** the four demo goals of `configs/env/gazebo_course_demo.yaml`. Colours show the mean-action run; the text gives both runs.
- `course_map_rehearsal1` is the same map for the first rehearsal, with the old goal 1.

**How the rehearsals ran.** As the real demo will:
- the course model, with no learning;
- the robot server in real mode, so the robot drives back to the start after each episode, with re-anchoring;
- the start heading fixed;
- the four goals in turn.

Gazebo with the mean action is close to deterministic, so a goal tends to fail or succeed every time.

**Rehearsal 2, the result** (2026-11-28, `20261128_course_demo_rehearsal2` and `20261128_course_demo_sampled`): after the three fixes listed below.

| Goal | Mean action | Sampled actions |
|---|---|---|
| 1 (0.00, -0.75), open floor to the right | 5 of 5, median 127 steps | 4 of 4, median 140 |
| 2 (0.80, -0.60), past box 1 on the right | 5 of 5, median 167 | 4 of 4, median 184 |
| 3 (-0.60, 0.65), past box 2 on the left | 3 of 4 (1 collision at step 48) | 4 of 4, median 132 |
| 4 (-0.60, -0.60), open floor behind | 4 of 4, median 120 | 4 of 4, median 136 |
| **All** | **17 of 18** | **16 of 16** |

- **Resets:** all 36 drive-back resets reached the start, and the control loop held 9.2 steps/s.
- **Mean against sampled:** the mean action takes 5-12 % fewer steps. Gazebo hides most of the zigzag; on the robot the difference was bigger (median 42 against 68 steps, section 2).
- **The one miss** looks like the start-position problem below: a collision at step 48, while turning on the spot at the start.

**Rehearsal 1, and what it found** (2026-11-27, `20261127_course_demo_rehearsal`, `course_map_rehearsal1`). Mean action, 15 episodes:
- old goal 1 (0.55, 0.60): never reached (timed out 3, collided 1);
- goal 2: collided 4 of 4, at about step 55;
- goals 3 and 4: reached 7 of 7.

**Fix 1: old goal 1 can't be reached by any policy.**
- **Between the boxes:** the gap between their corners is 0.42 m, but the lidar must stay 0.35 m from both, which needs 0.70 m.
- **Around either box:** going round leaves the ±1.0 m bounds.
- **Lidar offset:** this holds even if we credit the lidar's 6.4 cm offset behind the robot's centre (`--margin 0.286`).
- **Where the plan went wrong:** it assumed the robot could go round one box. The goal sampler only checked that goals were 0.4 m from the boxes, not that a path exists.
- **The fix:**
  - The goal moved to (0.00, -0.75), on open floor to the right.
  - `tb3_dreamer/env/reach.py` flood-fills the free space from the start.
  - With `task.goal.require_path` (on for the course, keeping 0.40 m from the boxes), the sampler skips goals outside that space.
  - A demo goal sequence now warns if a goal can't be reached.

**Fix 2: the drive-back reset must stop within 3 cm of the start, not 6 cm.** The first try at rehearsal 2 (`20261128_course_demo_*_postol006`) found this.
- **What happened.** After goal 2 succeeded, the robot drove back from behind box 1 and stopped 4 cm towards that box: within the old 6 cm tolerance.
- **Why that breaks the course.** The start is 0.45 m from both boxes, and the lidar sits 6.4 cm behind the centre. So from exactly (0, 0), turning on the spot clears box 1 by only 3.6 cm.
- **The effect.**
  - From 4 cm closer, the policy's turn toward the next goal read 0.34 m on the lidar, which counts as a collision.
  - The next resets left the robot where it was, because it was already within tolerance.
  - So almost every following episode ended within about 40 steps: 6 of 39 and 3 of 35 reached.
- **How we checked it.** Odometry matched Gazebo's true pose throughout. With `pos_tol: 0.03` in `configs/robot_server/real.yaml`, the same sequence went 6 of 6, then 17 of 18 in the full rehearsal.
- **Why it matters on the robot.** This would have hit the real robot too, in both the demo and fine-tuning on the course. Training in Gazebo used exact teleport resets, so the policy never started off the mark.

**Goal 2 now works.** In rehearsal 1 it always followed the old goal 1's time-out, and so a reset after a 300-step wander. Since the fixes it is reached every time.

**What it means for the demo.**
1. All four goals work in Gazebo: 33 of 34 episodes over both runs. They take 120-185 steps, about 15-22 s each on the robot.
2. **The start is tight.** Turning on the spot clears box 1 by only a few centimetres. On the floor:
   - tape the start mark carefully;
   - check that the robot comes back to it within about 3 cm;
   - if resets struggle on the real floor, moving both boxes 5 cm further out (centres at 0.65 m) gives real slack.
3. **The way back from goal 2 is tight too.** The drive-back passes within 0.18 m of box 1's corner, measured from the lidar; the body clears it by only a few centimetres. Watch it on the robot; the reset turns away only from obstacles straight ahead.
4. **Policy.** The course model was trained with walled-off goals and exact starts. Fine-tuning it on the robot, with the new sampler and real drive-back resets, is the next step in any case.

## 4. Real obstacle course (2026-12-01 and 2026-12-06)

The Gazebo course policy on the real robot, then fine-tuned there.
- **Real-robot setup:**
  - the course of section 3, built on the lab floor;
  - drive-back resets with lidar re-anchoring;
  - the Pi-side watchdog and battery cutoff.
- **This is not the paper's setting.** It is the paper's stated future work: pretrain in simulation, then fine-tune on the robot. The no-simulator result is section 2.

### Morning: the nominal course (`20261201_course_zeroshot`, `20261201_dreamer_course_finetune`, `20261201_course_demo`)

![real course fine-tune 1](figures/real_course_finetune1.png)

**Figure:** `real_course_finetune1`.
- **Line:** success over the last 10 episodes.
- **Diamonds:** the demo afterwards.

**Results:**
- **Zero-shot:** the Gazebo course model (section 3) reached 3 of 4 goals.
- **Fine-tune:** 45 episodes, 6.5k steps from it, random goals.
  - 76 % in all and 17 of the last 20 (85 %).
  - By region: right and ahead-right 13 of 14, behind the start on the right 20 of 23, **back-left on box 2's side 0 of 7**.
- **Demo** (mean action, 4 goals in turn): 8 of 10.
  - Goals 1, 2 and 4 every time.
  - **Goal 3 (back-left) 0 of 2:** the robot turned left and right on the spot at the start for the whole episode (video).
  - The run ended part-way through an episode, so the robot was left where it stopped.

### What changed for the afternoon
- **The course config is the course as built.**
  - Two 35 x 13 x 25 cm boxes at the positions the lidar measured.
  - The area extended to 1.6 m ahead, for a new **goal 5 at (1.10, 0.00), straight behind box 1**: the robot must drive round box 1 on its right.
  - Gazebo starts jittered by 3 cm, like the robot's resets.
  - 60 % of the training goals are demo goals, weighted towards the hard ones (`task.goal.focus`).
- **Drive-back resets follow a planned route round the boxes.**
  - The trainer sends waypoints from `ReachMap.path_from`, and the robot server passes them.
  - In Gazebo the old straight drive-back got stuck at box 1's corner after goal 5, until it timed out.
- **Demos end cleanly.** They stop after whole episodes (`--run.episodes`) and drive the robot home (`--run.home_at_end`).
- **Gazebo checks:**
  - training on the measured course, `20261201_dreamer_gazebo_course2` (30k steps) and `course3` (21.6k, goal 5 practised most);
  - then the demo rehearsal `20261201_course_demo_rehearsal4`, with drive-back resets and the mean action: **15 of 15, goal 5 included** (figure `course_map_rehearsal4`), ending 2 cm from the start.
  - The rehearsal before the extra goal 5 practice (`rehearsal3`) reached goals 1-4 12 of 12, but goal 5 0 of 3: the robot turned towards it too early and cut box 1's back corner.

### Afternoon: fine-tuning on the as-built course (`20261201_dreamer_course_finetune2`)

![real course fine-tune 2](figures/real_course_finetune2.png)

**The run.** 30 episodes, 6.3k steps, from `course3`. It was resumed at step 4253 (vertical line), after the changes listed under the table below. Goals per region, from the replay files (`scripts/analyse_episodes.py`; per-episode lists in `docs/data/runs/*/episodes.txt`):

| Goal region | Morning fine-tune | Afternoon fine-tune |
|---|---|---|
| right, ahead-right (goals 1, 2) | 13 of 14 | 5 of 7 |
| behind the start, right (goal 4) | 20 of 23 | 4 of 4 |
| **behind box 1 (goal 5)** | - | **6 of 9** |
| **back-left, box 2's side (goal 3)** | **0 of 7** | **1 of 8** |

**The changes at the resume (step 4253):**
- box 2 moved out from 0.46 to 0.57 m from the start;
- the area extended to 1.3 m behind;
- demo goal 3 moved to (-0.70, 0.65).

**Other failures:**
- Two collisions were a person stepping in front on purpose. The robot stopped both times.
- One was goal 5 cutting box 1's front-right corner.

All 26 drive-back returns of this run took their planned routes without a failure.

### Goal 3: why it still fails on the robot
The replay places the robot at each failure:
- **Leaving the area behind the start.** The robot drove back first, as it should, and overshot x = -1.0 m before turning (the episode ends there). The fix: the area now reaches 1.3 m behind.
- **Drifting into box 2 while turning round at the start.** Box 2 was 0.46 m away, and the lidar read 0.35 m: a collision. The fix: box 2 moved out to 0.57 m.
- **After both fixes**, the robot still hovered between the start and box 2. It edged left towards the goal, then turned round and round instead of first backing away.

**Checked in Gazebo on 2026-12-02**, on the current layout with the robot's drive-back resets:
- **The afternoon model (`finetune2`) fails goal 3 in Gazebo too: 0 of 8** (`20261202_goal3_practice_rehearsal`, sampled actions). It drifted into box 2 or timed out, as on the robot.
- **The Gazebo model it started from (`course3`) reaches it 4 of 4** (`20261202_goal3_test_course3`, mean action, about 130 steps each).

So the robot fine-tune lost goal 3; it is not just the real motors. The likely reason is its first 4.2k steps, which ran on the old layout. There, heading back-left ended in a collision with box 2 or by leaving the area at x = -1.0, so the fine-tune learned to avoid that side.

On 2026-12-06 `course3` reached goal 3 on the robot 1 of 3 times (next section).

### Second session (2026-12-06): goal 3 test and the filmed demo
Both runs used the mean action, with no learning, on the course as built. Before each run, `scripts/course_check.py` measured the box faces within 2 cm of `course_layout.yaml`. Before the demo, the whole course was moved to the right on the floor, every piece together. The check then read box 1 at 0.47 m and box 2 at 0.56 m.

- **Goal 3 with `course3` (`20261206_goal3_test_course3`): 1 of 3.**
  - One try timed out (401 steps), one collided near the end (385 steps), and the success took 381 of the 400 allowed steps.
  - The robot spent most of each try 0.65-0.70 m from the goal, which is 0.96 m from the start.
  - In Gazebo the same model reaches it 4 of 4 (`20261202_goal3_test_course3`). The goal-3 practice run has not been done.
- **The 4-goal demo with `finetune2` (`20261206_course_demo4`): 8 of 8, no collisions.**
  - Two rounds of goals 1, 2, 4 and 5. Steps per goal, round 1 / round 2: 131 / 125, 187 / 188, 111 / 111, 223 / 226.
  - Goal 5 went round box 1 cleanly both times (it failed 2 of 2 in the Gazebo rehearsal).
  - Between tries, re-anchoring corrected 1-4 cm and 1-2.5 deg of odometry drift. The robot ended 2.4 cm from the mark, 1.6 deg off.
  - Filmed from behind the start and from the right side.
  - The robot ran at about 8 steps a second (median 122 ms per step), with the GPU box heavily loaded.
- **Where the robot stops.** A goal counts as reached when the middle of the wheel axle is within 0.20 m, and the episode ends there. So the robot stops on a 20 cm circle round the mark, not on the mark itself. The axle is near the robot's front, so its body sits about a robot length from the mark.
  - On the side video, with the floor marks as reference points, the axle ended 18 cm from goal 1 and 20 cm from goal 4 (`figures/demo_goal_radius_check.jpg`).
  - The same frames show that the marks were drawn within 1-4 cm of each other's positions (goals 1, 2 and 4).
  - Draw the 20 cm circles on the floor (`scripts/plot_floor_marks.py` makes the sheet, `figures/course_floor_marks.png`), or the video looks like a miss.
  - Stopping closer needs a smaller `goal_radius`. The model never practised the last 20 cm, so test that in Gazebo first.
- **What the first battery went on:** robot problems, all in `docs/robot.md`, "Problems seen on 2026-12-06".
  - The wheel motors did not answer after a boot; a power cycle fixed it.
  - The gyro drifted 3.5 deg/min after it calibrated while the robot was being handled.
  - Our server got no data under the other group's new Fast DDS setup; `pi_session.sh` now handles it.
  - The motor driver crashed at 11.1 V under load; the cutoff is now 11.3 V.

### What it means
- **For the report.** The robot fine-tunes a simulator-trained policy to a real obstacle course in about 13k real steps over the day. It learned the hardest route, round box 1 to the spot behind it, on the real floor.
- **What is still hard.** Goal 3 has not been reached on the robot. The fine-tuned model lost it in Gazebo as well, after its early episodes on the wrong layout.
- **For a live demo.** Use goals 1, 2, 4 and 5 (`configs/env/real_course_demo4.yaml`, `--run.episodes` in whole rounds, `--run.home_at_end True`). Show goal 3 only as "works in simulation".
  - Its Gazebo rehearsal with `finetune2` (`20261202_course_demo4_rehearsal`, mean action) reached goals 1, 2 and 4 6 of 6 times and ended 2.4 cm from the mark.
  - Goal 5 failed there 2 of 2: the route passed box 1's front-right corner at exactly the collision distance.
  - On the robot this model reached goal 5 6 of 8 times, with both misses at that corner. So goal 5 is the risky one in the demo.
  - The filmed demo on 2026-12-06 reached all 8 goals, goal 5 included (2 of 2).
- **Practical lessons:**
  - **Battery:** it drains about 0.5 V an hour even with the motors off (Pi and lidar). Start each driving block on a full battery (about 12.4 V); 11.3 V cuts out (11.0 V until 2026-12-06).
  - **Battery swaps restart the Pi.** Put the robot back on its mark by hand, start the server, and check the placement with `scripts/course_check.py`. Today it caught a 7 deg turn.
  - **Network drops:** a laptop dropping off the team router ends the session. A tunnel that drops mid-run only pauses it: the trainer reconnects, but only if the tunnel comes back within about 2 minutes.

## 5. All archived runs

| Run (`docs/data/runs/`) | What | Episodes | Steps | Result | Code |
|---|---|---|---|---|---|
| `20261126_dreamer_gazebo_pretrain` | open area, overnight; the model for zero-shot | 6892 | 368k | 98 % over the last 100 | c93a61d |
| `20261126_dreamer_gazebo_s{0,1,2}` | open area, seed sweep | 454-530 | 31-34k | 90 % at 6.4-6.8k | fc5bc36 |
| `20261126_sac_gazebo_s{0,1,2}` | open area, seed sweep | 472-633 | 50k | 90 % at 18.7-28.3k | (monitor CSVs) |
| `20261127_rehearsal_zeroshot` | robot-day procedure in Gazebo: zero-shot | 15 | 0.8k | 15 of 15 | b6ededa |
| `20261127_rehearsal_finetune` | robot-day procedure in Gazebo: fine-tune | 42 | 2.0k | 42 of 42 | 8484138 |
| `20261127_real_zeroshot` | real robot, Gazebo policy | 6 | 0.7k | 4 of 5 (+1 dead motors) | 1f6537e |
| `20261127_dreamer_real_scratch` | real robot, from scratch (run 2) | 186 | 14.8k | 50 %, then 97 % | e9cedbb |
| `20261127_real_demo_mean` | real robot, demo with the mean action | 22 | 1.0k | 20 of 20 genuine | e9cedbb |
| `20261127_policymean_test_{mean,sampled}` | Gazebo, mean against sampled action | 21 / 19 | 1.1k each | all reached; 53.6 / 60.3 steps | 33c2cde |
| `20261127_dreamer_gazebo_course` | Gazebo obstacle course | 948 | 103k | 90 % at 34k | 2983ddb |
| `20261127_course_demo_rehearsal` | Gazebo course demo, rehearsal 1, mean action | 15 | 2.3k | goals 3, 4 yes; 1, 2 no | dcf9177 + random_yaw false |
| `20261128_course_demo_{rehearsal2,sampled}_postol006` | rehearsal 2 before the reset fix (6 cm tolerance) | 39 / 35 | 2.4k each | 6 / 3 reached | 507a7e5 |
| `20261128_course_demo_rehearsal2` | Gazebo course demo, rehearsal 2, mean action | 18 | 2.4k | 17 of 18 | 479b64a |
| `20261128_course_demo_sampled` | the same, sampled actions | 16 | 2.4k | 16 of 16 | 479b64a |
| `20261201_course_zeroshot` | real course (nominal), Gazebo course model | 4 | 0.8k | 3 of 4 | d3fa9ab |
| `20261201_dreamer_course_finetune` | real course (nominal), fine-tune | 45 | 6.5k | 76 %, 85 % over the last 20 | d3fa9ab |
| `20261201_course_demo` | real course demo, mean action, 4 goals | 10 | 2.0k | 8 of 10 | d3fa9ab |
| `20261201_dreamer_gazebo_course{2,3}` | Gazebo, measured course + goal 5, demo-goal practice | 236 / 135 | 30k / 21.6k | 93 % / 80 % at the end | e88eede / d1689e7 |
| `20261201_course_demo_rehearsal3{_straightreset,}` | Gazebo rehearsal, straight vs routed resets | 5 / 15 | 0.8k / 2.3k | reset stuck behind box 1 / goal 5 0 of 3 | e88eede / ebb3ea5 |
| `20261201_course_demo_rehearsal4` | Gazebo rehearsal after goal 5 practice | 15 | 2.4k | 15 of 15 | d1689e7 |
| `20261201_dreamer_course_finetune2` | real course as built, fine-tune (resumed at step 4253) | 30 | 6.3k | 16 of 30; by region above | d1689e7, then 0bea7f8 |
| `20261202_course_demo4_rehearsal` | Gazebo rehearsal of the 4-goal demo with `finetune2`, mean action | 8 | 1.3k | 6 of 8: goals 1, 2, 4 all; goal 5 0 of 2 | c527594 |
| `20261202_goal3_practice_rehearsal` | Gazebo rehearsal of goal-3 practice from `finetune2` (`episodes.txt`) | 13 | 3.3k | 2 of 13; goal 3 0 of 8 | 40d40c7 |
| `20261202_goal3_test_course3` | Gazebo, `course3` on goal 3 alone, mean action | 4 | 0.5k | 4 of 4 | 56de31f |
| `20261206_goal3_test_course3` | real course, `course3` on goal 3 alone, mean action | 3 | 1.2k | 1 of 3 | 1603720 |
| `20261206_course_demo4` | real course, the filmed 4-goal demo with `finetune2`, mean action | 8 | 1.3k | 8 of 8 | 1603720 |

## 6. Rebuilding the figures

From a fresh clone, with numpy and matplotlib (the `.venv` from `scripts/setup_gpu.sh` has both):

```bash
python scripts/plot_seed_sweep.py     # gazebo_seeds_{success,steps,return} + gazebo_seeds_summary.csv
python scripts/plot_real_run.py       # real_run2 + real_run2_summary.csv
python scripts/plot_course.py --name course_map_asbuilt    # the current course and demo goals, no run
# A course map must be drawn on the layout its run had: take configs/env from that commit first, then restore it:
#   git checkout d3fa9ab -- configs/env        (nominal course: rehearsals 1 and 2)
#   python scripts/plot_course.py --config configs/env/gazebo_course_demo.yaml --demo docs/data/runs/20261128_course_demo_rehearsal2 \
#       --compare docs/data/runs/20261128_course_demo_sampled --name course_map
#   python scripts/plot_course.py --config configs/env/gazebo_course_demo.yaml --demo docs/data/runs/20261127_course_demo_rehearsal \
#       --compare "" --goals 0.55,0.60 0.80,-0.60 -0.60,0.65 -0.60,-0.60 --name course_map_rehearsal1
#   git checkout d1689e7 -- configs/env        (measured course, goal 5: rehearsal 4)
#   python scripts/plot_course.py --config configs/env/gazebo_course_demo.yaml --demo docs/data/runs/20261201_course_demo_rehearsal4 \
#       --name course_map_rehearsal4
#   git checkout HEAD -- configs/env
python scripts/plot_real_run.py --run docs/data/runs/20261201_dreamer_course_finetune --sim "" --window 10 \
    --demo docs/data/runs/20261201_course_demo --demo-excluded 0 --name real_course_finetune1 --title "..."
python scripts/plot_real_run.py --run docs/data/runs/20261201_dreamer_course_finetune2 --sim "" --demo "" --window 10 \
    --mark 4253 "box 2 moved out, area extended" --mark-at top --name real_course_finetune2 --title "..."
python scripts/analyse_episodes.py runs/<run> --env configs/env/real_course_demo.yaml   # on the GPU box: needs replay/
python scripts/plot_real_run.py --run docs/data/runs/20261127_dreamer_gazebo_course --run-label "Gazebo obstacle course" \
    --demo "" --sim "docs/data/runs/20261126_dreamer_gazebo_s*" --sim-label "Gazebo open area, no boxes" --window 50 \
    --xlabel "environment steps in Gazebo (thousands); 1 step = 0.1 s" --name gazebo_course \
    --title "Dreamer learns the obstacle course in Gazebo" --subtitle "..."   # gazebo_course
```

All of these default to the copies in `docs/data/runs/`. To add a new run:
1. Copy its `scores.jsonl` (or the SAC CSVs), `config.yaml` and `git_hash.txt` from the GPU box into `docs/data/runs/<run>/`.
2. Point the script at it with `--run`, `--demo` or `--sim`.
3. Add a row to the tables above.
