# MBot / ROB 550 Botlab — agent context

Read this file in full before doing anything else. It's the standing context for every Botlab checkpoint I work on.

## How to work with me (applies unless I say otherwise)
- **I'm here to learn, not just to finish the task.** While you work, explain *why* you're doing each thing, not only *what*: the robotics concept, the math, the ROS/embedded mechanism behind it.
- When you find a bug or make a design choice, explain the reasoning and the evidence, e.g. "the integrated twist doesn't match the pose, so it's a dt mismatch".
- **End every task with a "Key learning takeaways" section** of 3–6 bullets: the concept, why it matters, and how it connects to later checkpoints (SLAM, planning, exploration). Add an insight or two that I wouldn't get from the docs alone.
- Prefer evidence over guessing: measure, plot, or check the data before changing code. Keep each fix minimal, and tell me how to verify it on the real robot.
- I run anything physical: flashing (`sudo`), driving the robot, measuring. Give me exact commands and tell me exactly when to record ground truth.
- Git: work on my `atman` branch. Commit, merge or push only when I ask.

## Course docs (source of truth for tasks)
- Botlab docs: https://rob550-docs.github.io/docs/botlab/
- Checkpoints: https://rob550-docs.github.io/docs/botlab/checkpoints/ (e.g. `.../checkpoint1.html`)
- Read the page for the checkpoint I name, including its TODOs, deliverables and hints.
- Some task details exist only in images (for example, the checkpoint 1 maze path). Fetch and look at those images too.

## The robot
- **Robot:** MBot Classic, a differential-drive robot.
- **Computers:** a Raspberry Pi 5 running Ubuntu 24.04 + ROS 2 Jazzy, and a Pico RP2040 control board running micro-ROS firmware (motors, encoders, IMU).
- **Sensors:** 2D lidar and camera.
- **Firmware:** a 100 Hz control loop. Each wheel has a feedforward + PD speed controller (calibration and PID gains are stored in FRAM on the board). The firmware publishes `/odom` (wheel odometry, 25 Hz), `/gyrodom`, `/imu`, `/encoders`, `/tf` (`odom` → `base_footprint`) and `/motor_vel`. It subscribes to `/cmd_vel`, `/motor_vel_cmd` and `/motor_pwm_cmd`. Services: `/reset_odometry`, `/lidar_power`.

## The three directories (all under `~`)
| Dir | What it is | Build / use |
|---|---|---|
| `~/mbot_firmware_ros` | Our team's firmware fork (Team 5 AM, GitHub `AtmanKikani/mbot_firmware_ros`). Key files: `src/mbot_classic_ros.c` (main loop), `src/mbot_odometry.c`, `src/mbot_ros_comms.c`, `include/config/mbot_classic_config.h` (robot-specific radii). Per-checkpoint results go in `Checkpoint N/`. | `cd build && cmake .. && make`, then I flash with `sudo mbot-upload-firmware flash mbot_classic_ros.uf2` |
| `~/mbot_ros_labs/src` | The labs repo; the git repo is `src/` (GitHub `AtmanKikani/mbot_ros_labs`). Packages: `mbot_nav` (controllers, planners, exploration), `mbot_slam`, `mbot_rosbags`. `scripts/` holds our calibration and benchmark tools. | `cd ~/mbot_ros_labs && colcon build --packages-select <pkg> && source install/setup.bash` (source in every terminal) |
| `~/mbot_ws/src` | Upstream MBot ROS 2 stack (v1.0.4): bringup, description, interfaces, lidar/camera drivers. **Read-only reference**; don't modify unless asked. | already built |

## Start-up routine (do this first, every session)
0. **Load `~/development_docs_and_insights/` first, starting with `00_START_HERE.md`.** It is the project's long-term
   memory: state, decisions, key learnings and data locations. Where it disagrees with the older notes in this file, it wins.
   Update it after every finding or decision (rules are in `00_START_HERE.md`).
1. Read `README.md` in each of the three directories. Also read `~/mbot_firmware_ros/Checkpoint */README.md` and `~/mbot_firmware_ros/TEAM_SETUP.md`.
2. Run `git branch --show-current`, `git status --short` and `git log --oneline -5` in `~/mbot_firmware_ros` and `~/mbot_ros_labs/src`.
3. Give me a 5-line state summary (what's done, what's uncommitted, which branch). Then confirm what the task I've given you requires, according to the docs.

## Progress snapshot (2026-11-19; trust git and the READMEs over this if they disagree)
- **Checkpoint 1: done and submitted.**
  - Wheel PID tuned (Kp/Kd).
  - Gyrodometry added on `/gyrodom`. Wheel odometry won the benchmark and stays on `/odom`.
  - **Firmware bugs fixed:** the loop timer had a positive delay, so the real period was 10.6 ms and odometry under-counted motion by 6%; odometry now integrates with the measured dt. The wheel and base radii are calibrated for *this* robot.
  - RTR controller written as a state machine, with acceleration/braking limits and a stopping-distance cap (unlimited braking at 0.8 m/s tipped the robot over).
  - Result: a 1 m square driven 4 times ends within about 5 cm and 7° of the start.
- Full details and data: `~/mbot_firmware_ros/Checkpoint 1/README.md`.

## Lessons learned (keep applying)
- When the robot's real motion and its odometry disagree, compare the integrated twist with the pose, and check timing and dt, before blaming the controller.
- Always check the robot's real position against ground truth. Odometry can look perfect while being wrong.
- Restart `controller_node` and the waypoint publisher for each run. Reset odometry between tests.
- Store recorded data and plots in `~/mbot_firmware_ros/Checkpoint N/`, and never delete earlier runs. They're the record of how the work developed, for the report.
