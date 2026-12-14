# MBot Botlab (ROB 550, team 5 AM): development docs and insights

**Load this folder at the start of every session** (`~/development_docs_and_insights`). Then read `09_handoff.md` for where the last session left off. It is the long-term memory of the project: what was built, what
was measured, what was decided and why, and what bit us. Chat context is lost between sessions; this folder isn't.

Last full update: 2026-12-13 evening (heading filter and wheel desaturation firmware written; Event 1 path announced).

## How to work with the owner (Atman); from `sources/agent_prompt.md`
- Explain **why**, not just what. End every task with **"Key learning takeaways"** (3-6 bullets).
- Evidence over guessing: measure, plot or check data before changing code. Keep fixes minimal; say how to verify on the robot.
- **Atman does everything physical:** flashing (`sudo`), driving, measuring. Give exact commands and say exactly when to record ground truth.
- **Git:** work on `atman`. Commit, merge or push **only when asked**. Experiments and test tooling go on the
  `characterisation-testing` branch (both repos), so `atman` stays clean.
- `~/mbot_ws/src` is read-only upstream reference. **Never read `/dev/mbot_microros` (ttyACM1)**; the debug console is `/dev/mbot_debug` (ttyACM0).
- Data lives **outside** the git repos. Never copy large bags (hard-link or move); never commit bags. The Pi's SD card is small (29 GB, about 7 GB free on 2026-12-13).

## Keeping this folder alive (rules for every agent)
1. At the end of any task that produced a finding, decision, measurement or gotcha, **update the matching doc here**:
   add to `10_decision_log.md` (dated), and to `08_key_learnings.md` if it's a lesson.
2. Detailed write-ups stay next to their code/data (checkpoint READMEs, `MOTOR_MODEL.md`, data READMEs), and are
   summarised here. `sources/` holds **copies** of them made by `./sync_sources.sh`.
   - **Never edit `sources/`:** edit the original, then re-run the script.
   - To add a new detailed doc, add a line to the script.
3. Mark anything unverified as such. Date everything. Prefer "measured on 2026-12-13 at 9.8 V" over "about".
4. If this folder and the code disagree, trust git and the data, then fix the doc.
5. **This folder is a git repo** (private GitHub repo `AtmanKikani/mbot_development_docs_and_insights`, created 2026-12-13).
   - After updating: `./sync_sources.sh`, then `git add -A`, then commit.
   - Push only when Atman asks, like the other repos.

## Index
| File | Contents |
|---|---|
| `01_hardware.md` | Robot, sensors, motor driver, lidar quirks, the 4 team robots, Wi-Fi |
| `02_firmware.md` | Firmware structure, topics and bandwidth, timing, wheel PID history, builds and flashing, open bugs |
| `03_odometry_imu_fusion.md` | Odometry fixes and calibration, IMU characterisation results, the fusion filter design |
| `04_slam_localization_scan_matching.md` | SLAM/MCL state, lidar timing and deskew, scan-matching plan for homing and calibration |
| `05_planning_and_control.md` | RTR, pure pursuit, the regulated pure pursuit plan, drive limits the controller must respect |
| `06_competition_plan.md` | Events and tolerances, critical path, the self-characterisation script plan |
| `07_data_tools_branches.md` | Where every piece of data and every script is, per branch; firmware images |
| `08_key_learnings.md` | Gotchas and lessons, collected across all checkpoints |
| `09_handoff.md` | **Latest session handoff:** state right now, next physical steps, next work, open questions |
| `10_decision_log.md` | Dated decisions with their reasons |
| `11_cp3_navigation_exploration_plan.md` | CP3 + Event 2 navigation plan: what scores, alternatives per component, two-tier simulator, benchmark levels L0-L4, phases, open decisions (2026-12-13) |
| `sources/` | Copies of the detailed original docs (checkpoint READMEs, MOTOR_MODEL, wheel-PID reports, ...), refreshed by `sync_sources.sh` |

## State on 2026-12-13 (check `git status` before trusting)
| Area | State |
|---|---|
| Checkpoint 1 (odometry, RTR) | Done, submitted |
| Checkpoint 2 (mapping, MCL, SLAM) | Done, submitted. Live SLAM tested; localization tested on bags only |
| Checkpoint 3 (planning, control, exploration) | Pure pursuit, now **regulated with precise and race modes** (2026-12-13), sim-tested with the measured drive model, **uncommitted on labs `atman`**, not run on the robot. Obstacle grid, A*, Theta*, frontier explorer: TODO (most competition points depend on these) |
| Checkpoint 4 (camera, AprilTags) | Not done; camera uncalibrated |
| IMU / drive characterisation | Done 2026-12-13 (`03_...`, `MOTOR_MODEL.md`). Compass dropped. Further characterisation cut to a short automated high-speed run |
| Heading filter + wheel desat | **Written 2026-12-13, uncommitted on firmware `atman`**, replayed on the recorded data and host-tested; not yet run on the robot |
| Event 1 | Path announced 2026-12-13: 7.32 m, 7 turns, net CCW; 0.15 m/s average is enough (`06_...`) |
| Firmware on `atman` | `2d6a65b` (1 ahead of origin, not pushed) + **uncommitted** `/motor_pwm` (bug fixed), heading filter, desat. Image `~/fw_backup/mbot_classic_ros_hf_desat_20261213.uf2`. **The old `..._pwm_20261213.uf2` is broken** |
| Robot currently flashed with | the magnetometer test build (`mbot_classic_ros_mag_rv_20261213.uf2`) until Atman reflashes |
| Forklift | Teammate writes the forklift motor/servo code only; 3D prints not yet mounted (will add mass) |

## Repos and folders
| Path | What |
|---|---|
| `~/mbot_firmware_ros` | Firmware fork (GitHub `AtmanKikani/mbot_firmware_ros`). Branches: `atman` (main work), `characterisation-testing`, `main`, `fix/wheel-pid-saturation` (merged history) |
| `~/mbot_ros_labs/src` | Labs repo (GitHub `AtmanKikani/mbot_ros_labs`): `mbot_nav`, `mbot_slam`, `mbot_rosbags`, `scripts/`. Same branch scheme |
| `~/mbot_ros_labs/Checkpoint N/`, `~/mbot_ros_labs/Competition/` | Data, plots, bags, per-checkpoint READMEs (outside git) |
| `~/mbot_wheel_model` | Python model of the wheel speed loop and the wheel-PID saturation bug investigation (not a git repo) |
| `~/fw_backup/` | Firmware images (see `07_...`) |
| `~/mbot_ws/src` | Upstream MBot stack, read-only |
