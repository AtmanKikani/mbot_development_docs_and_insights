# MBot Botlab (ROB 550, team 5 AM): development docs and insights

**Load this folder at the start of every session** (`~/development_docs_and_insights`). It is the long-term memory of the project: what was built, what
was measured, what was decided and why, and what bit us. Chat context is lost between sessions; this folder isn't.

- **Where things stand and what's next:** the state table and next steps on this page.
- **How the robot moves, senses and lags:** `12_sim_learnings.md`. Read it before touching a controller or simulator.
- **Testing code without the robot:** "Simulator tests" on this page.

Last full update: 2026-12-15 evening. State table and decision log: 2026-12-16, after the competition (Events 1 and 2 done, **won**).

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
| `10_decision_log.md` | Dated decisions with their reasons |
| `11_cp3_navigation_exploration_plan.md` | CP3 + Event 2 navigation plan: what scores, alternatives per component, two-tier simulator, benchmark levels L0-L4, phases, open decisions (2026-12-13) |
| `12_sim_learnings.md` | **Physics and characterisation in one place:** simulator parameters, top speed, delays, battery, grip, sensing errors, simulated against real results, wrong assumptions, what's still unknown; section 12 is the full simulator (2026-12-16) |
| `13_event2_review.md` | **Event 2:** SLAM audit with evidence, problem list, proposed plan and milestones, robot session commands, held-out maze seeds (2026-12-16) |
| `14_where_everything_is.md` | **The robot was returned on 2026-12-16: where all code, data and pictures are now**, results that can be quoted, notes for the project web page |
| `MBot_Forklift_Dimensions.pdf` | Team drawings of robot, forklift and box with a data table (mm, origin at the axle centre). `mbot_sim` geometry comes from it |
| `sources/` | Copies of the detailed original docs (checkpoint READMEs, MOTOR_MODEL, wheel-PID reports, ...), refreshed by `sync_sources.sh` |

## State on 2026-12-16 (check `git status` before trusting)
| Area | State |
|---|---|
| Checkpoint 1 (odometry, RTR) | Done, submitted |
| Checkpoint 2 (mapping, MCL, SLAM) | Done, submitted. Audit 2026-12-16: SLAM's pose is too weak for Event 2 (`13_...`); localization tested on bags only |
| Checkpoint 3 (planning, control, exploration) | Pure pursuit, obstacle grid, A*, frontier explorer: all worked on the robot in the competition, 2026-12-16. Theta*: still a stub. Plan in `11_...`, revised in `13_...` |
| Checkpoint 4 (camera, AprilTags) | Camera calibrated and tags read on the robot, 2026-12-16 (`08_...`, `13_...`) |
| Event 1 | Done 2026-12-16. Accuracy with SLAM 45.2 s, 0.3 cm off. Racing line 9.9 s clean, 9.4 s (cones not reported), 9.2 s with 2 cones bumped |
| Event 2 | Done 2026-12-16, full points: mapping 151 and 161 s, Level 3 139 s, always 4 of 4 tags |
| Firmware `atman` | `9089377`, pushed: heading filter, wheel desaturation, `/motor_pwm`, per-robot profiles. Robot flashed with `~/fw_backup/mbot_classic_ros_hf_desat_20261213.uf2` |
| Labs `atman` | `d2b62df`: final competition version, 2026-12-16 |
| Characterisation | Done for driving and heading (`12_...`). `robot_characterise.py` has never been run with the robot moving |
| Simulator | `mbot_sim` (2026-12-16): all three events, random mazes, scoring. Event 1 times within 1.3% of six real runs; camera and forklift rest on assumed values |
| Forklift | Teammate writes the motor/servo code; not mounted as of 2026-12-13 (adds mass: redo the characterisation) |

## Next steps
1. Event 1: ask the GSI whether cutting inside the drawn path is allowed; the 9.99 s depends on it. Measure the real gaps to the cones.
2. Event 1: run `event1_cone7_gap5_finish.csv` on a full battery, two or three times, to check it repeats.
3. **Full simulator `mbot_sim` is ready** (2026-12-16, PC `simpc`, `/home/aechmon/mbot_home/mbot_sim`; private GitHub repo `AtmanKikani/mbot_sim`, branch `main`, latest release tag `sim-v2`; its `CHANGELOG.md` says which old results still compare). Develop planners, explorer and Event 3 code against it. Next for it: measure what `12_...` section 12 and its README list as assumed, camera calibration first.
4. **Competition day: follow `~/COMPETITION.md`** (in the labs repo: `scripts/COMPETITION.md`). All of Events 1 and 2 was driven on 2026-12-16, see the end of `10_decision_log.md`. Never driven: the calibration.
5. Homing to the start pose with stationary lidar scans (needed for the 3 cm finishes).

## Simulator tests (Claude on the PC, host `simpc`)
Edit code only on the Pi. Copy it over, then ask the PC's Claude to build and test:
```bash
rsync -a ~/mbot_ros_labs/src/ simpc:mbot_home/mbot_ros_labs/src/
rsync -a ~/mbot_ros_labs/Competition/racelines/ simpc:mbot_home/mbot_ros_labs/Competition/racelines/
ssh simpc 'cd ~/mbot_home && ~/.local/bin/claude -p --resume 62c29406-352b-411c-927c-cc9f888c199d --permission-mode auto' <<'EOF'
Read mbot_sim/CLAUDE.md first. I changed <what>. Rebuild, run event1_raceline seeds 0-9 at level 1, and tell me
what got better or worse and why. Do not edit mbot_ros_labs.
EOF
```
- **Other scenarios:** swap `event1_raceline` for `event1_race`, `event1_accuracy`, `cp1_maze_slam`, `event2_explore` or `event3_vision`. They are defined
  in `mbot_sim/config/stacks.yaml` on the PC. For Event 2, name the worlds too: `maze:0-9 maze1 maze2` (`maze:<seed>` is a random maze).
- **Event 2 mazes are tunable** (2026-12-16): size, loops, number of tags, tags on walls or standing on the floor. Presets such as `maze:hard:0-4`, or
  `--maze width=6 loops=2 tags=5`. All settings: `mbot_sim/config/mazes.yaml`. Standing tags are below the lidar by default, so only the camera sees them [assumed].
- **`event2_explore` starts our real nodes** (SLAM, `navigation_node`, `controller_node`, `exploration_node`).
- **One request at a time.** Every call continues the same Claude session on the PC, so two agents would mix their work.
- **`rsync` doesn't delete:** a file removed or renamed on the Pi stays on the PC until it is removed there too.
- `simpc` is an entry in the Pi's `~/.ssh/config`. If it stops answering, the PC is off or its address has changed.
- **The PC's Claude sign-in can end any time up to 2026-12-19** (its own warning, 2026-12-16). If calls start failing, Atman runs `claude auth login` on the PC.
- How far to trust it: `12_...` section 12. How to use it: `~/mbot_home/mbot_sim/CLAUDE.md` on the PC, details in its `README.md`.

## Repos and folders
| Path | What |
|---|---|
| `~/mbot_firmware_ros` | Firmware fork (GitHub `AtmanKikani/mbot_firmware_ros`). Branches: `atman` (main work), `characterisation-testing`, `main`, `fix/wheel-pid-saturation` (merged history) |
| `~/mbot_ros_labs/src` | Labs repo (GitHub `AtmanKikani/mbot_ros_labs`): `mbot_nav`, `mbot_slam`, `mbot_rosbags`, `scripts/`. Same branch scheme |
| `~/mbot_ros_labs/Checkpoint N/`, `~/mbot_ros_labs/Competition/` | Data, plots, bags, per-checkpoint READMEs (outside git) |
| `~/mbot_wheel_model` | Python model of the wheel speed loop and the wheel-PID saturation bug investigation (not a git repo) |
| `~/fw_backup/` | Firmware images (see `07_...`) |
| `~/mbot_ws/src` | Upstream MBot stack (GitHub `AtmanKikani/mbot_ros2_ws`, branch `atman`): messages and robot model, needed to build the labs repo. Read-only |
| `simpc:~/mbot_home/` (the PC) | `mbot_sim` (the simulator; private GitHub repo `AtmanKikani/mbot_sim`) and copies of the repos above. Edit code on the Pi, not there |
