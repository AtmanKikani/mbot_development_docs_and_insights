# Where everything is, and what to say about it (2026-12-16)

Written when the robot was returned, for whoever builds on this next, first of all the agent making **Atman's project web page**.
The robot is gone: paths starting with `~/` in the other docs are on the robot, unless they say `simpc`. Use the table below instead.

## 1. The project in short
ROB 550 Botlab, University of Michigan, team 5 AM. A small two-wheeled robot (Raspberry Pi 5, RP2040 control board, 2D lidar, camera) that maps a maze it
has never seen, finds AprilTags, works out where it is when put down anywhere, and drives a course at its motors' limit.
ROS 2 Jazzy, C++ and Python, firmware in C. The team won the competition (told by Atman, 2026-12-16).

## 2. Where things are
| What | Where |
|---|---|
| Robot code: SLAM, planning, control, exploration, competition scripts | GitHub `AtmanKikani/mbot_ros_labs`, branch `atman`, commit `d2b62df` |
| Firmware | GitHub `AtmanKikani/mbot_firmware_ros`, branch `atman`; experiments on `characterisation-testing` |
| Simulator | GitHub `AtmanKikani/mbot_sim`, branch `main`; on the PC `~/mbot_home/mbot_sim` |
| Message types, robot model, camera package | GitHub `AtmanKikani/mbot_ros2_ws`, branch `atman` |
| These docs | GitHub `AtmanKikani/mbot_development_docs_and_insights`; on the PC `~/mbot_home/development_docs_and_insights` |
| **Pictures for the web page** | PC `~/mbot_home/mbot_website_media` (section 4) |
| All recordings, maps, logs, checkpoint data | PC `~/mbot_home/mbot_robot_data_20261216`: 11 zips, `README.txt` says what is in each, `SHA256SUMS.txt` has the checksums |
| Small essentials, without the large recordings | Google Drive (umich account), folder `MBot ROB 550 team 5 AM - robot data 2026-12-16` |
| Claude Code memory and sessions from the robot | `Claude_memory_and_conversations.zip`, in `drive_export` as copied to Atman's laptop. Private, not for publishing |
| Photos and videos of the robot | Atman's own: he adds them to `~/mbot_home/mbot_website_media/photos_and_videos`. If it is empty, ask him |

The PC's copy of `mbot_ros_labs/src` is **older** than GitHub (`e078482`) and has untracked files. Read the code on GitHub or in a fresh clone.

## 3. Results that can be quoted
| Result | Number | Source |
|---|---|---|
| Event 2 Level 1: explore an unknown maze, find 4 tags, return | 161 s, 4 of 4 tags, ended 0.6 cm off | `comp3/summary_map.txt` |
| Event 2 Level 3: put down anywhere, find itself, visit the tags in order, return | localised in 1.3 s, 139 s in total, 4 of 4 tags, 0 failed goals, ended 0.4 cm off | `comp2/summary_patrol.txt` and its log |
| Event 1 accuracy run with SLAM | 45.2 s, ended 0.3 cm off | `acc2/summary_accuracy.txt` |
| Event 1 speed run, no cone touched | 9.9 s | `wide1/summary_race.txt` |
| Event 1 speed run, tighter line | 9.4 s; **ask Atman whether it touched a cone** | `mid1/summary_race.txt` |
| Same course with pure pursuit, before the racing line | 15.4 s | `05_...` |
| SLAM: scan matching against our earlier particle filter, same recording | end error 0.4 cm against 3.4 cm (median of 20) | `13_...` section 1 |
| Simulator against real Event 1 runs | within 1.3% on lap time, six runs; two of them were used to fit the motor model | `00_START_HERE.md` state table, `12_...` section 12 |

**Say it correctly**
- End errors are **by the robot's own SLAM**, not a tape measure. Practice runs were also checked with standstill lidar scans: 0.3 to 0.5 cm (`run_2`, `run_3`).
- A 9.2 s run exists but **bumped 2 cones**. Don't quote it as a result.
- Mapping (`comp3`) and Level 3 (`comp2`) are from different runs on the same day.
- The racing line leaves the announced path, so it isn't a lap of the same length (about 5.5 m against 7.32 m).
- Simulated numbers must be called simulated.

## 4. Pictures (`mbot_website_media`)
| File | What it shows |
|---|---|
| `01_event2_final_map_comp3.png` | **Best single picture:** the final competition map, made by the robot, with the start and the 4 tags |
| `02_event2_map_before_after_cleanup_comp2.png` | Left: the live map. Right: the same scans redrawn **after the run**; keep that caption |
| `03_slam_map_with_driven_path_practice_lap4.png` | Practice maze with the driven path, 12.6 m, driven by hand |
| `04_...9.4s_run.png`, `05_...9.9s_run.png` | Planned racing lines, coloured by speed. The time in the title is the plan, not the result. Cones are drawn 10 cm wide but are 7 cm |
| `06_event1_accuracy_run_map_acc2.png` | Map of the Event 1 course. The bumps are probably the posts between wall panels |
| `07_...COURSE_MATERIAL.png` | The course's own drawing of the path: ask before publishing |
| `08_old_particle_filter_slam_diagram_checkpoint2.png` | The **earlier** SLAM. The competition used scan matching, so don't label this as the final system |
| `photos_and_videos/` | Atman's photos and videos. **Use these first:** a real robot says more than a plot. Ask what each clip shows if the name doesn't tell, and check with him before showing recognisable people |
| `09_gyro_calibration_spin_errors.png`, `10_wheel_speed_controller_model_comparison.png` | Calibration and wheel controller modelling, for a technical section |

More can be made: the `.mcap` recordings hold the scans, poses and tags, so the map being built can be replayed as an animation
(`scripts/live_map.py` in the labs repo drew the live page for the judges).

## 5. Stories worth telling, and where to read them
1. **Replacing our own SLAM.** An audit showed the particle filter's pose step was the weak point, not the sensors. Scan matching fixed it: `13_...`, `04_...`.
2. **The path beats the speed.** With the motors at their limit, a shorter line cut the time from 15.4 s to under 10 s: `05_...`, `12_...` section 9.
3. **A wheel controller bug** found by measuring inside the firmware: `02_...`, `sources/`.
4. **Simulate first.** A simulator fitted to real runs, random mazes, then the robot: `12_...`.
5. **Competition day.** Two cones bumped, a wider line, then faster again; a cluttered map fixed by replaying the recorded scans between attempts: end of `10_decision_log.md`.

## 6. Ask Atman before publishing
- Teammates' names and who did what. These docs don't record it.
- How to describe the use of AI: much of this code and these docs was written with Claude Code.
- Whether course rules allow publishing the code, the course drawings and the maze layouts. Don't link a repo that is private.
- Leave out e-mail addresses, network details, device addresses and the Claude sessions.
