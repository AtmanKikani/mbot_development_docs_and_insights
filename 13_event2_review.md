# Event 2 review: SLAM audit, revised plan, robot sessions (2026-12-16)

**Status: Atman answered on 2026-12-16 and said to go ahead (section 6). Building starts with M1.**
Evidence and tools: `~/mbot_ros_labs/Checkpoint 3/bench/20261216_slam_audit/`. Simulator: `sim-v2`.

## 1. The main result
Our SLAM loses accuracy in its own pose step, not in the sensors. The same recordings, two methods:

| | Current SLAM (particle filter) | Scan matching (prototype) |
|---|---|---|
| Real CP2 run, end error | median 3.4 cm, worst 13.6 cm, 20 seeds | 0.4 cm |
| Ten simulated drives, 12-48 m, true pose known: end error | median 4.1 cm, worst 45 cm, 30 runs | worst 0.06 cm |
| ... within 3 cm | 43% of runs | 100% |
| ... map distortion (after the best fit, including a size factor) | median 2.0 cm, worst 13 cm | worst 0.4 cm |
| Time per scan on the Pi | 57 ms as built, 18 ms optimised | about 1 ms |

**What scan matching is:** predict the pose with odometry, then shift and turn the scan until it lies on the walls already in the map.
**How far to trust it:** one real run with an independent end pose (3.3 min, 13 m, old firmware), plus two course bags checked only against a second matcher.
**Two settings were changed after failures on these same recordings:** the first version trusted odometry too much (7.6 cm off on the CP2 run, 5 to 10 cm on two large mazes) and rejected scans that looked into new ground. Any odometry sigma from 2x to 30x the first value now works, so it isn't finely tuned, but the table isn't an unseen test. M1 does that on new seeds. The simulated drives are gentle and their walls are too clean (section 5).
These numbers are the error of the pose *estimate*; where the robot really stops adds the controller's error.

## 2. Corrections to what we believed
| Claim | What the data says |
|---|---|
| "SLAM ended 9.6 cm off after 9 min" | The robot drove 3.3 min (13 m), then stood for 5.4 min. Lidar ICP between the still scans at both ends gives the true end as (1.5, -18.1) cm, +7.4 deg; the tape said (0.5, -15.0). **SLAM was 6.8 cm and 2.2 deg off** |
| "The simulator shows 2.7 cm SLAM error" | That number is the robot's true end position in runs **driven on odometry**. SLAM's pose was never scored. Distance is the same as on the robot (13.7 m); the difference is the new firmware's heading |
| "At most about 600 particles fit" | The package is built without optimisation (no `CMAKE_BUILD_TYPE`). With it the filter is 3.1x faster |
| "Scans are centred on their stamp" | True at 10 Hz (course bags: 0 and +5 ms). **On our robot at 7.6 Hz the centre is 26 ms after the stamp.** A fixed delay of about 45 ms before publishing fits all three. Newest-first ray order is right (residual 2.6 mm against 9.1 mm) |
| "The 5 cm against AMCL is mostly AMCL's error" | AMCL is 2.3 cm RMS from the scan-matched path, so most of it was ours |

Cleared: the lidar sits within 2 mm of the axle centre (URDF is right). The driver bins rays at exactly 1/3 deg, so the published increment (2pi/1079) is 0.09% too large.

## 3. Problems found
Impact is for Event 2. "Measured" = on recordings or with our real code offline; "read" = from the code only.

| # | Problem | Evidence | Impact | Fix |
|---|---|---|---|---|
| 1 | SLAM's pose step is too weak | Table above. Less noise, sharper weights and kept small motions, alone or together, left 8-12 cm RMS over the run. Localising in a *finished* map with the same filter gives 0.6 cm RMS | **Very high**: 200 pose + 100 map, and tag positions | Scan matching in `slam_node` |
| 2 | Explorer can never find a frontier: `isFrontierCell` needs occupancy 0, our free cells are 12 or more | Measured: 0 cells equal 0 in the CP2 map | **Blocks Level 1**: it would turn back after 10 s | Threshold |
| 3 | In localisation mode the controller gets a 267 ms old pose (p95 345 ms) | Measured on the bag. In simulation: 6.5 cm path error, 4-6 cm overshoot | **High**: loses the 3 cm tier alone | Newest `map->odom` combined with newest odometry |
| 4 | Replanning resets the controller every second | Measured with the real class: 0.25 to 0.025 m/s in one tick, 26 times on 6 m | Medium: jolts, +10% time | Keep speed across plans; replan only when needed |
| 5 | Standing still freezes the pose but keeps drawing the map | CP2 run: 6.8 cm off for 5.4 min in full view of the walls, 2,400 scans drawn there. 9 misses (1.2 s) erase a wall | **High** for stop-and-360 and for the finish | Match while still; add to the map only after moving |
| 6 | No check for a dead or frozen pose | Read: `lookupTransform(Time(0))` returns the last pose for ever | **High, safety**: drives blind if SLAM dies | Stop when the pose is older than 0.5 s |
| 7 | `/waypoints` is latched | Read | Safety: a restarted controller drives the old plan | Drop plans older than the node |
| 8 | Motion under 5 mm and 0.57 deg per scan is thrown away | Measured: 17 cm and 11 deg in total on the CP2 run. Limit is 0.038 m/s at our scan rate; the controller creeps at 0.04 | Medium, worst at the finish | Goes away with 1 |
| 9 | Map is fixed at 10 x 10 m around the odometry origin | Read | Unknown: depends on the arena | Larger grid, centred on the start |
| 10 | `exploration.launch.py` starts RTR, not pure pursuit | Read | Low | One line |
| 11 | **Corrected: the tag sizes are right.** Our tags are nested Custom48h12, 90 mm printed width. The detector wants the size at the border: 6/10 of it = 54 mm for the outer tag, 10.8 mm for the inner one (checked against the library). IDs 10, 20, ... 90 in the config are the inner tags | Library check | **Only ID 10 is a trap:** the config treats it as an inner tag, so an *outer* tag 10 would read 5x too close | Use outer tags only. Treat ID 10 as inner when it sits inside tag 1, otherwise as outer (54 mm) |

## 4. Revised plan
**Keep:** exact distance grid, A\* with clearance cost, pure pursuit in precise mode, nearest-frontier as baseline and cost-utility frontiers as the goal, one mission node.

**Change**
- **One pose engine for all levels:** scan matching. The particle filter stays in the repo as it is.
- **Homing becomes a final check, not a rescue.** Stop, average about 1 s of scans, match them to the scans from the start, correct, repeat until under 1 cm and 2 deg.
- **Level 3: search the whole map with one scan first, use the tag as a tie-breaker** (the course tip has it the other way round, and needs a tag in view). Real bags: 133 of 133 scans from a later part of the run placed correctly with no prior, 171 of 171 more with a complete map. Wrong answers only came from unmapped places, and there the runner-up was within 1.22x; correct ones were at least 2.7x better. So the robot can tell when it's unsure, and then turn or drive a little.
- **Exploring needs two goals: the lidar map complete AND four tags seen.** The camera sees a narrow cone, the lidar everything, so a finished map can still miss tags. The old plan had no answer for this.
- **Safety first:** slow-down near walls, emergency stop on raw scans and stale-pose stop come before any real maze drive.

**Drop:** tuning the particle filter, Theta\* and Voronoi (unless CP3 grading needs them), next-best-view sampling, the separate offline "Tier A" simulator (`mbot_sim` covers it).

| Milestone | Content | Passes when |
|---|---|---|
| M1 SLAM | Scan matching in `slam_node`, optimised build, problems 1, 5, 8, 9 | Real bags and 20 new simulated drives end under 1 cm in 95% of runs; runs live on the Pi |
| M2 Safe driving | Distance grid, A\*, problems 3, 4, 6, 7, 10, slow-down, emergency stop | No contact in 50 simulated drives; Event 1 scenarios unchanged; then robot session B |
| M3 Level 1 | Explore, find tags, return, final check, save map and tags | 90% of unseen mazes finish in time with the 3 cm return; then robot session C |
| M4 Level 2 | Patrol in ID order, 360 at each | As M3, all four tags; then robot session D |
| M5 Level 3 | Whole-map search, then patrol | As M4 from 5 random starts per maze; session D |

**Held-out seeds, never tuned on:** 900-939 for `maze:` and every preset. Development uses 0-99.

## 5. Simulator: too easy?
For SLAM, somewhat. Requests are in `simpc:~/mbot_home/SIM_REQUESTS.md`:
1. Score SLAM's own pose.
2. Scan timing: centre 26 ms after the stamp. It matters: the matcher copes with a 40 ms error, fails on 2 of 10 drives at 66 ms and on 9 of 10 at 100 ms.
3. Wall roughness: matching residual 2.96 mm on the robot against 1.95 mm simulated in the same maze.
4. **Our camera is an OV5647**, not the IMX219 assumed (`rpicam-hello --list-cameras`), so its view is probably narrower.
5. Check the odometry model against the CP2 run with the old heading source.

## 6. Atman's answers (2026-12-16)
- **Run plan:** Level 1 mapping, then straight to Level 3. No separate Level 2 run. The 10 minutes cover everything together.
- **Budget:** about 1 robot hour and 1.5 h of development. Keep robot tests few and combined.
- **Mazes:** two practice mazes. One has the tags on its walls; the other is the Event 3 mock-up, with tags on the pallet blocks.
- **Tags:** AprilTag 3, Custom48h12, nested, 90 mm printed width, IDs 1 to 10. Orient on the outer tag.
- **Arena:** about the size of the Event 1 and Event 3 maps.
- **Wall contact counts as failure.**
- **Still to confirm with the staff:** that a Level 3 patrol also earns the 100 points of Level 2 when Level 2 isn't run separately.

## 6b. What is built (2026-12-16, simulator only, not yet driven on the robot)
Interfaces: `mbot_nav/EVENT2_INTERFACES.md`. Code is in the labs repo, uncommitted.
| Part | State | Measured |
|---|---|---|
| **SLAM** (`mbot_slam/common/scan_slam`, `slam_node`) | New. The old filter is `slam_node_pf` | 20 simulated drives it had never seen: 20/20 within 3 cm, 19/20 within 1 cm, worst 2.0 cm. Real CP2 bag: 0.2 cm. 3-6 ms per scan on the Pi |
| **Finding itself** (`slam_node -p mode:=localize`) | New. Whole-map search with one scan, about 0.2-0.5 s on the Pi; believed only when a second scan agrees | Real bags: 163 of 163 right with a map that covers the place. 264 of 265 in simulated mazes, none wrong while sure. **In places that were never mapped it can be confidently wrong** (`slam_test`, map from the first 60%: 4 cases) |
| **Safe driving** (grid, A*, navigation, controller) | New | 900/900 plans; 120 simulated mazes without contact; stops 2 cm before an unmapped wall; stops 0.8-0.9 s after losing pose or scans |
| **Mission** (`event2_mission`, `event2.launch.py`) | New | With an ideal fake robot: 4/4 tags in 10/10 mazes, patrol 3/3 |

**The whole event in the simulator** (`sim-v2`, level 1, `maze:20-25`, tags on walls; map, restart, random unknown start, patrol):

| | Mapping (Level 1) | Patrol (Level 3) |
|---|---|---|
| Complete, no contact | 6 of 6 | 6 of 6, all tags in order |
| Time | median 97 s, max 140 s | median 105 s, max 127 s |
| True end error | median 0.5 cm, worst 1.4 cm | median 0.5 cm, worst 0.7 cm |
| Map | "Excellent" 6 of 6 | |

Event 1 on the same code: racing line 6 of 6 (9.40-10.11 s, as before), race mode without contact. These seeds were used during development, so the held-out check (900-939) is still to do.

**Camera calibrated 2026-12-16:** reprojection error 0.34 px over 27 views, horizontal view 57.4 deg (the explorer assumes 48, the simulator 62.2). Made with `scripts/camera_calibrate.py`, which needs no window. Camera, rectification and detector run together on the Pi at 11.5 Hz; no real tag has been detected yet.

**Larger mazes** (`sim-v2`, level 1, `maze:large:30-32`): mapping 3 of 3 complete, no contact, end error 0.8-1.1 cm, 4 of 4 tags, but in 253, 298 and 310 s against a limit of 330 s, so there is little time to spare in a maze that size.

**Rerun with the charger connected** (`sim-v2`, tags on walls, all runs valid):

| | Complete | Contact | True end error |
|---|---|---|---|
| Large mazes 30-32, patrol | 3 of 3 (118-152 s) | none | by SLAM 0.0-0.2 cm |
| Level 2 errors, `maze:33-38`, mapping | 6 of 6 (74-192 s) | none | worst 2.4 cm |
| Level 2 errors, `maze:33-38`, patrol | 5 of 6 (91-133 s) | none | worst 2.4 cm |

The sixth patrol (maze 34) visited all tags in order and ended 0.9 cm and 2.0 deg off. It only missed our own 1.5 deg target (1.5 by SLAM), not the rules' 15 deg.

**Free-standing tags fail** (`standing_tags`, `maze:39-41`, level 1). The boards are 15 cm high, below the lidar (18.4 cm), so only the camera sees them. Mapping was complete in 1 of 3; in mazes 40 and 41 the robot drove into a board and pushed on for over a minute. Two causes to fix if such tags are used: nothing notices "commanded to move but not moving" quickly, and boards are unknown until their tag is read. Atman's real maze has its tags on walls.

**Unsure localization** (maze 39 patrol): the search had the right place, but a similar one was only 1.6x worse (1.8 is required), and turning on the spot can't settle that. It stopped without driving. Idea: let a known tag in view decide.

**Invalid runs, not counted:** the patrols of that batch and several runs of the next (level 2) were stopped by us or aborted. The PC ran on battery and fell behind real time, so the simulator's stamps became over 0.5 s old and the controller's stale-pose stop refused to drive. `event2_sim.py` now marks such runs INVALID. Connect the charger before running three mazes at once.

**First real lap with the new SLAM** (`Competition/event2_runs/lap_4`, hand-driven, 12.6 m, 176 s, 2026-12-16):

| | Result |
|---|---|
| SLAM's end pose against standstill scans (start and end) | 0.1 cm and 0.1 deg off. The robot itself stood 2.8 cm from its start pose |
| Wheels and gyro alone | 9 cm and 3 deg off |
| Tags 1-4 | all read, 38-72 readings each at 0.25-1.1 m; positions repeat within 0.2 cm (median) standing still, about 1 cm while turning; within 1.3 cm of a mapped wall |
| Maze | about 3.9 x 2.0 m, tightest spot on the path 12 cm from the robot's centre to a wall |

**That lap showed a weakness:** real walls come out 3-4 cells thick in the map, so few points passed the "flat wall" test. 23 scans were not matched, and the whole-map search could settle 8 deg off. The limit is now 0.6 instead of 0.8, and cells hit only once no longer count. Weakest 5% of scans: 635 matched points instead of 103. 30 simulated drives: worst end error 0.07 cm instead of 1.98.

**Self-driving runs** use `scripts/event2_run.sh`. Any gamepad button, Ctrl+C or a dropped SSH connection stops the robot (tested with the drive commands disconnected; last command within 0.03 s). Before 2026-12-16 03:46 a dropped connection left everything running.

**The tag detector needs 4.5 GB of memory as shipped** (found 2026-12-16). `apriltag_ros` always asks for 2-bit error correction, and for Custom48h12 that table is huge; `max_hamming: 0` doesn't prevent it. On the Pi it fails to start under a 3.5 GB cap. `libfewer_bits.so` (in `mbot_nav`, loaded with LD_PRELOAD) brings it down to 68 MB. **Always start the detector through `event2.launch.py` or the `event2_*.sh` scripts, not `mbot_vision`'s launch file.**

Tools: `scripts/event2_sim.py` (the whole event in the simulator), `scripts/event2_record.sh` (robot test 1), `slam_replay`, `nav_check`.

## 6c. First self-driven robot runs and what they changed (2026-12-16)
**Result on the robot** (`Competition/event2_runs/run_2`, battery 9.9 V, `scripts/event2_full.sh`, no wall contact in either run):

| | Mapping | Level 3 |
|---|---|---|
| Time | 151 s | 202 s, 100 s of it searching for tag 4 |
| Tags | 1, 2, 3 found, 4 missed | 1, 2, 3 visited in order |
| True end pose (standstill lidar scans) | 0.3 cm, 1.3 deg | 0.5 cm, 1.0 deg |
| Localized | - | 17 s, after one full turn (the practice maze is nearly symmetric) |

The emergency stop held twice on the way back from mapping (15 mm from the outline) and freed itself.

**Why tag 4 was missed and the robot kept wandering.** It was in view in 82 pictures and never read.
1. **Motion blur.** The automatic exposure is 20-29 ms in the lab. Turning at 0.8 rad/s smears the picture by 9-13 pixels. In lap_4, 214 of 216 views were read when turning slower than 0.3 rad/s within 1.1 m, 7 of 20 at 0.3-0.6 rad/s, 1 of 119 above 0.8 rad/s. Beyond 1.1 m: 3 of 59 even when slow. Detector settings (`decimate`, blur) make no difference.
2. **Walls counted as seen when they weren't.** Any picture counted, at any turning speed up to 1.2 rad/s and up to 60 deg off the wall's normal. Real tags: 549 of 563 read under 20 deg, 6 of 75 beyond 60 deg. So the search skipped the right wall and revisited others.

**Changes:**
- **Exposure fixed at 8.3 ms**, gain automatic. `camera_ros` ignores a time given at its start, so the mission sets `ExposureTimeMode`, then `ExposureTime` through `/camera/set_parameters`. 8333 us is one flicker period of lamps on 60 Hz mains, which avoids banding. Checked at the sensor: 247 lines instead of 593-861, same brightness.
- **Looking around turns at 0.5 rad/s** (`/look_request`), which smears 2.4 pixels. The 360 deg turns at the tags stay at 0.8.
- **A wall counts as seen after 4 good pictures:** slower than 0.65 rad/s, within 1.0 m, within 50 deg of its normal, and with the whole tag inside the picture. Four readings are what confirms a tag.
- **If tags are still missing after the whole maze was seen, one second look from closer** (0.65 m), as long as there is time. Without all tags the run has failed anyway.
- **Level 3 visits the known tags first**, in ID order, and searches only afterwards. If it then finds one with a lower ID, it goes on from that one, so the order is right.
- `event2_full.sh` goes on to Level 3 whenever a map was saved.

**Second robot test with these changes** (`Competition/event2_runs/run_3`, 2026-12-16, battery 9.8 V): **all four tags found in one pass and all four visited in order.**

| | Mapping | Level 3 |
|---|---|---|
| Time | 113 s (was 151) | 120 s (was 202) |
| Tags | 4 of 4 | 4 of 4, camera 0.29-0.34 m from each (50 cm allowed), one full turn at each |
| True end pose (standstill lidar scans) | 0.4 cm, 1.3 deg | 0.3 cm, 1.6 deg |
| Localized | - | after 0.7 s, without turning |

- The summary said INCOMPLETE for Level 3 only because of our own 1.5 deg limit (rules: 15 deg). It is 3 deg now.
- "tag 1 expected here but not seen" was a bug: the mission asked whether the camera works before it had started. The tag was in the pictures. It asks on arrival now. Neither change has been driven on the robot yet.
- One emergency stop while mapping (19 mm from the outline), it freed itself.

**Simulator, `sim-v2`, same code as run_3** (`maze:33-38`, level 2 errors): mapping 6 of 6 (median 147 s, max 205), Level 3 6 of 6 (median 113 s, max 124), no contact, worst end 2.4 cm. Looking around more often while exploring (`sweep_gain` 0.6 instead of 1.2) wasn't faster: median 158 s, max 223; kept 1.2. Event 1 after the controller change: raceline 6 of 6 (9.46-10.05 s), race 6 of 6 (14.91-15.05 s), no contact.

## 7. Robot session A: no new code needed, about 60 min
**Replaced on 2026-12-16 by `scripts/event2_record.sh` (A2 and A3 in one lap, with the new SLAM). Only A1 is still done as written here. Robot runs: `scripts/event2_run.sh map|patrol <name>`.**
**Driving by hand: `scripts/gamepad_drive.py` (USB gamepad; hold a shoulder button and push the left stick; needs `sudo usermod -aG input mbot` once). Atman's pad is a DualShock 3 clone. Over USB it becomes an Xbox 360 pad within a second, so the PS3 cable pairing can't work. Hold its PS button until it shows up as "Gamepad", then pair it like any Bluetooth device (`scripts/gamepad_pair.py`); paired 2026-12-16, afterwards pressing PS should be enough. No change to `/etc/bluetooth/input.conf` is needed. In this mode hold L1 or R1 to drive. It has no motion sensors, so the script stops the robot after 1.5 s without any news from the pad. For pads with sensors it stops within about 0.6 s when the pad's motion sensors go silent, because Linux otherwise keeps the last stick position after the link is lost. The lap also records compressed camera pictures, about 0.4 GB per 15 min in all.**

Tests the riskiest unknowns (camera, tags, long runs) and gives the simulator real numbers. Robot driven by hand only.

**A1. Camera calibration, 15 min.** Proves tag distances can be trusted. Pass: reprojection error under 0.5 px.
```bash
ros2 run camera_ros camera_node --ros-args -p orientation:=180 -p width:=640 -p height:=480 -p format:=BGR888
# second terminal, on NoMachine. Set --size (inner corners) and --square (m) to your board:
ros2 run camera_calibration cameracalibrator --size 6x8 --square 0.025 --ros-args -r image:=/camera/image_raw -p camera:=/camera
# after Calibrate and Save:
tar -xvf /tmp/calibrationdata.tar.gz -C ~/mbot_ws/src/mbot_vision/calibration/
cd ~/mbot_ws && colcon build --packages-select mbot_vision && source install/setup.bash
```
**A2. Tag reading, 20 min.** Proves range and angle. Tag at its real height, robot still, 5 s each: camera to tag 0.3, 0.5, 0.8, 1.0 and 1.5 m square on (tape); then 0.5 m at 30, 45 and 60 deg;
then turn on the spot past the tag by teleop, slowly and at 1 rad/s. Write down the order. Pass: within 3 cm at 0.5 m, read at 1 m, read while turning.
```bash
ros2 launch mbot_bringup mbot_bringup.launch.py           # terminal 1: lidar and TF. Stop it before A3, which starts its own
ros2 launch mbot_vision apriltag.launch.py                # terminal 2 (takes 4.5 GB, see 6b)
# terminal 3 (terminal 4: teleop as in A3):
mkdir -p ~/mbot_ros_labs/"Checkpoint 4" && ros2 bag record /detections /tf /tf_static /odom /scan /camera/camera_info -o ~/mbot_ros_labs/"Checkpoint 4"/tags_1
```
**A3. Long maze drive, 20 min.** Proves SLAM on 8-10 real minutes with the new firmware. Still for 20 s, teleop through every corridor at least twice and in both directions, stop within about 30 cm of the start, still for 10 s.
No tape needed: the still scans give the truth. Type 0 at the three prompts. Pass (offline): end error under 1 cm and 1 deg. Use `mapping`, not `slam`: the `slam` bag is 1.5 GB.
```bash
~/mbot_ros_labs/src/scripts/live_run.sh longrun_1 mapping
ros2 run teleop_twist_keyboard teleop_twist_keyboard      # second terminal; press x 7 times: 0.24 m/s, turning stays 1 rad/s
```
**Later sessions:** B (after M2) emergency stop, slow-down and the CP3 video; C (after M3) two full Level 1 runs; D (after M5) Levels 2 and 3 together. Details come with each milestone.
