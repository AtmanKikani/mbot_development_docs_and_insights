# Checkpoint 2 — SLAM

Team 5 (group 5, section AM). Code lives in `~/mbot_ros_labs/src/mbot_slam` (branch `atman`); data and plots in
this folder (`~/mbot_ros_labs/Checkpoint 2/`, moved from `~/mbot_firmware_ros/` on 2026-11-20).

> **Corrections, 2026-12-16** (audit: `~/development_docs_and_insights/13_event2_review.md`). The text below is kept as submitted.
> - Live run: 3.3 min of driving, then 5.4 min standing still. SLAM ended **6.8 cm / 2.2°** off and odometry 17.9 cm / 7.3°, measured with lidar ICP; the tape was about 3 cm off.
> - The limit of 600 particles comes from a build without optimisation; with it an update is 3.1x faster.
> - AMCL is itself 2.3 cm RMS from a scan-matched path, so it doesn't explain most of the 5 cm difference.
> - The scan centre is 26 ms after the stamp on our 7.6 Hz lidar, not on it.

## Status and handoff (read this first)
- **Checkpoint 2 is complete and submitted material is ready** (2026-11-20): Tasks 2.1, 2.2, 2.3 coded and tested
  on the course bags; live SLAM run of the Checkpoint 1 maze done; `submission/` holds the PDF, map and full bag.
  The forklift/Design Lab CAD is handled by the team separately (not in this folder).
- **Code** is in `~/mbot_ros_labs/src` on branch `atman` (mbot_slam: all TODOs; mbot_nav: `maze_publisher`
  `leg` parameter). See `git log` / `git status` there for whether it has been committed.
- **Tools** are in `~/mbot_ros_labs/src/scripts/` (see `scripts/README.md`). Offline bag tools use an isolated
  `ROS_DOMAIN_ID` and never play `/cmd_vel`, so they are safe with the robot plugged in.
- **Things that will bite you again:**
  - The lidar driver (`sllidar_ros2`) stores rays *newest first* and centres the scan on `header.stamp`.
    Deskew and all three nodes assume this (see Task 2.1 below). Don't "fix" it back to the template's convention.
  - `sllidar_node` sometimes fails with `SL_RESULT_OPERATION_TIMEOUT` at start-up: unplug/replug the lidar USB.
  - `teleop_twist_keyboard` (Jazzy) has no `speed`/`turn` parameters; press `z` ~11× to get ~0.16 m/s.
  - One `ros2 topic echo`/`ros2 ...` CLI call takes ~4 s on the Pi; never poll with short timeouts.
  - `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` on the Pi: view from a laptop with `foxglove_bridge` over SSH
    (port 8765) or RViz in NoMachine; native RViz on the laptop can't see the robot.
  - Disk: a 9-min SLAM bag is 1.5 GB, mostly the `Path` topics (each message re-sends the whole path).
    Hard-link or move bags; never copy them; keep them out of git. On 2026-12-03 the full run bag was deleted
    (downloaded off the Pi first) plus old VS Code servers/caches: 8.6 GB free after cleanup.
  - The course templates are for the old LCM botlab; submit exactly the items they list, as ROS 2 equivalents
    (RViz screenshot, ros2 bag, .pgm+.yaml, PDF). Team: group 5, section AM.

## Task 2.1 — Odometry-based mapping

### Implementation
- **Deskew** (`src/common/moving_laser_scan.cpp`, `MovingLaserScan::deskewScan`): every ray gets its own
  lidar pose, linearly interpolated between the pose at the start and end of the scan. Yaw change is the
  wrapped shortest difference; ray heading = interpolated lidar yaw + beam angle. Poses are `lidar_link`
  in `odom`, so the lidar's +π mount (URDF `rpy="0 0 3.14"`) is already included.
- **Bresenham** (`src/common/mapping.cpp`): integer, all-octant, symmetric error-term form. Returns the cells
  from the origin to the hit, both included, hit last.
- **Log-odds update** (`mapping.cpp`, `mapping_node.cpp`): cells a ray passed through get `kMissLogOdds` (−0.4);
  the end cell gets `kHitLogOdds` (+0.85); both clamped to [−2.0, 3.5].
- **`deskew` parameter** on `mapping_node` (default `true`) for A/B tests.

### Two lidar timing facts the template gets wrong (found from data)
1. **Rays are stored backwards in time.** `sllidar_ros2` writes `ranges[N-1-k]` = k-th sample measured
   (`sllidar_node.cpp` `publish_scan`, `inverted:=false`), but still publishes a positive `time_increment`.
   So the last array element is measured first. Deskew uses `t = (N-1-i)/(N-1)`.
2. **The scan is centred on `header.stamp`, not started at it.** The driver stamps before
   `grabScanDataHq()`, which returns a rotation that has already begun. Start/end poses are looked up at
   `stamp ∓ scan_time/2`.

Evidence: `scripts/deskew_timing_sweep.py` replays the `slam_test` bag in numpy under different timing
models and scores (a) mean distance of hit points to the bag's reference map walls and (b) number of cells
holding 90% of the hits (sharpness; needs no reference). Output in `2.1/deskew_timing_sweep.txt` and
`2.1/deskew_offset_sweep.txt`:

| Model | Mean dist. to ref. wall | Cells for 90% of hits |
|---|---|---|
| No deskew, pose at stamp | 1.219 cm | 340 |
| Template convention (forward order, window starts at stamp) | 1.30 cm | 349 |
| **Reversed order, window centred on stamp (used)** | **1.202 cm** | **334** |

Forward order is worse than no deskew at *every* time offset tried; reversed order beats no deskew at every
offset when both are centred on the same instant.

### ROS bag result (`slam_test`), C++ node
`2.1/bag_maps/`, made with `scripts/bag_mapping.sh` (isolated `ROS_DOMAIN_ID`, `/cmd_vel` not played, so it
is safe with the robot plugged in). Scored by `scripts/compare_maps.py` against `mbot_rosbags/slam_test.pgm`:

| Map | Occupied cells | Precision (±5 cm) | Recall (±5 cm) |
|---|---|---|---|
| Deskew off | 454 | 91.9% | 98.9% |
| **Deskew on (final)** | **451** | **91.6%** | **98.9%** |
| Deskew, template timing (wrong) | 502 | 84.1% | 98.7% |

Plot: `2.1/bag_maps/deskew_comparison.png`. Two runs with deskew on gave identical maps (deterministic).
On this gently driven bag the correct deskew is about neutral on the thresholded map; the wrong timing
convention clearly hurts (spurs and thickened walls at turns). Deskew matters most in fast turns; see the
spin test below.

### Why the map is not ideal (observations)
- Walls are 2–3 cells (10–15 cm) thick: 5 cm cells, ±½-cell quantisation at both ray ends, and odometry
  drift, so repeated passes see the same wall at slightly different places.
- The interior wall near x ≈ 1.55 m is doubled/offset: odometry drift between the first and later passes
  (no loop closure, since odometry is treated as ground truth).
- Single stray hits show as black specks in the saved map: one hit (log-odds 0.85, p = 0.70) is already
  over map_saver's 0.65 occupied threshold.

### Real-world runs
See "Live SLAM run" below: the odometry-only map of the same run is regenerated from its bag
(`regen_from_submission_bag/cp1_maze_odom_only.*`).

## Task 2.2 — Monte Carlo localization (`maze1` bag)

### Implementation
- **Action model** (`action_model.cpp`): odometry Δ → (rot1, trans, rot2), noise σ = √(k·|component|)
  (k1 = 0.015 rotation, k2 = 0.008 translation), new pose by rotate-translate-rotate. Two fixes beyond the template:
  - *Pure rotation* (trans < 5 mm): rot1 = 0, rot2 = Δθ. Otherwise atan2 of jitter gives a random rot1, and
    √(k1·|rot1|) adds large fake heading noise.
  - *Reversing*: if |rot1| > 90°, flip to a negative translation instead of a ~180° turn → drive → ~180° turn.
  - σ floored at 1e-6 (std::normal_distribution needs σ > 0).
- **Sensor model** (`sensor_model.cpp`): endpoint on an occupied cell scores its log-odds; otherwise ½ of the
  log-odds of an occupied cell one cell beyond, else one cell before (along the ray). Every 2nd ray.
- **Particle filter** (`particle_filter.cpp`): low-variance resampling; estimate = weighted mean, heading
  averaged as a unit vector (mean of +179° and −179° must be 180°, not 0°).
- **Node**: `num_particles` parameter; wall time of every `ParticleFilter::update` that ran is logged
  (`PF_TIMING`). Odometry looked up at scan end = stamp + scan_time/2 (same timing as 2.1).

Run with `scripts/bag_localization.sh <out> <N>` (isolated domain, no `/cmd_vel`); evaluated with
`scripts/eval_localization.py` against nav2 AMCL (`/amcl_pose` in the bag), interpolated at each AMCL stamp.

### Deliverable 1 — update time (`2.2/timing_table.txt`, Raspberry Pi 5)
| Particles | Mean | p95 | Max | Position RMSE vs AMCL | Heading RMSE |
|---|---|---|---|---|---|
| 100 | 18.9 ms | 20.0 ms | 22.2 ms | 5.3 cm | 2.1° |
| 400 (default) | 62.7 ms | 65.9 ms | 91.8 ms | 5.0 cm | 2.0° |
| 500 | 77.0 ms | 80.6 ms | 87.1 ms | 5.0 cm | 2.0° |
| 1000 | 148.5 ms | 155.0 ms | 162.1 ms | 5.2 cm | 2.5° |

- Cost is linear: t ≈ 4.9 ms + 0.144 ms/particle (p95: 5.4 ms + 0.150 ms/particle). Most of it is the
  per-particle deskew + ray scoring.
- **Max at 10 Hz (100 ms budget): ≈ 660 particles on the mean, ≈ 630 on p95 → use ≤ 600.**
- At 1000 particles an update (148 ms) is longer than the scan period (~98 ms): the node fell behind and
  ran ~400 updates instead of ~600 (counts are logged every 50), and accuracy got slightly *worse*.
- Accuracy is flat from 100 to 500 particles (~5 cm): the remaining error is mostly the reference itself
  (AMCL zig-zags ±10 cm on the first leg, where the 27 cm max error occurs), not our filter.

### Deliverable 2 — estimated vs reference path
`2.2/pf_500_paths.png` (and `paths_vs_reference.png` for 100/500/1000). The filter tracks AMCL to 5 cm RMSE;
odometry dead reckoning from the same start is ~0.4 m off by the second loop.

## Task 2.3 — SLAM (`slam_test` bag)
- `slam_node.cpp` `updateGrid`: same free/occupied update as mapping (2 cm grid). Odometry lookup at
  stamp + scan_time/2. No parameter tuning was needed: defaults (k1 0.015, k2 0.008, log-odds clamp [−2, 3.5],
  400 particles) gave a clean map on the first run.
- Runs in real time: `/estimated_pose` at 10.30 Hz = `/scan` rate (10.29 Hz), so no scans are dropped.
- Repeatable: two runs scored precision 96.3% / 97.2%, recall 98.3% / 99.2% (±5 cm vs reference).
- Block diagram: `2.3/slam_block_diagram.png` (source `.dot`).

### Deliverable — SLAM map vs Task 2.1 (`2.3/bag_maps/slam_v1_vs_odom.png`)
| Map | Precision (±5 cm) | Recall (±5 cm) |
|---|---|---|
| 2.1 odometry mapping (5 cm grid) | 91.6% | 98.9% |
| **2.3 SLAM (2 cm grid)** | **96.3–97.2%** | **98.3–99.2%** |

Why SLAM is better: in 2.1 every scan is placed with the odometry pose, so drift accumulates and a wall seen
on two passes is drawn twice (the interior wall near x ≈ 1.55 m is doubled). SLAM localizes each scan
against the map built so far before adding it, so the second pass is pulled onto the first and the wall is
drawn once. Walls are also thinner because a better pose spreads repeated hits over fewer cells (and the
SLAM grid is 2 cm vs 5 cm, so the comparison is not purely the pose estimate).

## Checkpoint submission (template `~/mbot_ros_labs/group__group_num___section__checkpoint_2.docx`)
Template is written for the old LCM botlab; ROS 2 equivalents:
- Part 1 botgui screenshot with SLAM_POSE + MBOT_ODOMETRY → RViz `slam.rviz`, Map + EstimatePath + OdomPath,
  LaserScan and PointCloud2 off.
- Part 2 `.lcm` log → ros2 bag of the run; `.map` → `.pgm` + `.yaml`.
- Live run: `scripts/live_run.sh cp1_maze_slam slam` → `Checkpoint 2/live/cp1_maze_slam/`.

### Part 3 draft — SLAM system description
Our SLAM alternates particle-filter localization and occupancy-grid mapping on one shared map (unlike
FastSLAM, particles do not carry their own maps: the map is updated from the filter's estimate). Each lidar scan
(~10 Hz) runs one cycle: (1) the action model turns the odometry change since the last scan into a
rotate-translate-rotate motion and moves each of 400 particles by a noisy sample of it, with variance
proportional to the size of each component (pure rotations and reversing are handled explicitly so they
don't inject fake heading noise); (2) the sensor model scores each particle by projecting every second
lidar ray from that particle's pose into the current map and adding the wall confidence of the cell it
lands in (half credit for a wall one cell before or after); (3) the pose estimate is the weighted mean
(heading averaged as a unit vector), and particles are resampled with low-variance resampling; (4) the
scan is then added to the map from the estimated pose: Bresenham traces each ray on a 2 cm grid, cells
crossed get a "free" log-odds update and the end cell an "occupied" one, clamped so that ~9 contrary
observations can still flip a confident cell.

Features worth knowing: every scan is **deskewed**, i.e. each of the 1080 rays gets its own pose
interpolated across the ~0.1 s the lidar takes to rotate. We found from data that the lidar driver stores
rays in reverse time order and centres the scan on its timestamp; the template's assumption (forward order,
starting at the stamp) made maps *worse* than no deskew, so we use the measured convention. On the course
`slam_test` bag the SLAM map matches the reference walls to within 5 cm for 96–97% of occupied cells, vs 92%
for odometry-only mapping, and it removes the doubled walls that odometry drift creates. It runs in real
time on the Raspberry Pi 5 (update ≈ 63 ms at 400 particles, limit ≈ 600 particles at 10 Hz).


## Live SLAM run — Checkpoint 1 maze (`live/cp1_maze_slam6/`, 2026-11-20)
- `scripts/live_run.sh cp1_maze_slam6 slam`; driven by the CP1 RTR controller (0.2 m/s, 0.785 rad/s):
  `maze_publisher` out to End, then `maze_publisher -p leg:=return` back to Start (no odometry reset between).
  Duration 535 s, 4081 scans; SLAM processed every scan (4081 `/estimated_pose`).
- Runs 1–3 failed at start-up: runs 1–2 the lidar driver timed out (`SL_RESULT_OPERATION_TIMEOUT`, fixed
  by replugging the lidar USB); run 3 was a bug in `live_run.sh` (2 s per-try wait, but one
  `ros2 topic echo` takes ~4 s on the Pi; fixed). Runs 4–5 had bags but no saved map; runs 2–5 were deleted
  by Atman (only `live/cp1_maze_slam/` with a start-up log and `live/cp1_maze_slam6/` remain).

### End-of-run pose vs ground truth (robot told to return to Start, facing +x)
| | x | y | yaw | Error vs truth |
|---|---|---|---|---|
| Ground truth (tape; yaw from wall angles) | 0.5 cm | −15.0 cm | **+7.9°** | — |
| Odometry | 1.5 cm | −0.2 cm | −0.1° | **14.8 cm, ~8°** |
| SLAM estimate | −0.4 cm | −24.6 cm | +5.1° | **9.6 cm, ~3°** |

- Yaw ground truth: the typed value was −7°, but the dominant maze-wall angle in the lidar frame changed by
  +7.9° (±0.6°) between the first and last 30 scans, i.e. the robot turned 7.9° *counter-clockwise*. Same
  magnitude, opposite sign: a CW/CCW slip when typing. Confirmed by Atman: the robot was rotated
  anticlockwise. (`odom_at_end.txt` is kept as typed.)
- Odometry ends almost exactly at its target because the controller drives *on odometry*; the robot really
  ended 15 cm and ~8° off. SLAM sees most of that drift.
- In the screenshot, **yellow = odometry path** (out and back lie on top of each other, because the
  controller made odometry retrace itself) and **blue = SLAM estimate** (out and back separate: the true
  path drifted on the return).

### Odometry-only map vs SLAM on the same run (Task 2.1 real-world + Task 2.3 deliverable)
Both regenerated offline from `live/cp1_maze_slam6/submission_bag` (`scripts/bag_mapping.sh`), scored against
the live SLAM map (`regen_from_submission_bag/cp1_maze_maps.png`):

| Map | Agreement with live SLAM map (precision / recall, ±5 cm) |
|---|---|
| SLAM regenerated from the bag | 99.8% / 99.2% (the bag reproduces the run) |
| Odometry-only mapping (2.1 code, 5 cm grid) | 65.8% / 76.3% |

The odometry-only map draws the start room's walls twice, ~10–15 cm apart: the outbound and return passes
disagree by the same drift measured at the end (15 cm, 7.9°). SLAM draws each wall once. Only the first
~1 s of each regeneration had failed TF lookups (10 and 9), before `/tf_static` arrived.

## Submission (`submission/`)
Exactly the three items the template asks for, as ROS 2 equivalents:
- `group_5_AM_checkpoint_2.pdf` (and the `.docx` it was made from): the filled template. Part 1 screenshot is
  `live/cp1_maze_slam6/cp1_maze_slam6_rviz_screenshot_2.jpeg`, cropped to the RViz 3D view.
- `group_5_AM_checkpoint_2_bag/`: the **full** ros2 bag of the run (1.6 GB, uploaded via Google Drive).
  **Deleted from the Pi on 2026-12-03** to free space (the Drive/downloaded copy is the only one now); only
  `metadata.yaml` is kept here and in `live/cp1_maze_slam6/bag/`.
- `group_5_AM_checkpoint_2_map.pgm` + `.yaml`: the map saved at the end of the run (2 cm/cell).

`live/cp1_maze_slam6/submission_bag/` (5.4 MB, lossless for the raw sensors) is kept as a compact copy for
offline work (all regeneration in this README used it); it was not submitted. Large bags are not committed to git.
