# Checkpoint 3 and competition navigation: plan, alternatives, simulator, benchmarks

**2026-12-16: `13_event2_review.md` proposes changes to this plan (SLAM by scan matching, homing as a check, no Tier A simulator). Waiting for Atman's decision; until then both are proposals.**

Written 2026-12-13 (late) at Atman's request: "plan thoroughly, provide alternatives, fine-tune the simulator so we can test different algorithms, develop a testing and benchmarking strategy, then we begin development." **Nothing in this file is built yet.** Decisions Atman needs to make are in the last section.

## 1. What scores (course pages read 2026-12-13; `06_...` has Event 1)
| Item | Points | What it needs from navigation |
|---|---|---|
| **CP3 submission** | grade | Video: set a goal pose, robot drives the lab maze, RViz shows map + planned path (task 3.1, A* minimum). Frontier exploration and unknown-start localisation: written explanation only, not required. |
| Event 1 accuracy run | 100 pose (< 3 cm, 3 cm, 15 deg) + 100 map | Follow the path **with SLAM running**; map quality is judged. |
| **Event 2 L1, exploration** | **200 pose return (< 3 cm, 15 deg) + 100 map** | Autonomous exploration (RViz goals: -25%), **own SLAM** (slam_toolbox: -50%), return to start. 10 min limit. Map 2 is revealed on the day. |
| Event 2 L2, patrol | +100 (25 per tag) | Visit 4 AprilTags in ID order, each within 50 cm, rotate 360 at each, return. |
| Event 2 L3, recovery | +100 | Unknown start in the known map: global localisation, then L2. |
| Event 3, warehouse | 400 | Navigate a known map (slam_toolbox allowed), AprilTag crates, forklift. |
| Event 1 speed run | 100 (done) | Thresholds "may be adjusted" after day 1. Race mode does 15.4 s. |

**Biggest block: Event 2 L1 (300 points).** It needs exploration that finishes in 10 min, a good SLAM map, and a 3 cm return. The 3 cm return needs ICP homing: SLAM alone ended 6.8 cm off after 3.3 min of driving in CP2 (corrected 2026-12-16). **ICP homing also serves the Event 1 accuracy run**, so it pays twice.

## 2. Current state of the code (labs `atman`, `mbot_nav`)
- **Stubs (course templates):** distance transform (`obstacle_distance_grid.cpp`: the queue is seeded, the expansion is a TODO), A* neighbour expansion, waypoint headings, `smoothPath`, Theta*, `detectFrontiers`, `clusterFrontiers`.
- **Working:** `isFrontierCell`, `isLineFree` (fixed 15 cm clearance, hard-coded), the node plumbing (`exploration_node` -> `/goal_pose` -> `navigation_node` -> `/waypoints` -> `controller_node`), and the regulated pure pursuit controller (robot-validated).
- **Integration bug found while reading (not yet fixed):**
  - `navigation_node` replans every 1 s and republishes `/waypoints`.
  - `PurePursuitController::setPlan` resets `last_v_`/`last_w_` and restarts tracking.
  - **Under navigation the robot would stutter once per second.**
  - Fix: keep speed and heading state across replans; skip the in-place rotation when the new path starts ahead of the robot; ideally publish a new plan only when it changes materially.
- **Goal-reached logic is split** across three nodes with different thresholds (0.15 m in navigation and exploration, 1.5-2 cm in the controller).
- **Missing pieces for the events:** collision safety in the controller (it trusts the planner), a stop-and-scan behaviour for map quality, homing, a mission state machine (explore -> return -> home -> patrol).

## 3. Alternatives per component (recommendation first)

### 3.1 Obstacle distance grid
| Option | Accuracy | Cost (500x500 grid, Pi 5) | Notes |
|---|---|---|---|
| **A. Exact Euclidean distance transform (Felzenszwalb-Huttenlocher, 2 passes)** | exact | ~5 ms (estimate) | Recommended: exact clearance makes the inflation radius mean what it says. |
| B. Brushfire BFS, 8-neighbour (the template's intent) | up to ~8% error | similar | Simplest; error matters in 61 cm corridors with ~15-20 cm margins. |
| C. Brushfire that propagates the nearest-obstacle cell (8SSEDT style) | near-exact | similar | Middle ground. |

**Unknown cells:** treat as obstacles when navigating a finished map. During exploration, treat them as passable but high cost within a band, so paths may end at a frontier but not cut through unknown space.

### 3.2 Global planner
| Option | Path | Safety | Effort | Notes |
|---|---|---|---|---|
| **A. A\* (8-connected) with clearance cost + clearance-aware pruning** | near-shortest | tunable | S | Recommended baseline. Cost = length x (1 + w x f(clearance)), hard limit at robot radius + margin. Pruning only keeps a shortcut if every point on it has >= the required clearance. Flat arrays, not `unordered_map`. |
| B. Theta\* (any-angle) | shortest, fewest waypoints | hugs corners at the inflation limit | S-M | Template exists. Clearance cost along segments is awkward. Benchmark it against A. |
| C. Voronoi / medial-axis biased A\* | longer | maximal clearance | M | Corridor centre lines: best for SLAM and localisation, slowest. |
| D. Hybrid A\* / state lattice | kinematically smooth | good | L | Overkill: a differential drive can turn in place. Not recommended. |

**Path post-processing for regulated pure pursuit:**
- Headings = the direction of the next segment; the final heading = the goal's.
- Optionally round corners where clearance allows.
- RPP already rounds or stops at corners by turn angle, so start without rounding.

### 3.3 Local execution
| Option | Notes |
|---|---|
| **A. Regulated pure pursuit (precise mode) + proximity slow-down + scan-based emergency stop** | Recommended. Slow-down: scale speed down when the distance grid along the lookahead arc is < X. E-stop: minimum raw lidar range in a forward cone (works even if the map is wrong). Small additions to existing, tested code. |
| B. DWA / MPPI local planner (Nav2 style) | Handles moving obstacles and map errors better; heavy to tune; the arenas are static. Not now. |

### 3.4 Exploration strategy
| Option | Expected behaviour | Effort |
|---|---|---|
| E1. Nearest frontier (the template's selection) | Simple, robust. Known to zig-zag and leave small pockets to revisit. **Baseline for benchmarking.** | S |
| **E2. Cost-utility frontiers: one Dijkstra wavefront from the robot gives the path cost to every frontier cell; score = gain (cluster size, or unknown area visible from the goal) - lambda x path cost; hysteresis + blacklist** | Fewer wasted trips, no unreachable goals, cheap (one wavefront per decision). **Recommended.** | M |
| E3. Next-best-view sampling (sample free poses, raycast expected information gain) | Best coverage per metre, more compute, more tuning. Stretch goal if E2 leaves time on the table. | M-L |
| E4. TSP / hierarchical frontier ordering (FUEL style) | Best for large spaces. The arenas are small. Not recommended. | L |

**Details whatever the selection:**
- **Goal = a reachable free cell with clearance near the frontier,** not the cluster centroid. A centroid can sit in unknown space or inside a wall.
- **Termination:** no reachable cluster above a minimum size, then return home.
- **Map-quality behaviour:**
  - drive in precise mode;
  - optionally stop and do a slow 360 at each goal (trade time for map quality; the benchmark will say if it's worth it);
  - **don't treat cells seen only at long range as explored.**

### 3.5 Return home and homing (Event 2 L1, Event 1 accuracy)
| Option | Expected end error | Notes |
|---|---|---|
| **A. Plan home on the SLAM map, final approach in precise mode, then ICP homing: match stationary scans at the end against stationary scans recorded at the start, drive the residual, repeat** | mm to 1 cm (ICP accuracy 0.2 mm / 0.002 deg on stationary pairs) | Recommended. `scan_match.py` exists (Python, firmware repo). Needs a homing node and a short "drive this small offset" motion (RTR or RPP in precise mode). |
| B. Trust the SLAM pose | Current SLAM: 6.8 cm after 3.3 min (CP2, corrected 2026-12-16) | Fails the 3 cm tier. Scan matching may pass it, see `13_...`. |
| C. Trust odometry | 1-2 cm on a 7 m loop (Event 1), more after 10 min of exploration | Fine for Event 1 at a push; not for Event 2. |

### 3.6 Orchestration
| Option | Notes |
|---|---|
| **A. Keep the course's three nodes for CP3; planner and explorer as ROS-free C++ libraries; add a `mission_node` state machine later** (explore -> return -> home -> patrol) | Recommended. Matches the checkpoint template; the libraries are what the offline benchmark calls directly. |
| B. One combined navigation node now | Fewer race conditions, but diverges from the course structure early. |

### 3.7 Later phases (planned, not detailed here)
- **Event 2 L2:** AprilTag detection (camera calibration first), storing tag poses in the map frame, visit-in-order planning.
- **Event 2 L3:** global localisation by spreading particles over free space. The 600-particle real-time limit is tight, so seed with an AprilTag prior (the course tip), then refine with walls.
- **Event 3:** navigation in a known map + the teammate's forklift code.

## 4. Simulator: options and recommendation
**Superseded 2026-12-16:** Tier B exists as `mbot_sim`, a separate MuJoCo + ROS repo on the PC (`00_START_HERE.md`, "Simulator tests"). It also runs without ROS, about 15 times faster than real time. The text below is the original plan.

**Constraints:**
- Raspberry Pi 5, 4 cores, 8 GB, **no usable GPU**.
- Gazebo's lidar sensor needs GPU rendering. The `gz_*` vendor libraries are installed, but no ROS bridge is.
- Stage and Flatland aren't installed and aren't maintained for Jazzy.

| Option | Verdict |
|---|---|
| Gazebo (gz) | No: GPU lidar on a Pi 5, and its physics wouldn't model our small robot better than the measured model. |
| Stage / Flatland | No: unmaintained for Jazzy, and still needs our drive model bolted on. |
| **Tier A: offline C++ harness (no ROS)**: world grid, lidar raycast, simple mapping from the true pose, planner and explorer libraries, time from the drive model | **Yes**: 50-100x faster than real time on many maps and seeds, for **choosing algorithms**. |
| **Tier B: `mbot_sim` ROS node, a drop-in for firmware + lidar** (`/cmd_vel` in; `/odom`, `/tf` odom->base_footprint, `/scan`, `/imu`, `/battery_adc`, `/ground_truth` out) | **Yes**: runs the **real SLAM + navigation + exploration nodes unchanged**, real time, for **integration, timing and failure modes**. |
| Tier C: bag replay + robot | Already exists; it stays the final judge. |

**What "fine-tuned" means for the sim (each from data, not guesses):**
1. **Drive model:**
   - have: per-wheel top speed vs battery, desaturation, 0.07 s wheel lag fitted;
   - to fit:
     - braking from the race stops (the sim overshoots where the robot stopped short);
     - low-speed deadband (the robot crept at 0.04 m/s);
     - in-place turn scrub;
     - acceleration limits.
   - **Data:** existing `fw_checks` CSVs plus one recorded bag of a precise and a race run (`/cmd_vel`, `/motor_vel`, `/odom`).
2. **Odometry error model:**
   - heading: filter residual about 0.05 deg/turn;
   - distance scale error, lateral slip in turns.
   - **Target:** reproduce CP2's odometry drift (17.9 cm / 7.3 deg over 3.3 min and 13 m, old wheel-only heading; corrected 2026-12-16) and Event 1's 1-2 cm end error.
3. **Lidar model (from `maze1`/`slam_test` bags with `/amcl_pose` and the saved maps):**
   - range noise vs range, dropout rate vs range and incidence angle, min and max range;
   - self-occlusion by the robot's posts, if any;
   - 10.4 Hz, rays stored newest-first, mount rotated by pi, the 2pi/1079 increment;
   - **motion during the scan**, so deskew gets exercised.
4. **Worlds:**
   - `maze1`, `maze2`/`slam_test`, the CP1 maze, the Event 1 course with cones;
   - **the Event 3 map** digitised from the course website;
   - **a procedural maze generator** with 61 cm cells, for Map 2, which is unknown in advance;
   - optional: random clutter.
5. **Validation (the sim earns trust only if it matches the robot):**
   - drive: the sim reproduces 44.5 / 15.9 / 15.4 s and the end errors of the three 2026-12-13 runs;
   - SLAM: real SLAM on the real `slam_test` bag (96-97% map precision) vs SLAM on the sim fed the same trajectory;
   - a **sim-to-real gap table** in this file, updated after every robot test.

**Timing caveat:** SLAM and the controller use wall-clock timers, so Tier B runs at real speed unless those timers move to ROS time (a small change; `use_sim_time` then allows 2-3x speed-up if CPU allows). Real time is the default.

## 5. Testing and benchmarking strategy
| Level | What | Runs | Pass / metric |
|---|---|---|---|
| **L0 unit tests** (gtest, `colcon test`, no ROS) | Distance transform vs brute force on random grids; A\* cost vs Dijkstra; every planned segment clears robot radius + margin; pruning keeps validity; frontier detection and clustering on hand-made grids; headings | every build, < 10 s | all pass |
| **L1 planner benchmark** (offline) | 6+ maps x 200 random start/goal pairs, planners A/B/C (+ settings) | per algorithm change, ~1-2 min | success rate; path length / optimal; min and mean clearance; waypoints; turn count; **execution time predicted by `controller_sim` (precise and race)**; plan time median / p95 / max on the Pi |
| **L2 exploration benchmark** (Tier A) | maps x 10 start poses x seeds, explorers E1/E2(/E3) and options (360 at goals, gain definition, lambda) | per explorer change, ~minutes | time to 90/95/99% of reachable free area; completion; distance; in-place rotation; decisions/min; failures (stuck, oscillation, unreachable loops); decision compute time |
| **L3 system-in-the-loop** (Tier B, SLAM in the loop) | full stack on sim worlds, 10 min limit | candidates only, real time | **map quality vs truth** (`compare_maps.py`, ±5 cm precision/recall); SLAM pose error over time; exploration completion; **end-pose error with and without ICP homing**; **collisions (truth clearance < robot radius) = fail**; CPU per node |
| **L4 robot** | lab maze: CP3 navigation video; exploration runs; homing; bags recorded with a fixed topic list | after L3 passes | same metrics as L3, with ICP on stationary scans as end-pose truth; feeds the sim-to-real gap table |

**Organisation:**
- **Code:** benchmarks as C++ executables in `mbot_nav` (or a new `mbot_sim` package) plus one Python report script.
- **Results:** CSV + a markdown summary under `~/mbot_ros_labs/Checkpoint 3/bench/<date>_<name>/`, outside git.
- **Baselines:** recorded in this file. Every change reruns L0-L1 (fast); explorer changes also rerun L2; only candidates go to L3 and the robot.

## 6. Phases (sizes S/M/L; order to confirm)
| Phase | Content | Size |
|---|---|---|
| **0. Sim + benchmark infrastructure** | lidar/odometry/drive models fitted from data; Tier A harness + worlds (procedural mazes, Event 3 map); Tier B `mbot_sim` node; validation against the 3 robot runs and the `slam_test` bag | L |
| **1. CP3 core** | exact distance transform; A\* + clearance cost + pruning + headings; L0 tests; L1 benchmark (A\* vs Theta\*); fix the replan stutter; proximity slow-down and e-stop; **robot: maze navigation video (CP3 submission)** | M |
| **2. Exploration + homing** | E1 baseline, E2; L2 benchmark; L3 runs; return home; **ICP homing node**; robot exploration in the lab maze | M-L |
| 3. Event 2 L2/L3, Event 3 | AprilTags, mission node, global localisation, forklift integration | L |

**Order choice:** Atman asked for the simulator first. If the CP3 deadline is close, Phase 1's planner work doesn't need the simulator (L0/L1 are offline) and can run in parallel with Phase 0.

## 7. Decisions needed from Atman
1. **Simulator (settled 2026-12-16: `mbot_sim` is built, see section 4):** two tiers (offline harness + ROS `mbot_sim`) as recommended, or only one?
2. **Planner:** A\* with clearance cost + Theta\* for comparison (recommended), or add the Voronoi option to the benchmark too?
3. **Explorer:** E1 baseline + E2 (recommended), and whether E3 is worth a slot.
4. **Where the sim and benchmark code lives (sim settled: its own repo, `mbot_sim`; benchmark code still open):** labs `atman` (new `mbot_sim` package + `mbot_nav` tests; recommended, since it's development infrastructure), or the `characterisation-testing` branch.
5. **CP3 deadline:** decides whether Phase 1 runs in parallel with Phase 0.
6. **Robot footprint (CAD values now in `12_...` section 12: 193 mm wide, 125 mm turning radius without forklift; ruler check still open):** measure the outer width and length including wheels (the description file only says body 0.18 x 0.13 m). The inflation radius depends on it.
