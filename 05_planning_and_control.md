# Planning and control

Delays, top speeds and simulator parameters: see `12_sim_learnings.md` (newer than the numbers in this file).

## Existing controllers (`mbot_nav`, `sources/cp3_planning_control_README.md`)
- **RTR** (Checkpoint 1) is the default. It's a state machine (rotate, translate, rotate) with:
  - acceleration **and braking** slew limits (defaults: 0.6 m/s^2 linear, 3 rad/s^2 angular, both directions; `max_*_decel` parameters);
  - a braking cap v <= sqrt(2 a_dec d);
  - minimum speeds of 0.04 m/s and 0.15 rad/s.
- The CP1 README line "applied only when speeding up" is out of date (verified in `rtr_controller.cpp` on 2026-12-13).
- Before braking limits existed, unlimited braking at 0.8 m/s tipped the robot over.
- **Pure pursuit** (Checkpoint 3) is **uncommitted on labs `atman`**, sim-tested only. Select it with `-p controller:=pure_pursuit`. It has:
  - forward-only segment tracking;
  - curvature 2 sin(a)/L_d;
  - slowing (not clipping) on tight arcs;
  - braking cap v <= sqrt(2 a_dec d);
  - U-turn stops.
- **In simulation it is 2.4x faster than RTR** on the CP1 maze. At L = 0.3 it cuts corners by up to about 7 cm; at high speed by about 13 cm.
- **Not yet in sim:** slip, deadband, saturation, latency.
- `use_localization:=true` drives on the SLAM/MCL pose (never used live).
- **Planners** (obstacle distance grid, A*, Theta*) and the frontier explorer: TODO.

## Decision: regulated pure pursuit (2026-12-13)
- **Chosen over NMPC:** predictable, quick to tune, and built on existing code.
- NMPC would handle constraints and lag more elegantly but costs more time.
- The characterisation numbers feed either.
- **Implemented 2026-12-13** (labs `atman`, uncommitted; see "Regulated pure pursuit: as built" below). Simulated only; no robot run yet.

## Drive limits the controller must respect (measured, `sources/firmware_MOTOR_MODEL.md`)
1. **Per-wheel speed limit, not per-axis:** |vx ± B*wz| <= v_wheel_max(V_batt).
   - At 9.8 V: L 0.65, R 0.62 m/s.
   - **Above that, the weaker right wheel saturates, and the robot veers right at about 11 deg/s** (2 m at 0.8 m/s: 70-90 cm and 28-45 deg off).
   - **Until firmware desaturation is verified on the robot, keep commands under about 0.55 m/s.** It's written (2026-12-13): it scales both wheels and keeps the curvature.
2. **Event 1 path (announced 2026-12-13, `06_...`):** a 24 ft (7.32 m) loop, **net CCW** with a notch: 5 left turns and 2 right turns, all 90 deg. In left (CCW) turns **the right wheel is on the outside and is the weaker one**, so the corner speed limit is v + B*w <= v_R_max.
   - The gyro under-reads most in CCW (-0.42%).
3. **Braking:** 3 m/s^2 from 0.6 m/s is slip-free (verified). Untested: from top speed, a velocity step to 0 (full reverse PWM), and with forklift mass.
4. **Latency:**
   - stops at 3 m/s^2 overshoot by 5-7 cm (wheels counted it, so it's late braking, not slip);
   - causes: odom at about 18 Hz, wheel lag, command latency;
   - **wheel lag measured 2026-12-13** (drive check, commanded x desat k against `/motor_vel`): first order, **tau ≈ 0.07 s**, no extra dead time visible (RMSE 1.3 cm/s). The wheels were at 0 about 0.1 s after the command hit 0. It's shorter than the 0.2 s PWM filter suggests, because the PID and feedforward act before that filter.
   - **start the stop ahead of time.** At 1 m/s^2 the overshoot is 1-2 cm.
5. **Unsaturated drift:** the robot curves right about 1.4 deg/m open loop; feedback on the pose corrects it.

## Two modes, one controller (decided 2026-12-13)
- **Precise mode** (SLAM, exploration, localisation, Event 1 accuracy run): low speed and gentle acceleration, so the wheels never saturate and odometry stays clean.
- **Race mode** (Event 1 speed run): the same regulated pure pursuit with a speed profile at the measured envelope.
  - v <= v_wheel_max / (1 + B*|kappa|);
  - braking before corners, starting early to allow for latency.
- **The firmware desaturation is only a safety net** under both. If the profile stays inside the envelope, it never fires.

## Speed run strategy notes
- Score: ≤ 50 s earns full points. The robot must end within 20 cm and 45 deg.
- **The path is 7.32 m, so 50 s needs only 0.15 m/s on average** (announced map, 2026-12-13). Top speed isn't the problem; corner handling and the stop accuracy are.
- Ingredients:
  - RPP with a speed profile from the limits above;
  - desaturation in firmware;
  - possibly a fresh battery (raises v_max);
  - the fused heading.

## Regulated pure pursuit: as built (2026-12-13)
**Code** (labs `atman`, uncommitted; the CP3 state was saved first as `~/mbot_ros_labs/Checkpoint 3/cp3_pure_pursuit_uncommitted_20261213.patch`):
- `pure_pursuit_controller.{hpp,cpp}`;
- `controller_node.cpp` (`mode` parameter, every tunable as a parameter, battery subscription, 1 Hz log of the limiting term);
- `event1_publisher.cpp`;
- `tools/controller_sim.cpp`;
- README section in `mbot_nav`.

**Regulation.** v is the lowest of:
- cruise speed;
- the outer wheel's limit: `kv * v_wheel_max / |1 -/+ B kappa|`, per wheel; kv is the battery scale, capped at 1;
- `w_max / |kappa|`;
- `sqrt(a_lat / |kappa|)`;
- **corner preview:** brake so the robot is at the corner speed about L before each rounded vertex, using kappa ≈ 2 sin(phi/2) / L;
- braking to the next stop vertex.

Then the existing slew limits apply.
- Adaptive lookahead L = clamp(0.7 s x v, 0.25, 0.45) in race mode.
- **Latency compensation:** the pose is predicted 0.1 s ahead with the last command.

**Modes:**
- `precise`: 0.25 m/s, 0.5 m/s^2, stops at turns > 69 deg.
- `race`: 0.6 m/s cap, wheels L 0.60 / R 0.57 m/s (measured top x 0.92), a_lat 1.5, 1 m/s^2, stops only at U-turns.

**Simulator** (`ros2 run mbot_nav controller_sim`): the real controller code with
- wheel lag tau (default 0.1 s);
- firmware desaturation at 0.95 x the battery-scaled top speed;
- 0.42% right-wheel ground mismatch;
- /odom at 18 Hz with a 0.03 s delay.

| Event 1, simulated | Time | Path error max | Cone clearance | Stop error |
|---|---|---|---|---|
| race, 9.45 V | **15.0 s** | 8.8 cm | 27 cm | 2.2 cm |
| race, 8.0 V (battery-aware) | 17.7 s | 7.7 cm | 28 cm | 2.1 cm |
| race, 2 loops | 28.3 s | 9.2 cm | 27 cm | 2.7 cm |
| race, no latency compensation | 15.0 s | 8.8 cm | 26 cm | **8.8 cm** |
| race, odom delay 0.1 s | 15.1 s | 7.4 cm | 26 cm | 6.3 cm |
| race, tau 0.2 s | 15.5 s | 7.8 cm | 24 cm | 7.4 cm |
| precise | 44.1 s | 2.9 cm | 30 cm | 2.5 cm |

- **Without battery awareness**, at 8 V the firmware desaturation was active 14 of 17 s. With it: 0.1 s.
- **On the robot:** tune `latency` from the stop error (overshoot means raise it).
- **Precise mode at 44 s is too close to 50 s** for Event 1. Use race mode, or precise with `-p max_linear_vel:=0.4`.

### First robot run (2026-12-13 ~21:15, full-scale class Event 1 map, `mode:=precise`)
- **Completed: 44.5 s against 44.1 s simulated**, so the sim's timing model holds on hardware.
- All 7 corners were taken as stop-and-turn. On straights |w| <= 0.09 rad/s (no weaving).
- Odometry end pose (0.001, -0.005) m, 0.0 deg. **Physical end error by eye: about 1-2 cm, yaw negligible.** Not measured: the robot was moved first.
- Log: `~/mbot_ros_labs/Competition/rpp_runs/20261213_2115_precise_full_scale.log`.
- Before the run the firmware had stopped silently (USB up, no topics, no debug output). A reset fixed it; cause unknown. A debug-console capture to `Competition/fw_checks/debug_console_20261213.log` is running to catch it if it happens again.

### First race-mode run (2026-12-13 ~21:30, full-scale map, `mode:=race -p max_linear_vel:=0.5`)
- **15.9 s against 15.7 s simulated.** The wheel limits were what set the speed in every corner (`wheel_right` in the lefts, `wheel_left` in the rights), as designed. The user reported no wide corners or cone contact.
- **End error:**
  - by hand: about 2.6 cm short along the last leg, about 0 cross-track, about 5 deg CW (eyeballed);
  - by odometry: 3.1 cm short, -2.96 deg.
  - **Odometry matched the position within about 0.5 cm over the 7.3 m run.** The error was the race tolerances (3 cm, 2.9 deg): it stops at the first tick inside them.
  - The remaining ~2 deg of yaw is unverified (eyeballed).
- **Sim vs robot at the stop:** the sim overshoots by 2-3 cm, but the real robot crept in at the 0.04 m/s minimum for about 1 s. The real wheels brake faster than the sim's 0.1 s lag model. The sim is pessimistic about stopping; that's fine for safety, but don't tune `latency` from it.
- **Change:** race `goal_threshold` 0.03 -> 0.015 and `heading_threshold` 0.05 -> 0.02. Costs about 0.2 s.
- Log: `~/mbot_ros_labs/Competition/rpp_runs/20261213_2130_race_v0.5_full_scale.log`.

### Full-speed race run (2026-12-13 ~21:40, full-scale map, `mode:=race`, tolerances 1.5 cm / 0.02 rad)
- **15.4 s** (sim 15.0-15.2 s). Peak 0.57 m/s on straights (right-wheel cap). Battery 9.36-9.57 V.
- **End:** within about 1 cm by eye; odometry (0.1, 0.3) cm.
- **Update 2026-12-15: mostly explained** by the uncorrected gyro scale and drift in `/gyrodom` (`12_sim_learnings.md`, section 6).
- **Yaw was an open question:** odometry says -1.30 deg, raw gyro -4.72 deg, and by eye it looked about 5 deg CW.
  - **Why the 5 deg is probably an eyeballing error:** if the true heading had been 3-4 deg off during the last 1.2 m leg, the robot would have ended 5-8 cm sideways, not within 1 cm.
  - **Why that's not settled:** the precise run (in-place turns) looked fine by eye; race turns are taken while moving.
  - **Settle it with lidar:** a stationary scan at the start and at the end, matched with `scan_match.py`. Event 1 allows 45 deg, so this is low priority.
- **Event 1 status: well inside the scoring** (50 s, 20 cm, 45 deg) in both modes. Further race tuning has no scoring value unless there's a speed ranking.
- Log: `~/mbot_ros_labs/Competition/rpp_runs/20261213_2140_race_full_speed_full_scale.log`.

### Teammate handoff (2026-12-13)
- `~/mbot_ros_labs/src/mbot_nav/CONTROLLER_HANDOFF.md` is a note for a teammate's agent (Event 3). It covers:
  - controller use and gotchas: publish waypoints once per goal, forward only, idle `/cmd_vel` zeros, docking waypoints;
  - the lidar-free quick characterisation (`--only still,topspeed --apply`, then flash and `fw_drive_check`);
  - per-robot race limits as `-p` parameters, never changed defaults.
- His agent should treat these docs as context, not as its own rules.

## Event 1 racing line for a 10 s run (2026-12-15, simulated only, labs `atman` uncommitted)
**Goal (Atman):** 10 s, accepting 1-2 cm from the cones, on a fresh battery (11.15 V idle).

- **Optimiser:** `mbot_nav/scripts/event1_raceline.py` (SciPy). B-spline path, speed profile from per-wheel top speed x battery, lateral and yaw acceleration; clearance measured to the robot's real outline (chassis mesh: 5.4 cm ahead and **12.6 cm behind** the axle; wheels to about +-10 cm).
- **Tracker:** `controller:=raceline` (`raceline_controller.*`): curvature feedforward plus error feedback. Pure pursuit cut corners by up to 9 cm, too much here. Refuses a wrong start pose; stops at 10 cm error or 0.3 s without `/odom`.
- **Monte Carlo:** `raceline_sim`. Assumed 1-sigma errors (**not measured**): start 5 mm / 0.5 deg, cones 8 mm, gyro 0.3%, distance 0.4%, top speed 3%.
- **Lines:** `~/mbot_ros_labs/Competition/racelines/event1_{3,5,8}cm.csv` + PNG, for an **assumed** 5 cm cone radius.

| Line (10.8 V loaded) | Time | Runs that hit a cone |
|---|---|---|
| 8 cm | 10.35 s | 0% |
| **5 cm** | **9.94 s** | 0.5% |
| 3 cm | 9.68 s | 18% |

**What matters (ideal times, 6 cm line):** battery 10.8 -> 9.7 V costs 1.1 s; clearance 6 -> 2 cm saves 0.5 s; accelerating harder saves 0.1 s.
**Sensitivity of hits:** start aim 1.5 deg instead of 0.5: 24%; gyro error 1.2%: 15% (similar 5 cm line); real cone radius 7.5 cm on the 5 cm line: 33%.
**Open:** cone size and robot outline to measure; is cutting off the announced path allowed; the ~4 deg race-mode yaw gap from 2026-12-13; the voltage model is unverified above 10 V.

### First robot run of the racing line (2026-12-15 16:26, 8 cm line, 60% speed)
- **Tracking worked:** 16.98 s (planned 16.56), never more than 1.2 cm off the line **by odometry**. Log: `Competition/rpp_runs/20261215_1626_raceline_8cm_60pct.log`. The bag stopped before the run started, so there is no motion data.
- **End pose (Atman, by eye):** more than 5 cm short, about 30 deg CW.
  - Position: odometry read (0.011, 0.111) m, where the line was designed to end (10 cm short).
  - Heading: the line turned about 20 deg in its last 2 cm, and 1-2 cm before its end it pointed 22-31 deg CW. That accounts for most of the 30 deg. The simulator gave 16-18 deg whatever the lag, so **a few degrees of real heading error can't be ruled out**; the end heading wasn't logged.
- **Finish redesigned:** the line ends within 2 cm / 5 deg of the start pose, then a short turn in place. The controller now logs the end pose. Costs about 0.4 s. Old lines: `racelines/old_finish_20261215/`.
- **The table above is for the old finish.** New, simulated (10.8 V loaded, end about 3 cm / 6 deg): 8 cm 10.79 s, 0% hits; 5 cm 10.38 s, 0.5%; 3 cm 10.13 s, 18%.
- **Fast settings for the 5 cm line: 9.85 s, 0.7% hits, end about 3 cm / 11 deg** (9.68 s at 11.0 V): `race_margin:=0.95 race_accel:=2.5 race_decel:=2.0 race_end_heading_tolerance:=0.17`. Margin 0.95 is the firmware's own limit. Not run on the robot.

### Second robot run: full speed, 8 cm line (2026-12-15 16:36)
- **11.01 s** (planned 10.29), line error rms 0.8 cm, worst 2.2 cm (at the finish). End pose by odometry 4.5 cm / -9.3 deg; Atman: "much closer". No tape or protractor numbers, so real heading error is still unchecked. Gyro-only odometry turned 2 deg further than `/odom`.
- Bag `Competition/rpp_runs/raceline_2`; analysis `racelines/analyse_run.py <bag> <line.csv>`.
- **Measured:** full-duty wheel speed = voltage model within about 1% at 10.5 V. Command to wheel: dead time 0.03-0.05 s + lag 0.02 s. Sag 0.22 V (10.75 V idle, 10.53 V moving). Left duty briefly above 1 at launch; 0.9-1.0 on straights.
- `raceline_sim` gained `sag= top= dead=`. With those values it gives 10.7-11.0 s for this run.
- **Cones are 7 cm across** (Atman), not the 10 cm assumed, so this line really planned a 9.5 cm gap. Both tools now default to 3.5 cm radius.
- **New lines** (`racelines/event1_cone7_gap{4,5}.csv`; old ones in `old_10cm_cones/`). Calibrated simulation, 10.75 V idle, fast settings (`race_margin:=0.95 race_accel:=2.5 race_decel:=2.0 race_end_heading_tolerance:=0.17`), error sizes still assumed:

| Planned gap | Time | Runs that hit a cone |
|---|---|---|
| **5 cm** | **9.86 s** | 1.1% |
| 4 cm | 9.75 s | 5.2% |
| 3 cm | 9.64 s | 22% |

Normal settings on the 5 cm line: 10.29 s. On the 4 cm line, aiming 1.5 deg off at the start raises hits to 44%; 11.2 V idle gives 9.45 s.

### Third robot run: 9.99 s (2026-12-15 16:48, `event1_cone7_gap5.csv`, fast settings)
- **9.99 s** (planned 9.45) at 10.64 V idle, 10.36 V moving. Line error rms 0.8 cm, worst 2.2 cm, at the finish. Bag `raceline_3`, log `20261215_1648_raceline_gap5_fast.log`. Cone gaps weren't reported.
- End by odometry: 4.2 cm left of Start, -14.0 deg. No final turn happened: the robot was already inside the 0.17 rad tolerance around the line's end heading (-6.7 deg).
- **Odometry against reality:** Atman reported about 4 cm short and 10 deg CW just before this run started, so that most likely describes run 2 (odometry 4.5 cm, -9.3 deg). By eye only, but no sign of a large heading error.
- **Why about 4 cm, twice:** the line ends 2 cm from Start by design, and both runs curled in about 2 cm early on the last tight bend.
- `event1_cone7_gap5_finish.csv` ends within 0.5 cm / 1 deg of the start pose instead. Simulated cost about 0.04 s. Not run on the robot.
- Simulations were using the Pi's CPU around this run; `/cmd_vel` still held 19.9 Hz, worst gap 50 ms. Check `ps -C controller_node` before heavy jobs (`pgrep -f` matches its own shell).

