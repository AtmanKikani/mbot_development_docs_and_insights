# Planning and control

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
- **Yaw is an open question:** odometry says -1.30 deg, raw gyro -4.72 deg, and by eye it looked about 5 deg CW.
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
