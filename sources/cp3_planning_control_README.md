# Checkpoint 3 — Path planning, control and exploration

Team 5 (group 5, section AM). Code in `~/mbot_ros_labs/src/mbot_nav` (branch `atman`); data and plots in this
folder (`~/mbot_ros_labs/Checkpoint 3/`, symlinked from `~/mbot_firmware_ros/Checkpoint 3`).

## Status and handoff (read this first)
- **Done (2026-12-03):** pure pursuit controller, tested in an offline simulation only. **Not yet run on the robot.**
- **Not committed yet:** `mbot_nav` README, `controller_node.cpp`, `pure_pursuit_controller.{hpp,cpp}` on `atman`.
- **To do:** obstacle distance grid (do first: both planners need it), A* (+ `smoothPath`, waypoint heading),
  Theta*, frontier explorer. Checkpoint 3 template/task list not yet seen.
- Planners can be tested offline on a saved map: `ros2 launch mbot_nav path_planning.launch.py map_name:=…`,
  then 2D Pose Estimate + 2D Goal Pose in RViz.

## Pure pursuit controller (`controllers/pure_pursuit_controller.{hpp,cpp}`)
Choose it at runtime; RTR stays the default, so Checkpoint 1 commands are unchanged:
```bash
ros2 run mbot_nav controller_node --ros-args -p controller:=pure_pursuit -p max_linear_vel:=0.3 -p lookahead:=0.3
```
Shared parameters with RTR: `max_linear_vel` (cruise speed), `max_angular_vel`, `kp_angular` (in-place turns),
`max_{linear,angular}_{accel,decel}`. New: `lookahead` (m, default 0.3).

### How it works (each 20 Hz tick)
1. **Path:** robot position at plan time + waypoints, as a polyline. Repeated points are dropped.
2. **Lookahead point:** intersection of a circle of radius L around the robot with the current segment, forward root.
   The segment index only moves forward (a segment is finished when its end is inside the circle or passed), so
   paths that revisit points (`maze_publisher leg:=both`, multi-loop squares) are followed in order. If the robot is
   more than L off the path, it aims at the closest point on the segment moved L further along.
3. **Steering:** lookahead in robot frame at bearing α, distance L_d; curvature κ = 2 sin α / max(L_d, L/2); ω = v·κ.
4. **Speed:**
   - cruise `max_linear_vel`;
   - if v·κ > `max_angular_vel`, lower v (not ω) so the robot stays on the arc;
   - if the angular slew limit clips ω, scale v by the same ratio (same reason);
   - braking cap v ≤ √(2·a_dec·(d_to_next_stop − 2 cm)); min 0.04 m/s; accel/brake slew limits as in RTR (anti-tip).
5. **Stops:** only (a) at the start or whenever the lookahead point is > 80° off the nose (rotate in place until
   < 11°), (b) at **U-turn vertices** (turn > ~115°, `stop_turn_angle` 2.0 rad): driven into, then turned on the spot,
   because a plain lookahead would turn ~L early (e.g. 30 cm short of End on `leg:=both`), (c) at the goal: arrival
   is 2 cm *along-track* (an overshoot ends the plan, no reversing), then rotate to the last waypoint's θ (±1.1°).
   Intermediate waypoint θ are ignored. 90° corners are rounded, not stopped at.

### Offline simulation (2026-12-03)
Kinematic unicycle, first-order motor lag τ = 0.1 s, real controller code at 20 Hz, no noise/slip. (Harness was a
throwaway in the session scratchpad and is no longer on disk.)

| Path / settings | Controller | Time | Full stops | Cross-track max / RMS | Final error |
|---|---|---|---|---|---|
| CP1 maze `leg:=both`, 0.3 m/s, 1.0 rad/s | RTR | 124.0 s | 18 | 1.4 / 0.5 cm | 1.5 cm |
| same | **Pure pursuit, L = 0.3** | **51.9 s** | **2** | 7.3 / 2.7 cm | 1.3 cm |
| same | Pure pursuit, L = 0.2 | 61.8 s | 2 | 3.7 / 1.7 cm | 1.5 cm |
| 1 m square × 4, 0.3 m/s, 1.0 rad/s | RTR | 120.8 s | 16 | 1.4 / 0.6 cm | 1.5 cm |
| same | Pure pursuit, L = 0.3 | 55.0 s | 1 | 6.6 / 2.5 cm | 1.6 cm |
| maze, CP1 fast (0.8 m/s, 3.14 rad/s, accel 1.2/1.0, 10/6) | RTR | 98.5 s | 18 | 1.5 / 0.5 cm | 1.5 cm |
| same | Pure pursuit, L = 0.4 | 26.6 s | 6 | 13.3 / 6.3 cm | 5.6 cm |

- Pure pursuit's cross-track error is all at corners (it cuts them by design). In the 61 cm maze cells that still
  leaves ~13 cm between robot and wall corner at L = 0.3, 0.3 m/s. At high speed corner cutting reaches ~13 cm and
  the last short segment isn't long enough to converge laterally: use L ≈ 0.2 or ≤ 0.5 m/s near walls.
- Bugs found in sim and fixed: (1) coasted ~3 cm past the goal (braking aimed at the goal, not at the tolerance
  edge); (2) on fast corners ω ramped up too slowly, the lookahead swung behind and it fell into rotate-in-place
  (fixed by scaling v with clipped ω and raising the rotate threshold from 57° to 80°).

### Robot test (to do)
Same terminals as CP1; robot on Start facing End:
```bash
python3 ~/mbot_ros_labs/src/scripts/square_benchmark.py                          # T1: resets odom, records, plots
ros2 run mbot_nav controller_node --ros-args -p controller:=pure_pursuit         # T2
ros2 run mbot_nav maze_publisher --ros-args -p leg:=both                         # T3 (or square_publisher -p loops:=4)
```
Watch the first corner: real slip and motor deadband are not in the sim.
