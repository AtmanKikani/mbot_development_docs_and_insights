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
- **Regulation to add:** speed from curvature and from the wheel limits below, plus approach slowing.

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
   - causes: odom at about 17 Hz, the 0.2 s PWM low-pass, command latency;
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
