# Final competition plan

Course docs: https://rob550-docs.github.io/docs/botlab/ (source of truth for rules).

## Events and full-points tolerances (as read on 2026-12-12)
- **Event 1:**
  - accuracy run: end within **3 cm (x and y) and 15 deg**;
  - the accuracy run must also **run SLAM and produce a map**, worth up to 100 of the 300 points (rules page read 2026-12-16; our runs before that used odometry only, so they would have lost those points);
  - speed run: ≤ 50 s for 100 points, end within 20 cm and 45 deg.
  - **Path (class announcement, 2026-12-13; image `~/mbot_ros_labs/Competition/event1_path_announced_20261213.png`):**
    - not a plain rectangle;
    - from Start: right 2 ft, up 2, right 2, down 2, right 2, up 4, left 6, down 4 to End = Start;
    - **24 ft = 7.32 m, 7 right-angle turns (5 left, 2 right), net CCW**;
    - 6 cones sit in the middle of the 2 ft cells, about 1 ft from the path lines; walls about 1 ft outside the path;
    - **50 s needs only 0.15 m/s on average.**
    - A practice copy is set up in front of the projector screen in class.
  - Every team must at least attempt Event 1 to get the competition grade.
- **Event 2 (factory patrol), level 1:** return to start within 3 cm / 15 deg. **Map 2 is revealed only on the day** (it tests exploration).
- **Event 3 map** is on the course website. Events 2 and 3 run in the atrium.
- **Event 3 (warehouse/forklift):** docking using relative positioning on AprilTags (tags must come within 50 cm of the camera).
- **Allowed:** extra sensors and electronics (confirmed with the GSI).

## Ownership
- **Atman (with Claude):** everything except the forklift motor/servo code, which the teammate writes. That includes docking, navigation, odometry and homing.

## Critical path (revised 2026-12-13 evening)
Most points depend on SLAM, exploration and localisation, so characterisation is cut to the minimum.
1. **Firmware** (done 2026-12-13: pushed and verified on the robot):
   - `/motor_pwm` (with the `&node` bug fixed);
   - wheel desaturation;
   - heading filter with per-direction gyro scale and zero-velocity bias updates;
   - (later) message bundling.
2. **Regulated pure pursuit** with precise and race modes (`05_...`): done, robot-validated 2026-12-13.
3. **Short high-speed characterisation**, automated, using **encoders, `/motor_pwm`, battery and gyro only, without scan matching:**
   - duty sweeps for the top speed per wheel and direction against voltage;
   - steps for the time constant;
   - hard stops for braking and pitch;
   - arcs, with gyro vs wheel yaw rate to detect slip.

   `scripts/fw_drive_check.py` is its first piece.
4. **ICP scan matching** for homing (the 3 cm stops); it is no longer needed for characterisation.
5. **Checkpoint 3 remainder:** obstacle distance grid, A*, Theta*, frontier explorer.
6. **Camera calibration, AprilTags, docking.**
7. **Start-pose homing** integrated into the event runs.

## Self-characterisation script: **written 2026-12-13** (firmware `tools/characterisation/robot_characterise.py`, guide `sources/firmware_characterisation_strategy.md`)
- Spins with lidar scan matching as truth, an open-loop duty sweep for top speed, and an optional straight.
- `--apply` writes the robot profile.
- Not yet run on the robot.

The original plan follows for reference.
**Goal:** one command, about 5-10 min, **no manual measurement**. Rerunnable per robot and per mass configuration. Output: `robot_<hostname>_<config>.yaml` for the filter and controller.

**What it measures:**
1. Still for 30 s: gyro bias and noise.
2. Speed steps (forward, backward, spin): per-wheel lag and delay, tracking error, left/right mismatch.
3. Top-speed bursts with the battery voltage logged: per-wheel v_max(V). Repeat across a discharge to fit v_max against V.
4. Braking ladder (1/2/3/4 m/s^2): slip from the accelerometer and gyro; distance from the lidar.
5. Spins CW/CCW at 3 rates against lidar rotation: wheelbase scale and per-direction gyro scale.
6. Straights towards a wall against lidar distance: wheel radius scale.

**Truth sources:**
- encoders for wheel motion;
- gyro and accelerometer for slip;
- **ICP on stationary scans** for absolute rotation and distance (no deskew needed when stopped).

**Space and environment:**
- Spins, step tests and top-speed tests can mostly run **as spins in place**: a clear circle about **0.8 m** across.
- Straights and braking need a **clear lane about 3 m x 1.5 m** (2 m run plus acceleration, braking, overshoot, and the veer if a wheel saturates).
- **Lidar needs static structure within about 0.5-5 m in several directions,** including something at the end of the lane. Not a featureless corridor.
- Nobody walking within about 2 m. A few distant moving people are tolerable (ICP outlier rejection).

## Ideas parked
- **Optical flow (PMW3901): dropped.** Near-field version wouldn't arrive in time; glossy terrazzo.
- **Compass: dropped** (`03_...`).

## Ideas to explore (not scheduled)
- **Offline racing line for Event 1** (Atman, 2026-12-13): the path is known, so optimise the line and speed profile offline, with a physics model whose parameters come from a short characterisation run just before the event.
  - **Assessment (2026-12-13):** 0.15 m/s average already earns full points, so a faster line only pays if there's a ranking or bonus for time (check the rules).
  - The speed-profile part (curvature and braking limits) comes with the regulated pure pursuit anyway.
  - This partly reverses the earlier "no motor-physics model" decision (`10_...`); a model only for the speed profile would be enough.
