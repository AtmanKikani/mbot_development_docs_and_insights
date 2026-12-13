# Final competition plan

Course docs: https://rob550-docs.github.io/docs/botlab/ (source of truth for rules).

## Events and full-points tolerances (as read on 2026-12-12)
- **Event 1:**
  - accuracy run: end within **3 cm (x and y) and 15 deg**;
  - speed run: **CCW rectangular loop** (confirmed by Atman), ≤ 50 s for 100 points, end within 20 cm and 45 deg.
- **Event 2 (factory patrol), level 1:** return to start within 3 cm / 15 deg.
- **Event 3 (warehouse/forklift):** docking using relative positioning on AprilTags (tags must come within 50 cm of the camera).
- **Allowed:** extra sensors and electronics (confirmed with the GSI).

## Ownership
- **Atman (with Claude):** everything except the forklift motor/servo code, which the teammate writes. That includes docking, navigation, odometry and homing.

## Critical path (2026-12-13)
1. **Firmware:**
   - `/motor_pwm` (done, uncommitted);
   - wheel desaturation;
   - two-state heading/bias Kalman filter with zero-velocity update;
   - per-direction gyro scale;
   - (later) message bundling.
2. **ICP scan matching module,** validated against the 2026-12-13 poster/tape data. It serves both homing and characterisation.
3. **Self-characterisation script** (below). Run it on each robot, then again after mounting the forklift.
4. **Regulated pure pursuit** on the measured limits; test on the robot (the CP3 pure pursuit hasn't run on hardware yet).
5. **Checkpoint 3 remainder:** obstacle distance grid, A*, Theta*, frontier explorer.
6. **Camera calibration, AprilTags, docking.**
7. **Start-pose homing** integrated into the event runs.

## Self-characterisation script (planned, not written)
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
