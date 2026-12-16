# Decision log

Newest last. Each entry: date, decision, why, evidence.

| Date | Decision | Why / evidence |
|---|---|---|
| 2026-11-06..10 | Replace the RCLib wheel PID with `wheel_pid` (commits `acadb9b`-`692266a`, in `atman` by 2026-11-17) | Saturation bug measured on hardware (`sources/wheel_pid_*`) |
| 2026-11-10 | Integrate odometry with the measured dt; calibrate the radii | Odometry under-counted 6%; 1 m square x4 now within about 5 cm / 7 deg |
| 2026-11-10 | Keep wheel odometry on `/odom` (not gyrodom) | Won the CP1 benchmark; gyrodom lacked scale and bias correction |
| 2026-11-20 | Lidar: rays reversed, scan centred on stamp | Deskew timing sweep (CP2) |
| 2026-11-20 | CP2+ data goes in `~/mbot_ros_labs/Checkpoint N/`, outside git | Code lives in the labs repo; bags are large |
| 2026-12-03 | Pure pursuit as the CP3 controller, RTR stays the default | Sim: 2.4x faster on the CP1 maze |
| 2026-12-12 | Atman owns everything but the forklift motor/servo code | Team split |
| 2026-12-12 | Odometry plan: start-pose scan matching plus IMU fusion | 3 cm tolerance is beyond dead reckoning |
| 2026-12-12 | Optical flow (PMW3901) dropped | Wouldn't arrive in time; glossy terrazzo; mounting issues |
| 2026-12-13 | **Compass dropped** | Status reset to 0; 2-6 deg RMS, 70 deg RMS near another MBot; field 3x Earth's |
| 2026-12-13 | **Two-state Kalman filter (heading plus gyro bias) in firmware, with a zero-velocity update** | Bias wanders between trials; firmware integration beats the Pi (0.31 vs 0.50 deg/turn) |
| 2026-12-13 | Per-direction gyro scale | CCW -0.42% / CW -0.20%, same pattern as CP1 |
| 2026-12-13 | Competition firmware without the magnetometer | Extra loop jitter (24% vs 8.5%), lower publish rate, no benefit |
| 2026-12-13 | Braking up to 3 m/s^2 from 0.6 m/s allowed | No slip measured; nub prevents tipping |
| 2026-12-13 | **Wheel-target desaturation in firmware; keep commands under about 0.55 m/s until then** | 0.8 m/s command saturated both wheels; the weaker right wheel made it veer about 11 deg/s |
| 2026-12-13 | **Regulated pure pursuit** (not NMPC) for the speed run and navigation | Quicker to build and tune; the measured per-wheel limits feed it |
| 2026-12-13 | Characterise closed-loop drive behaviour with an automated script, lidar ICP as truth; no motor-physics model | Voltage, mass and robot change the physics; the wheel PID hides most nonlinearity |
| 2026-12-13 | Add `/motor_pwm` (every 2nd tick, compile flag) | See saturation directly; costs about 0.5 messages per tick |
| 2026-12-13 | Test tooling and test firmware go on `characterisation-testing` in both repos | Keep `atman` clean for competition code |
| 2026-12-13 | Homing and calibration scan matching on **stationary** scans | Avoids the deskew problem at a 10 Hz lidar scan rate |
| 2026-12-13 | Project memory in `~/development_docs_and_insights` (own git repo, private GitHub), loaded first every session | Chat context is lost between sessions; one entry point, one owner per fact, and an update rule. `sources/` holds copies (not symlinks), so the repo stands alone off the Pi |
| 2026-12-13 | **Heading filter without the wheel yaw-rate update** (gyro plus per-direction scale; bias from zero-velocity updates at stops; heading held while still) | Wheels noisier than the gyro on spins and straights, and their systematic yaw error exceeds the gyro bias. Replay: spins -0.02 +- 0.05 deg/turn, static drift 0 (`03_...`) |
| 2026-12-13 | Gyro scales from the firmware-integrated gyro: CCW 1.00409, CW 1.00259 (replaced 1.00425 / 1.00201) | The filter runs on firmware-rate data; refit through the filter: 1.00410 / 1.00268 |
| 2026-12-13 | `/odom` heading = filter output (compile flag `MBOT_ODOM_FUSED_HEADING`); `/gyrodom` stays the raw gyro integral | One switch to fall back; the raw baseline stays visible |
| 2026-12-13 | Desaturation scales both wheel targets using a measured top-speed model and the live (loaded) battery voltage, with a 0.95 margin; no feedback governor | Predictable and host-testable. It doesn't cost top speed: on a straight the weaker wheel caps it anyway |
| 2026-12-13 | **Two driving modes on one regulated pure pursuit:** precise (SLAM, exploration, accuracy) and race (speed run at the envelope) | Slow, predictable motion suits odometry and SLAM; the speed run needs a speed profile, not a different controller |
| 2026-12-13 | **Characterisation cut to the minimum; ICP no longer needed for it.** High-speed characterisation uses encoders, `/motor_pwm`, battery and gyro, non-interactively | Event 1 needs only 0.15 m/s average (7.32 m in 50 s); most points depend on SLAM, exploration and localisation; Atman wants no manual measurement or prompts |
| 2026-12-13 | Diagnostics go in spare fields (`/motor_vel` `velocity[2]` = desat k, `/gyrodom` `twist.linear.z` = bias), not new topics | Every new topic lowers all other rates |
| 2026-12-13 | Heading filter and desaturation firmware **passed the robot checks** (still: 0.000 deg/60 s; 0.8 m/s straight: equal wheels, -0.66 deg over 2 m); ready to commit | `fw_checks/20261213_195820`, `_200124`, `_200324`; `MOTOR_MODEL.md` |
| 2026-12-13 | **Per-robot firmware profiles** (`include/config/robots/<hostname>.h`, picked by CMake) and **an automated characterisation** (`robot_characterise.py`): lidar scan matching as truth, no tape, no prompts | Teammates and other robots clone the repo; Atman wants this step to be fast. Each Pi builds its own firmware, so profiles sit side by side |
| 2026-12-13 | Characterisation tools live in the **firmware repo on `atman`** (`tools/characterisation/`), not on the labs `characterisation-testing` branch | They're now part of setting up any robot, not experiments; their output is firmware constants |
| 2026-12-13 | Top speed measured with an open-loop duty sweep **while spinning in place** | Needs about 1 m of space instead of a 3 m lane; gives all four wheel directions; loading differs slightly from straight driving (covered by the margin) |
| 2026-12-13 | Regulated pure pursuit: **one controller, `mode:=precise|race`**; the mode sets the defaults, and parameters override one value at a time | One code path to test; launch files (RTR) untouched. Race limits at 0.92 x measured top speed because the 0.95 firmware margin was thin in the drive check |
| 2026-12-13 | Controller wheel limits **scale down with battery voltage** (same model as the firmware, capped at 1) | Simulated 8 V: desat active 14 s, reduced to 0.1 s with this. Never scaling up keeps race speeds within what was measured |
| 2026-12-13 | Simulator wheel lag **tau = 0.1 s**, from the drive check fit (0.07 s), not the 0.2 s PWM filter constant | Evidence over guessing; the stop errors depend on it |
| 2026-12-13 | Teammate **kaipowei** invited to this docs repo with **write** access (read-only isn't possible on a personal account's private repo) | So his agent can read the controller docs for Event 3. The handoff note tells his agent not to edit or push here. Check for unexpected pushes with `git fetch` and `git log HEAD..origin/main` |
| 2026-12-15 | Event 1: **planned racing line + dedicated tracker** (`controller:=raceline`) instead of pushing pure pursuit harder | 10 s over 7.32 m needs 0.73 m/s average including corners, above what the motors give; the line is 5.45 m. Pure pursuit's corner cutting rules out tight clearances |
| 2026-12-15 | Target **5 cm planned clearance**, not 1-2 cm | 3 cm saves 0.26 s but raises simulated cone hits from 0.5% to 18% |
| 2026-12-15 | Physics, delays and characterisation results live in **`12_sim_learnings.md`**; the start page no longer points to `09_handoff.md` and carries the state and next steps itself | Atman's request. One place for the numbers a simulator or controller needs |
| 2026-12-16 | **Full simulator in its own repo, `mbot_sim` (MuJoCo 4.1 + ROS 2 Jazzy in a local conda env, laptop)**, not Isaac or Gazebo | Accurate contacts for forks and crates, fast on a CPU, camera on the RTX 4060. The robot's own firmware C code runs inside it, so wheel control and heading filter are the real ones |
| 2026-12-16 | Simulator middleware: CycloneDDS without the camera, Fast DDS with it | 30 races each: Fast DDS froze `/odom` for 0.3 s in 18, Cyclone in 0. But Cyclone loses the 0.9 MB images. Cause of the Fast DDS freeze not found |
| 2026-12-16 | **Code is edited only on the Pi**, copied to the PC with `rsync`, then built and tested there by the PC's own Claude session | Atman's workflow: one place for edits. Commands in `00_START_HERE.md` |
| 2026-12-16 | **`mbot_sim` pushed to its own private GitHub repo** (`AtmanKikani/mbot_sim`, `512e059`) | Atman asked for everything relevant to be pushed; until then the PC had the only copy |
| 2026-12-16 | **Random Event 2 mazes are tunable, loops rare by default, half the AprilTags stand on the floor** (`mbot_sim/config/mazes.yaml`) | Atman: loops are unrealistic in the competition, and tags need not be on walls. The half, and the 15 cm board the lidar can't see, are assumptions |
| 2026-12-16 | **Finding, no decision yet:** the particle-filter pose step limits SLAM; scan matching is proposed instead. The 2026-11-20 entry on scan timing holds only at 10 Hz (26 ms later on our lidar) | Same recordings, both methods: `13_event2_review.md`. Atman decides |
| 2026-12-16 | **Event 2: go ahead with the revised plan. Map (Level 1), then straight to Level 3, all within 10 min. Any wall contact is a failure** | Atman's answers, `13_event2_review.md` section 6 |
| 2026-12-16 | **SLAM by scan matching is in `slam_node`;** the Checkpoint 2 particle filter is kept as `slam_node_pf`. Navigation, safety layer, explorer and mission built the same day by parallel agents on fixed interfaces (`mbot_nav/EVENT2_INTERFACES.md`) | 6 of 6 complete simulated events; robot runs still to come |
| 2026-12-16 | Event 1: run `comp.sh race` (gap5 line) on a full battery first, then `racelines/event1_full_gap5_end8.csv` (stops 8 cm from Start). Speed settings stay | Atman: top times are now ranked for a bonus, target under 9.6 s. Motors are the limit, so settings gain 0.04 s at most. Simulated at 11.1 V idle: 9.60 s and 9.46 s, about 1% cone hits each; 9.86 V idle gives 10.8 s. New line **not yet run on the robot** |
| 2026-12-16 | Event 1 speed runs on the robot, by odometry: gap5 line 9.2 s but **bumped 2 cones**; old 8 cm line 9.9 s, clean; old 5 cm line (`old_10cm_cones/event1_5cm.csv`, real gap 6.5 cm) 9.4 s, cones not reported | 11.4-11.1 V idle. Started with `ros2 launch mbot_nav event1.launch.py mode:=race`, which needs no lidar or gamepad |
| 2026-12-16 | Event 1 accuracy map: `clean_map` drawing and 1.5 cm cells, only in `event1.launch.py`. A wall needs several agreeing scans, and only space reachable from the robot is drawn | First real run (acc1): 45.3 s, end 0.2 cm / -1.2 deg by SLAM, but ghost walls: one stray hit painted a wall. Replay of acc1 is clean, same poses; 1 cm cells leaked. Default drawing (Event 2) is byte-identical on that replay. Not yet driven, not committed |
| 2026-12-16 | Event 1 accuracy repeated with the clean map (acc2): 45.2 s, end 0.3 cm / -1.1 deg by SLAM; Atman: map looks good | First robot run of `clean_map` |
| 2026-12-16 | **Event 2 competition run (comp2): Level 3 complete in 139.4 s**, 4 of 4 tags in ID order, 0 failed goals, end 0.4 cm / 1.4 deg by SLAM | Ran at 10.5 V from the keyboard, without a gamepad. First robot run of the two changes made after run_3 (looser final heading, camera check on arrival) |
| 2026-12-16 | Live map for judges: `scripts/live_map.py`, a web page on port 8080, instead of Foxglove | The Foxglove UI took too long to set up during the event. Only listens, so it can stay on for every run |
