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
