# Firmware (`~/mbot_firmware_ros`)

## Structure
- `src/mbot_classic_ros.c` holds the 100 Hz control loop (`mbot_loop`, a hardware timer) and the publish timer (`mbot_publish_state`, nominally 120 Hz).
- `src/mbot_odometry.c` does odometry and gyrodometry. `src/mbot_ros_comms.c/.h` holds publishers, subscribers and messages.
- `src/mbot_controller.c` and `src/wheel_pid.c` are the wheel speed controllers. `mbot/src/imu/imu.c` drives the BHI160.
- Robot-specific radii: `include/config/mbot_classic_config.h`.
- Calibration (feedforward slope/intercept per wheel and direction) and PID gains live in **FRAM** on the board, set by the calibration program and `ros2 param set`.
- Live gains (2026-12-12): kp 0.6, ki 0, kd 0.01, tf 0.1, `control_mode` 2 (FF + PID).
- Command to wheel: see `sources/firmware_MOTOR_MODEL.md`.
  - The chain is FF + PID, then a **0.20 s PWM low-pass**, then duty.
  - 1 s command timeout gives PWM 0.

## Topics (atman)
- **Published:**
  - `/imu` and `/motor_vel` every publish tick;
  - `/encoders` and `/tf` every 2nd tick;
  - `/odom` and `/gyrodom` every 4th tick;
  - `/battery_adc` every 25th tick;
  - **new, uncommitted:** `/motor_pwm` every 2nd tick (`mbot_interfaces/MotorPWM`, applied duty after the low-pass, raw driver sign, behind `MBOT_PUBLISH_MOTOR_PWM`).
- **Subscribed:** `/cmd_vel`, `/motor_vel_cmd`, `/motor_pwm_cmd`.
- **Services:** `/reset_odometry`, `/lidar_power`.
- **Publisher limit:** `RMW_UXRCE_MAX_PUBLISHERS` 10. With `/motor_pwm`, 8 are used.

## Bandwidth ceiling (important, not fixed yet)
- **micro-ROS over USB carries about 260-300 messages/s, whatever the message size.**
  - So the "120 Hz" publish timer really runs at about 70-75 Hz, and `/odom` gets about 17-19 Hz (nominal 25).
  - Each extra topic slows all the others: `/motor_pwm` adds about 0.5 messages per tick.
- **History:**
  - November `54d37fb`: 96-98 Hz.
  - The CP1 firmware: about 75 Hz. Adding `/gyrodom` is the likely cause; not isolated.
  - The magnetometer streams: about 70 Hz.
- **Planned fix:** bundle several values into fewer messages.

## Timing
- The control loop uses the **measured** dt (`encoder_delta_t`) since the CP1 fix. Before that, the timer had a positive delay (period 10.6 ms) and odometry under-counted by 6%.
- **Jitter:** the IMU FIFO is read inside a GPIO interrupt, which delays the loop timer. Share of loop ticks more than 200 us off nominal:
  - 8.5% without the magnetometer;
  - 15-24% with it.
- Check any new build with `fw_timing_check.py` (on `characterisation-testing`).

## Wheel PID history (`sources/wheel_pid_*`)
- **RCLib PID saturation bug (2026-11):** `rc_filter_march` stored the clamped output in its history. With ki > 0 that caused:
  - a slow climb to target;
  - a reverse kick at the start of a step with PI + D;
  - wheels that kept turning on a zero command until the 1 s timeout, then restarted at about 1.3 rad/s on the next zero command.
- **Measured directly** with a debug build that published the PID output. **Replaced by `wheel_pid`:**
  - standard form, clamp applied only to the output;
  - conditional-integration anti-windup;
  - reset on stale commands and on mode entry.
- **Unresolved:** the fixed debug build went silent once, possibly twice (needed a Pico reset); the cause is unknown. No hang has been seen since (for example a 9-minute SLAM run on 2026-11-20). Watch for it.
- Wheel-loop simulator and step-test tools: `~/mbot_wheel_model/`.

## Magnetometer build (branch `characterisation-testing`, commit `77b1baf`)
- Adds `/imu_mag` (25 Hz, tesla, `covariance[0]` = calibration status 0-3).
- With `MBOT_PUBLISH_IMU_RV 1` it also adds `/imu_rv` (BHI160 mag-fused rotation vector).
- **Dropped for the competition** (compass unusable indoors, extra jitter). Kept for reference.

## Building and flashing
```bash
cd ~/mbot_firmware_ros/build && cmake .. && make          # builds mbot_classic_ros.uf2
sudo mbot-upload-firmware flash <image.uf2>               # Atman runs this
```
- Images are kept in `~/fw_backup/` (list in `07_data_tools_branches.md`).
- After flashing, check `ros2 topic echo --once /encoders`: `delta_time` should be about 10000.

## Open firmware work (priority order)
1. **Wheel-target desaturation:** if either wheel needs |pwm| > 1, scale both targets by the same factor, keeping curvature.
2. **Two-state Kalman filter:** heading plus gyro bias, with a zero-velocity update; publish the fused heading on `/odom`. Design in `03_...`.
3. **Per-direction gyro scale** (CCW 1.00425, CW 1.00201, to be re-measured per robot).
4. **Bundle messages** to lift the publish-rate ceiling.
5. **Optional:** gyro range 500 deg/s so a bump can't clip it.
