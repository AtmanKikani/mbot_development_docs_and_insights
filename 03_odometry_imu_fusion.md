# Odometry, IMU and the fusion design

## Wheel odometry (Checkpoint 1, `sources/cp1_odometry_and_rtr_README.md`)
- **Loop-timing fix:** integrate with the measured dt. Before, odometry under-counted motion by 6%.
- **Radius calibration** with `scripts/odom_calibration.py` (2 m straight plus spins on the poster): wheel radius 0.04183 -> 0.04172 m, base radius 0.085 -> 0.08695 m.
- **Result:** a 1 m square driven 4 times ends about 4-5 cm and +7 deg from the start (the controller drives on odometry, so odometry itself reads near 0).
- **Gyrodometry** (`/gyrodom`: wheel distance plus gyro heading) lost the CP1 benchmark. That was only because it had no gyro scale or bias correction (CCW -0.35%, CW -0.10%, drifting bias).

## IMU characterisation, 2026-12-13
Data: `~/mbot_ros_labs/Competition/imu_cal/` (`sources/imu_cal_data_README.md`). Firmware: the magnetometer build. Scripts are on `characterisation-testing`.

| Quantity | Value | Meaning |
|---|---|---|
| Gyro z white noise (ARW) | 2.6e-4 rad/s/rt-Hz (0.9 deg/rt-h) | 0.36 deg of random heading wander in 10 min: negligible |
| Gyro z bias, static 5 min | -0.21 mrad/s (-0.7 deg/min if uncorrected) | |
| **Gyro z bias between trials** | **-0.11 to -0.59 mrad/s** | **wanders**: estimate it continuously |
| Bias instability (Allan minimum) | < 4.3e-5 rad/s (still falling at 100 s) | |
| **Gyro scale** | **CCW 1.00425, CW 1.00201** (under-reads) | same pattern as CP1: calibrate per direction |
| Gyro heading per turn, after scale | 0.31 deg/turn integrated in firmware (`/gyrodom`); 0.50 on the Pi from `/imu` | the Pi gets only about half the samples: **fuse in firmware** |
| BHI160 game rotation vector | under-reads rotation by 2% (7 deg/turn) | don't use its orientation for heading |
| Accelerometer noise | std 0.09-0.15 m/s^2 horizontal (static); a 1 deg pitch puts 0.17 m/s^2 of gravity on it | useless for position, OK for detecting slip and impacts |
| Lever arm (from centripetal accel in spins) | about 9 cm and 2 cm from the axle along the two board axes (size only, direction not verified) | correct for it if the accelerometer is used while turning |

**Wheel odometry in the same session:**
- **Spins at 0.5/1.5/3 rad/s:** 0.00% systematic error and 0.55 deg/turn random. **No slip up to 3 rad/s.**
- **Straights (2 m forward, 2 runs):** distance under-reads **0.69 ± 0.02%** (a deleted backward run over-read 0.35 cm, about +0.17%; check both directions before correcting).
  - Heading within about 0.7-1 deg over 2 m.
  - Gyro and wheels were comparable on straights, but the ground truth was ±0.8 deg (tape possibly not straight).
- **Braking at 3 m/s^2 from 0.6 m/s:** no measurable slip (the distance error was the same as a gentle run).
- Small left/right speed mismatch: the robot curves right 1.4 deg/m at low speed, and drifts 5-9 mm per 3 spin turns. **Odometry sees both.**

## Compass: dropped (2026-12-13)
- **The BHI160's mag calibration status was 2 at the end of the static run but 0 throughout the spin session.** The robot had been moved to the poster, and another MBot was placed nearby. Its mag-fused output then equalled the gyro-only output.
- **Our own hard/soft-iron-calibrated compass against the gyro:**
  - 2 deg RMS at 0.5 rad/s, 6 deg RMS (18 deg peak) at 3 rad/s;
  - **70 deg RMS when another MBot was placed nearby**;
  - the local field is about 158 uT (3x Earth's) near steel cabinets.
- Indoors with other robots around, a compass adds error instead of removing it.

## Fusion design (decided 2026-12-13, not implemented yet)
**Two-state Kalman filter in the firmware, at 100 Hz.**
- **State:** heading theta and gyro bias b.
- **Predict:** theta += (gz - b) * s_dir * dt, with s_dir the per-direction gyro scale.
- **Update:** with the wheel yaw rate (or its increment). A slow, steady disagreement is blamed on the bias; a sudden one means slip, so trust the gyro.
- **Zero-velocity update:** when both wheel speeds are 0, gz itself measures b. This is the strongest bias correction, and the robot stops often.
- **Position:** wheel distance along the fused heading. Distance scale per robot from calibration.

**Starting noise values (tune later):**
- Q_theta = ARW^2 = 6.7e-8 rad^2/s;
- Q_b about (4e-5 rad/s)^2 per 100 s;
- wheel yaw noise 1.5e-3 rad per rad turned plus about 0.5 deg/m driven.
- **Expected weighting:** about 75% gyro while turning, about 50/50 on straights.

**Not worth it:** full INS with the accelerometer (double-integrated noise and tilt give metres of error within seconds), the compass, or a larger state.

**Limits:** dead reckoning won't give 3 cm. Even 0.5 deg of heading error is 2.6 cm over 3 m. **Final position accuracy comes from scan matching to the start pose** (`04_...`). The filter's job is to bring the robot back within about 10-20 cm and a few degrees so the match locks on.
