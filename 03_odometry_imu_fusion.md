# Odometry, IMU and the fusion design

Short version with the latest numbers: `12_sim_learnings.md`, section 6.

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

## Fusion design (implemented 2026-12-13 in `src/heading_filter.c`; replayed, then verified on the robot the same day)
**Two-state Kalman filter in the firmware, at 100 Hz: heading theta and gyro bias b.**
- **While moving:** theta += s_dir * (gz - b) * dt.
  - s_dir is the per-direction scale from the **firmware-integrated** gyro (`/gyrodom` spins): **CCW 1.00409, CW 1.00259**.
  - The 1.00425 / 1.00201 quoted above came from the Pi-side `/imu`, which got only about half the samples.
- **At a stop** (both encoders 0 ticks for 0.25 s and |gz - b| < 0.02 rad/s):
  - zero-velocity update: gz measures b (Kalman update, R = ARW^2/dt);
  - the heading is held;
  - the heading-bias covariance also corrects the heading for the bias error accumulated while driving.
- **Noise values:**
  - ARW 2.59e-4 rad/sqrt(s);
  - bias random walk 3.9e-5 rad/s/sqrt(s), i.e. 0.3 mrad/s per minute. That's faster than the Allan bias instability, because the bias moved -0.11 to -0.59 mrad/s between trials. The bias estimate then averages over about 7 s of stillness.
  - Scale residual 4.7e-6 rad^2 per rad turned (variance only).
- **Position:** wheel distance along the mid-step filtered heading.
- **The wheel yaw-rate update was dropped** (the 2026-12-12 plan had it).
  - The wheels are noisier than the gyro on spins (0.55 vs 0.31 deg/turn) and on straights (0.58 vs 0.014 deg/m).
  - Their systematic yaw error while curving (about 0.4 deg/m, i.e. about 2 mrad/s at 0.3 m/s) is larger than the gyro bias itself, so the update would pull the bias the wrong way.
  - Estimated information: 10 s of driving pins the bias only to about 1.7 mrad/s, against about 0.15 mrad/s from a 2 s stop.
  - The earlier "about 50/50 on straights" expectation didn't survive the numbers.

**Replay against the 2026-12-13 recordings** (`~/mbot_firmware_ros/tests/host/heading_filter_replay.py`, the same C code; results in `tests/host/README.md`):

| Test | Raw gyro | Wheel odometry | Filter |
|---|---|---|---|
| 6 spins, error per turn (deg) | -1.27 +- 0.51 | 0.00 +- 0.55 | **-0.02 +- 0.05** (leave-one-out 0.07, max 0.11) |
| Straight 0.3 m/s, heading error (deg) | -0.29 | +0.63 | **-0.05** |
| Straight 0.6 m/s with a 3 m/s^2 stop | -0.86 | -1.03 | **-0.67** |
| Static 300 s, heading drift (deg) | -3.90 | 0 | **0.000** |

- The spin errors are within the poster reading accuracy, so the real limit is unknown below about 0.3 deg/turn.
- Straight truth is +-0.8 deg.
- A single shared scale leaves +-0.25 deg/turn of opposite CCW/CW errors, so keep the per-direction scale.

**Not worth it:** full INS with the accelerometer (double-integrated noise and tilt give metres of error within seconds), the compass, or a larger state.

**Limits:** dead reckoning won't give 3 cm. Even 0.5 deg of heading error is 2.6 cm over 3 m. **Final position accuracy comes from scan matching to the start pose** (`04_...`). The filter's job is to bring the robot back within about 10-20 cm and a few degrees so the match locks on.

**On the robot, 2026-12-13 19:58** (`fw_drive_check.py --dist 0 --still 60`):
- `/odom` heading held to 0.006 deg and 0.000 deg over two 60 s still windows; the raw gyro drifted -0.95 deg/min.
- The bias estimate matched the raw mean rate within about 0.03 mrad/s.
- **At the start the bias estimate was -1.13 mrad/s.** It settled to -0.26 in about 15 s.
  - Cause unverified: gyro warm-up after boot, or slow handling. Rotation slower than 0.02 rad/s with the wheels still is treated as "stopped" and absorbed into the bias.
  - **Let the robot sit still for 15-20 s after power-up or handling before a run.**
