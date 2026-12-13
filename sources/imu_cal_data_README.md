# IMU, odometry and drive characterisation data (2026-12-13)

Firmware for all sessions: `mbot_classic_ros_mag_rv_20261213.uf2` (magnetometer plus the BHI160 mag-fused rotation
vector on `/imu_rv`). Its source is on the `characterisation-testing` branch of `mbot_firmware_ros`. The scripts are
on the `characterisation-testing` branch of `mbot_ros_labs/src`.
Each session folder holds:
- one CSV per stream for each trial;
- `trials.csv` (ground truth);
- `meta.json`, which records any unit corrections;
- `notes.txt` (operator notes);
- a ros2 `bag/` of every topic except the lidar and camera.

| Folder | What | Battery |
|---|---|---|
| `20261213_163906_static_all` | 5 min still: gyro/accel noise, Allan deviation, bias | 10.4 V |
| `20261213_165100_spin_all` | 6 spins on the yaw poster: 0.5/1.5/3 rad/s, 3 turns, CW and CCW | 10.07 V |
| `20261213_170908_straight_all` | 1 straight, 2 m forward at 0.3 m/s. The backward run was deleted (inconsistent truth) | 9.95 V |
| `20261213_175431_brake_0.6ms_3ms2` | 2 m forward at 0.6 m/s, braking at 3 m/s^2, untouched stop | 9.76 V |
| `saturation_0.8ms_no_truth/` | 2 runs at 0.8 m/s, CSV only: the wheel saturation record. No ground truth, picked up by hand | 9.8 V |
| `analysis/` | `summary.txt` and plots from `analyze_imu.py` on the four valid sessions | |

Regenerate the analysis:
```bash
python3 ~/mbot_ros_labs/src/scripts/analyze_imu.py 20261213_163906_static_all 20261213_165100_spin_all \
    20261213_170908_straight_all 20261213_175431_brake_0.6ms_3ms2 --out analysis
```

## Conclusions

1. **Compass: dropped.**
   - The BHI160 mag status fell to 0 during the spins, so its mag-fused output equalled the gyro-only output.
   - Our own calibrated compass: 2-6 deg RMS error and up to 18 deg while turning; 70 deg RMS with another MBot nearby.
   - The field here is about 158 uT, roughly 3x Earth's, so the room dominates.
2. **Gyro, z axis:**
   - white noise 0.9 deg/rt-h (negligible);
   - **bias wanders -0.1 to -0.6 mrad/s between trials**, so it needs continuous estimation, including at every stop;
   - scale under-reads: -0.42% CCW, -0.20% CW, the same pattern as Checkpoint 1;
   - integrating in the firmware is better (0.31 deg/turn) than on the Pi (0.50).
   - The BHI160 game rotation vector under-reads rotation by 2%: don't use it.
3. **Wheels:**
   - spins up to 3 rad/s: no slip, 0.00% systematic error, 0.55 deg/turn random;
   - forward distance under-reads **0.69 +- 0.02%** (2 runs; the deleted backward run over-read 0.35 cm, about +0.17%);
   - no slip braking at 3 m/s^2 from 0.6 m/s.
4. **Drive:**
   - the wheels saturate at about 0.62-0.65 m/s at 9.8 V, the right wheel weaker, so the robot veers right at about 11 deg/s;
   - hard stops overshoot by 5-7 cm from latency;
   - full details in `~/mbot_firmware_ros/MOTOR_MODEL.md`.
5. **Recommended fusion:** a two-state Kalman filter (heading plus gyro bias) in the firmware.
   - Predict with the gyro; update with the wheel yaw rate.
   - Zero-velocity bias update whenever the wheels stop.
   - Position from wheel distance.
   - Start-pose scan matching for the final 3 cm.
