# Data, tools, branches and firmware images

## Data (all outside git)
Copy it from the Pi to use it elsewhere: `~/mbot_ros_labs/Competition`, `~/mbot_ros_labs/Checkpoint 2`, `~/mbot_wheel_model` (about 260 MB). The `slam_test` and `maze1` lidar bags are in the labs repo.

| Location | Contents |
|---|---|
| `~/mbot_firmware_ros/Checkpoint 1/` | CP1 benchmarks (1.1, 1.3, 1.4), submission |
| `~/mbot_ros_labs/Checkpoint 2/` | CP2 maps, MCL timing, live SLAM run (`live/cp1_maze_slam6/submission_bag`, 5.4 MB compact bag; the full 1.6 GB bag is only on Google Drive) |
| `~/mbot_ros_labs/Checkpoint 3/` | CP3 README (pure pursuit sim results) |
| `~/mbot_ros_labs/Competition/event1_path_announced_20261213.png` | Event 1 path from the class announcement (copy of the image Atman saved in `~/Downloads`) |
| `~/mbot_ros_labs/Competition/rpp_runs/` | Event 1 run logs, and bags `raceline_2` (11.01 s) and `raceline_3` (9.99 s) |
| `~/mbot_ros_labs/Competition/racelines/` | Event 1 racing lines (CSV, PNG) and `analyse_run.py` |
| `~/mbot_ros_labs/Competition/fw_checks/` | Output of `fw_drive_check.py` (one folder per run, CSV) |
| `~/mbot_ros_labs/Competition/imu_cal/` | 2026-12-13 IMU/odometry/drive characterisation sessions (131 MB with bags). Index and conclusions in its `README.md` |
| `~/mbot_wheel_model/results*/` | Wheel-PID bug investigation (Nov 2026) |

- `~/mbot_firmware_ros/Checkpoint 2` and `Checkpoint 3` are symlinks to the labs folders, excluded from git locally.
- **Bags are large** (a 9-min SLAM bag is 1.5 GB, mostly `Path` topics re-sending the whole path). Move or hard-link, never copy, never commit.

## Scripts
**Labs repo, `scripts/`, on `atman`:**
- `odom_calibration.py`: radius calibration (tape and poster).
- `square_benchmark.py`, `yaw_benchmark.py`: CP1 benchmarks.
- `bag_mapping.sh`, `bag_localization.sh`: offline replay on an isolated `ROS_DOMAIN_ID`, never plays `/cmd_vel`.
- `eval_localization.py`, `compare_maps.py`, `deskew_timing_sweep.py`.
- `live_run.sh`: live SLAM run plus bag.

**On `characterisation-testing` only** (`git checkout characterisation-testing` in `~/mbot_ros_labs/src`):
- `imu_calibration.py static|spin|straight`: guided recording with ground-truth prompts. Records every stream except lidar/camera, plus a bag.
- `analyze_imu.py`: rates, Allan deviation, scales, slip, filter numbers.
- `mag_live_check.py`: live compass check (rotate by hand).
- `fw_timing_check.py`: loop jitter and publish rates after flashing.

Usage is in that branch's `scripts/README.md`.

**Firmware repo `tools/characterisation/` (on `atman`, commit `9089377`; moved there so teammates who clone the firmware have them):**
- `robot_characterise.py`: automated per-robot characterisation, about 10 min. It writes `include/config/robots/<host>.h` with `--apply`; runs are saved in `~/mbot_characterisation/`.
- `scan_match.py`: point-to-line ICP on stationary scans (truth for characterisation; reusable for homing).
- `fw_drive_check.py`: non-interactive robot check of the 2026-12-13 firmware.
  - It does a still window, one ramped straight (default 0.8 m/s, 2 m), then another still window.
  - It prints the heading drift while still, the gyro bias, the desat factor k, the lateral error, the yaw rate, and the PWM.
  - `--dist 0` only listens and never moves the robot.

**Firmware host tests (`~/mbot_firmware_ros/tests/host/`, on firmware `atman`, committed in `876a12d`):**
- `build_host_test.sh`: `wheel_pid` and `wheel_desat` unit tests.
- `heading_filter_replay.py`: the firmware heading filter replayed against the `imu_cal` sessions.

**`~/mbot_wheel_model/`:** wheel speed-loop simulator, `robot_step_test.py`, `compare_robot.py`, host test for `wheel_pid`.

## Git branches (verified 2026-12-13)
| Repo | Branch | Head | Contents |
|---|---|---|---|
| firmware | `atman` | `9089377` | Adds, on top of `2d6a65b`: `e90fba8` `/motor_pwm`; `876a12d` heading filter and desat (the verified image); `9089377` per-robot profiles and the characterisation tools. **Pushed 2026-12-13** |
| firmware | `characterisation-testing` | `77b1baf` | magnetometer streams (`/imu_mag`, `/imu_rv`), `MOTOR_MODEL.md`. Pushed |
| firmware | `main` / `fix/wheel-pid-saturation` | `aa7a72e` | `main` = `origin/main`; the fix branch is fully merged |
| labs | `atman` | `edbfe08` (2026-12-15) | CP1 + CP2 + regulated pure pursuit (`mode:=precise|race`), `event1_publisher`, `controller_sim`, Event 1 racing line (`raceline_*`). **Pushed** |
| labs | `characterisation-testing` | `b425a2c` | the four characterisation scripts. Pushed |
| labs | `main` | `08f4759` | `origin/main` (CP1) |

## Firmware images (`~/fw_backup/`)
| Image | What |
|---|---|
| `mbot_classic_ros_hf_desat_20261213.uf2` | **atman + `/motor_pwm` (fixed) + heading filter on `/odom` + wheel desaturation, no magnetometer. Currently flashed** (since 2026-12-13, verified on the robot) |
| `mbot_classic_ros_pwm_20261213.uf2` | **Broken, don't flash:** `/motor_pwm` publisher init passed `&node` and would most likely halt at micro-ROS init |
| `mbot_classic_ros_pre_mag_build20261110.uf2` | atman as of CP1 (no magnetometer, no PWM topic). Known-good fallback |
| `mbot_classic_ros_mag_rv_20261213.uf2` | magnetometer plus `/imu_rv`. Recorded the 2026-12-13 data |
| `mbot_classic_ros_mag_lean_20261213.uf2` | magnetometer without `/imu_rv` |
| `mbot_classic_ros_54d37fb.uf2` | original course release (old RCLib PID bug) |
| `mbot_classic_ros_debug_old_956807e.uf2` | old controller plus PID debug output |

Flash with: `sudo mbot-upload-firmware flash ~/fw_backup/<image>`.

**2026-12-13 late:** both `characterisation-testing` branches (labs `b425a2c`, firmware `77b1baf`) pushed to origin as new branches. Firmware `fix/wheel-pid-saturation` is identical to `main` (`aa7a72e`); not pushed.
