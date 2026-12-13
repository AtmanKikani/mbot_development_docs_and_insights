# Data, tools, branches and firmware images

## Data (all outside git)
| Location | Contents |
|---|---|
| `~/mbot_firmware_ros/Checkpoint 1/` | CP1 benchmarks (1.1, 1.3, 1.4), submission |
| `~/mbot_ros_labs/Checkpoint 2/` | CP2 maps, MCL timing, live SLAM run (`live/cp1_maze_slam6/submission_bag`, 5.4 MB compact bag; the full 1.6 GB bag is only on Google Drive) |
| `~/mbot_ros_labs/Checkpoint 3/` | CP3 README (pure pursuit sim results) |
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

**`~/mbot_wheel_model/`:** wheel speed-loop simulator, `robot_step_test.py`, `compare_robot.py`, host test for `wheel_pid`.

## Git branches (verified 2026-12-13)
| Repo | Branch | Head | Contents |
|---|---|---|---|
| firmware | `atman` | `2d6a65b` | CP1 fixes, wheel_pid, `MOTOR_MODEL.md`. **1 commit ahead of `origin/atman` (`aa7a72e`); not pushed. Uncommitted: `/motor_pwm` publisher and a `MOTOR_MODEL.md` update** |
| firmware | `characterisation-testing` | `77b1baf` | magnetometer streams (`/imu_mag`, `/imu_rv`), `MOTOR_MODEL.md`. Local only |
| firmware | `main` / `fix/wheel-pid-saturation` | `aa7a72e` | `main` = `origin/main`; the fix branch is fully merged |
| labs | `atman` | `a58273d` | CP1 + CP2 code (pushed to `origin/atman`). **Uncommitted: CP3 pure pursuit** (`mbot_nav`) |
| labs | `characterisation-testing` | `b425a2c` | the four characterisation scripts. Local only |
| labs | `main` | `08f4759` | `origin/main` (CP1) |

## Firmware images (`~/fw_backup/`)
| Image | What |
|---|---|
| `mbot_classic_ros_pwm_20261213.uf2` | **atman + `/motor_pwm`, no magnetometer.** Recommended next flash |
| `mbot_classic_ros_pre_mag_build20261110.uf2` | atman as of CP1 (no magnetometer, no PWM topic). Known-good fallback |
| `mbot_classic_ros_mag_rv_20261213.uf2` | magnetometer plus `/imu_rv`. Recorded the 2026-12-13 data. **Currently flashed** |
| `mbot_classic_ros_mag_lean_20261213.uf2` | magnetometer without `/imu_rv` |
| `mbot_classic_ros_54d37fb.uf2` | original course release (old RCLib PID bug) |
| `mbot_classic_ros_debug_old_956807e.uf2` | old controller plus PID debug output |

Flash with: `sudo mbot-upload-firmware flash ~/fw_backup/<image>`.
