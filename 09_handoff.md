# Handoff: 2026-12-13 (end of the IMU and drive characterisation session)

Read `00_START_HERE.md` first; this note says where things stand and what comes next.
Replace this note at the end of each session; git history keeps the old ones.

## What this session (2026-12-12 to 12-13) did
1. **Audit for the final competition:** state of hardware, firmware, SLAM and controllers (summarised in `00`-`06`).
2. **IMU and odometry characterisation on the robot:** static 5 min, 6 poster spins, straights, a 3 m/s^2 brake test.
   - Results are in `03_odometry_imu_fusion.md`; data and conclusions in `~/mbot_ros_labs/Competition/imu_cal/`.
3. **Decisions** (all in `10_decision_log.md`):
   - compass dropped;
   - two-state Kalman filter (heading plus gyro bias, zero-velocity update) in the firmware;
   - per-direction gyro scale;
   - wheel-target desaturation;
   - regulated pure pursuit;
   - an automated self-characterisation script with lidar ICP as ground truth;
   - stationary-scan matching for homing.
4. **Found wheel saturation:** at 9.8 V the wheels top out at L 0.65 / R 0.62 m/s, and above that the robot veers right at about 11 deg/s. Documented in `~/mbot_firmware_ros/MOTOR_MODEL.md`.
5. **Added the `/motor_pwm` publisher** to the firmware (uncommitted; built; **not yet flashed**).
6. **Housekeeping:**
   - deleted invalid runs and fixed unit-entry mistakes in the saved data;
   - moved test scripts and the magnetometer firmware to `characterisation-testing` branches;
   - created this docs repo (private on GitHub) and verified it against code, git and the session record.

## State right now (verified 2026-12-13 evening)
| Item | State |
|---|---|
| **Flashed firmware** | `mbot_classic_ros_mag_rv_20261213.uf2` (magnetometer test build: `/imu_mag` and `/imu_rv` live, no `/motor_pwm`) |
| **Battery** | about 9.75 V at the last test: charge before the next driving session |
| Firmware repo `atman` | `2d6a65b`, **1 commit ahead of origin, not pushed**. **Uncommitted:** `/motor_pwm` publisher (4 files in `src/`) and a `MOTOR_MODEL.md` update |
| Labs repo `atman` | `a58273d` = origin. **Uncommitted:** CP3 pure pursuit (`mbot_nav`: README, `controller_node.cpp`, `pure_pursuit_controller.{hpp,cpp}`), not yet run on the robot |
| `characterisation-testing` branches | firmware `77b1baf`, labs `b425a2c`: **local only, not pushed** |
| Docs repo | `main` = `origin/main` (private GitHub) |
| Robot hardware | anti-tip nub on; forklift prints **not mounted** |
| Disk | 7.3 GB free |
| `gh` | logged in as AtmanKikani, token stored in plain text; git uses it (`gh auth setup-git`) |

## Atman's next physical steps
1. Charge the battery.
2. Flash the firmware with `/motor_pwm`, without the magnetometer:
   ```bash
   sudo mbot-upload-firmware flash ~/fw_backup/mbot_classic_ros_pwm_20261213.uf2
   ```
   Check: `ros2 topic hz /motor_pwm` (about 35 Hz) and `ros2 topic echo --once /encoders` (`delta_time` about 10000).
   For loop jitter and publish rates, run `fw_timing_check.py` (on the labs `characterisation-testing` branch).
3. Find a test space for the self-characterisation run:
   - an 0.8 m circle for the spins;
   - a 3 m x 1.5 m lane;
   - static structure within 0.5-5 m in several directions;
   - no featureless corridor.

## Next development work (in order)
1. After the PWM firmware checks out on the robot, commit `/motor_pwm` on firmware `atman` (ask first).
2. **Firmware:**
   - wheel-target desaturation (scale both wheels together);
   - two-state heading/bias Kalman filter with zero-velocity update;
   - per-direction gyro scale;
   - fused heading on `/odom`.
   - Design and starting noise values: `03_...`. Check it offline first by replaying the 2026-12-13 sessions.
3. **ICP scan-matching module** (stationary scans). Validate it against the 2026-12-13 poster and tape numbers. It serves both homing and characterisation.
4. **Self-characterisation script** (spec in `06_competition_plan.md`), on `characterisation-testing`. Run it per robot, and again after the forklift is mounted.
5. **Regulated pure pursuit** using the measured per-wheel limits. Note the CCW track has the weaker right wheel on the outside. Then the first robot test of pure pursuit.
6. Checkpoint 3 remainder (obstacle distance grid, A*, Theta*, frontier explorer); camera calibration, AprilTags, docking; homing integrated into the events.

## Open questions for Atman
- **Deskew:** what exactly was "sampling more instead of interpolating poses" (`04_...`)? It isn't in the code or the CP2 record.
- Keep the two 0.8 m/s saturation runs (CSV only, `imu_cal/saturation_0.8ms_no_truth/`) or delete them?
- Push firmware `atman` (`2d6a65b`) and the `characterisation-testing` branches to GitHub?
- `gh auth logout` after pushing if teammates use this robot's account?
- Competition details not yet read from the rules: rectangle track dimensions, timing start/stop, homing allowances.

## Watch out for (details in `08_key_learnings.md`)
- **Unit typos at prompts** (mm vs m, mm vs cm) have happened twice; the straight script now refuses robot dimensions over 1 m.
- **Keep commands under about 0.55 m/s until desaturation exists,** or the robot veers.
- **Every new micro-ROS topic lowers all the other topics' rates** (about 265 messages/s total).
- Never read `/dev/mbot_microros` (ttyACM1). Firmware topics are best-effort. Atman flashes and drives; agents don't.
- Update these docs after every finding, run `./sync_sources.sh`, and commit. Push only when asked.
