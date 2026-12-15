# Handoff: 2026-12-13 evening (firmware: heading filter and wheel desaturation)

Read `00_START_HERE.md` first; this note says where things stand and what comes next.
Replace this note at the end of each session; git history keeps the old ones.

## What this session did
1. **New information:** the Event 1 path was announced (`06_...`).
   - It's a 7.32 m net-CCW loop with a notch and 7 right-angle turns, not a rectangle.
   - 50 s needs only 0.15 m/s on average.
   - Map 2 is revealed on the day.
2. **Strategy** (`10_decision_log.md`):
   - characterisation cut to the minimum; ICP not needed for it;
   - two driving modes (precise and race) on one regulated pure pursuit;
   - the racing-line idea is parked in `06_...` with an assessment.
3. **Firmware written, uncommitted on `atman`, not yet run on the robot:**
   - `src/heading_filter.c`: gyro heading, per-direction scale, bias re-learnt at every stop. It now drives `/odom`.
   - `src/wheel_desat.c`: scales both wheel targets together, using a battery-voltage-aware top speed.
   - Fixed a real bug in last session's `/motor_pwm` code (`&node`); **that old image is broken**.
   - Built: `~/fw_backup/mbot_classic_ros_hf_desat_20261213.uf2`.
4. **Design change, based on evidence:** the planned wheel yaw-rate update was dropped (`03_...`).
   - Replay of the exact C code on the 2026-12-13 data: spins -0.02 +- 0.05 deg/turn; static drift 0.
   - Raw gyro on the same data: -1.27 deg/turn; wheel odometry: 0.55 deg/turn random.
5. **Tools:**
   - host tests (`tests/host/`);
   - `heading_filter_replay.py`;
   - `scripts/fw_drive_check.py` (untracked, labs), a non-interactive robot check.

## State right now (verified 2026-12-13, 19:50)
| Item | State |
|---|---|
| **Flashed firmware** | **`mbot_classic_ros_hf_desat_20261213.uf2`** (flashed about 19:55). Boots; `/motor_pwm` 37.9 Hz, `/odom` 18.5 Hz (was 17) |
| **Still check: PASSED** (19:58, `Competition/fw_checks/20261213_195820_v0.8_d0`) | `/odom` yaw -0.006 deg and 0.000 deg over two 60 s windows, while the raw gyro drifted -0.95 deg/min. Bias -0.26/-0.30 mrad/s against a raw mean of -0.28/-0.26 |
| Still check rerun (20:01) | passed: -0.002 / 0.000 deg; bias -0.34 vs raw -0.33 mrad/s |
| **Drive check: PASSED** (20:03, `fw_checks/20261213_200324_v0.8_d2`) | 0.8 m/s commanded: k 0.764 (0.766 predicted), wheels L 0.602 / R 0.602 m/s, heading -0.66 deg and lateral -1.6 cm over 2 m by odometry (before: 28-45 deg, 70-90 cm). Right wheel at duty 0.95 steady, briefly saturated while accelerating |
| **Don't flash** | `mbot_classic_ros_pwm_20261213.uf2` (would most likely halt at micro-ROS init) |
| Firmware repo `atman` | **`9089377`, pushed 2026-12-13:** `/motor_pwm`; filter and desat (the verified image); per-robot profiles and `tools/characterisation/`. `characterisation_strategy.md` at the repo root |
| Labs repo `atman` | **`a62e415`, pushed 2026-12-13:** regulated pure pursuit, `event1_publisher`, `controller_sim` (the pre-regulation CP3 diff is kept in `Checkpoint 3/cp3_pure_pursuit_uncommitted_20261213.patch`) |
| `characterisation-testing` branches | firmware `77b1baf`, labs `b425a2c`: local only, not pushed |
| Battery | about 9.75 V at the last drive: charge first |

## Atman's next physical steps (about 10 minutes)
1. Charge the battery.
2. Flash the new image:
   ```bash
   sudo mbot-upload-firmware flash ~/fw_backup/mbot_classic_ros_hf_desat_20261213.uf2
   ```
   Then check:
   - `ros2 topic hz /motor_pwm`: about 35 Hz;
   - `ros2 topic hz /odom`: about 17 Hz;
   - `ros2 topic echo --once /encoders`: `delta_time` about 10000.
3. **Still check** (the robot doesn't move):
   ```bash
   python3 ~/mbot_ros_labs/src/scripts/fw_drive_check.py --dist 0 --still 60
   ```
   Expect `/odom` yaw change 0.000 deg while raw `/gyrodom` drifts (about -0.7 deg/min), and a bias of about -0.1 to -0.6 mrad/s.
4. **Saturation check**, with 3 m of clear floor straight ahead:
   ```bash
   python3 ~/mbot_ros_labs/src/scripts/fw_drive_check.py
   ```
   This runs 0.8 m/s for 2 m. Expect:
   - min desat k about 0.73;
   - peak about 0.59 m/s;
   - yaw rate a few deg/s at most (it was 10-18 deg/s);
   - lateral error a few cm.

   No tape measurement is needed. A rough look at whether it went straight is enough.
5. Optional rotation check: spin it a few turns by teleop and return it to a known heading; `/odom` yaw should match within about 0.5 deg.
6. If anything looks wrong: rebuild with `MBOT_ODOM_FUSED_HEADING 0` or `MBOT_WHEEL_DESAT 0` in `src/mbot_classic_ros.h`. The fallback image is `mbot_classic_ros_pre_mag_build20261110.uf2`.

## Next development work (in order)
1. **Done:** firmware committed. Optional: run `robot_characterise.py` once on this robot (about 10 min, `--straight 0` if there's no lane) to validate the tool against the 2026-12-13 manual numbers, before relying on it for other robots.
2. **Regulated pure pursuit: robot-validated on the full Event 1 map** (2026-12-13): precise 44.5 s, 1-2 cm; race 15.4 s, about 1 cm, yaw open (`05_...`). Was: (2026-12-13, labs `atman`, uncommitted; `05_...` "as built"). **Next: the first robot run.** Use a half-size copy first (`event1_publisher -p scale:=0.5`, `mode:=precise`), then race mode at full size on the class copy. Tune `latency` from the stop error. Commit when Atman asks.
3. **Checkpoint 3 + exploration: plan written, awaiting Atman's decisions** (`11_cp3_navigation_exploration_plan.md` section 7). Includes the replan-stutter bug between `navigation_node` and the regulated pure pursuit. **This is where most points are** (Event 2 = 500).
4. ICP stationary scan matching for homing (the 3 cm stops).
5. Short automated high-speed characterisation:
   - top speed against voltage and backward;
   - step response;
   - braking.

   This replaces the guessed `v_stall` and the assumed backward limits in `wheel_desat.c`.
6. Camera calibration, AprilTags, docking.

## Open questions for Atman
- Event 1 rules: is there any ranking or bonus for faster than 50 s? That decides whether the racing-line idea is worth anything.
- Do cones or walls carry penalties if clipped?
- Carried over from last session:
  - the deskew "sampling more" question;
  - `gh auth logout`.

## Watch out for (details in `08_key_learnings.md`)
- Desaturation verified on the robot, so commands above 0.6 m/s are now slowed rather than veering. The margin is thin while accelerating near the top speed (`MOTOR_MODEL.md`).
- Every new micro-ROS topic lowers the other topics' rates; diagnostics go in spare fields (`02_...`).
- Read firmware compiler warnings.
- Unit typos at prompts have happened twice.
- Never read `/dev/mbot_microros` (ttyACM1). Atman flashes and drives; agents don't.
- Update these docs after every finding, run `./sync_sources.sh`, and commit. Push only when asked.

## Update 2026-12-15: Event 1 racing line
- Built and simulated, **uncommitted on labs `atman`**, not run on the robot (`05_...`, last section). Next: measure cones and outline, 60% run on the 8 cm line, then full speed, with a bag recorded each time.
- CP3 decisions (`11_...` section 7) are still open.
- **First robot run done** (8 cm line, 60%): tracked within 1.2 cm by odometry; the finish was redesigned afterwards. Next: 8 cm line at full speed, with a bag that covers the run.
- **Second run:** 8 cm line at full speed, 11.01 s, within 2.2 cm by odometry. Cones are 7 cm wide. Next: `event1_cone7_gap5.csv` with the fast settings (9.86 s simulated), and measure the end angle and the gaps.
- **Third run: 9.99 s**, target met (5 cm line, fast settings). Next: repeat with `event1_cone7_gap5_finish.csv` on a full battery; measure cone gaps; GSI answer on cutting the drawn path.
