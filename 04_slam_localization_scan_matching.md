# SLAM, localization and scan matching

**2026-12-16: audited. The particle-filter pose step is the weak part; the proposal is to replace it with scan matching. Evidence: `13_event2_review.md`.**

## What exists (`sources/cp2_slam_README.md`, `sources/mbot_slam_README.md`)
- **`mbot_slam`:** occupancy-grid mapping (Bresenham, log-odds), MCL (400 particles, low-variance resampling) and SLAM (localize, then map, on one shared 2 cm grid).
- **Real time on the Pi 5:**
  - about 63 ms per update at 400 particles;
  - cost about 4.9 ms + 0.144 ms per particle, so the limit is about 600 particles at 10 Hz;
  - **that is the unoptimised build** (no `CMAKE_BUILD_TYPE`). With `-O3` an update takes 18 ms instead of 57 ms (2026-12-16).
- **On the course `slam_test` bag:** SLAM map precision 96-97% within ±5 cm, against 92% for odometry-only mapping.
- **Live SLAM of the CP1 maze** (corrected 2026-12-16: 3.3 min and 13 m of driving, then 5.4 min standing still):
  - SLAM end pose **6.8 cm / 2.2 deg** from the truth, odometry 17.9 cm / 7.3 deg;
  - truth = lidar ICP between the still scans at both ends. The tape, about 3 cm off, had given 9.6 cm / 3 deg and 14.8 cm / 8 deg;
  - replayed with 20 random seeds, the same code ends 0.6 to 13.6 cm off;
  - the controller drove on odometry.
- **`localization_node`:** tested on bags only.
- **`controller_node -p use_localization:=true`:** exists, never used live.

## Lidar timing facts (found from data; the template is wrong)
1. **Rays are stored backwards in time:** `ranges[N-1-k]` is the k-th ray measured.
2. **The scan is centred near `header.stamp`,** not started at it.
   - **Corrected 2026-12-16:** exact only at about 10 Hz (course bags: 0 and +5 ms). On our robot (7.6 Hz) the centre is **26 ms after** the stamp, which is 1.2 deg at 0.785 rad/s.
   - One rule fits all three bags: the scan ends about 45 ms before its message arrives.

**Evidence:** `scripts/deskew_timing_sweep.py`. With the template's convention, deskewing made maps *worse* than not deskewing; with this convention, slightly better. **Don't "fix" it back.**

## Deskew: current method and the concern (2026-12-13)
- **Current (`MovingLaserScan::deskewScan`):** each ray's pose is **linearly interpolated** between the lidar poses at scan start and scan end (`stamp ∓ scan_time/2`).
- **Atman's concern:** at about 10 Hz the scan takes about 0.1 s.
  - Fast turns: at 3 rad/s the robot turns 17 deg within one scan.
  - Velocity changes within a scan make linear interpolation between two poses inaccurate.
- **Atman's recollection (2026-12-13, verbatim):** "i tried to combat this earlier by sampling more instead of interpolating poses between a scan start and end."
  - Not found in the code, the CP2 README or the CP2 session record. **Verified on 2026-12-13: the code uses start/end linear interpolation.**
  - Ask Atman what exactly was sampled (denser pose lookups across the scan is the likely meaning) before reworking deskew.
- **Implications:**
  - **For homing and calibration, match scans taken while the robot is stopped.** With zero motion, deskew doesn't matter; average a few stationary scans for less noise.
  - Deskew only matters for scans taken while moving (SLAM and localization during runs). There:
    - per-ray poses should come from a high-rate pose source: the planned firmware fused odometry at 100 Hz, not `/odom` at 17 Hz;
    - this ties into the bandwidth ceiling (`02_firmware.md`).

## Scan-matching plan (decided 2026-12-12/13)
- **Start-pose homing:** at the start, record several stationary scans. On return, stop near the start, ICP-match the current stationary scan to the start scan, then drive the residual. Repeat if needed.
  - This, not dead reckoning, is how the 3 cm / 15 deg tolerance is met.
- **The same ICP is the automatic ground truth for the self-characterisation script** (`06_...`). It replaces the poster and tape.
  - Expected: sub-degree rotation, and mm-level translation towards a wall.
  - **Needs structure in several directions.** A featureless corridor can't fix position along the corridor.
- Not built yet. **Validate it once against the 2026-12-13 poster/tape numbers before trusting it.**

## Lidar angle increment (found 2026-12-13, unverified which is physical)
- `sllidar_ros2` reports 1080 rays with `angle_increment` = 2pi/1079, so the reported angles span 360.33 deg; the first and last rays both claim -pi/+pi.
- If the real spacing is 2pi/1080, every bearing is stretched by 0.093% about `angle_min`. That's 0.17 deg at the far end, about 9 mm at 3 m.
- **Harmless for the characterisation** (it only measures leftover angles of a few degrees). **Worth checking for SLAM and homing:** compare the ICP residual with both increments on real stationary pairs.
- The sign convention was checked on the CP2 bag: scan-match rotation and odometry yaw had the same sign in 11 of 11 turns.

## Scan matching module (2026-12-13)
- `~/mbot_firmware_ros/tools/characterisation/scan_match.py`: point-to-line ICP with Huber weights, tightening gates, and an optional coarse rotation search.
- Between independent stationary clouds from the CP2 bag: 0.002 deg / 0.2 mm with the same ray sampling; at most 0.06 deg / 0.7 mm with different sampling.
- Intended for start-pose homing too (stationary scans only).
