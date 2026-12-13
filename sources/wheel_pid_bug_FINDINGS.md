# MBot wheel-PID saturation test: findings and work log

Date: 2026-11-06. Robot: MBot Classic. Firmware source: `~/mbot_firmware_ros`, commit 54d37fb.

This file covers everything found and done during the session. `REPORT.md` is the shorter report in the format `TEST_PLAN.md` asks for, and holds the full speed tables.

## Summary

- **The suspected bug is confirmed on hardware** under the plan's criteria, on both wheels, in `control_mode` 1 (PID only).
- With kp 0.6, adding `ki` = 0.05 cut the speed at t = 2 s from about 9 rad/s to about 2 rad/s. The wheels were still short of target after 10 s.
- **Second effect, found by simulation and then measured:** with the same gains, the wheels keep turning after the command goes to 0, until the firmware's command timeout cuts the motors.
- The test scripts needed several fixes before they could produce valid data (see section 3).
- Parameters are back to their original values. No firmware was changed.

## 1. Where the data is

All paths are in `/home/mbot/mbot_wheel_model/results/`.

### Per-run data

| Run | Purpose | Speed data | Plots | Gains used | Samples |
|---|---|---|---|---|---|
| Step 1 `pwm04` | Open-loop plant check | `pwm04_left.csv`, `pwm04_right.csv` | `compare_pwm04_left.png`, `compare_pwm04_right.png` | Not relevant (PWM bypasses the PID) | 578 |
| Run 2 `p_only` | Control, no integral | `p_only_left.csv`, `p_only_right.csv` | `compare_p_only_left.png`, `compare_p_only_right.png` | `params_p_only.txt` | 1158 |
| Run 3 `pi_ki005` | The suspected issue | `pi_ki005_left.csv`, `pi_ki005_right.csv`, `pi_ki005_tail.csv` | `compare_pi_ki005_left.png`, `compare_pi_ki005_right.png` | `params_pi_ki005.txt` | 1157 (tail 1532) |
| Run 4 `pid_kick` | PI + D reversal | `pid_kick_left.csv`, `pid_kick_right.csv`, `pid_kick_tail.csv` | `compare_pid_kick_left.png`, `compare_pid_kick_right.png` | `params_pid_kick.txt` | 577 (tail 882) |
| Run 5 `pi_ramp` | Ramp mitigation | `pi_ramp_left.csv`, `pi_ramp_right.csv`, `pi_ramp_tail.csv` | `compare_pi_ramp_left.png`, `compare_pi_ramp_right.png` | `params_pi_ramp.txt` | 1158 (tail 1724) |

The clearest single picture of the bug is `compare_pi_ki005_right.png`.

### File formats

- **`<run>_left.csv`, `<run>_right.csv`:** columns `t,ref,w_hat`.
  - `t`: seconds since the test node started.
  - `ref`: the command in the wheel frame, in rad/s (a duty value for `pwm04`).
  - `w_hat`: measured `/motor_vel` in rad/s.
  - Recording ends when the script exits, about 1 s after the command ends.
- **`<run>_tail.csv`:** columns `mono,left,right`.
  - `mono`: the Pi's monotonic clock in seconds, not test time.
  - Recorded from before the run until after the wheels stopped, by `tail_listen.py`.
  - To line one up with its run, use the drop in speed when the command ends. The moment of script exit used for the "after script exit" figures below was not saved in the file.

### Other files

| File | Contents |
|---|---|
| `REPORT.md` | Report in the plan's format, with verdict and speed tables |
| `params_backup.txt` | Parameters before any change |
| `params_after.txt` | Parameters after the restore (identical to the backup) |
| `battery_before.txt`, `battery_after.txt` | `/battery_adc` messages; the battery voltage is the 4th `volts` value |
| `tail_listen.py` | The listen-only recorder (copied here from the session's temporary folder) |

Related files in the parent folder are `robot_step_test.py` (patched, see section 3), `compare_robot.py`, `mbot_wheel_sim.py`, `plant_params.json` and `TEST_PLAN.md`.

**No data exists for the failed first attempt at step 1.** It recorded 0 samples, and the repeat overwrote its header-only CSVs.

## 2. Findings about the firmware and the robot

### 2.1 Slow response with a small `ki` (confirmed)

Speeds are in rad/s, as single readings at the time shown. Steady-speed noise is about 0.1 rad/s standard deviation.

| t (s) | 1.5 | 2.0 | 3.0 | 5.0 | 8.0 | 10.9 |
|---|---|---|---|---|---|---|
| Run 2, left (ki = 0) | 9.11 | 8.85 | 9.04 | 9.13 | 9.14 | 9.12 |
| Run 2, right (ki = 0) | 9.17 | 9.30 | 9.12 | 8.97 | 8.98 | 9.06 |
| Run 3, left (ki = 0.05) | 1.72 | 1.96 | 2.60 | 3.36 | 4.59 | 5.92 |
| Run 3, right (ki = 0.05) | 1.64 | 2.08 | 2.56 | 3.58 | 4.77 | 5.75 |
| Run 3, predicted | 1.7 | 2.0 | 2.6 | 3.7 | 5.0 | 6.0 |

Verdict criteria, fixed in the plan before the runs:
- **Run 3 below 50 % of run 2 at t = 2.0 s:** met. Left is 22 % (1.96 vs 8.85) and right is 22 % (2.08 vs 9.30).
- **Run 3 still rising at t = 8 s:** met. The fitted 7–9 s slope is +0.36 rad/s² on the left and +0.40 rad/s² on the right.

Cause: `rc_filter_march` in `~/mbot_firmware_ros/rc/src/math/filter.c` saves the clamped output into the output history. With ki > 0, `rc_filter_pid` builds a recursive filter that uses that history as `u[n-1]`, so whatever the clamp cuts off is lost. This comes from reading the code and from simulation. Duty was not logged on the robot, so the cause was not measured directly.

### 2.2 Wheels reverse at the start of a step with PI + D (confirmed)

In run 4 (kp 0.2, ki 1.0, kd 0.01), a positive step first drove the wheels backwards.
- **Minimum speed:** −2.24 rad/s on the left at t = 1.18 s, and −2.25 rad/s on the right at t = 1.17 s. The prediction was about −2.4.
- **Afterwards:** speed reached about 10 rad/s by t = 2 s, then held 10.01 (left) and 9.99 (right) over 3–5 s.
- **Prediction gap:** at t = 1.5 s the robot was about 1 rad/s behind the prediction (5.97 and 5.73 vs 6.9), on a steep part of the rise.

### 2.3 A ramp fixes the climb but not the stop (measured)

In run 5, ramping at 2 rad/s² with the same gains as run 3 reached about 9.5 rad/s at t = 10.9 s, against about 5.8 rad/s in run 3. Its speeds stayed close to the prediction. The command still drops to 0 as a step, so it does not help the stop (section 2.4).

### 2.4 Wheels don't stop on a zero command with these gains (measured)

This is outside the plan's criteria and does not affect the verdict.

| Run | Gains (kp, ki, kd) | Speed while commanded 0 (rad/s) | Stopped |
|---|---|---|---|
| 2 | 0.6, 0, 0 | Brief flick: −0.32 left, −0.16 right | Promptly |
| 3 | 0.6, 0.05, 0 | About 3.3–3.6 | About 1.0–1.1 s after script exit, roughly 2 s after the command ended |
| 4 | 0.2, 1.0, 0.01 | No lingering spin | About 0.5 s after the command ended |
| 5 | 0.6, 0.05, 0 | About 6.1–7.1 | About 1.2 s after script exit, roughly 2 s after the command ended |

- **What stopped them:** the wheels slowed to 0 only once the firmware's 1 s command timeout took effect, not because of the zero commands.
- **Possible risk, not tested:** a node that keeps publishing zeros would hold off that timeout, so the robot might not stop. Check this before using gains like these on the floor.

### 2.5 The plant model fits this robot (measured)

Sign check passed: `w_hat` was positive on both wheels from t = 1.5 s until the command ended.

| Wheel | Robot steady speed, 3–5 s (rad/s) | Model (rad/s) | Difference | Robot at t = 1.5 s | Model at t = 1.5 s |
|---|---|---|---|---|---|
| Left | 6.01 | 6.16 | −2.5 % | 5.16 | 5.30 |
| Right | 5.75 | 6.25 | −8.0 % | 4.57 | 5.55 |

Both are within the plan's ±20 % limit. The right wheel is the larger miss, at about 18 % low at t = 1.5 s.

### 2.6 Other observations

- **Feedback rate:** `/motor_vel` arrives at about 96–98 Hz, against the plan's ~120 Hz and the firmware's 120 Hz timer (`ROS_TIMER_HZ`). `ros2 topic hz`, a listen-only node and the run CSVs all agree. Cause not investigated. The largest gap between samples in the reported runs was 29 ms.
- **Battery:** 10.92 V before the runs and 10.65 V after run 5. An earlier reading in the session was about 11.0 V.
- **Wheel symmetry:** left and right matched closely in all closed-loop runs. There were no stalls.
- **Code observations, neither tested:**
  - `pid_updated` in `parameter_callback` (`src/mbot_controller.c`) is `static` and never reset, so after the first accepted set the callback returns true for any later call.
  - The firmware applies polarity to the velocity before the feedforward lookup, which the simulator's comments describe as a bug. All closed-loop runs used mode 1, where feedforward plays no part.

## 3. Problems found in the test tools

| Problem | Effect | Resolution |
|---|---|---|
| `--pwm`, `--ramp` and `--mode pwm` were missing from the scripts | Step 1 and run 5 could not run | Fixed by `mbot_wheel_model(1).zip` |
| Raw +PWM gives a negative `w_hat` on this robot (motor polarity −1, encoder polarity +1) | The sign check would have failed wrongly | Fixed by the zip: `--pwm` publishes `polarity × duty`. Confirmed: +0.4 goes out as −0.4 |
| `--ramp 2` was ambiguous | Only a slope of 2 rad/s² matches the plan's table, not a ramp lasting 2 s | Fixed by the zip: it's a slope |
| Ctrl-C crashed with `RCLError: publisher's context is invalid` | No zeros sent and no CSV saved, contrary to safety rule 3 | **Patched by me**; tested on an isolated ROS domain |
| No 12 rad/s limit in velocity mode | `--speed 99` was published as given | **Patched by me** |
| `/motor_vel` is best-effort, but the script subscribed as reliable | 0 samples in the first step 1 attempt | **Patched by me**; also warns if a run records no samples |
| A plain `0` is sent as an integer, and these gains are doubles | The firmware's micro-ROS library has a type-mismatch rejection, so a gain would probably stay unchanged. Not tested live | Always sent `0.0`, and read back all gains before each closed-loop run |
| Restoring `0.1` would not match the backup's `0.10000000149011612` | The step 6 comparison would fail | Restored the exact backup strings |

### Local patches to `robot_step_test.py`

The local script differs from `mbot_wheel_model(1).zip` as follows. Downloading the zip again would remove these changes. `compare_robot.py` and `mbot_wheel_sim.py` are identical to the zip.

```diff
+from rclpy.qos import QoSProfile, ReliabilityPolicy
+from rclpy.signals import SignalHandlerOptions

-        self.create_subscription(MotorVelocity, "/motor_vel", self.on_vel, 50)
+        # The firmware publishes /motor_vel best-effort, so a default (reliable) subscription gets nothing.
+        self.create_subscription(MotorVelocity, "/motor_vel", self.on_vel,
+                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))

-    rclpy.init()
+    if not a.pwm and abs(a.speed) > 12.0:
+        raise SystemExit("--speed should be <= 12 rad/s for this test")
+    # Keep rclpy from shutting its context on SIGINT, so the stop commands below can still publish.
+    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

+    except KeyboardInterrupt:
+        print("interrupted: sending stop commands")

+        if not node.rows:
+            print("WARNING: no /motor_vel samples received; this run has no data")
```

## 4. What was done, in order

1. **Read** `TEST_PLAN.md`, the README, the test scripts, the simulator, the firmware controller and main loop, the RCLib filter code, and the ROS message definitions.
2. **Checked the robot read-only:** nodes, topics, gains, battery and feedback rate.
3. **Reproduced the plan's predictions** in the simulator, and used it to predict the behaviour at the end of each run.
4. **Found the Ctrl-C failure** by running the script at zero speed on isolated ROS domain 99, where nothing could reach the robot.
5. **Installed the zip:** copied `robot_step_test.py`, `compare_robot.py` and `mbot_wheel_sim.py` from `mbot_wheel_model(1).zip`.
6. **Patched** Ctrl-C and the speed limit, and retested on domain 99.
7. **Step 0:** preflight checks, parameter backup and battery reading.
8. **Step 1, first attempt:** the robot spun clockwise as expected (seen by the operator), but recorded 0 samples because of the subscriber mismatch.
9. **Patched the subscriber** and checked it with a listen-only node, which sent no commands.
10. **Step 1, repeat:** passed.
11. **Runs 2–5:** each started only after the operator's "go". Gains were set and read back first, and the run would not start if any value was wrong.
12. **Step 6, restore:** done straight after run 5 with the exact backup values.
13. **Step 7, report:** wrote `REPORT.md`, generated from the CSVs. An error in the first draft (battery misread as 0.68 V) was caught on proofreading and fixed.

### Exact run commands

Run from `/home/mbot/mbot_wheel_model/`. Before each closed-loop run, `control_mode` was 1 and tf was 0.1 on both wheels.

| Run | kp, ki, kd | Command |
|---|---|---|
| Step 1 | Not relevant | `python3 robot_step_test.py --pwm --speed 0.4 --hold 4 --post 1 --name results/pwm04` |
| 2 | 0.6, 0.0, 0.0 | `python3 robot_step_test.py --speed 10 --hold 10 --name results/p_only` |
| 3 | 0.6, 0.05, 0.0 | `python3 robot_step_test.py --speed 10 --hold 10 --name results/pi_ki005` |
| 4 | 0.2, 1.0, 0.01 | `python3 robot_step_test.py --speed 10 --hold 4 --name results/pid_kick` |
| 5 | 0.6, 0.05, 0.0 | `python3 robot_step_test.py --speed 10 --hold 10 --ramp 2 --name results/pi_ramp` |

To regenerate a plot, run this from `results/`, using the gains for that run:

```bash
python3 ../compare_robot.py pi_ki005_right.csv --wheel right --mode pid --kp 0.6 --ki 0.05 --kd 0
python3 ../compare_robot.py pwm04_right.csv --wheel right --mode pwm
```

### What was changed on the robot and in the folder

- **Robot:** gains and `control_mode` were changed for the runs and restored. Each `ros2 param set` also writes to FRAM. No firmware was flashed or edited, and no calibration was run.
- **Restored values:** `control_mode` 2; both wheels kp 0.1, ki 0, kd 0.01, tf 0.1. `params_after.txt` is identical to `params_backup.txt`.
- **Folder:**
  - The three scripts were updated from the zip, and `robot_step_test.py` was patched.
  - `results/` was created.
  - Running the simulator also created `__pycache__/`.
  - `TEST_PLAN.md` was not edited.
- **Git:** nothing was committed. `mbot_wheel_model/` is not a git repository.

## 5. Limits of this evidence

- **Cause:** strongly supported by the code and simulation, but duty was not logged on the robot.
- **Default mode:** `control_mode` 2 (FF + PID), which is what the default parameters use, was not tested.
- **Corrected PID:** never run on hardware. The "positional" curves in the plots are simulation only.
- **Repeatability:** each condition ran once, in a fixed order, while the battery fell 0.27 V.
- **Flashed firmware:** that the binary on the Pico matches commit 54d37fb was not checked directly.
- **FRAM:** the restore was checked through the parameter server. The robot was not rebooted to read the values back from FRAM.
- **Readings at set times:** the tables use single interpolated samples, so small differences between them are within noise.
