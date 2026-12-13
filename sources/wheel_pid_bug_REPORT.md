# MBot wheel-PID saturation test: report

Date: 2026-11-06. Tested on hardware in `control_mode` 1 (PID only), with firmware `mbot_firmware_ros` at commit 54d37fb (no local changes to tracked files). That the flashed binary matches this source was not checked directly.

## Verdict: issue confirmed

The plan's "issue confirmed" criteria are met on both wheels, and the criteria were not changed after seeing the data.

| Criterion | Left | Right | Met |
|---|---|---|---|
| Run 3 at t = 2.0 s below 50 % of run 2 | 1.96 vs 8.85 (22 %) | 2.08 vs 9.30 (22 %) | Yes |
| Run 3 still rising at t = 8 s (fitted slope, 7–9 s) | +0.36 rad/s² | +0.40 rad/s² | Yes |

What the evidence does and doesn't show:
- **Measured:** the slow response, the reversal in run 4, and the zero-command behaviour, all close to the simulator's predictions.
- **Supported by code reading and simulation, not measured directly:** the cause. `rc_filter_march` stores the clamped output as `u[n-1]`, and of the two PID forms simulated, only that recursive one reproduces the data. Controller output (duty) was not logged.
- **Not tested on hardware:** a corrected PID. The "positional" curves in the plots are simulation only.
- **Not tested:** `control_mode` 2 (FF + PID), the mode these defaults use. Each condition was also run only once.

## 1. Battery and plant check

Battery: **10.92 V** before the runs (`battery_before.txt`), **10.65 V** after run 5 (`battery_after.txt`). Battery voltage during calibration is unknown.

Sign check: **passed**; `w_hat` was positive on both wheels from t = 1.5 s until the command ended.

| Wheel | Robot steady speed, 3–5 s (rad/s) | Model (rad/s) | Difference | Robot at t = 1.5 s | Model at t = 1.5 s |
|---|---|---|---|---|---|
| Left | 6.01 | 6.16 | -2.5 % | 5.16 | 5.30 |
| Right | 5.75 | 6.25 | -8.0 % | 4.57 | 5.55 |

Both wheels are within ±20 %, so the model fits. The right wheel is the larger miss: about 18 % low at t = 1.5 s.

## 2. Runs 2–5

Speeds are in rad/s, as single interpolated readings from each CSV; the signal has a standard deviation of about 0.1 rad/s at steady speed.

**Run 2 `p_only`** (kp, ki, kd = 0.6, 0, 0)

| t (s) | 1.5 | 2.0 | 3.0 | 5.0 | 8.0 | 10.9 |
|---|---|---|---|---|---|---|
| Left, robot | 9.11 | 8.85 | 9.04 | 9.13 | 9.14 | 9.12 |
| Right, robot | 9.17 | 9.30 | 9.12 | 8.97 | 8.98 | 9.06 |
| Predicted | 9.1 | 9.1 | 9.1 | 9.1 | 9.1 | 9.1 |

**Run 3 `pi_ki005`** (kp, ki, kd = 0.6, 0.05, 0)

| t (s) | 1.5 | 2.0 | 3.0 | 5.0 | 8.0 | 10.9 |
|---|---|---|---|---|---|---|
| Left, robot | 1.72 | 1.96 | 2.60 | 3.36 | 4.59 | 5.92 |
| Right, robot | 1.64 | 2.08 | 2.56 | 3.58 | 4.77 | 5.75 |
| Predicted | 1.7 | 2.0 | 2.6 | 3.7 | 5.0 | 6.0 |

**Run 4 `pid_kick`** (kp, ki, kd = 0.2, 1.0, 0.01)

| t (s) | 1.5 | 2.0 | 3.0 | 5.0 | 8.0 | 10.9 |
|---|---|---|---|---|---|---|
| Left, robot | 5.97 | 10.04 | 10.07 | 10.25 | – | – |
| Right, robot | 5.73 | 10.07 | 9.83 | 10.09 | – | – |
| Predicted | 6.9 | 10.1 | 10.0 | 10.0 | – | – |

**Run 5 `pi_ramp`** (kp, ki, kd = 0.6, 0.05, 0, ramp 2 rad/s²)

| t (s) | 1.5 | 2.0 | 3.0 | 5.0 | 8.0 | 10.9 |
|---|---|---|---|---|---|---|
| Left, robot | 0.64 | 1.60 | 3.69 | 7.31 | 9.28 | 9.55 |
| Right, robot | 0.79 | 1.51 | 3.33 | 7.35 | 9.28 | 9.56 |
| Predicted | 0.8 | 1.7 | 3.6 | 7.4 | 9.4 | 9.5 |

**Run 4 minimum speed, t = 1.0–1.6 s:** left -2.24 rad/s at t = 1.18 s; right -2.25 rad/s at t = 1.17 s. Predicted: about −2.4 rad/s. The wheels did reverse briefly.

**Run 5 (mitigation):** the ramp worked on the way up, reaching about 9.5 rad/s by t = 10.9 s against about 5.8 rad/s in run 3 with the same gains. It does not help when the command drops back to 0 (see section 4).

## 3. Comparison plots

`compare_<run>_<wheel>.png` in this folder, for `pwm04`, `p_only`, `pi_ki005`, `pid_kick` and `pi_ramp`, left and right.

## 4. Unusual observations

**In runs 3 and 5 (kp 0.6, ki 0.05, kd 0), the wheels didn't stop on a zero command.** Run 4, which also has ki > 0, did stop. This was predicted by the simulator but is not covered by the plan's criteria. The wheels kept turning until the firmware's 1 s command timeout cut the motors, about 2 s after the command went to 0 in this test.

| Run | Speed while commanded 0 (rad/s) | Stopped | Recording |
|---|---|---|---|
| 2 `p_only` | Brief flick, −0.32 left, −0.16 right | Promptly | CSVs |
| 3 `pi_ki005` | About 3.3–3.6 | About 1.0–1.1 s after script exit | `pi_ki005_tail.csv` |
| 4 `pid_kick` | No lingering spin | About 0.5 s after the command ended | `pid_kick_tail.csv` |
| 5 `pi_ramp` | About 6.1–7.1 | About 1.2 s after script exit | `pi_ramp_tail.csv` |

Consequence: with gains like those in runs 3 and 5, publishing zeros doesn't stop the robot while commands keep arriving. A node that keeps publishing zeros would keep the timeout from firing; this case was not tested.

Other notes:
- **Feedback rate:** `/motor_vel` arrived at about 96–98 Hz, against the plan's expected ~120 Hz and a 120 Hz firmware timer. Cause not investigated. Largest gap between samples was 29 ms in the runs reported here.
- **Wheel differences:** left and right behaved alike in all closed-loop runs, apart from the right wheel's lower open-loop speed noted above. No stalls.
- **Battery:** it fell 0.27 V during testing, and the runs were done in a fixed order, so later runs had slightly less voltage.

## 5. Parameters restored

**Yes.** `params_after.txt` is identical to `params_backup.txt` (`diff` is empty): `control_mode` 2; both wheels kp 0.1, ki 0, kd 0.01, tf 0.1, restored using the exact backup strings. This confirms the values the parameter server reports. The firmware saves to FRAM on each set, but the robot was not rebooted to read them back.

## 6. Differences from the test plan

- **Failed first attempt at step 1:** it recorded 0 samples because the script subscribed to the best-effort `/motor_vel` as RELIABLE. The robot did move (seen by the operator: clockwise spin). The run was repeated with the operator's approval and its empty CSVs were overwritten.
- **Patches to `robot_step_test.py`, not in `mbot_wheel_model(1).zip`:**
  - Subscribe to `/motor_vel` as best-effort, and warn if a run records no samples.
  - Make Ctrl-C send zeros and save the CSVs. As supplied, it crashed with `RCLError` and did neither, contrary to safety rule 3.
  - Refuse `--speed` above 12 rad/s.
- **Scripts:** `robot_step_test.py`, `compare_robot.py` and `mbot_wheel_sim.py` come from `mbot_wheel_model(1).zip`, not the earlier version that lacked `--pwm`, `--ramp` and `--mode pwm`.
- **Additions:**
  - Listen-only recorders for runs 3–5 (`*_tail.csv`), which send no commands.
  - Gain read-backs before each closed-loop run (`params_<run>.txt`).
  - `battery_after.txt`.
- **Gain values:** zero gains were sent as `0.0`, because the parameters are doubles.
- **Step 0 rate check:** the final `ros2 topic hz` call in the backup step returned no output. The rate above comes from earlier `ros2 topic hz` readings, a listen-only node and the run CSVs.

No firmware was flashed or edited, no calibration was run, and only the listed parameters were changed.
