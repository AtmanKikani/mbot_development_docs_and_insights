# Wheel-PID saturation: fix and verify, status report

Status on 2026-11-10: **paused, partly complete.** Written so the work can be resumed later; `RESUME.md` has the step-by-step. The plan is `../FIX_AND_VERIFY_PLAN.md`.

## Summary

- **Cause measured directly (Phase 1):** a debug build of the unchanged firmware published the left wheel's PID output.
  - After the command dropped to 0, the output went to −1.0, then turned **positive (+0.436)** while the wheel was still turning forward. A healthy controller's output would be negative there.
  - It stayed positive, averaging **+0.173** over 7–10 s.
  - That is the hidden offset the clamp leaves behind.
- **Restart after a timeout confirmed on hardware (B_old):** after a 1 s command timeout, the next *zero* command restarted the wheels at about 1.3 rad/s.
- **The fix passed every fixed-firmware check that could be judged:** stop (A), restart (B), climb (A), reverse kick (C), and stop failure in the default mode (F).
- **Unresolved:** the fixed debug build went silent once during a run and probably a second time while idle, needing a Pico reset. The cause is unknown (section 6). **The fix is not ready to merge until this is explained.**
- **Not done:** the D_fix repeat and the old-firmware comparison block (C_old, D_old, E_old, F_old), so criteria 6–8 have no old-firmware comparison.
- **Robot now:** original firmware (`54d37fb`, `~/fw_backup/mbot_classic_ros_54d37fb.uf2`), with new tuned gains (section 7).

## 1. Firmware and builds

All builds are from `~/mbot_firmware_ros`, branch `fix/wheel-pid-saturation`, which is **not pushed**. `main` and `atman` are untouched; both point at `54d37fb`.

| Image | Commit | Debug PID output | SHA-256 | Copy kept at |
|---|---|---|---|---|
| Baseline release | 54d37fb | Off | `9d5e4ec9…afa443` | `~/fw_backup/mbot_classic_ros_54d37fb.uf2` |
| Old controller, debug | 956807e | On | `ea736850…459e7b` | `~/fw_backup/mbot_classic_ros_debug_old_956807e.uf2` |
| Fixed, debug | 692266a | On | `6fecafde…68ff9` | `build_debug_fix/mbot_classic_ros.uf2` |
| Fixed, release | 692266a | Off | `60d9a5f3…790c0` | `build/mbot_classic_ros.uf2` |

- **Reproducible baseline:** rebuilding `54d37fb` gives the same bytes as the 3 November image. Building `956807e` with the debug option OFF is also **byte-identical to the baseline**, so the debug option changes nothing when it's off.
- **Not verified:** the binary on the Pico can't be read back, so which image was running in each run rests on the flash log and on the robot's behaviour.
- **Warnings:** a clean rebuild of the fixed debug image has the same warning set as the old debug image, with none in `wheel_pid.c` or `mbot_controller.c`.
- **`build_debug_old/` is out of date:** it now contains the fixed source in its tree. Use the copy in `~/fw_backup/`, not a rebuild.

Branch commits, oldest first:

```
956807e Add MBOT_DEBUG_PID option to publish left wheel PID output
acadb9b Add wheel_pid, a standard-form wheel velocity PID
44afc1d Use wheel_pid instead of RCLib for the wheel speed controllers
67deff4 Reset the wheel PIDs on stale commands and on entering a velocity mode
21e42a1 Update wheel PID gains inside a critical section
692266a Make parameter_callback report only what it applied
```

Each commit compiles on its own. `mbot_params_t` and everything under `mbot/` are unchanged, so the FRAM layout is unchanged. The fixed build read the existing FRAM gains correctly after both flashes.

## 2. Host test

`host_test.txt`, reproduced from the branch with `tests/host/build_host_test.sh`:

| Check | Expected | Result |
|---|---|---|
| Unsaturated equivalence, worst relative difference | ≤ 1e-5 | **4.73e-06**, pass |
| PI step, RCLib | `1, 1, 1, 0.804, 0.716, 0.322, 0.227, −0.072` | Exact match |
| PI step, fixed | Stays at 1 | Stays at 1 |
| PID with e = 10, RCLib | `1, −0.8, −1, −1` | Exact match |
| PID with e = 10, fixed | Stays at 1 | Stays at 1 |

## 3. Phase 1: cause measured (A_old)

Run on the old-controller debug build with kp 0.6, ki 0.05, kd 0 and `control_mode` 1. The plot is `compare_A_old_left.png`, whose bottom panel shows the robot's PID output against the simulated one.

| Criterion 1 (left wheel) | Limit | Measured | Result |
|---|---|---|---|
| Output reaches −1.0 after the drop | Within 30 ms | −1.000, first seen at **+39 ms** | **Not met as written** |
| Positive peak while the wheel still turns forward | ≥ +0.3 within 150 ms | **+0.436** at +101 ms, wheel at +1.44 rad/s | Pass |
| Mean output over 7–10 s | ≥ +0.1 | **+0.173** (prediction about +0.2) | Pass |

- **The 39 ms:** it's measured from the first CSV row with a zero command, which isn't when the firmware received it. Commands go out every 20 ms, the loop runs every 10 ms, and the serial link adds latency, so this clock may not be able to resolve 30 ms. The limit was not changed.
- **The pattern the plan requires is present,** so the explanation stands.

## 4. Results by run

Speeds are in rad/s, read at the given file times. "First" is the time of the first sample: **a value over 0.9 s means discovery delay ate the lead-in** (section 6). L and R are the left and right wheels.

### Run A: stop with zeros still arriving (kp 0.6, ki 0.05, kd 0, `control_mode` 1)

| t (s) | 3 | 6.5 | 8 | 10 | 13.9 |
|---|---|---|---|---|---|
| Predicted, firmware as is | 2.61 | 1.95 | 1.74 | 1.52 | 1.11 |
| A_old, L / R (first sample 0.015 s) | 2.43 / 2.56 | 1.78 / 1.92 | 1.63 / 1.77 | 1.30 / 1.58 | 1.12 / 1.20 |
| Predicted, fixed | 9.25 | 0.17 | 0.16 | 0.13 | 0.11 |
| A_fix, L / R (first sample 0.015 s) | 9.14 / 9.11 | 0.03 / 0.45 | 0.00 / 0.26 | 0.00 / 0.00 | 0.11 / 0.00 |

- **Criterion 2:**
  - Means over 6.6–7.0 s: **0.154 / 0.142** (limit ≤ 0.4).
  - Means over 8–14 s: **0.118 / 0.122** (limit ≤ 0.3).
  - The precondition is met: A_old at 8 s is 1.63 / 1.77, at least 1.0.
  - **Pass.**
- **Criterion 5:** A_fix at t = 3 s is **9.14 / 9.11** (limit ≥ 8.0). **Pass.**
- **Single readings after the stop:** values like 0.45 are one encoder tick per 10 ms sample; the criteria use window means.
- **PID output over 7–10 s:** +0.109, still positive because the ordinary integrator drains slowly with ki 0.05, as predicted.
- **First A_fix attempt:** stopped publishing at t = 9.5 s (section 6). Its first sample was also late, at 1.78 s. It was invalid and was repeated, and its CSVs were overwritten.
  - Before the drop out, its numbers matched the repeat: about 9.0 rad/s at t = 3 s, then 0.08–0.14 rad/s after the stop.

### Run B: restart after a timeout (same gains)

| t (s) | 6.3 | 7.2 | 11.4 | 11.8 | 12.5 | 15 | 19.4 |
|---|---|---|---|---|---|---|---|
| Predicted, firmware as is | 2.02 | 1.86 | 0 | **1.34** | **1.32** | **1.07** | **0.78** |
| B_old, L / R (first sample **1.92 s**) | 1.36 / 1.52 | 1.54 / 1.38 | 0 / 0 | 1.43 / 1.57 | 1.28 / 1.42 | 1.09 / 1.12 | 0.80 / 0.80 |
| B_fix, L / R (first sample **1.40 s**) | 0.32 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |

- **Criterion 3, old side:** B_old mean over 12–13 s is **1.29 / 1.31** (limit ≥ 0.6). **Restart confirmed.** The left PID output jumped to +1.0 on the first zero command after the silence.
- **Criterion 3, fixed side:** B_fix maximum over 11.5–19.5 s is **0.000 / 0.000** (limit ≤ 0.4). **Pass.** The PID output was exactly 0 over that window.
- **Late starts:** both runs started late. B_old's late start shortened its step to about 4.1 s, which explains its low 6.3 and 7.2 s values; with a shorter step the restart can only be smaller, so if anything it's understated. The user chose to keep B_fix, because the criterion window (11.5–19.5 s) is timed by the script well after the step.
- **Gain reset before B_old:** gains were re-sent to clear the PID state left over from A_old. That wasn't in the plan.

### Run C: reverse kick (kp 0.2, ki 1.0, kd 0.01, `control_mode` 1)

| t (s) | 1.5 | 2 | 3 | 5.5 | Minimum over 1.0–1.6 s |
|---|---|---|---|---|---|
| Predicted, firmware as is | 6.88 | 10.09 | 10.0 | 1.25 | −2.45 |
| C_fix, L / R (first sample 0.013 s) | 9.31 / 9.15 | 10.15 / 10.17 | 10.09 / 9.77 | 0.32 / 0.16 | **0.00 / 0.00** |
| Predicted, fixed | 9.76 | 10.05 | 10.0 | 0.15 | 0.0 |

- **Criterion 4, fixed side:** **pass**, with the limit at ≥ −0.3.
- **Old side:** C_old **was not run**. The first test (`../results/REPORT.md`, run 4) measured −2.24 / −2.25 on the original firmware.

### Run D: regression, P only (kp 0.6, ki 0, kd 0, `control_mode` 1)

D_fix is **invalid**. The first sample came at 2.84 s, and the independent listener shows the wheels moved for only 2.2 s, so commands were delayed too. Once moving, it held about 8.95 rad/s. D_old **was not run**, so criterion 6 isn't judged.

### Run E: default gains in `control_mode` 2 (kp 0.1, ki 0, kd 0.01)

| t (s) | 1.5 | 2 | 3 | 5.5 |
|---|---|---|---|---|
| Predicted, firmware as is | 7.96 | 8.29 | 8.31 | 0.06 |
| Predicted, fixed | 8.11 | 8.30 | 8.32 | 0.01 |
| E_fix, L / R (battery 9.55 V) | 7.00 / 7.32 | 7.05 / 7.39 | 7.19 / 7.66 | 0 / 0 |
| `tune_kp01`, L / R: original firmware, battery 10.9 V | 7.34 / 7.57 | 7.56 / 8.10 | 7.71 / 8.20 | 0 / 0 |

- **Criterion 7 isn't judged.** E_old was not run on the old debug build. `tune_kp01` has the same gains and command, but it ran on the release build with a **fresh battery** (10.9 V against 9.55 V), so the 0.3–0.5 rad/s difference can't be separated from the voltage change.
- **Prediction gap:** the robot is below prediction in both cases. The plan expected this: the model uses the run-5 calibration, and the robot has since been recalibrated.

### Run F: stop failure in `control_mode` 2 (kp 0.3, ki 0.3, kd 0)

| t (s) | 1.5 | 2 | 3 | 5.5 | 8 | 11.9 |
|---|---|---|---|---|---|---|
| Predicted, firmware as is | 5.51 | 6.39 | 7.35 | **2.26** | 0.28 | 0.02 |
| F_fix, L / R (first sample 0.002 s) | 7.70 / 7.96 | 7.86 / 7.86 | 7.95 / 7.95 | 0.16 / 0 | 0 / 0 | 0 / 0 |
| Predicted, fixed | 8.11 | 8.07 | 8.03 | −0.04 | ≈0 | ≈0 |

- **Criterion 8, fixed side:** F_fix mean over 5.5–6.0 s is **0.083 / 0.000** (limit ≤ 0.5). **Pass.**
- **Old side:** F_old **was not run**, so the comparison isn't made.

### Criterion 9: `pid_updated`

Sending the integer 1 to `left_wheel.kp`, after a successful double set:

| Build | Response | Value afterwards |
|---|---|---|
| Old controller | `Setting parameter failed: Type mismatch` | Unchanged (0.6) |
| Fixed | `Setting parameter failed: Type mismatch` | Unchanged (0.6) |

- **Passes as written, but doesn't tell the builds apart.** The micro-ROS parameter server rejects the wrong type before the firmware's callback runs.
- **Contradicts the plan:** the plan expected the old firmware to report success; it didn't.
- **Evidence for the fix:** code review only. See `ISSUE_param_callback.md`.

### Pass/fail summary

| # | Criterion | Result |
|---|---|---|
| 1 | Cause measured (A_old) | Positive peak and positive mean pass. **The −1.0-within-30-ms check is not met as written (+39 ms).** |
| 2 | Stop fixed (A_fix) | **Pass** |
| 3 | Restart: confirmed on old, fixed on new | **Pass / Pass** |
| 4 | Kick fixed (C_fix ≥ −0.3) | **Pass.** C_old not run |
| 5 | Climb fixed (A_fix at 3 s ≥ 8.0) | **Pass** |
| 6 | No regression (D) | **Not judged:** D_fix invalid, D_old not run |
| 7 | Defaults (E) | **Not judged:** E_old not run (`tune_kp01` is confounded by the battery change) |
| 8 | Default mode (F_fix ≤ 0.5) | **Pass.** F_old not run |
| 9 | `pid_updated` | Passes, but **the test can't tell the builds apart** |

### Battery voltage by block

| Block | Volts |
|---|---|
| Phase 0 (06 Nov) | 9.80–9.93 |
| Old debug build, A_old and B_old | 9.79–9.86 before, 9.83 after |
| Fixed debug build (10 Nov), before A_fix | 9.71–9.73 |
| Fixed debug build, during the block | 9.65 → 9.63 → 9.59 → 9.57 → 9.55 |
| Fixed debug build, after F_fix | 9.37 |
| After battery swap, tuning on the original firmware | 10.88–11.12 |

## 5. Differences from the plan

1. **Late starts:** 5 of 12 runs started late because DDS discovery delayed the first `/motor_vel` sample, and in D_fix also the commands. From A_fix onwards each run was checked against a 0.9 s limit set before seeing data. An optional script fix is described in `RESUME.md`.
2. **Gains re-sent before B_old,** to clear PID state left from A_old.
3. **Extra recordings:** every run from the A_fix repeat onwards also recorded the debug console (`*_console.txt`, cleaned copy `*_console_clean.txt`) and an independent listen-only `/motor_vel` log (`*_tail.csv`).
4. **Run order changed:** the old-firmware block (C_old to F_old) and the D_fix repeat were not run, because the user stopped to get back to other lab work.
5. **Final firmware:** the robot runs the original release firmware, not the fixed build, because of the unexplained hang. The gains are the new tuned set (section 7), not the backup.
6. **Operator error during diagnosis:** during the hang investigation the assistant read `/dev/ttyACM1` (the micro-ROS link) by mistake, thinking it was the debug console. It also ran `stty` on that port, but only after the Pico had already gone silent. The real debug console is `/dev/mbot_debug` (`ttyACM0`), and `tools/console.py` now refuses the micro-ROS port.
7. **Time gap:** the work ran over two sessions, 6 and 10 November. The Pi rebooted in between, and temporary helper scripts were lost and recreated in `tools/`.

## 6. Open problem: the fixed debug build went silent

| | First event | Second event |
|---|---|---|
| When | 10 Nov, 09:59, during the first A_fix attempt | 10 Nov, between 10:31 and 10:47 |
| What happened | `/motor_vel` and `/battery_adc` stopped at file time 9.5 s, about 3.5 s after the wheels stopped, while zero commands were still being published | The Pico connected at 10:31:20 and was silent by 10:47 |
| Robot state | Running a test | No test was running |
| State afterwards | The agent stayed active and the node still appeared in the ROS graph, but no messages flowed. Parameter reads failed | "Node not found" |
| Recovery | User reflashed the same image, and everything came back | User flashed the original firmware |

- **Caution about the second event:** the user also swapped the battery around then, and the exact timing relative to the 10:31 connection is unknown. It may not be a firmware hang at all.
- **Original firmware for comparison:** it stayed responsive through the whole first test (6 Nov) and through Phase 1. Its later runs on 10 Nov (`tune_*`) were also clean, but that's too short a time to compare reliably.
- **Debug console:** it was recorded during the 6 later fixed-firmware runs (A_fix repeat to F_fix) and showed no errors. It wasn't being recorded during either event.
- **Untested hypotheses:**
  - A fault in the new code. It runs `mbot_controller_reset()` from the timer interrupt every stale tick, and `apply_gains()` disables interrupts in the parameter callback, though no gain change happened during the first event.
  - A USB or agent fault.
  - A power fault.
- **Next step:** soak-test both images idle for 30 minutes or more with `tools/console.py` recording `/dev/mbot_debug` and `tools/vel_check.py` checking periodically. See `RESUME.md`.

## 7. Robot state at the end, and the tuning result

**Firmware:** the original release, `54d37fb` (`~/fw_backup/mbot_classic_ros_54d37fb.uf2`), flashed by the user on 10 Nov.

**Gains:** the original gains were restored first and checked (`params_after.txt` is identical to `params_backup.txt`). FRAM had held kp 0.3, ki 0.3 from F_fix, which would trigger the stop failure on this firmware.

The user then asked for a quick tune. With **ki = 0** none of the bugs apply. These are runs at 8 rad/s for 4 s in `control_mode` 2 with kd 0.01, on a fresh battery (10.9–11.0 V):

| kp | Mean error 2–5 s, L / R | Spread 2–5 s, L / R | Time to 90 %, L / R | Peak, L / R | Stopped cleanly |
|---|---|---|---|---|---|
| 0.1 (old default) | +0.30 / −0.10 | 0.113 / 0.096 | 0.41 / 0.33 s | 8.02 / 8.34 | Yes |
| 0.3 (late start; 3–5 s window) | +0.15 / −0.03 | 0.110 / 0.107 | 0.37 / 0.33 s | 8.13 / 8.32 | Yes |
| **0.6 (chosen)** | **+0.08 / −0.03** | 0.129 / 0.100 | **0.29 / 0.29 s** | 8.17 / 8.29 | Yes |

**Set and read back** (`params_final_tuned.txt`): `control_mode` 2, both wheels kp 0.6, ki 0.0, kd 0.01, tf 0.1. Plots are `compare_tune_kp01_*.png` and `compare_tune_kp06_*.png`.

Limits of this tuning:
- **Untested conditions:** lower speeds, direction reversals and loaded driving.
- **Original firmware still has the bugs:** don't add `ki` > 0 here. Ramp large steps, and don't rely on zero commands alone to stop the robot when ki > 0.
- **Restoring the old defaults:** use the exact strings in `params_backup.txt`.

## 8. Out of scope, follow-ups (not tested)

- **Feedforward polarity order:** the firmware computes `calibrated_pwm_from_vel_cmd(polarity·ω)` instead of `polarity·calibrated_pwm_from_vel_cmd(ω)`. E and F ran below the model's prediction, but the model also uses the old calibration and the battery was low, so these runs say nothing specific about this suspected bug.
- **Least-squares point count** in `tests/mbot_calibrate_classic.c`.

## 9. Files

All in `results_fix/`:

| File | Contents |
|---|---|
| `<run>_left.csv`, `<run>_right.csv` | Run data. Columns `t, ref, w_hat`; the left file also has `u_pid` (debug builds only). An empty `ref` means nothing was published |
| `<run>_tail.csv` | Independent listen-only `/motor_vel` log (`mono, left, right`) |
| `<run>_console*.txt` | Debug console capture |
| `compare_<run>_<wheel>.png` | Robot data against the simulator |
| `params_<run>.txt` | Gains read back before each run |
| `params_backup.txt`, `params_after.txt`, `params_final_tuned.txt` | Original gains, restore check, final tuned gains |
| `predictions.txt` | Predictions fixed before any run (SHA-256 `aec11b53…`) |
| `host_test.txt` | Host test output |
| `criterion9_old.txt`, `criterion9_fix.txt` | Integer parameter test on each build |
| `battery_*.txt` | Battery readings |
| `*_build*.txt`, `*_sha.txt`, `*_commit.txt`, `*.log` | Build records |
| `tools/` | Helper scripts used for the runs; usage in `RESUME.md` |
| `ISSUE_wheel_pid_saturation.md`, `ISSUE_param_callback.md`, `PR_DESCRIPTION.md` | Drafts, **not posted** |
