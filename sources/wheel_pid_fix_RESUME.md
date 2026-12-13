# Resuming the wheel-PID fix work

Read `REPORT_FIX.md` first. This file is the checklist for picking the work up again.

## State when paused (2026-11-10)

| Item | State |
|---|---|
| Firmware on the Pico | Original release `54d37fb` (`~/fw_backup/mbot_classic_ros_54d37fb.uf2`) |
| Gains in FRAM | Tuned for normal use: `control_mode` 2, kp 0.6, ki 0.0, kd 0.01, tf 0.1 on both wheels (`params_final_tuned.txt`) |
| Original gains | `params_backup.txt` (`control_mode` 2, kp 0.1, ki 0, kd 0.01, tf 0.1). Restore with the exact strings in that file |
| Branch | `~/mbot_firmware_ros`, `fix/wheel-pid-saturation`, 6 commits, **not pushed**. Your untracked `Checkpoint 1/` folder is untouched |
| Images | Old controller debug: `~/fw_backup/mbot_classic_ros_debug_old_956807e.uf2`. Fixed debug: `~/mbot_firmware_ros/build_debug_fix/`. Fixed release: `~/mbot_firmware_ros/build/` |
| Build folders | `build_debug_old/` and `build_debug_fix/` are excluded in `.git/info/exclude`. **Don't rebuild `build_debug_old/`**: it would now build the fixed source |

## What's left, in order

1. **Investigate the silence (section 6 of the report)** before anything else on the fixed build.
   - Flash the fixed debug image.
   - Leave the robot idle for 30 minutes or more.
   - Meanwhile, record `/dev/mbot_debug` with `tools/console.py`, and run `tools/vel_check.py` every minute or so.
   - Repeat with the original image. If only the fixed build goes silent, the bug is in the new code.
2. **D_fix repeat** (fixed debug build, `control_mode` 1, kp 0.6, ki 0, kd 0): `--speed 10 --hold 4 --post 1`.
3. **Old-firmware block:**
   - Flash `~/fw_backup/mbot_classic_ros_debug_old_956807e.uf2`.
   - Run C_old, D_old, E_old and F_old with the plan's commands.
   - Optionally run B_old again cleanly, as `B_old_rerun`.
   - Keep the battery voltage similar to the fixed block. Those runs were at 9.4–9.7 V, so either recharge both blocks or rerun the fixed block on the new battery too.
4. **Judge criteria 4 (old side), 6, 7 and 8** exactly as written in the plan, and update `REPORT_FIX.md` and `PR_DESCRIPTION.md`.
5. **Finish Phase 4:** choose the firmware, restore or keep the gains, and save `params_after.txt` again. Push and open the PR only if you decide to.

Each run that moves the robot needs a person watching and about 1 m of clear floor. Flashing needs `sudo`, so you run it yourself:
`! sudo mbot-upload-firmware flash <file.uf2>`.

## How to run a test

Run these from `~/mbot_wheel_model`, with the usual ROS environment:

```bash
source /opt/ros/jazzy/setup.bash; source ~/mbot_ws/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# set + verify gains, record debug console and an independent log, run:
bash results_fix/tools/run.sh D_fix 7 1 0.6 0.0 0.0 -- --speed 10 --hold 4 --post 1
python3 results_fix/tools/an.py D_fix 1.5,2,3,5.5          # speeds at probe times
python3 compare_robot.py results_fix/D_fix_left.csv --wheel left --kp 0.6 --ki 0 --kd 0
python3 results_fix/tools/vel_check.py                      # link alive? wheels stopped?
```

- `run.sh` arguments are NAME, DURATION_S, MODE, KP, KI, KD, `--`, then the `robot_step_test.py` arguments. It refuses to run if any gain doesn't read back correctly.
- **Check the first-sample time** that `an.py` prints. Over 0.9 s means DDS discovery ate the lead-in, and file-time criteria aren't valid.
- **Optional script fix for late starts, not made:** have `robot_step_test.py` wait until `/motor_vel` is arriving and its `/motor_vel_cmd` publisher has matched the firmware's subscriber before starting its clock. That would end the late starts. It's a deviation from the plan's scripts, so record it if you make it.
- **Never read `/dev/mbot_microros` (`ttyACM1`):** it's the agent's link. The debug console is `/dev/mbot_debug`.

## Notes

- Send doubles as `0.0`, not `0`. An integer is rejected with "Type mismatch".
- On the old controller, re-send the gains before each run. That rebuilds the PID and clears any leftover state, which the old firmware never resets on its own.
- The predictions in `predictions.txt` are fixed and must not be changed. The E and F predictions use the run-5 calibration, so judge those runs qualitatively.
