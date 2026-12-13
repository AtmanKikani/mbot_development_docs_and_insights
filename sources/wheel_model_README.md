# MBot wheel-speed loop model

Python model of one MBot wheel plus a line-by-line copy of the firmware's 100 Hz speed loop:
FF line → RCLib PID → PWM low-pass filter → wheel.

## Files

- `fit_plant.py`: rebuilds `plant_params.json` from calibration logs (`python fit_plant.py data/run*.txt > plant_params.json`)
- `mbot_wheel_sim.py`: the plant, the RCLib filters and `simulate()`
- `run_tests.py`: compares FF only, PID only and FF + PID on five test commands, and writes `mode_comparison.png`

## Examples

```
python run_tests.py                                  # firmware as flashed
python run_tests.py --ff correct --no-bug            # fixed calibration fit and FF polarity order
python run_tests.py --ff correct --no-bug --kp 0.2 --ki 1.0 --kd 0
python run_tests.py --robot my_step.csv              # overlay a robot recording on the step test
```

The robot CSV needs a header `t,ref,w_hat`:
- `t`: time in seconds from the command
- `ref`: commanded wheel speed in rad/s
- `w_hat`: `/motor_vel` for that wheel

Use the firmware's wheel frame: the left wheel is positive forward, the right wheel is negative forward.

## Robot tests

- `TEST_PLAN.md`: the first hardware test (already done; results in your `results/` folder).
- `FIX_AND_VERIFY_PLAN.md`: plan for a Claude Code agent to measure the cause, apply the fix, and
  verify it on the robot.
- `predictions.py`: model predictions for that plan, for the firmware as it is and for the fix.
- `firmware_fix/`: reference fix (`wheel_pid.c/.h`) and a host test against RCLib
  (`./build_host_test.sh ~/mbot_firmware_ros`).
- `robot_step_test.py`: profiles built from --pre/--hold/--post/--silence/--resume. It subscribes
  best-effort, Ctrl-C sends zeros, and it records `u_pid` from debug builds.
- `compare_robot.py`: replays a recorded CSV through the simulator (`--pid rclib|fixed|both`),
  including the firmware's 1 s timeout.
