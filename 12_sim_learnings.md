# Sim learnings: MBot physics, delays and characterisation

Everything measured about how this robot moves, senses and lags, and what that means for a simulator or controller.
Written 2026-12-15, covering 2026-11-06 to 2026-12-15. Robot: `mbot-AM-team5-aukikani`. **Other MBots need their own numbers** (section 10).

**Status tags:** **[M]** measured on the robot. **[F]** fitted so that a model matches robot data. **[C]** read from code. **[I]** inferred, not tested directly. **[A]** assumed.
Where this file and an older doc disagree, this one is newer. Raw evidence: section 11.

## 1. Copy these into a simulator

| Parameter | Value | Tag |
|---|---|---|
| Wheel radius r | 0.04172 m | M |
| Half track B (base radius) | 0.08695 m | M |
| Forward top speed at 9.45 V loaded | L 0.652, R 0.619 m/s | M |
| Top speed at other voltages | multiply by (V - 1.0) / 8.45, V = **loaded** voltage | M at 9.8, 10.35 and 10.5 V |
| Sag, idle to driving | 0.22-0.27 V | M |
| Command to wheel speed | dead time 0.035 s, then first-order lag 0.03 s | F |
| Firmware loop | 100 Hz | M |
| Firmware speed cap | both wheels scaled together at 0.95 x top speed | C, M |
| `/cmd_vel` from our controllers | 20 Hz | M |
| `/odom` | 18 Hz, worst gap 65 ms | M |
| `/odom` delay | 0.04 s | F, loosely |
| Straight-line pull | curves right about 1.4 deg/m without feedback (right wheel 0.42% slow on the ground) | M, model F |
| Wheel slip | none, inside the limits in section 5 | M |
| Outline from the axle midpoint | x -0.126 to +0.054 m, body y +-0.083 m, wheels y +-0.100 m | from the CAD meshes, not measured |

```
wL = (v - B*w) / r          wR = (v + B*w) / r            # rad/s, forward positive
top_i(V) = top_i(9.45 V) * (V - 1.0) / 8.45
k = min(1, 0.95*topL/|vL|, 0.95*topR/|vR|)                # scale BOTH wheels: the curvature is kept
wheel speed: wait 0.035 s, then dv/dt = (k*v_cmd - v) / 0.03, limited to +-top_i(V)
```

## 2. Wheels and motors

### Top speed
| Loaded voltage | Left | Right | Source |
|---|---|---|---|
| 9.27-9.56 V (9.8 V idle) | 0.652 m/s | 0.619 m/s | plateau at saturation, 2026-12-13 |
| 10.5 V | model x 0.99 | model x 1.01 | duty about 0.90, scaled to full duty, 2026-12-15 |
| 10.35 V | model x 1.00 | model x 1.02 | same method |

- **The voltage model holds within about 2% from 9.45 to 10.5 V.** Not tested below 9.3 V or above 10.6 V loaded.
- **The right wheel is about 5% weaker.** On a CCW course it is also the outer wheel in most turns, so it usually sets the speed limit.
- Turning costs speed: the outer wheel does v + B*|w|, so on a curve v <= top / (1 + B*|curvature|). At a 0.3 m radius that takes 22% off.
- The 1.0 V offset is a guess. The November sweeps start moving at 0.05-0.09 duty, which suggests 0.5-0.9 V **[I]**. Between 9.45 and 10.5 V the difference is under 1%.
- **Backward is probably 11-15% faster than forward [I].** November full-duty sweeps: L 0.697 forward / 0.773 backward, R 0.664 / 0.765 m/s, battery voltage not recorded. The firmware assumes equal, which is safe but slow in reverse.

### Duty and dead zone
- Speed against duty is straight above 0.3 duty (fit error under 0.2 rad/s, November sweeps). Below about 0.05 duty the wheels barely move.
- Steady 0.65 m/s at 10.4-10.5 V takes 0.90-1.0 duty. There is little left for corrections at race speed.
- `/motor_pwm` is the controller output **before** the driver clips it, so values above 1 mean saturation (1.24 seen at launch).
- In the final in-place turn, commands of 0.4-1.3 rad/s gave uneven motion: near 0, then up to 1.7 rad/s (one run). Expect jerky, imprecise slow turns. The RTR controller uses a 0.15 rad/s minimum.

### How it stops
- Duty 0 **brakes** (windings shorted); it doesn't coast. Negative duty while still rolling brakes harder.
- Velocity-mode stops go through the wheel PID, so a speed step to 0 is the hardest stop. In November that tipped the robot over from 0.8 m/s. The front nub was added later.

## 3. Delays and lags

| Stage | Value | Tag |
|---|---|---|
| Controller tick | 50 ms, so a command is 0-50 ms late | M |
| Command to wheel: dead time | L 0.03 s, R 0.04-0.05 s | F, 2 runs |
| Command to wheel: lag after that | 0.02-0.03 s | F, 2 runs |
| Same thing as a single lag | 0.07 s | F, drive check 2026-12-13 |
| Bare motor (no controller) | L 0.046 s, R 0.029 s | F, November 0.2-duty steps |
| PWM low-pass in firmware | 0.20 s | C |
| Wheels stopped after a zero command | about 0.1 s | M |
| `/odom` spacing | 56 ms typical, 65 ms worst | M |
| Pose age assumed by the race controller | time since arrival + 0.05 s | A |
| Firmware command timeout | 1.0 s, then PWM 0 | C, M |
| Battery filter for the speed model | 0.5 s | C |
| Lidar scan | about 100 ms; at 3 rad/s the robot turns 17 deg during one scan | M |

- **The 0.20 s PWM filter is not the lag you see.** Feedforward and PID push through it, so the closed loop responds in 0.05-0.08 s. Using 0.20 s in the simulator made it overshoot stops by 5-7 cm that the robot didn't.
- **The two lag models agree in total** (0.055-0.08 s against 0.07 s). Use dead time + lag for race tracking; the single lag is fine for slow driving.
- **Distance cost:** 0.1 s of total delay at 0.65 m/s is 6.5 cm. Predict the pose ahead before steering or braking.
- Latency compensation in simulation cut the pure pursuit stop error from 8.8 to 2.2 cm.

## 4. Battery
- Full is about 11.1 V idle; runs so far used 11.15 V down to 9.4 V.
- Sag while racing: 10.75 to 10.53 V, and 10.63 to 10.36 V with harder acceleration (lowest 10.03 V). It recovers within a couple of seconds.
- **Plans made at idle voltage are optimistic.** The race controller plans from the idle reading, one reason real runs take 0.4-0.7 s longer than its "planned" time.
- On the Event 1 racing line, 10.8 to 9.7 V loaded costs about 1.1 s in the optimiser: roughly **0.1 s per 0.1 V**.

## 5. Grip, braking and acceleration
| Test | Result |
|---|---|
| Spins up to 3 rad/s | no slip; 0.00% systematic, 0.55 deg/turn random |
| Braking at 1 m/s^2 from 0.6 m/s | clean; stops 1-2 cm late |
| Braking at 3 m/s^2 from 0.6 m/s | no measurable slip; stops **5-7 cm late** from delay, not skidding |
| Cornering in race runs | peak 1.2-1.4 m/s^2 sideways; no sign of slip in the heading comparison (section 6) |
| Launch to 0.5 m/s | 0.42 s with the acceleration limit at 1.5 **and** at 2.5 m/s^2 |
| Peak acceleration reached | 1.7 and 2.1 m/s^2 at those two settings |

- **Raising the acceleration limit barely helps:** the launch was no faster. Duty is already at its limit there.
- Not tested: grip above 1.4 m/s^2 sideways, braking from full speed on a full battery, or anything with the forklift fitted.

## 6. Heading and distance sensing

**Gyro**
- Reads low: multiply by 1.00409 (CCW) and 1.00259 (CW), for the gyro integrated in firmware.
- Bias wanders from -0.1 to -0.6 mrad/s between trials; -1.13 mrad/s was seen just after start-up, settling in about 15 s. **Keep the robot still for 15-20 s before a run.**
- White noise 2.6e-4 rad/s/rt-Hz: negligible. It clips at 250 deg/s (4.36 rad/s), and the wheels could spin the robot at about 7 rad/s, so cap turns (races use 3.5).

**Fused heading on `/odom`** (replayed on recorded data)
- Spins -0.02 +- 0.05 deg/turn; no drift while still. Raw gyro: -1.27 deg/turn.

**The "4 degree yaw gap" is mostly explained [I].** `/gyrodom` is the uncorrected gyro, so it should differ from `/odom`:

| Run | Turned CCW / CW | Gap predicted from the gyro scale | Gap measured |
|---|---|---|---|
| 2026-12-15, 11.01 s | 469 / 118 deg | 1.61 deg | 1.77 deg |
| 2026-12-15, 9.99 s | 440 / 94 deg | 1.56 deg | 1.67 deg |

The 3.4 deg gap on 2026-12-13 fits the same 1.6 deg plus raw drift (about 1 deg/min) since the reset. There was no bag, so that part can't be checked. **Judge runs by `/odom`, not `/gyrodom`.**

**Distance**
- Forward distance reads 0.69% short (2 runs), about 4 cm over the racing line. Not corrected: the one backward run disagreed.
- One encoder tick is 0.07 mm of travel. In a 10 ms sample one tick reads as 7 mm/s, so slow speeds look noisy.

**Against the real world**
- Race, 2026-12-13: odometry matched the real end position within about 0.5 cm over 7.3 m (measured by hand).
- 2026-12-15: Atman saw about 4 cm and 10 deg; odometry said 4.5 cm and 9.3 deg (by eye).
- **Heading error is what hurts:** 1 deg is 1.7 cm per metre travelled.

**Not usable here:** compass (2-6 deg RMS, 70 deg near another MBot), BHI160 game rotation vector (2% low), accelerometer for position.

## 7. Message timing
- micro-ROS carries about 260-300 messages/s in total, whatever their size. **Each new topic slows all the others.**
- Rates seen in race bags: `/motor_vel` 72 Hz, `/motor_pwm` about 36 Hz, `/odom` 18 Hz, `/battery_adc` about 3 Hz.
- Firmware loop timing varies: 8.5% of ticks are more than 0.2 ms off. Use the measured dt. Assuming 10 ms once made odometry 6% short.
- Firmware topics are best-effort: a reliable subscriber gets nothing.

## 8. Does the simulator match the robot?

| Run | Simulated | Real | Prediction made |
|---|---|---|---|
| Pure pursuit, precise | 44.1 s | 44.5 s | before |
| Pure pursuit, race at 0.5 m/s | 15.7 s | 15.9 s | before |
| Pure pursuit, full race | 15.0-15.2 s | 15.4 s | before |
| Racing line, 8 cm, 60% speed | 17.0 s | 16.98 s | after |
| Racing line, 8 cm, full speed | 10.8 s; 10.7-11.0 s calibrated | 11.01 s | before; after |
| Racing line, 5 cm, fast settings | 9.86 s; 10.02 s with the real battery voltage | 9.99 s | before; after |

- **Lap time: trust it to about 3%**, and expect the robot to be slightly slower than predicted.
- **Path tracking:** simulated worst error 1.1-1.2 cm. Real: 0.8 cm RMS, 2.2 cm worst, in the last tight bend on both full-speed runs.
- **Finish: the simulator is too kind.** It predicted 3 cm and 7-9 deg; odometry gave 4.2-4.5 cm and 9-14 deg.
- **Stopping after a straight: too pessimistic.** The pure pursuit simulator overshoots by 2-3 cm where the robot crept in.

**Which simulator for what** (labs `mbot_nav`, real controller code in both)
| Tool | Use | Notes |
|---|---|---|
| `controller_sim` | RTR and pure pursuit | single lag, default 0.1 s; knows about the right-hand pull |
| `raceline_sim` | racing line with random errors | defaults are older guesses; **pass the calibrated values below** |

```bash
ros2 run mbot_nav raceline_sim file=<line.csv> runs=800 vbat=<idle V> sag=0.25 dead=0.035 tau=0.03 odom_delay=0.04
```
Neither one models slip, lidar, the dead zone or jerky slow turns.

## 9. What simulation taught us
1. **The path beats the speed.** The racing line cut the distance by 26% (7.32 to 5.43 m). A fresh battery adds about 12% speed.
2. **Planned gap is not real gap.** Errors use up about 2 cm: the 5 cm line typically leaves 2.8 cm and about 0.9 cm in the worst 5% of runs.
3. **Placement matters more than control.** Aiming 1.5 deg off at the start raises cone hits from 5% to 44% on the 4 cm line. A 1.2% gyro error raises them to 24%.
4. **Small gaps buy little time.** 5 to 3 cm saves 0.2 s and takes hits from 1% to 22%.
5. **Pure pursuit cuts corners** by up to 9 cm at race speed. Following the line's curvature directly keeps it within about 2 cm.
6. **Don't finish in a tight curve.** The line turned 20 deg in its last 2 cm, so stopping slightly early left a large heading error.

**The hit rates rest on assumed errors [A]:** start 5 mm and 0.5 deg, cones 8 mm, gyro 0.3%, distance 0.4%, top speed 3%. Use them to compare lines, not as real probabilities.

**Assumptions that were wrong, and what corrected them**
| We assumed | It was | Found by |
|---|---|---|
| Wheel lag 0.2 s (the PWM filter) | 0.05-0.08 s | fitting logged commands to wheel speed |
| Cones 10 cm wide | 7 cm | measuring one |
| Loop period 10 ms | 10.6 ms at the time | odometry 6% short |
| Planning at idle voltage is fine | 0.22-0.27 V too high | bag of a race run |
| More acceleration means a faster launch | no change | comparing two bags |
| Wheel yaw rate would help the heading filter | it's noisier than the gyro | replaying recorded data |
| Lidar rays stored in time order | newest first, centred on the stamp | deskew sweep (CP2) |

## 10. Characterising a robot
- Automated, about 10 minutes, no tape: `~/mbot_firmware_ros/tools/characterisation/robot_characterise.py`, then `fw_drive_check.py`. Guide: `sources/firmware_characterisation_strategy.md`. **The first has never been run with the robot moving.**
- From a race bag: `~/mbot_ros_labs/Competition/racelines/analyse_run.py <bag> <line.csv>` gives dead time, lag, duty, sag and tracking error.
- Redo it after fitting the forklift: mass changes acceleration, braking and probably top speed.

**Still unknown, most useful first**
1. Real heading error after a race: match stationary lidar scans from before and after with `scan_match.py`.
2. True `/odom` delay: it has only been fitted through lap time.
3. Backward top speed, and forward top speed above 10.6 V.
4. Real robot outline, with a ruler. It sets every clearance.
5. Distance scale in both directions (the 0.69%).
6. Wheel heading from `/motor_vel` came out 3.5-4.3 deg below the fused heading over a race. It may be missed samples, or tyre scrub in fast turns.
7. Grip limit, and everything with the forklift fitted.
8. Why the firmware once went silent (2026-12-13); needed a reset.

## 11. Where the evidence is
**None of the data below is in git:** copy it from the Pi (about 260 MB). Fresh clones of the repos were built and run on 2026-12-15 without it.

**Live wheel controller** (read 2026-12-15): `control_mode` 2 (feedforward + PID), both wheels kp 0.6, ki 0, kd 0.01, tf 0.1. The feedforward slopes are stored only on the control board; `plant_params.json` has the November values, which may have been replaced since. The firmware prints the live ones on the debug console at boot.

| Topic | Location |
|---|---|
| Race runs, 2026-12-13 and 12-15 | `~/mbot_ros_labs/Competition/rpp_runs/`: logs; bags `raceline_2`, `raceline_3` |
| Top speed, braking, gyro, spins | `~/mbot_ros_labs/Competition/imu_cal/`, `sources/imu_cal_data_README.md` |
| Wheel scaling and heading checks | `~/mbot_ros_labs/Competition/fw_checks/` |
| Motor model, stopping | `sources/firmware_MOTOR_MODEL.md` |
| Motor sweeps, bare motor lag | `~/mbot_wheel_model/plant_params.json` |
| Heading filter design | `03_odometry_imu_fusion.md` |
| Controllers and run-by-run history | `05_planning_and_control.md` |

## 12. Full simulator `mbot_sim` (2026-12-16, laptop: `/home/aechmon/mbot_home/mbot_sim`, see its README)
**Simulated against real.** Same binaries and parameters, battery voltage from each log, 5 runs each. The motor model was fitted on the last two, so only the first four are a test.

| Run | Robot | `mbot_sim` |
|---|---|---|
| Pure pursuit, precise | 44.5 s | 44.3 s |
| Pure pursuit, race 0.5 m/s | 15.9 s | 15.7 s |
| Pure pursuit, full race | 15.4 s | 15.4 s |
| Racing line, 8 cm, 60% | 16.98 s | 17.08 s |
| Racing line, 8 cm (fitted) | 11.01 s | 11.02 s |
| Racing line, 5 cm, fast (fitted) | 9.99 s | 9.96 s |

**New facts from the recorded data**
- **The lidar ran at 7.6 Hz, not 10 Hz, on our own CP2 live run** (131 ms per scan; the course bags have 95-97 ms). Deskew and stationary-scan timing should read the period from the messages. Why ours is slower isn't known.
- **The lidar reads about 0.8% long** (22 straight legs of the live run against taped wheel distance, standard error 0.1%).
- **Maze cells are about 62.6 cm, not 61 cm:** the CP1 maze, corrected for that lidar scale. The two course mazes fit within about 1-2% of that. Event 1's path is announced in feet, so it stays 61 cm.
- **Lidar dropouts come in fixed patches:** 5-9% of rays are missing most of the time, next to each other, and the median ray never drops. Corrupted ranges (>3 cm off) sit almost only on edges.
- Motor model fitted to race bags: time constants L 0.046 / R 0.030 s, close to the November sweeps.
- In races the robot turned 0.9% more than its wheels say (two runs); this is item 6 of "Still unknown", seen again.

**What the simulator says (not yet checked on the robot)**
- Event 1, 40 randomised robots, fast racing line: 9.4-11.0 s, no contact; end about 4 cm and 14 deg off, so usually 75 of 100 pose points.
- Event 1, precise mode with our SLAM, 8 randomised robots: 43-44 s, end 1.3 cm (median), 7 of 8 runs the full 300 points.
- Event 3 is possible: a driver that knows every true position makes all four stacks in 266 s. With randomisation it got the full 400 points in 7 of 12 runs; the misses followed wall contact.
- **Event 3 layout traps** (positions read off the course picture): the fork tips reach 20 cm ahead of the axle, so the robot can't turn on the spot in front of the red boxes by the walls. The posts beside the two lower reds leave about 7 cm for half a robot (8-10 cm): come in about 12 deg off square.
- **Fork tolerance:** up to 10 mm sideways and 12 deg of heading still picked up, because the box slides and lines itself up; 13 mm pushes it away. Lift 2-6 mm goes in, 0 and 8 mm don't. Rests on assumed crate mass, friction and slot height, and doesn't hold for a box against a wall.
- AprilTags (54 mm, our `decimate: 4`) are read to about 1.2 m square on and 0.9 m at an angle. Square on, the yaw is the weakest number. Our camera isn't calibrated, so real distance errors are unknown.
- **SLAM in the CP1 maze:** 6 of 6 runs finished (2 nominal, 4 randomised). Map precision 0.99, recall at least 0.995; end error 2.7 cm median, 6.3 cm worst. **Corrected 2026-12-16: that is the robot's true end position while driving on odometry, not SLAM's error.** SLAM's own pose, replayed on ten longer simulated drives (`sim-v2`): median 4.1 cm, worst 45 cm (`13_...`).

**Reported by the simulator's agent, no saved result files found (2026-12-16)**
- Event 2: a driver that knows the true map completed 958 of 960 patrols without contact, over 8 kinds of random maze (saved: `mbot_sim/docs/event2_maze_sweep.txt`). It shows the mazes are drivable, not that our explorer works.
- Random mazes have no loops in 93% of cases by default (500 checked). Atman: loops are unrealistic in the competition; set `loops` to test them.
- One pick and stack with true positions known: 12 of 12 at level 1, 10 of 12 at level 2.
- AprilTags through the real `apriltag_ros`: 0.2993 m read at a true 0.300 m, about 120 ms delay.
- Lidar differences left: fewer identical neighbouring readings than the robot (0.31 against 0.41-0.50), and no rays that are always missing.

**Robot outline** (from `MBot_Forklift_Dimensions.pdf`: CAD, not a ruler; mm from the axle centre): 193 wide over the wheels, body from -125 to 45. With forks, the front reaches 198.
Turning on the spot therefore sweeps a radius of about 125 without the forklift and about 200 with it.

**Setting it up from GitHub:** `mbot_sim` needs these folders beside it, with these names. `setup_env.sh` has never been run on a clean machine.
- `mbot_firmware_ros` (branch `atman`), `mbot_ws/src` (`mbot_ros2_ws`, branch `atman`), `mbot_ros_labs/src` (`mbot_ros_labs`, branch `atman`).
- `mbot_ros_labs/Competition/racelines/`: **not on GitHub**, copy it from the Pi. The `event1_raceline` scenario needs it.
- Only to refit or revalidate: `~/mbot_wheel_model/plant_params.json` and the recorded bags, also not on GitHub.
