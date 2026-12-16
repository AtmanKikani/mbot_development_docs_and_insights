# Key learnings and gotchas (cumulative)

Add new ones at the end of the right section, dated.

## Measurement and debugging method
- When real motion and odometry disagree, compare the integrated twist with the pose, and check timing and dt, before blaming the controller. (CP1: a timer delay made odometry under-count 6%.)
- **Always check against real ground truth.** Odometry can look perfect while being wrong, especially when the controller drives on that same odometry.
- **Check ground truth against itself.** A heading change implies a lateral offset; if they disagree, suspect the measurement first. (2026-12-13)
- **Ask how the data was produced before interpreting it.** Being picked up by hand looks exactly like a crash to an IMU. (2026-12-13)
- **Units typed at prompts are a classic silent error.** It happened twice: mm instead of m, and mm instead of cm. Scripts should range-check robot dimensions. (2026-12-13)
- Separate systematic errors (calibrate them) from random ones (they set the filter noise). Measure errors along the direction of motion, so CW/CCW and forward/backward scale errors don't cancel into fake noise.
- **Skidding shows as odometry under-counting** (the wheels stop while the body slides). Compare with a gentle run of the same length to separate slip from scale error.
- Keep the measurement-error budget in mind: ±0.8 deg ground truth can't separate two sensors that differ by 0.5 deg.

## Firmware and embedded
- **RCLib `rc_filter_march` stores the clamped output in its history.** A recursive PID with ki > 0 then loses whatever the clamp cut off: slow climb, reverse kick, wheels running on a zero command. Replaced by `wheel_pid`.
- **micro-ROS throughput is limited by message count (about 260-300 messages/s), not size.** Adding a topic slows every other topic.
- Interrupt work (IMU FIFO in a GPIO IRQ) delays the control timer: use the measured dt everywhere.
- **DRV8874 PH/EN: duty 0 brakes (windings shorted); negative duty while rolling is plugging (harder).** Velocity-mode stops go through the PID's reverse output. The hardest stop is a velocity step with no deceleration ramp.
- **Saturation breaks feedback.** Two independently saturated wheel loops lose steering authority, so the weaker wheel steers the robot. Desaturate both targets together.
- **A sensor's status flag matters as much as its data.** The BHI160 quietly dropped its compass (status 0), making its mag-fused output a copy of the gyro-only one.

## Sensors
- **Gyro:** the dominant error is a wandering bias, not noise. It needs continuous estimation, and every stop is a free bias measurement.
- **Gyro scale is direction-dependent** (CCW under-reads more). It was repeatable across CP1 and 2026-12-13.
- Integrating the gyro on the Pi from a rate-limited topic loses samples; integrate in the firmware.
- **A compass indoors reads the room** (steel, other robots), not north.
- **The accelerometer can't give position** (double integration, tilt leaking gravity), but it's good for slip and impact detection.
- **Lidar driver:** rays are stored newest-first and the scan is centred near its stamp (26 ms later on our 7.6 Hz lidar, 0-5 ms at 10 Hz). The template convention made deskew worse than none.
- **Check what a score measures before quoting it.** The simulator's "2.7 cm SLAM error" was the robot's true end position while it drove on odometry; SLAM's pose was never scored (2026-12-16).
- **One finished run says little about a random algorithm.** The same SLAM on the same bag ends 0.6 to 13.6 cm off, depending only on the random seed.
- **Standing still isn't harmless for our SLAM:** the filter stops updating, but every scan is still drawn into the map at the frozen, wrong pose.
- **`apriltag_ros` takes 4.5 GB of memory for Custom48h12,** whatever `max_hamming` says. Three of them froze a 15 GB PC and looked like lost camera images. Load `libfewer_bits.so` (`mbot_nav`): 68 MB (2026-12-16).
- **Give `ros2 topic echo --once` the message type in scripts.** Without it the command quits at once if the topic doesn't exist yet, so a "wait for /scan" check passes or fails by luck (2026-12-16; `live_run.sh` still has it).
- **Scripts that start driving nodes must trap HUP.** When SSH drops, bash ends without its EXIT trap and the nodes keep driving (2026-12-16).
- **Thresholds tuned on clean simulated walls fail on real ones.** Check how close real data comes to each limit, not only whether the result is right (2026-12-16, wall flatness in `scan_slam`).
- **Set a build type.** Without `CMAKE_BUILD_TYPE`, colcon builds unoptimised C++: 3.1x slower here.

## ROS and tooling
- `/motor_vel` and other firmware topics are **best-effort**; a reliable subscriber receives nothing.
- `ros2 bag record` as a child process steals stdin: use `--disable-keyboard-controls` and stdin=DEVNULL.
- Keep rclpy from handling SIGINT (`SignalHandlerOptions.NO`) so Ctrl-C can still publish stop commands.
- Send ROS double parameters as `0.0`, not `0`, or they're rejected with a type mismatch.
- Run offline replays on an isolated `ROS_DOMAIN_ID` and never replay `/cmd_vel`.
- One `ros2` CLI call takes about 4 s on the Pi.
- Restart `controller_node` and the waypoint publisher for every run; reset odometry between tests.

## Control and planning
- Unlimited braking at 0.8 m/s tipped the robot over (CP1). The nub now allows 3 m/s^2 from 0.6 m/s without slip.
- **Stopping distance shrinks with deceleration, but latency doesn't.** The harder the brake, the larger the share latency takes (5-7 cm overshoot at 3 m/s^2).
- **Track direction meets hardware asymmetry:** on a CCW loop the weaker right wheel is always on the outside of the turn.
- **Pure pursuit cuts corners by about the lookahead's effect.** In narrow mazes use a smaller L or a lower speed.

## Sensor fusion
- **Check each sensor's error per unit of motion before deciding the weights.** On this robot the gyro beats the wheels both turning (0.31 vs 0.55 deg/turn) and on straights (0.014 vs 0.58 deg/m). A wheel yaw update would have pulled the bias the wrong way, because systematic wheel yaw error (about 2 mrad/s while curving) is bigger than the gyro bias (0.1-0.6 mrad/s).
- **Stops are the best bias measurement:** a 2 s stop pins the bias to about 0.15 mrad/s, while 10 s of driving with wheel comparison gives about 1.7 mrad/s.
- **Replay firmware C code on recorded data** by compiling it into a shared library (ctypes). It tests the exact code, with no "Python model vs firmware" gap.
- **Fit scales on the data path you'll use.** The Pi-side `/imu` saw half the samples and gave different per-direction scales from the firmware-integrated gyro.

- **A synthetic test must model the sensor, not the maths.** Rolling a scan array by whole turns' worth of rays looked like a rotation, but the driver's increment (2pi/1079 over 1080 rays) made each full turn add 0.33 deg. The analysis was right; the test was wrong. Real sensors repeat after a full turn.

- **Measure the lag before tuning against it.** The sim's guessed 0.2 s wheel lag made both modes overshoot the goal by 5-7 cm. The drive check log already held the answer (0.07 s), and with it the overshoot was 2 cm. Logs saved "just in case" pay off.
- **Let the planner know what the safety net knows.** At low battery the firmware desaturation saved the path but ran 80% of the time. Feeding the same battery model into the controller's speed limits moved the work back to the planner, where it brakes early instead of scaling late.

- **Near a top-speed limit, shorten the path before raising the speed.** Event 1: the line saves 25% of the distance; the fresh battery gives about 12% more speed.
- **Plan clearance for the errors, not for the plan.** A 3 cm line averages 0.9 cm of real clearance once placement errors are included.

## Camera
- **Check the exposure before tuning a tag detector.** Automatic exposure was 20-29 ms; at 0.8 rad/s no tag could be read, and no detector setting helped (2026-12-16). Read it at the sensor: `v4l2-ctl -d /dev/v4l-subdev2 -C exposure` (33.8 us per line). `camera_ros` silently ignores an `ExposureTime` given at its start; set it once the camera runs, and check at the sensor.
- **"Seen" must mean "a tag here would have been read".** A coverage map that counts blurred, oblique or single pictures sends the robot away from the wall that hides the tag.

## Process
- **A ROS node started "just to check its parameters" is live on the robot network.** A test `controller_node` ran 10 minutes publishing zero `/cmd_vel` while the micro-ROS agent was up (2026-12-13; harmless, it was idle). For smoke tests use `ROS_DOMAIN_ID=77`, remap `/cmd_vel`, and wrap the command in `timeout`.
- **Read compiler warnings on firmware builds.** "Incompatible pointer type" on 2026-12-13 was a real bug (`&node` for `node`) that would have halted boot.
- Characterise at the level the controller works at: closed-loop wheel response, not motor physics. Make it a rerunnable script, because mass, battery and robot all change the numbers.
- Keep experiments on `characterisation-testing` so they can't leak into competition builds.
- Correct data where it's stored and record the correction (`meta.json`, notes).
- **Replay runs the model was not fitted on.** `mbot_sim` matched the two races used for its motor fit, which proves little; the four others, within 1.3%, are the evidence (2026-12-16).
- **A test rig can fail like the robot.** "Raceline ABORTED: no fresh /odom" in the simulator was the DDS middleware freezing, not the controller. Compare with a second middleware before changing control code.
