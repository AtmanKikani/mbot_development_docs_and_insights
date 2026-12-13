# Hardware

## Robot (MBot Classic, Atman's robot `mbot-AM-team5-aukikani`)
- Differential drive. Raspberry Pi 5 (Ubuntu 24.04, ROS 2 Jazzy) plus an RP2040 control board running micro-ROS firmware.
- **Drive:**
  - two 78:1 gearmotors, 48-count encoders;
  - DRV8874 H-bridges in PH/EN mode, PWM at 10 kHz;
  - calibrated wheel radius 0.04172 m, base radius (half track) 0.08695 m (2026-11-10).
- **Caster at the rear** (type not recorded). A 3D-printed **anti-tip nub** on the front (December 2026) lets it brake hard without tipping.
  - Nub tip to caster: 0.143 m. Nub tip to wheel axle: 0.042 m.
  - Nub and caster are both on the centreline, so they're usable as marks.
- **Forklift:** 3D prints not yet mounted. They'll add mass and inertia, so **rerun the drive characterisation after mounting.**
- **Team has 4 MBots.** Each needs its own radius calibration (`sources/firmware_TEAM_SETUP.md`). Motor behaviour also differs per robot.

## Sensors
- **IMU: BHI160B with BMM150 magnetometer, on the control board.**
  - Gyro range 250 deg/s (clips in violent events). Sensor rate 200 Hz.
  - The game rotation vector (gyro + accel) is the `/imu` orientation.
  - Lever arm, from centripetal acceleration in the 2026-12-13 spins: about 9 cm from the wheel axle along one board axis and about 2 cm along the other. Size only; the direction was not verified.
  - It sits tilted about 3.5 deg relative to gravity (static run).
  - Details in `03_odometry_imu_fusion.md`.
- **Lidar: Slamtec RPLidar** (`sllidar_ros2`), about 10 Hz, about 1080 rays per scan.
  - **Rays are stored newest-first**, and the scan is **centred on `header.stamp`**.
  - `SL_RESULT_OPERATION_TIMEOUT` at start-up: unplug and replug the USB.
  - Mounted rotated by pi (URDF `rpy="0 0 3.14"`).
- **Camera:** not calibrated yet (`mbot_vision/calibration/` empty). `apriltag_ros` is installed.
- **Battery:** read on `/battery_adc` (4th `volts` value).
  - 4 of 5 pips read 10.42 V (2026-12-13). 10.9 V was seen on 2026-12-12; about 11 V when fresh. Tests have run down to 9.4 V.
  - **Top wheel speed depends on battery voltage.**

## Motor driver facts that matter (see `sources/firmware_MOTOR_MODEL.md`)
- **duty 0 brakes; it doesn't coast.** It's DRV8874 slow decay with the windings shorted. Coasting would need PMODE high.
- **Negative duty while still rolling forward brakes harder (plugging).** That's how velocity-mode stops happen, through the wheel PID.
- **The right wheel is about 5% weaker at saturation.** At 9.8 V the top speed is L 0.65 / R 0.62 m/s.

## Floor and environment
- The competition floor is **glossy or matte terrazzo** (bad for optical flow, so that was dropped).
- **The lab has several steel cabinets,** and the magnetic field there is about 158 uT (3x Earth's). Another MBot nearby throws a compass off by tens of degrees.
- The yaw poster (±15/30/45 deg marks) and tape measures are available for ground truth.

## Networking
- At boot the robot joins hotspot `rar`, else MWireless, else its own AP (`mbot_wifi_ap`, 192.168.3.1). Set up 2026-12-13; MWireless login is not yet verified on campus.
- `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` on the Pi. View from a laptop with `foxglove_bridge` over SSH (port 8765), or RViz in NoMachine.
- One `ros2 topic echo` CLI call takes about 4 s on the Pi; never poll with short timeouts.
