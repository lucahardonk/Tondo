# IMU collision detection

The standalone `tondo_collision_detect` node is an observer, not a safety controller. It never publishes to `cmd_vel` and never stops the robot. Tune thresholds with logged driving data before trusting events for protection or automatic stopping.

## Inputs and outputs

| Item | ROS 2 type | Default |
|---|---|---|
| IMU input | `sensor_msgs/Imu` | `/imu/data` |
| Command input | `geometry_msgs/Twist` | `/diff_drive_controller/cmd_vel` |
| Wheel odometry input | `nav_msgs/Odometry` | `/odom` |
| Collision event | `tondo_collision_interfaces/CollisionEvent` | `/tondo/collision` |
| Metrics | `std_msgs/String` (JSON) | `/tondo/collision/metrics` |
| Docking mode input | `std_msgs/Bool` | `/tondo/collision/docking` |

`CollisionEvent` contains a timestamp, `direction` (`front`, `back`, `left`, or `right`), normalized `intensity`, `kind` (`impact` or `stall`), `expected_dock`, and the acceleration, jerk, gyro mismatch, command, and wheel-speed measurements. Direction is an inference from IMU axes and motion, not a confirmed contact point.

## Detection rules

| Cue | Purpose |
|---|---|
| Linear acceleration above threshold | Sudden impact after removing dominant gravity |
| Derivative of IMU acceleration (jerk) | Sharp contact transient |
| Gyro deviation from IMU history, command, and odometry | Unexpected rotation or blocked motion |
| Commanded speed versus wheel speed sustained for a duration | Stall against an obstacle |
| Samples older than timeout | Rejected; no event inferred from stale data |

IMU and motion messages are associated using the ROS clock. Gravity is removed from the dominant vertical axis. Lateral acceleration selects left/right; otherwise command sign helps classify front/back. Intensity is the largest threshold-normalized cue, so values above 1 cross at least one threshold.

## Docking

Expected dock contact requires all of: docking mode enabled, a reverse command above the minimum speed, rear direction, and either a stall or continuing wheel motion. It expires after the dock allowance. Outside explicit docking mode, the same reverse contact is reported as unexpected. Publishing `true` on the docking topic or starting with `--docking` enables this classification; a docking controller must manage that mode itself.

## Parameters and flags

| ROS parameter / CLI flag | Default | Meaning |
|---|---:|---|
| `accel_threshold`, `--accel-threshold` | 4.0 m/s² | Linear acceleration residual |
| `jerk_threshold`, `--jerk-threshold` | 35.0 m/s³ | Acceleration derivative |
| `gyro_threshold`, `--gyro-threshold` | 1.8 rad/s | Gyro mismatch |
| `stall_min_command`, ROS only | 0.08 m/s | Minimum command for stall |
| `stall_command_ratio`, ROS only | 0.20 | Relative wheel/command mismatch |
| `stall_duration`, `--stall-duration` | 0.35 s | Sustained stall window |
| `stale_timeout`, `--stale-timeout` | 0.50 s | Maximum input age |
| `dock_min_reverse_speed`, ROS only | 0.04 m/s | Minimum reverse docking command |
| `dock_allow_duration`, ROS only | 1.5 s | Allowed expected-contact window |
| `event_cooldown`, ROS only | 0.60 s | Minimum interval between events |
| `gravity`, ROS only | 9.80665 m/s² | Local gravity magnitude |
| `lateral_ratio`, ROS only | 1.5 | Lateral versus longitudinal axis ratio |
| `imu_topic`, `cmd_vel_topic`, `odom_topic`, `event_topic`, `metrics_topic`, `docking_topic`, ROS only | Values above | Topic remapping |
| `--docking` | off | Initially enable dock-contact classification |
| `--once` | off | Spin once, then clean up; useful for startup checks |

All numeric ROS parameters can be overridden with `ros2 run ... --ros-args -p name:=value`. Thresholds and durations must be positive.

## Run

From the repository root, run the synthetic tests and build the detector image:

```bash
./scripts/setup_collision.sh
# Alternatively, after building tondo-base:
docker compose -f docker/compose.yaml --profile collision up -d --build collision
docker compose -f docker/compose.yaml logs -f collision
```

Start it with the default Compose profiles using `docker/tondo.sh up`; the collision service is opt-in for standalone Compose runs. Stop only the detector with `docker compose -f docker/compose.yaml --profile collision down`, or stop the whole Compose project with `docker/tondo.sh down`. The service has no USB, input, or other device mounts. The IMU driver remains a separate responsibility; on the IMU branch it publishes `/imu/data`. For a host ROS 2 installation after building the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run tondo_collision_detect collision_detect --stall-duration 0.35 --accel-threshold 4.0
ros2 topic echo /tondo/collision
ros2 topic echo /tondo/collision/metrics
```

The node installs SIGINT/SIGTERM handlers and destroys its timer, subscriptions, publishers, node, executor, and ROS context on exit. Logs prefixed `COLLISION EXPECTED_DOCK` or `COLLISION UNEXPECTED` identify each event. Metrics are cumulative counts published as JSON once per second.
