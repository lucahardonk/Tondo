# tondo_imu — Yahboom 10-axis IMU at 100 Hz

ROS 2 Jazzy Python driver for the **Yahboom 10-axis IMU module** (the new
6/9/10-axis modules, ICM20948 + magnetometer + barometer, GD32 MCU running
Mahony/AHRS, USB Type-C serial). Deployed on Tondo via USB at 100 Hz (2027-01-01).

## Hardware — ICM-20948, separate magnetometer and barometer on one board

| Item | Specification |
| --- | --- |
| Module | Yahboom 10-axis IMU, silkscreen **MRA02 V1.0** ([Amazon](https://www.amazon.it/dp/B0FY3FBYL7)) |
| Accelerometer and gyroscope | TDK InvenSense **ICM-20948** |
| Magnetometer | Separate sensor, 8 gauss (800 µT) |
| Barometer | 300–2000 hPa |
| Microcontroller | GD32 at 72 MHz, onboard Mahony fusion |
| Serial | Fixed at 115200 baud; USB via **CH340** (`1a86:7523`) |
| Output rate | 10–100 Hz; vendor default 25 Hz, **Tondo uses 100 Hz** |
| I2C | 100 kHz |
| Power | 3.3 or 5 V, 11 mA |
| Startup | 5 s; keep the module still |
| PCB | 31 × 24.6 mm |
| Mounting holes | 4 × Ø2.2 mm on 25.2 × 17 mm |

The CH340 has no serial number, so USB adapters of the same type look identical.
Tondo identifies the IMU by the USB port it is plugged into (see the
[Docker Compose service](#permanent-docker-compose-service--starts-with-the-default-stack));
replug it into the same port.

## Performance — chip figures from the ICM-20948 datasheet

Yahboom publishes no board-level performance figures. These values describe the
ICM-20948 chip only; vibration on the robot adds to the measured noise.

| Quantity | Value |
| --- | --- |
| Gyroscope noise | 0.015 °/s/√Hz (~0.1 °/s rms at 100 Hz) |
| Initial gyroscope bias | Up to ±5 °/s |
| Accelerometer noise | 230 µg/√Hz |

## Axes — X points away from the USB-C connector

From the board silkscreen, confirmed by the official CAD `YB-MRA02.STEP`.

| Axis | Direction on the bare board |
| --- | --- |
| +X | Away from the USB-C connector |
| +Y | Left, looking at the component side with the USB-C at the bottom |
| +Z | Out of the component side, upward from the PCB |

The ICM-20948 sits at **X +12.5 mm, Y +3.7 mm** from the PCB centre, and
`imu_link` is placed at the centre of that chip.

The Yahboom driver negates the magnetometer Y axis, and `tondo_imu` does the
same when publishing `/imu/mag`. It has not been verified that the resulting
magnetometer axes match the accelerometer and gyroscope axes.

## 3D-printed case — the IMU is rotated 180° about Z

The PCB lies flat on the case floor with its components towards the lid. The
case's X axis points towards the USB-C, so the IMU's X and Y axes point opposite
to the case's, while Z is the same.

- **Case to 2020 extrusion:** two tabs with 4 M5 holes (A, B, C, D) at 20 mm pitch.
- **PCB to case:** 4 countersunk M2×6 screws from below.
- **Lid:** held on Ø3 mm standoffs; an alternative lid has the IMU axes engraved.

| File in [`docs/imu_case/`](../../../docs/imu_case/) | Contents |
| --- | --- |
| [`imu_base.step`](../../../docs/imu_case/imu_base.step), [`.stl`](../../../docs/imu_case/imu_base.stl) | Case base (STL is ready to print) |
| [`imu_lid.step`](../../../docs/imu_case/imu_lid.step), [`.stl`](../../../docs/imu_case/imu_lid.stl) | Plain lid with Ø3 mm standoffs |
| [`imu_lid_axes.step`](../../../docs/imu_case/imu_lid_axes.step), [`.stl`](../../../docs/imu_case/imu_lid_axes.stl) | Lid with engraved axes |
| [`imu_drawing.pdf`](../../../docs/imu_case/imu_drawing.pdf) | Dimensioned drawing |
| [`imu_axes.png`](../../../docs/imu_case/imu_axes.png) | IMU axes and sensor position relative to the case |
| [`imu_case.sculta`](../../../docs/imu_case/imu_case.sculta), [`imu_lid_axes.sculta`](../../../docs/imu_case/imu_lid_axes.sculta) | Editable Sculta sources |

![IMU axes relative to the printed case](../../../docs/imu_case/imu_axes.png)

## TF — `robot_center` → `foro_D` → `imu_link`

`foro_D` is the centre of M5 hole D (top right in the drawing, on the USB-C
side), on the face of the case that rests on the 2020 extrusion (z = 0 of the
case). Its axes are parallel to the case: **X towards the USB-C, Y towards holes
C and D, Z towards the lid**.

| Parent → child (fixed joints) | xyz (m) | rpy (rad) | Source |
| --- | --- | --- | --- |
| `robot_center` → `foro_D` | 0.1876, −0.010, 0.118 | 0, 0, −π/2 | Measured mount, checked in RViz and on the robot (2027-01-01) |
| `foro_D` → `imu_link` | −0.0225, −0.0243, 0.0041 | 0, 0, π | Case CAD |

The chain is defined in
[`sensors_v2.xacro`](../tondo_description/urdf/sensors_v2.xacro), with the values
in [`tondo_v2_properties.xacro`](../tondo_description/urdf/tondo_v2_properties.xacro`.
The fixed `foro_d_imu_*` properties come from the CAD. The sensor position has a
tolerance of ±1 mm in X/Y; Z is the chip centre: 2 mm floor + 1.6 mm PCB + ~0.5 mm.

### Real mount — case on the upper plate, USB-C facing the robot's right

The case rests on top of the upper plate, centred on the robot centreline and
against the front face of the lidar mount foot, with the **USB-C facing the
robot's right** (`foro_d_yaw` = −π/2). Hole D is then at the front right of the
case.

| Frame from `robot_center` | xyz (m) | rpy (rad) |
| --- | --- | --- |
| `foro_D` | 0.1876, −0.010, 0.118 | 0, 0, −π/2 |
| `imu_link` | ≈ 0.163, 0.012, 0.122 | 0, 0, +π/2 |

With this mount the IMU's X axis points to the robot's left (its Y points
backwards). This is fine: TF rotates the IMU data into the robot frame, so the
EKF and Nav2 read it already rotated. `robot_localization` uses this TF chain,
so the rotation matters.

## Usage — 6 axes, and only yaw rate in the EKF for now

| Item | Recommendation |
| --- | --- |
| Fusion mode | Use **6 axes** (accelerometer + gyroscope), not 9 |
| EKF | Use only `vyaw` (angular velocity about Z); fusing accelerations is a future to-do |
| Gyroscope bias | Calibrate at startup with the robot still |
| Magnetometer | Published on `/imu/mag`, but disturbed: do not rely on it |
| Barometer | Not used by the EKF; possible future use: detecting which floor the robot is on |

- **Magnetometer:** it read 61 µT on the robot, against the ~47–48 µT expected in
  Trentino. The robot disturbs the magnetic field, so the 9-axis yaw is not
  reliable indoors. `tondo_imu` only sets the output rate; it does not set the
  module's fusion mode.
- **Gyroscope bias:** 0.01 rad/s was measured at rest. If not removed, that is
  ~34°/min of yaw drift. `tondo_imu` does not yet calibrate or remove this bias.
  Keep the robot still for the first 5 s after power-up.
- **Accelerations:** the published acceleration still includes gravity. Adding
  linear accelerations to the EKF first requires removing gravity and knowing the
  real `imu_link` pose.
- **Barometer:** `/imu/pressure` gives no useful information to a planar EKF.
  These planned changes are listed in the main [to-do list](../../../README.md).

## Still to verify — firmware axes and 9-axis yaw reference

1. **Firmware axes match the silkscreen.** Hold the module still and tilt it: the
   axis pointing up should read a positive acceleration (about +9.8 m/s²).
   Expected when mounted in REP-103: flat, +Z reads about +9.8 m/s²; turning
   counterclockwise as seen from above, gyroscope Z is positive; tilting the
   nose down, X reads positive.
2. **9-axis yaw reference.** Old Yahboom documentation says yaw 0 corresponds to
   Y pointing north.

## Driver choice — a custom node publishes SI units and reconnects

The vendor repo <https://github.com/YahboomTechnology/IMU-Sensor> ships
`imu_ros2_device` (executable `ybimu_driver`). We inspected it (source zip
from the official Google Drive download links) and wrote a small clean
package instead, because the vendor node:

- hardcodes `/dev/ttyUSB0`-style ports and has no parameter for the device;
- publishes acceleration in **g**, not m/s² (REP-103);
- publishes magnetometer in **µT** (and negates y), not Tesla;
- publishes barometer/euler as `Float32MultiArray`, not the ROS message types;
- has no covariances, no reconnect logic, bare `except` clauses, and no
  checksum/garbage resynchronization beyond the vendor parser.

Sources:

- Vendor repo: <https://github.com/YahboomTechnology/IMU-Sensor>
- Protocol document (official "Communication Protocol.xlsx") and source zip:
  <https://drive.google.com/drive/folders/1r4Gi7AVtn-yMbl0oHOCulOSXuH0XiBUu>
- Product page (115200 baud, default 25 Hz, 10–100 Hz, Type-C):
  <https://category.yahboom.net/products/yahboom-imu-sensor-modules>

Note: this is **not** the older metal-case module
(<https://github.com/YahboomTechnology/10-axis_IMU_Module>, 921600 baud,
CP2102) — different protocol, do not mix them up.

## Protocol — checksummed little-endian frames

Frame: `0x7E 0x23 LEN FUNC DATA... CHECKSUM` (little-endian). `LEN` is the
total frame length; `CHECKSUM` is the sum of all preceding bytes mod 256.

| FUNC | Payload | Meaning |
| --- | --- | --- |
| `0x04` | 9 × int16 | raw accel (×16/32767 g), gyro (×2000/32767·π/180 rad/s), mag (×800/32767 µT) |
| `0x16` | 4 × float32 | quaternion, order **w, x, y, z** |
| `0x26` | 3 × float32 | euler roll/pitch/yaw (rad) |
| `0x32` | 4 × float32 | height (m), temperature (°C), pressure (Pa), reference pressure (Pa) |

## Topics — all published in SI units in `imu_link`

| Topic | Type | Units |
| --- | --- | --- |
| `/imu/data` | `sensor_msgs/msg/Imu` | rad/s, m/s² (gravity kept), normalized quaternion (x,y,z,w in the message) |
| `/imu/mag` | `sensor_msgs/msg/MagneticField` | Tesla |
| `/imu/pressure` | `sensor_msgs/msg/FluidPressure` | Pascal |

## Parameters — defaults and what they control

| Name | Default | Description |
| --- | --- | --- |
| `port` | `/dev/serial/by-path/pci-0000:00:14.0-usb-0:2:1.0-port0` | serial device (placeholder — set via `TONDO_IMU_DEVICE`) |
| `baud` | `115200` | serial baud |
| `rate` | `100` | module output rate, 10–100 Hz (sent with the documented `0x60` command) |
| `frame_id` | `imu_link` | TF frame |
| `set_rate` | `true` | send the rate command on connect |
| `reconnect_delay` | `2.0` | seconds between reconnect attempts |
| `stream_timeout` | `3.0` | seconds without data before reconnecting |
| `orientation_covariance` | diag 0.01 | 9-element row-major |
| `angular_velocity_covariance` | diag 0.01 | 9-element row-major |
| `linear_acceleration_covariance` | diag 0.1 | 9-element row-major |
| `magnetic_field_covariance` | diag 1e-8 | 9-element row-major |
| `fluid_pressure_covariance` | `100.0` | variance (Pa²) |

The node reconnects automatically when the device is unplugged or absent at
startup, detects a stalled stream, and closes the serial port on shutdown.
It never changes the baud permanently and never starts calibration.

## Run — manually or as a container

```bash
ros2 run tondo_imu ybimu_driver --ros-args -p port:=/dev/tondo_imu
```

Or via Docker Compose profile `imu` (see root README). The compose service
bind-mounts the pure-Python package read-only, so no image rebuild is needed;
a rebuilt `tondo-base` image also works.

## Tests — parser checks with synthetic frames

```bash
cd ros2_ws && colcon test --packages-select tondo_imu
colcon test-result --verbose
```

The parser tests use clearly labeled **synthetic** frames (no hardware
recordings).

## Permanent Docker Compose service — starts with the default stack

The `imu` service in `docker/compose.yaml` has profiles `imu` and `drive`,
starts with the default stack, and uses `restart: unless-stopped`.
It mounts host `/dev` read-only (rslave), with access limited to USB serial
devices (major 188), and opens `TONDO_IMU_DEVICE` from `~/Tondo/.env`.
The current device is the stable by-path link for the IMU USB port:

    /dev/serial/by-path/pci-0000:00:14.0-usb-0:2:1.0-port0

### Switching to /dev/tondo_imu

1. As root, copy `/home/tondo/Tondo/ros2_ws/src/tondo_imu/udev/99-tondo-imu.rules` to `/etc/udev/rules.d/99-tondo-imu.rules`,
   run `udevadm control --reload-rules`, and replug only the IMU (or reboot).
2. Check that `ls -l /dev/tondo_imu` points to the same device as the by-path link.
3. In `~/Tondo/.env`, set `TONDO_IMU_DEVICE=/dev/tondo_imu`.
4. Recreate only the IMU service:

       cd ~/Tondo/docker && TONDO_LIDAR_DEVICE=/dev/rplidar TONDO_ODRIVE_DEVICE=/dev/ttyACM0 docker compose --env-file ~/Tondo/.env -f compose.yaml --profile imu up -d --no-deps imu
