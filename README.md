# Tondo (v3 — Raspberry Pi 5 / ROS 2 Jazzy)

A two-layer differential-drive mobile robot, cut on my CNC, built to explore **ROS 2**, **SLAM**, **Nav2**, and onboard perception on a **Raspberry Pi 5 (ARM64)**.

![Type: Personal project](https://img.shields.io/badge/Type-Personal%20project-blue)
![Status: Working prototype](https://img.shields.io/badge/Status-Working%20prototype-orange)
![Category: Robotics](https://img.shields.io/badge/Category-Robotics-red)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy%20ARM64-22314E?logo=ros&logoColor=white)
![Nav2](https://img.shields.io/badge/Nav2-navigation-lightgrey)
![SLAM](https://img.shields.io/badge/SLAM-2D%20LiDAR-lightgrey)
![Docker](https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white)

## How it works (animated diagram)

![Tondo v3 in action: a stylized two-layer differential-drive robot rotating a 2D LiDAR sweep while a Nav2-style path leads from start to goal across an obstacle map](docs/tondo-readme-demo.svg)

> **Note:** the diagram above is an animated SVG. Some Markdown renderers show it
> without animation (or not at all) — open
> [docs/tondo-readme-demo.svg](docs/tondo-readme-demo.svg) directly in a browser
> to see it animate.

![Tondo poster: the two-layer mobile robot with its screen, next to an indoor occupancy map in RViz](project_poster.png)

▶️ [Watch Tondo driving down the hallway](https://www.youtube.com/shorts/NeaxA3WcWII?feature=share)

## Contents

- [Architecture Overview](#architecture-overview)
- [Quick Start (Raspberry Pi 5)](#quick-start-raspberry-pi-5)
- [Docker Compose Profiles](#docker-compose-profiles)
- [Microsoft Kinect v1 (ROS 2 Jazzy)](#microsoft-kinect-v1-ros-2-jazzy)
- [Hardware & USB IDs](#hardware--usb-ids)
- [Repository Layout](#repository-layout)
- [Project Photos](#project-photos)
- [Videos](#videos)
- [Authors and Contributions](#authors-and-contributions)
- [Future Work](#future-work)

## Architecture Overview

Tondo v3 upgrades the original stack to **ROS 2 Jazzy** on **Raspberry Pi 5 (ARM64)** using **CycloneDDS** (`rmw_cyclonedds_cpp`) and a modular **Docker Compose** layout with a shared base image (`tondo-base:jazzy`) plus a dedicated Kinect image (`tondo-kinect:jazzy`).

```text
Joystick (/dev/input/js0) ──► joystick_pkg ──┐
                                             ├──► diff_drive_bridge ──► odrive_pkg ──► ODrive v3.6 ──► wheels
Nav2 (tondo_bringup) ────────────────────────┘
RPLIDAR (/dev/rplidar) ──► rplidar_ros ──► SLAM Toolbox / Nav2 (map + localization)
Kinect v1 (045e:02ae/02b0/02ad) ──► tondo_kinect_v1 ──► RGB, Depth, Tilt, LED, 4-mic DOA
tondo_description ──► URDF / xacro robot model & TF tree
```

## Quick Start (Raspberry Pi 5)

### 1. Provision the Raspberry Pi 5 host

Run the idempotent host setup script (installs Docker Engine + Compose plugin, native ROS 2 Jazzy on Ubuntu 24.04 Noble if desired, user device groups, udev rules, and the `gspca_kinect` blacklist):

```bash
# Preview actions without modifying the system (no root required)
./host/setup_pi5.sh --dry-run

# Apply setup (use --docker-only to skip native ROS 2 on Ubuntu 24.04)
sudo ./host/setup_pi5.sh
```

Log out and back in (or run `newgrp docker`) so the new group memberships (`docker`, `video`, `audio`, `dialout`, `input`, `plugdev`) take effect.

### 2. Configure the environment

```bash
cp .env.example .env
# Edit .env if your host GIDs or ROS_DOMAIN_ID differ
# (check with: getent group dialout input plugdev audio video)
```

### 3. Build and launch the stack

```bash
# Build base + Kinect images for the profiles you need
./docker/tondo.sh build drive lidar kinect nav

# Start the default core stack (drive + lidar)
./docker/tondo.sh up

# Or start specific profiles (or 'all')
./docker/tondo.sh up drive lidar kinect nav

# Check running services / follow logs / stop
./docker/tondo.sh ps
./docker/tondo.sh logs
./docker/tondo.sh down
```

## Docker Compose Profiles

Managed via [`docker/compose.yaml`](docker/compose.yaml) and [`docker/tondo.sh`](docker/tondo.sh). Omitting profiles selects the default core stack (`drive` + `lidar`); `all` expands to `drive lidar kinect nav voice`.

| Profile | Purpose |
| --- | --- |
| `drive` | Compose services `tondo_description`, `odrive`, `diff_drive`, `joystick` |
| `lidar` | Compose service `rplidar` (Slamtec RPLIDAR driver, `/dev/rplidar`) |
| `kinect` | Compose service `kinect` (`tondo_kinect_v1`, libfreenect + PortAudio) |
| `nav` | Compose services `slam`, `nav2` (`tondo_bringup` launch files) |
| `voice` | Compose service `voice`: audio-device hook; currently a placeholder, with no voice processing |
| `dev` | Compose service `dev`: interactive ROS 2 Jazzy shell with mounted `ros2_ws/src` |

## Microsoft Kinect v1 (ROS 2 Jazzy)

The custom `tondo_kinect_v1` package ([`ros2_ws/src/tondo_kinect_v1/`](ros2_ws/src/tondo_kinect_v1/)) provides native ARM64 ROS 2 Jazzy support for the Xbox 360 Kinect v1 without legacy ROS 1 bridges:

- **RGB & Depth streaming:** direct `ctypes` bindings to `libfreenect` (`kinect_v1_node`), publishing calibrated RGB/depth images and `CameraInfo`.
- **Tilt motor & RGB LED ring:** ROS 2 topics to command the motorized tilt (`-30°..+30°`) and LED state.
- **4-Mic Direction of Arrival (DOA):** `kinect_audio_doa_node` uses GCC-PHAT across the 4-microphone linear array (`16 kHz`) to estimate sound azimuth and confidence.
- **Host requirement:** [`host/modprobe/blacklist-kinect.conf`](host/modprobe/blacklist-kinect.conf) blacklists `gspca_kinect` so `libfreenect` can claim the USB camera interface cleanly.

## Hardware & USB IDs

| Component | Details / USB ID | Host Path / Group |
| --- | --- | --- |
| **Compute** | Raspberry Pi 5 (ARM64, Ubuntu 24.04 / Raspberry Pi OS) | — |
| **Chassis** | Two-layer CNC-cut round differential-drive frame ([CNC V3](https://github.com/lucahardonk/CNC_V3)) | See [`hardware/3d_models/`](hardware/3d_models) |
| **Motor Controller** | ODrive v3.6 (FOC, USB `1209:0d32`) | `/dev/bus/usb`, `/dev/ttyACM*` (`plugdev`, `dialout`) |
| **2D LiDAR** | Slamtec RPLIDAR (CP2102, USB `10c4:ea60`) | `/dev/rplidar` symlink (`dialout`) |
| **3D Camera + Mic Array** | Microsoft Kinect v1 — Camera `045e:02ae`, Motor/LED `045e:02b0`, 4-Mic Audio `045e:02ad` | `/dev/bus/usb`, `/dev/snd` (`plugdev`, `audio`) |
| **Teleop** | USB / Bluetooth Gamepad | `/dev/input/js0` (`input`) |

ODrive calibration notes are preserved in [`docs/odrive_calibration.md`](docs/odrive_calibration.md).

## Repository Layout

| Path | Description |
| --- | --- |
| [`docker/`](docker) | ARM64 ROS 2 Jazzy base & Kinect Dockerfiles, CycloneDDS config, `compose.yaml`, and the `tondo.sh` CLI |
| [`host/`](host) | Raspberry Pi 5 provisioning script (`setup_pi5.sh`), udev rules (`udev/99-tondo.rules`), and the Kinect modprobe blacklist |
| [`ros2_ws/src/`](ros2_ws/src) | ROS 2 Jazzy packages: `tondo_description`, `odrive_pkg`, `diff_drive_bridge`, `joystick_pkg`, `tondo_bringup`, `tondo_kinect_v1` |
| [`docs/`](docs) | Calibration and technical documentation (`odrive_calibration.md`) |
| [`hardware/3d_models/`](hardware/3d_models) | SolidWorks, Fusion 360, DXF, CNC toolpaths, and printable STL mounts |
| [`media/`](media) | Build, bench-test, RViz, and SLAM map photos |

## Project Photos

![Cutting the chassis on the CNC V3 with the laptop sending the job](media/cnc_cutting_chassis.jpg)
*Cutting the chassis on my CNC V3.*

![The bottom chassis layer with the two wheels, standing on the floor](media/base_chassis.jpg)
*The bottom layer of the chassis with the two driven wheels.*

![A 3D-printed omniwheel next to a bag of screws](media/printed_omniwheel.jpg)
*A 3D-printed omniwheel.*

![The RPLIDAR on the desk next to its box](media/rplidar.jpg)
*The RPLIDAR 2D LiDAR.*

![Ceci wiring the robot at the desk](media/ceci_wiring.jpg)
*Wiring session with Ceci.*

![The first layer with wheels on the desk, next to the PC](media/first_layer_with_wheels.jpg)
*Early tests on the desk.*

![The robot on the desk next to the PC and monitor](media/bench_setup.jpg)
*The robot on the bench next to the development PC.*

![Terminals running the ROS 2 nodes on two monitors](media/ros2_terminals.jpg)
*Running the ROS 2 nodes.*

![LiDAR scan of the room shown in RViz](media/rviz_lidar_scan.jpg)
*A LiDAR scan in RViz.*

![A broken SLAM map caused by an inverted TF](media/failed_slam_tf_inverted.jpg)
*A failed SLAM map: the TF was inverted.*

![A clean occupancy map of the house in RViz](media/good_slam_map.jpg)
*The map after the fix.*

![The complete robot with the screen on its mast](media/complete_robot_so_far.jpg)
*The complete robot so far, with the screen on top.*

## Videos

**Build**

- [▶️ Cutting the frame on the CNC V3](https://youtube.com/shorts/Pzi32CGhgRA?feature=share)
- [▶️ Cutting the chassis on the CNC](https://youtube.com/shorts/NxjsbsmzPis?feature=share)
- [▶️ Wheel motor test 1](https://youtube.com/shorts/FKgTNQgQhOo?feature=share)
- [▶️ Charging](https://youtube.com/shorts/IpHYgK0Ef6g?feature=share)

**Driving with Mapping and Navigation**

- [▶️ First drive test (FOC tuning)](https://youtube.com/shorts/wOw1GvJQslw?feature=share)
- [▶️ Bench test with RViz](https://youtube.com/shorts/ceys6g1wF9Q?feature=share)
- [▶️ Driving in the bedroom](https://youtube.com/shorts/GK_djsgfPig)
- [▶️ Driving down the hallway](https://youtube.com/shorts/NeaxA3WcWII?feature=share)
- [▶️ Navigation map on screen](https://youtube.com/shorts/BUAy1aCnKlU?feature=share)

## Authors and Contributions

- **Luca Hardonk** designed, cut, built, and programmed the robot.
- Inspired by **Articulated Robotics** and their [ROS 2 differential-drive tutorial series](https://www.youtube.com/watch?v=OWeLUSzxMsw&list=PLunhqkrRNRhYAffV8JDiFOatQXuU-NnxT).

## Future Work

- **3D SLAM & obstacle avoidance:** integrate Kinect v1 depth clouds with Nav2 costmaps.
- **Onboard AI voice agent:** combine the 4-mic DOA array, speakers, and a local/remote voice agent for autonomous room navigation and interaction.
- **Manipulation:** add dual arms for household manipulation tasks.