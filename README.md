# Tondo

A two-layer differential-drive mobile robot, cut on my CNC, that I built to learn ROS 2, Nav2 and SLAM with a 2D LiDAR.

![Type: Personal project](https://img.shields.io/badge/Type-Personal%20project-blue)
![Status: Working prototype](https://img.shields.io/badge/Status-Working%20prototype-orange)
![Category: Robotics](https://img.shields.io/badge/Category-Robotics-red)
![ROS 2](https://img.shields.io/badge/ROS%202-22314E?logo=ros&logoColor=white)
![Nav2](https://img.shields.io/badge/Nav2-navigation-lightgrey)
![SLAM](https://img.shields.io/badge/SLAM-2D%20LiDAR-lightgrey)
![Docker](https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white)

![Tondo poster: the two-layer mobile robot with its screen, next to an indoor occupancy map in RViz](project_poster.png)

▶️ [Watch Tondo driving down the hallway](media/hallway_drive_with_screen.mp4)

## 📚 Contents

- [Project Description](#project-description)
- [How it works](#operation)
- [Technology and engineering decisions](#technology)
- [Project structure](#structure)
- [File guide](#files)
- [Project photos](#photos)
- [Videos](#videos)
- [Authors and contributions](#authors)
- [Future work](#future)

<a id="project-description"></a>
## 🎯 Project Description

I made Tondo to explore **mobile robots**, **Nav2** and, above all, to learn **ROS 2** and **SLAM**. Building and programming a mobile robot and doing SLAM with a 2D LiDAR is basic knowledge that every robotics engineer should be familiar with. I didn't just study it at university: I wanted hands-on experience, so I built one.

I used my [CNC V3](https://github.com/lucahardonk/CNC_V3) to cut a **two-layer robot**, inspired by the TurtleBot but way bigger.

The project was first intended to learn ROS and SLAM. Later, when I learned Docker, I also made a **Docker version**: a stack with one container for each node that controls the robot. I also added **speakers** and a **3D camera**.

The project was **very successful**: the navigation worked very well, even if sometimes the robot lost track of its position in the map. Overall I'm pretty happy with it, and it's a great development platform that I will keep expanding.

<a id="operation"></a>
## ⚙️ How It Works

1. The **2D LiDAR** (RPLIDAR) scans the room around the robot.
2. **SLAM** turns those scans into an **occupancy map** of the house, which I check live in **RViz**.
3. **Nav2** uses the map to plan a path to a goal and sends velocity commands.
4. The **differential-drive** layer turns those commands into wheel speeds for the **ODrive** motor controller, so the two driven wheels move the robot. It can also be driven by hand with a **joystick**.

<a id="technology"></a>
## 🛠️ Technology and Engineering Decisions

| Technology or component | Role in this build | What I personally did |
| --- | --- | --- |
| CNC V3 | Cutting the two chassis layers | Designed and cut the two-layer chassis |
| ROS 2 | Robot software framework | Wrote the packages for joystick, ODrive, diff-drive bridge and robot description |
| RPLIDAR (2D LiDAR) | Laser scans for mapping and localization | Mounted it and ran it through the `rplidar_ros` driver |
| SLAM + Nav2 | Mapping and autonomous navigation | Built maps of the house and navigated in them |
| ODrive | Motor control for the driven wheels | Tuned the motors (FOC) and drove them from ROS 2 |
| Docker Compose | One container per node | Wrote a Dockerfile per node and a compose stack |

### 🔍 Engineering Spotlight: one container per node

**Why I used it:** after the ROS and SLAM part worked, I learned Docker and wanted to apply it to a real robot.

**Implementation:** [`docker/docker-compose.yml`](docker/docker-compose.yml) builds a shared base image, then separate containers for the **joystick**, the **RPLIDAR**, the **ODrive**, the **diff-drive** bridge and the **robot description**. The source in `ros2_ws/src` is mounted into the containers, and the joystick, LiDAR and ODrive containers get access to their devices.

**A lesson from the map:** one of my first SLAM attempts produced a broken map because a TF was inverted (see the [photos](#photos)). After fixing the transforms, the map came out clean.

<a id="structure"></a>
## 🔧 Project Structure

```
Joystick ──► joystick_pkg ──┐
                            ├──► diff_drive_bridge ──► odrive_pkg ──► ODrive ──► wheels
Nav2 (goals) ───────────────┘
RPLIDAR ──► rplidar_ros ──► SLAM / Nav2 (map + localization)
tondo_description ──► robot model (URDF) for RViz and TF
```

<a id="files"></a>
## 📁 File Guide

| File or folder | Why open it? |
| --- | --- |
| [`ros2_ws/src/`](ros2_ws/src) | My ROS 2 packages: `joystick_pkg`, `odrive_pkg`, `diff_drive_bridge`, `tondo_description` |
| [`docker/`](docker) | One Dockerfile per node and the `docker-compose.yml` stack |
| [`src/`](src) | Third-party packages used: `rplidar_ros`, `odrive_ros2_control`, `twist_mux` |
| [`TondoDowngrade/`](TondoDowngrade) | A separate Docker setup with the `tondo_diffdrive` package |
| [`old_files/3d_models/`](old_files/3d_models) | CAD parts, CNC files and printed mounts of the robot |

<a id="photos"></a>
## 🖼️ Project Photos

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

<a id="videos"></a>
## 🎬 Videos

GitHub doesn't play these inline: click to open or download.

**Build**
- [▶️ Cutting the frame on the CNC V3](media/frame_cutting_cncv3.mp4)
- [▶️ Cutting the chassis on the CNC](media/chassis_cnc_cutting.mp4)
- [▶️ Wheel motor test 1](media/wheel_motor_test_1.mp4)
- [▶️ Wheel motor test 2](media/wheel_motor_test_2.mp4)
- [▶️ Changing](media/changing.mp4)

**Driving**
- [▶️ First drive test (FOC tuning)](media/first_drive_test_foc_tuning.mp4)
- [▶️ Bench test with RViz](media/bench_test_rviz.mp4)
- [▶️ Robot and RViz](media/rviz_and_robot.mp4)
- [▶️ Driving in the bedroom](media/bedroom_drive.mp4)
- [▶️ Driving in the garage 1](media/garage_drive_1.mp4)
- [▶️ Driving in the garage 2](media/garage_drive_2.mp4)
- [▶️ Driving down the hallway](media/hallway_drive_with_screen.mp4)
- [▶️ Driving in the living room](media/living_room_drive.mp4)

**Mapping and navigation**
- [▶️ SLAM map on screen](media/slam_map_on_screen.mp4)
- [▶️ Navigation map on screen](media/navigation_map_on_screen.mp4)

<a id="authors"></a>
## 👤 Authors and Contributions

- **Luca Hardonk** designed, cut, built and programmed the robot.
- My guide for this project was **Articulated Robotics**: their [step-by-step tutorial series](https://www.youtube.com/watch?v=OWeLUSzxMsw&list=PLunhqkrRNRhYAffV8JDiFOatQXuU-NnxT) is an awesome guide to both learning ROS and building differential-drive robots.

<a id="future"></a>
## 🔭 Future Work

- **Better mapping:** sometimes the robot lost track of the map. Maybe a **3D SLAM** would help.
- **AI agent:** connect an AI agent so it goes around the house autonomously and talks, using the speakers and the 3D camera.
- **Manipulation:** maybe later add **two arms** to do manipulation tasks around the house.
