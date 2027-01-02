# Tondo (v3 — Raspberry Pi 5 / ROS 2 Jazzy)

A two-layer differential-drive mobile robot, cut on my CNC, built to explore **ROS 2**, **SLAM**, **Nav2**, and onboard perception on a **Raspberry Pi 5 (ARM64)**.

![Type: Personal project](https://img.shields.io/badge/Type-Personal%20project-blue)
![Status: Working prototype](https://img.shields.io/badge/Status-Working%20prototype-orange)
![Category: Robotics](https://img.shields.io/badge/Category-Robotics-red)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy%20ARM64-22314E?logo=ros&logoColor=white)
![Nav2](https://img.shields.io/badge/Nav2-navigation-lightgrey)
![SLAM](https://img.shields.io/badge/SLAM-2D%20LiDAR-lightgrey)
![Docker](https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white)

![Tondo poster: the two-layer mobile robot with its screen, next to an indoor occupancy map in RViz](project_poster.png)

▶️ [Watch Tondo driving down the hallway](https://www.youtube.com/shorts/NeaxA3WcWII?feature=share)

## 📚 Contents

- [Architecture Overview](#architecture)
- [Quick Start (Raspberry Pi 5)](#quick-start)
- [Joystick drive demo: deploy and physical test](docs/joystick-drive-demo.md)
- [Docker Compose Profiles](#profiles)
- [Microsoft Kinect v1 (ROS 2 Jazzy)](#kinect-v1)
- [Yahboom IMU](ros2_ws/src/tondo_imu/README.md)
- [Hardware & USB IDs](#hardware)
- [Repository Layout](#layout)
- [Project Photos](#photos)
- [Videos](#videos)
- [Authors and Contributions](#authors)
- [Future Work](#future)

---

<a id="architecture"></a>
## ⚙️ Architecture Overview

Tondo v3 upgrades the original stack to **ROS 2 Jazzy** on **Raspberry Pi 5 (ARM64)** using **CycloneDDS** (`rmw_cyclonedds_cpp`) and a modular **Docker Compose** layout with a shared base image (`tondo-base:jazzy`) plus a dedicated Kinect image (`tondo-kinect:jazzy`).

```
Joystick (/dev/input/js0) ──► joystick_pkg ──┐
                                              ├──► diff_drive_bridge ──► odrive_pkg ──► ODrive v3.6 ──► wheels
Nav2 (tondo_bringup) ─────────────────────────┘
RPLIDAR (/dev/rplidar) ──► rplidar_ros ──► SLAM Toolbox / Nav2 (map + localization)
Kinect v1 (045e:02ae/02b0/02ad) ──► tondo_kinect_v1 ──► RGB, Depth, Tilt, LED, 4-mic DOA
tondo_description ──► URDF / xacro robot model & TF tree
```

---

<a id="quick-start"></a>
## 🚀 Quick Start (Raspberry Pi 5)

### 1. Provision the Raspberry Pi 5 host
Run the idempotent host setup script (installs Docker Engine + Compose plugin, native ROS 2 Jazzy on Ubuntu 24.04 Noble if desired, user device groups, udev rules, and the `gspca_kinect` blacklist):

```bash
# Preview actions without modifying the system
./host/setup_pi5.sh --dry-run

# Apply setup (use --docker-only to skip native ROS 2 on Ubuntu 24.04)
sudo ./host/setup_pi5.sh
```

Log out and back in (or run `newgrp docker`) so the new group memberships (`docker`, `video`, `audio`, `dialout`, `input`, `plugdev`) take effect.

### 2. Configure environment
```bash
cp .env.example .env
# Edit .env if your host GIDs or ROS_DOMAIN_ID differ (check with: getent group dialout input plugdev audio video)
```

### 3. Build and launch the stack
```bash
# Build base + Kinect images for the profiles you need
./docker/tondo.sh build drive lidar kinect nav

# Start default core stack (drive + lidar)
./docker/tondo.sh up

# Or start specific profiles (or 'all')
./docker/tondo.sh up drive lidar kinect nav

# Check running services / follow logs / stop
./docker/tondo.sh ps
./docker/tondo.sh logs
./docker/tondo.sh down
```

---

<a id="profiles"></a>
## 🐳 Docker Compose Profiles

Managed via `docker/compose.yaml` and `./docker/tondo.sh`:

| Profile | Purpose |
| --- | --- |
| `drive` | `tondo_description`, `odrive_pkg`, `diff_drive_bridge`, `joystick_pkg` |
| `lidar` | Slamtec RPLIDAR driver (`/dev/rplidar`) |
| `kinect` | Custom `tondo_kinect_v1` container (`libfreenect` + PortAudio) |
| `nav` | `tondo_bringup` SLAM Toolbox + Nav2 tuned for Raspberry Pi 5 |
| `ekf` | Optional 2D IMU EKF (`robot_localization`) fusing wheel odom at 50 Hz + IMU yaw rate |
| `voice` | Audio / voice I/O container hook |
| `dev` | Interactive ROS 2 Jazzy development shell with mounted `ros2_ws/src` |

### Baked ROS workspace

The base image builds and installs every package in `ros2_ws/src`; the entrypoint sources `/ros2_ws/install/setup.bash` and fails if it is missing. Building tondo-base first, then tondo-kinect and tondo-rtabmap, rebuilds all images:

```bash
./docker/tondo.sh build drive lidar kinect nav mapping3d
```

After any code change, rebuild the images and recreate the containers; no `docker cp` is needed. This also applies to **IMU and charger**: previously a container restart picked up their mounted source code, but now those code changes require an image rebuild and container recreation. The joystick runs the installed module `joystick_pkg.joy_supervisor`.

Intentional mounts remain: joystick `/dev/input` and `/run/udev`; device access for odrive, kinect, voice, IMU and charger; maps and the RTAB-Map database; EKF config and launch file; AMCL `nav2_params.yaml`; AprilTag `docker/apriltag` and `docker/apriltag/prefix`; and the writable `ros2_ws/src` mount for the `dev` profile only.

### 🧭 Optional EKF (IMU + wheel odometry)

With the `ekf` profile, `robot_localization` runs an Extended Kalman Filter at 100 Hz
(`predict_to_current_time`), in the classic 2D setup: wheel odometry (`/odom`) for vx, vy
and the IMU gyro z (`/imu/data`) for vyaw. When the EKF is enabled, `diff_drive_bridge`
stops publishing the `odom -> base_footprint` TF (param `publish_odom_tf`, set to `false`
by `docker/tondo.sh` when the `ekf` profile is active).

```bash
./docker/tondo.sh up drive imu ekf
```

| Parameter | Default | Note |
| --- | --- | --- |
| `publish_odom_tf` | `true` | `false` when EKF publishes the odom TF |
| `odom_frame` / `base_frame` | `odom` / `base_footprint` | same frames as without EKF |
| `frequency` | `100.0` | with `predict_to_current_time`, no RViz extrapolation errors |
| `two_d_mode` | `true` | planar robot |

#### Calibrazione 2027-01-02 — ruote, IMU e AMCL tarati su prove reali

| Cosa | Valore | Perché |
| --- | --- | --- |
| Raggio ruota | 0.1155 m (era 0.11) | 2.00 m misurati: 1.905 m con 0.11, 2.004 m con 0.1155 |
| IMU in EKF | solo gyro z, covarianza 1e-4 | fermo per 30 s: gyro z 0 esatto; le accelerazioni davano ~3 cm/s di deriva da fermo, tolte |
| Yaw | niente yaw AHRS né yaw ruote | lo yaw AHRS viene dal magnetometro, disturbato in casa; gyro 359.5° su giro da 360° |
| AMCL | alpha1-4 0.05, update 0.10 m / 0.10 rad, sigma_hit 0.1, z_hit 0.8, z_rand 0.2, max_beams 120, resample 2 | su 2 m AMCL vede 1.86 m (prima 1.23), salti max 8 cm (prima 16); update a 0.05 non migliora, il limite è la mappa |

---

<a id="charger-monitor"></a>
## 🔌 Monitoraggio ricarica (Arduino) — stato di carica e tensioni

Un Arduino Uno/Nano (CH340, USB `1a86:7523`) legge solo ingressi analogici (nessun relè). Il nodo ROS `tondo_charger` legge la porta seriale e pubblica lo stato di carica.

### Hardware e pin — percorso seriale stabile e conversione ADC

| Elemento | Valore |
| --- | --- |
| MCU | Arduino Uno / Nano, CH340 (`1a86:7523`), solo letture analogiche |
| Percorso seriale | `/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0` (stabile) |
| `ttyUSB0` / `ttyACM0` | LiDAR / ODrive (non usare) |
| A0 | Corrente di carica, ACS712 20 A (0.100 V/A, zero a 2.5 V) |
| A1 | Tensione batteria (scale 5.994140625, offset 1.1) |
| A2 | Tensione caricatore (assunto lo stesso partitore di A1, da verificare) |

Conversione: `volt = adc/1023 * adc_vref * scale + offset` con `adc_vref = 5.0` (ADC 10 bit). I default `batt_scale` e `charger_scale = 5.994140625` con `offset = 1.1` riproducono la conversione della batteria del vecchio firmware con relè (`adc/1024*30 + 1.1`); lo sketch analog-only non ha costanti di calibrazione, quindi **verificare A2 con il multimetro**.

### Protocollo seriale — 115200 baud, 20 Hz, media su 30 campioni

| Campo | Valore |
| --- | --- |
| Formato | `$CHG,<seq>,<a0>,<a1>,<a2>*<XX>` (`XX` = XOR dei byte tra `$` e `*`) |
| Boot ID / Richiesta ID | `$ID,tondo_charger_monitor,1.0.0` / `?` |

**Nota:** aprire la porta seriale resetta l'Arduino.

### Topic ROS — cosa pubblica il nodo

| Topic | Tipo | Note |
| --- | --- | --- |
| `/charger/charging` | `std_msgs/msg/Bool` | `transient_local` (latched), reliable; true/false su cambio e periodicamente; false all'avvio o se i dati vanno persi |
| `/battery_state` (alias `/charger/battery_state`) | `sensor_msgs/msg/BatteryState` | stato batteria |
| `/charger/raw` | `std_msgs/msg/Float32MultiArray` | `[seq, a0, a1, a2]` |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | stato salute |

### Rilevamento ricarica — soglie con isteresi e debounce

| Parametro | Default |
| --- | --- |
| `charging_source` | `voltage` (A2 > soglia, anche a batteria piena) |
| `charging_threshold_v` / `charging_current_threshold_a` | 20.0 V (A2) / 0.1 A (A0) |
| `charging_hysteresis_v` / `charging_hysteresis_a` | 1.0 V / 0.05 A |
| `charging_debounce_s` | 1.0 s |

`charging_source` ammette anche `current` (A0 ≥ soglia) e `both`; tutti i parametri sono configurabili.

### Uso dal nodo dock/robot — non confondere `false` con "fuori dal dock"

Dopo il docking, attendere qualche secondo che `/charger/charging` diventi `true` per confermare il collegamento; marchiare il robot come *docked/charging* solo quando è `true`. **Non** trattare `false` come prova che il robot sia fisicamente fuori dal dock: `false` nasce anche quando i dati Arduino vanno persi (verificare `/diagnostics`). I consumatori devono usare QoS `transient_local` per ricevere il valore latched. Nav2 usa `SimpleNonChargingDock`; questo pacchetto non modifica il dock controller.

```python
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool

class ChargingMonitor(Node):
    def __init__(self):
        super().__init__('charging_monitor')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/charger/charging', self.cb, qos)
    def cb(self, msg):
        self.get_logger().info(f'charging={msg.data}')
```

### Verifica ROS da NUC — comandi di controllo

```bash
cd ~/ros_jazzy_bridge && ./shell.sh
source /opt/ros/jazzy/setup.bash
ros2 topic echo /charger/charging std_msgs/msg/Bool --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /battery_state sensor_msgs/msg/BatteryState --once
```

### Firmware, servizio e calibrazione — build, avvio e verifica

| Azione | Comando / valore |
| --- | --- |
| Build / flash | `firmware/tondo_charger_monitor/build_flash.sh build\|flash` |
| FQBN | `arduino:avr:uno` (Nano: `arduino:avr:nano`, o `...:cpu=atmega328old`) |
| Install arduino-cli | `mkdir -p ~/.local/bin && curl -fsSL https://github.com/arduino/arduino-cli/releases/download/v1.6.1/arduino-cli_1.6.1_Linux_64bit.tar.gz \| tar -xz -C ~/.local/bin arduino-cli && ~/.local/bin/arduino-cli core update-index && ~/.local/bin/arduino-cli core install arduino:avr` |
| Avvio servizio | `cd ~/Tondo && TONDO_LIDAR_DEVICE=/dev/rplidar TONDO_ODRIVE_DEVICE=/dev/ttyACM0 docker compose --env-file ~/Tondo/.env -f docker/compose.yaml --profile charger up -d --no-deps charger` |
| Dry run (prima fermare il servizio) | `... --profile charger run --rm --no-deps charger python3 -u -m tondo_charger --dry-run` (stampa ADC grezzi e tensioni sui pin) |

Il servizio `charger` (profilo `charger`) non ricostruisce l'immagine: il pacchetto è bind-mount read-only; le variabili di calibrazione (scale/offset per A0/A1/A2) sono mostrate nel servizio. L'utente host `tondo` non è nel gruppo `dialout`: per flashare dall'host serve che Luca esegua `sudo usermod -aG dialout tondo` e rientri.

**Calibrazione** — verificare prima i valori esistenti, cambiarli solo se non corrispondono: single-point `scale = misurato / tensione_pin` (offset 0); two-point `scale = (V2-V1)/(p2-p1)`, `offset = V1 - scale*p1`; zero ACS712 = tensione pin A0 a corrente nulla. Confrontare la batteria con `/battery/voltage` (~24.8 V). **Non collegare mai 24 V direttamente ai pin dell'Arduino.**

### TODO — symlink udev stabile

- [ ] Verify charger calibration with a multimeter (battery A1 and charger A2 on and off the dock, ACS712 zero on A0); values currently assumed A1/1024*30+1.1, same for A2, ACS712 20A zero 2.5 V.
- [ ] Charger monitor readings wrong at first deploy (2027-01-01): charger 17.1 V (A2 2.67 V) -> charging=false, current 13.2 A at standstill (A0 3.85 V); battery OK (24.85 V vs ODrive 25.0). Check wiring/floating pins and ACS712 zero, then set TONDO_CHARGER_* in .env. Board is a Mega 2560: flash with FQBN=arduino:avr:mega:cpu=atmega2560 (build_flash.sh defaults to Uno).
- [ ] Yahboom IMU (from branch feat/imu-yahboom fe5411d): now deployed permanently via USB at 100 Hz as compose service imu, with tondo_imu and imu_link in URDF v2; remaining: 6 vs 9-axis fusion.
- [ ] IMU: install udev rule ros2_ws/src/tondo_imu/udev/99-tondo-imu.rules (root) and switch to /dev/tondo_imu.
- [x] IMU mount pose (2027-01-01): case on the upper plate against the lidar mount, USB-C to the right; foro_D (0.1876, -0.010, 0.118), yaw -pi/2; imu_link about (0.163, 0.012, 0.122).
- [ ] Test the speaker (audio output on the robot).
- [ ] IMU barometer: use /imu/pressure (Pa) to estimate which floor the robot is on (reference pressure per floor, drift compensation); later.
- [ ] IMU improvements (redearch review): gyro bias calibration at startup + zero-velocity update when still; publish /imu/data_raw (no orientation); /diagnostics (rate, checksum errors, reconnects, bias); timestamp on receipt minus fixed latency; REP-103 axis check (flat acc z +9.8, CCW gyro z > 0, nose down acc x > 0) and board quaternion convention.
- [x] EKF accelerations (2027-01-02): tried ax/ay, removed (about 3 cm/s creep at rest: ax bias 0.33 m/s^2 from 1.9 deg IMU pitch); gyro covariance set to 1e-4.
- [ ] Laser odometry: rf2o_laser_odometry fusing vx and vyaw into the local EKF as a third source, no TF (proposal: [docs/laser-odometry-rf2o.md](docs/laser-odometry-rf2o.md)).
- [ ] AMCL: remaining error (1.86 m seen on 2.03 m, jumps up to 8 cm on the way back) is the map; remap the room with the calibrated odometry and retest.
- [ ] Lidar keeps spinning after shutdown (USB power stays on): enable NUC BIOS "Deep S4/S5" (Power > Secondary Power Settings).
- [ ] docker-rplidar-1 does not restart after a shutdown (Exited 137, unless-stopped counts the shutdown stop as a manual stop): fix the restart policy or start order.
- [ ] ODrive idle/closed-loop services (deployed 2027-01-01, Luca to test): /odrive/idle keeps the motors idle and USB connected (/detach_odrive is an alias), /odrive/closed_loop re-enables them, latched /odrive/state reports closed_loop, idle or disconnected; copied into docker-odrive-1, include in next image rebuild.

> **TODO (Luca, richiede root):** creare il symlink `/dev/tondo_arduino`. Regola di esempio: `SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="tondo_arduino", GROUP="dialout", MODE="0660"`.

---

<a id="kinect-v1"></a>
## 🎥 Microsoft Kinect v1 (ROS 2 Jazzy)

The custom `tondo_kinect_v1` package (`ros2_ws/src/tondo_kinect_v1/`) provides native ARM64 ROS 2 Jazzy support for the Xbox 360 Kinect v1 without legacy ROS 1 bridges:

- **RGB & Depth streaming:** direct `ctypes` bindings to `libfreenect` (`kinect_v1_node`), publishing calibrated RGB/depth images and `CameraInfo`.
- **Tilt motor & RGB LED ring:** ROS 2 topics to command the motorized tilt (`-30°..+30°`) and LED state.
- **4-Mic Direction of Arrival (DOA):** `kinect_audio_doa_node` uses GCC-PHAT across the 4-microphone linear array (`16 kHz`) to estimate sound azimuth and confidence.
- **Host requirement:** `host/modprobe/blacklist-kinect.conf` blacklists `gspca_kinect` so `libfreenect` can claim the USB camera interface cleanly.

---

<a id="hardware"></a>
## 🛠️ Hardware & USB IDs

| Component | Details / USB ID | Host Path / Group |
| --- | --- | --- |
| **Compute** | Raspberry Pi 5 (ARM64, Ubuntu 24.04 / Raspberry Pi OS) | — |
| **Chassis** | Two-layer CNC-cut round differential-drive frame ([CNC V3](https://github.com/lucahardonk/CNC_V3)) | See `hardware/3d_models/` |
| **Motor Controller** | ODrive v3.6 (FOC, USB `1209:0d32`) | `/dev/bus/usb`, `/dev/ttyACM*` (`plugdev`, `dialout`) |
| **2D LiDAR** | Slamtec RPLIDAR (CP2102, USB `10c4:ea60`) | `/dev/rplidar` symlink (`dialout`) |
| **3D Camera + Mic Array** | Microsoft Kinect v1 — Camera `045e:02ae`, Motor/LED `045e:02b0`, 4-Mic Audio `045e:02ad` | `/dev/bus/usb`, `/dev/snd` (`plugdev`, `audio`) |
| **Teleop** | USB / Bluetooth Gamepad | `/dev/input/js0` (`input`) |

ODrive calibration notes are preserved in [`docs/odrive_calibration.md`](docs/odrive_calibration.md).
Watchdog notes and the local mock-test command are in
[`docs/odrive-watchdog.md`](docs/odrive-watchdog.md).

Yahboom 10-axis IMU (CH340 USB `1a86:7523`): hardware, printed case, TF and driver usage are described in [`ros2_ws/src/tondo_imu/README.md`](ros2_ws/src/tondo_imu/README.md).

---

<a id="layout"></a>
## 📁 Repository Layout

| Path | Description |
| --- | --- |
| [`docker/`](docker) | ARM64 ROS 2 Jazzy base & Kinect Dockerfiles, CycloneDDS config, `compose.yaml`, and `tondo.sh` CLI |
| [`host/`](host) | Raspberry Pi 5 provisioning script (`setup_pi5.sh`), udev rules (`99-tondo.rules`), and Kinect modprobe blacklist |
| [`ros2_ws/src/`](ros2_ws/src) | ROS 2 Jazzy packages: `tondo_description`, `odrive_pkg`, `diff_drive_bridge`, `joystick_pkg`, `tondo_bringup`, `tondo_kinect_v1` |
| [`docs/`](docs) | Calibration and technical documentation (`odrive_calibration.md`); [`docs/models/`](docs/models) Intel NUC model; [`docs/apriltag/`](docs/apriltag) printable dock tags; [`docs/imu_case/`](docs/imu_case) IMU case |
| [`hardware/3d_models/`](hardware/3d_models) | SolidWorks, Fusion 360, DXF, CNC toolpaths, and printable STL mounts |
| [`media/`](media) | Build, bench-test, RViz, and SLAM map photos |
| [`gui_text_to_speech/`](gui_text_to_speech) | Text-to-speech GUI utility |
| [`src/`](src) | Third-party reference packages |

---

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

---

<a id="videos"></a>
## 🎬 Videos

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

---

<a id="authors"></a>
## 👤 Authors and Contributions

- **Luca Hardonk** designed, cut, built, and programmed the robot.
- Inspired by **Articulated Robotics** and their [ROS 2 differential-drive tutorial series](https://www.youtube.com/watch?v=OWeLUSzxMsw&list=PLunhqkrRNRhYAffV8JDiFOatQXuU-NnxT).

<a id="future"></a>
## 🔭 Future Work

- **3D SLAM & obstacle avoidance:** integrate Kinect v1 depth clouds with Nav2 costmaps.
- **Onboard AI voice agent:** combine the 4-mic DOA array, speakers, and local/remote voice agent for autonomous room navigation and interaction.
- **Manipulation:** add dual arms for household manipulation tasks.
