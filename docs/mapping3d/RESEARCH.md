# Mapping 3D con Kinect v1 su Tondo (ROS 2 Jazzy) — ricerca

Documento di ricerca, nessuna implementazione. Stato: **tutte le affermazioni sui pacchetti apt per Jazzy sono da verificare** (`apt-cache policy <pkg>` dentro `ros:jazzy-ros-base` o su packages.ros.org). Le 6 ricerche web previste hanno restituito risultati vuoti; il confronto si basa sulla conoscenza del dominio e sul codice del repo.

## 1. Contesto letto nel repo

- Robot: Intel NUC7i7BNH, no GPU. Tutto in Docker compose, immagine `tondo-base:jazzy` (`docker/base/Dockerfile`, Ubuntu 24.04 / ROS 2 Jazzy).
- TF/navigation: `map -> odom -> base_link/base_footprint -> lidar_link, camera_link`. `slam_toolbox` in mapping o localization (`ros2_ws/src/tondo_bringup/config/slam_toolbox.yaml`, `slam_localization.yaml`) su `map/mesiano_2`; Nav2 già presente.
- Kinect v1 (`ros2_ws/src/tondo_kinect_v1`): RGB 15 Hz, depth 15 Hz, `/kinect/depth/points` (PointCloud2 XYZ+rgb, circa 307200 punti grezzi per frame, QoS BEST_EFFORT), `/kinect/tilt/cmd` e `/kinect/tilt/state` in gradi, `/kinect/imu/accel`. Frame `camera_link_optical`; catene TF fisse `base_link -> camera_link (-0.11, 0, 0.8) -> camera_link_optical` (`tondo_description/urdf/camera.xacro`).
- Esiste già `rtabmap` in compose profilo `mapping3d` (`docker/rtabmap/mapping3d.launch.py`): avvia **solo il nodo SLAM** `rtabmap_slam/rtabmap`, con `publish_tf: true`, quindi pubblica `map -> odom` e **va in conflitto con slam_toolbox**. Usa `Grid/3D: true` ma remappa `depth/image` e non gestisce lo sweep del tilt. Database in `maps/rtabmap/rtabmap.db`, con `delete_db_on_start: true` di default.
- Sul branch `feat/kinect-tilt-tf` (commit 61ebd6f) esiste `base_camera_joint` revolute pubblicato su `/joint_states` dal feedback del tilt: va rebasato su `tondoV3` in futuro; in questa ricerca lo si assume come requisito TF.

## 2. Confronto delle alternative

| Soluzione | Pro | Contro | Pacchetti apt per Jazzy (DA VERIFICARE) | CPU NUC7 | Tilt |
|---|---|---|---|---|---|
| RTAB-Map (con odom/localizzazione esterna) | RGB-D completo, loop closure, grid 3D, mesh | Se fa SLAM pubblicato `map -> odom` litiga con slam_toolbox; va configurato `RGBD/LocalizeOnly` + `publish_tf=false` e odom esterno; più pesante; setup complesso | `ros-jazzy-rtabmap-ros`, `ros-jazzy-rtabmap-launch` (già usato nel repo) | Alto: registration RGB-D a 15 Hz su i7-7gen senza GPU è al limite | Non gestisce il tilt: servono TF dinamici corretti o nuvole pre-transformate |
| OctoMap (`octomap_server`) | Occupancy 3D, octree, compatto, standard per navigazione 3D | Non usa colore, solo occupancy; non fa SLAM; richiede cloud già trasformata in `map` | `ros-jazzy-octomap-server`, `ros-jazzy-octomap-mapping`, `ros-jazzy-octomap-rviz-plugins` (DA VERIFICARE) | Medio: voxel carving a 10-14 Hz con downsample è fattibile | Accetta cloud in frame `map`; tilt gestito da chi transforma |
| Voxblox / nvblox | TSDF, mesh, ottimo per mapping 3D | nvblox richiede GPU/CUDA: escluso sul NUC. Voxblox (CPU) non è un pacchetto ROS 2 Jazzy mainstream, integrazione manuale | `ros-jazzy-voxel-grid` ecc. (DA VERIFICARE; voxblox ROS2 non standard apt) | Voxblox CPU pesante; nvblox impossibile senza GPU | Come OctoMap: cloud in `map` |
| Accumulo semplice PCL (voxel grid + cloud in `map`) | Massimo controllo, minimo overhead, nessuna dipendenza extra oltre a PCL; perfetto per nuvola coerente con `map` di slam_toolbox | No TSDF/mesh nativo, no occupancy; salvataggio custom (PCD) | `ros-jazzy-pcl-ros`, `ros-jazzy-pcl-conversions`, `libpcl-dev` (DA VERIFICARE) | Basso-medio con downsample aggressivo | Il nostro nodo accumula: trasforma ogni cloud con TF `camera_link_optical -> map` all'istante del frame |

**Raccomandata: accumulo semplice di nuvole PCL nel frame `map` di slam_toolbox**, con voxel grid downsample e salvataggio PCD. Evita un secondo SLAM, nessuna GPU, integra il tilt nel nodo di accumulo. OctoMap è un upgrade opzionale in futuro (lo stesso accumulatore può pubblicare una cloud occupancy su `/map3d/points` consumata da `octomap_server`).

## 3. Architettura proposta

Nodi e servizi in un nuovo package `tondo_mapping3d` (Python/rclpy + PCL via `pcl_ros` o NumPy per il voxel grid, per ridurre dipendenze).

- **Nodo `map3d_accumulator`**: sottoscrive `/kinect/depth/points`; per ogni cloud:
  1. legge il tilt dall'ultimo `/kinect/tilt/state` e il timestamp del frame;
  2. richiede a TF2 la transform `camera_link_optical -> map` al timestamp del cloud (usa il buffer TF; con il joint revolute rebasato, `base_camera_joint` pubblica la rotazione del tilt su `/joint_states`, quindi `robot_state_publisher` genera la TF corretta);
  3. se la TF non è disponibile o il robot si è mosso, **scarta il frame** (nessun accumulo mentre ci si muove);
  4. trasformata la cloud in `map`, downsample con voxel grid (es. 5 cm), accumula in un vettore di punti; pubblica `/map3d/cloud` (PointCloud2 in `map`) a rate ridotto (es. 1 Hz) per RViz;
  5. parametri chiave: `voxel_size`, `min_range`, `max_range`, `accumulation_enabled`, `map_frame: map`, `camera_frame: camera_link_optical`, `max_accumulated_points` (limite memoria), `save_path`.
- **Servizio `map3d`** (nome servizio `/map3d/sweep`, tipo custom `tondo_mapping3d/srv/Map3d.srv`):
  - Richiesta: `string site_name` (es. `mesiano_2_punto_a`), `float32 tilt_start_deg`, `float32 tilt_end_deg`, `float32 tilt_step_deg`, `float32 settle_timeout_sec`, `bool require_stationary`.
  - Risposta: `bool success`, `string message`, `int32 clouds_accumulated`, `string output_path`.
  - Comportamento: verifica che il robot sia fermo (nessun movimento in `/odom` o `/cmd_vel` per `settle_timeout_sec`); per ogni angolo del sweep pubblica `/kinect/tilt/cmd` (Float32 gradi), attende che `/kinect/tilt/state` sia stabile entro tolleranza (es. 0.5°) per un tempo minimo, poi abilita l'accumulo per un numero di frame / secondi; alla fine disabilita accumulo, salva la mappa.
  - In futuro Nav2: un behavior/nav2 plugin o un nodo orchestratore chiama `/map3d/sweep` dopo che Nav2 ha raggiunto un waypoint; ogni site salva un file separato o aggiunge alla mappa globale.
- **Salvataggio/caricamento**: servizio `/map3d/save` e `/map3d/load` (o parametri della richiesta `map3d`); formato PCD (PCL) in `maps/mapping3d/<site>.pcd` + un YAML con metadati (frame, voxel size, numero punti). RViz: display PointCloud2 su `/map3d/cloud` con frame `map`, colore rgb.
- **TF**: un solo autore di `map -> odom` = slam_toolbox. Il nodo accumulator **non pubblica TF**. Per il tilt serve il joint revolute (`feat/kinect-tilt-tf`) pubblicato su `/joint_states`; in assenza, fallback: il nodo accumulator applica manualmente la rotazione di tilt alla cloud in `camera_link` prima della transform TF (approssimazione, da verificare).

## 4. Compose: servizi da aggiungere (proposta, non implementata)

Nel profilo `mapping3d`, sostituire/rimuovere il servizio `rtabmap` attuale (che pubblica TF in conflitto) e aggiungere:

- `mapping3d`: build su `tondo-base:jazzy` + `ros-jazzy-pcl-ros` (DA VERIFICARE), command `ros2 run tondo_mapping3d map3d_accumulator`; volumi `../maps/mapping3d:/maps/mapping3d`.
- `kinect` già esistente (profilo `kinect`) deve girare insieme.
- RViz: config in `ros2_ws/src/tondo_description/rviz/` con display `/map3d/cloud`.

## 5. Budget CPU realistico (NUC7i7BNH, no GPU)

- Nav2 + slam_toolbox già girano; il Kinect driver usa un thread libfreenect.
- Il nodo accumulator deve fare downsample **prima** di accumulare: da 307200 punti grezzi a pochi migliaia con voxel 5 cm. NumPy vectorizzato o PCL `VoxelGrid` a 14 Hz su i7-7gen: fattibile ma al limite se Nav2 è pieno; recommended rate di accumulo 5-7 Hz (subsample dei frame) durante lo sweep, non 14 Hz continui.
- OctoMap/RTAB-Map in SLAM mode sarebbe troppo pesante; in locale-only/accumulazione sono più leggeri ma non necessari.
- Misurare con `top`/`htop` dentro i container durante un test sul robot (DA FARE).

## 6. File nel repo (proposta)

```
ros2_ws/src/tondo_mapping3d/
  package.xml
  setup.py / CMakeLists.txt
  tondo_mapping3d/
    map3d_accumulator.py
    map3d_sweep_node.py        # servizio sweep + save/load
  srv/Map3d.srv
  config/map3d.yaml
  launch/mapping3d.launch.py
docker/mapping3d/Dockerfile   # oppure profile mapping3d su tondo-base
docs/mapping3d/RESEARCH.md    # questo file
maps/mapping3d/               # output PCD/YAML
```

## 7. Rischi e test sul robot

- TF del tilt: senza joint revolute rebasato, la cloud non è nella posa corretta; testare che `camera_link_optical -> map` cambi con il tilt.
- QoS BEST_EFFORT di `/kinect/depth/points`: il subscriber deve usare sensor-data QoS.
- Timestamp RGB vs depth: il driver usa stamp separati; per la cloud si usa `depth_stamp`, da verificare la coerenza con TF.
- Robot in movimento: scartare i frame; testare che lo sweep si interrompa se `/odom` cambia.
- Memoria: cloud accumulate illimitate; imporre cap e salvataggio periodico.
- Pacchetti apt per Jazzy: verificare `apt-cache policy ros-jazzy-pcl-ros ros-jazzy-octomap-server` dentro il container.
- Test sul robot (DA FARE, nessun comando eseguire ora): sweep da fermo in un punto noto, confronto nuvola 3D con mappa 2D `mesiano_2`, verifica che non ci siano due autore `map -> odom`.

## Fonti / link (da verificare, ricerche web vuote)

- RTAB-Map ROS 2: https://introlab.github.io/rtabmap/ e https://github.com/introlab/rtabmap_ros
- OctoMap ROS 2: https://github.com/OctoMap/octomap e docs.ros.org octomap_server
- PCL ROS 2: https://github.com/ros-perception/perception_pcl
- nvblox (richiede GPU): https://github.com/nvblox/nvblox
- ROS 2 Jazzy packages: https://docs.ros.org/en/jazzy/

Nota: nessuna fonte web è stata effettivamente letta (backend di ricerca ha restituito liste vuote); i link sono riferimenti noti da verificare.
