# tondo_mapping3d

Mappatura 3D con la Kinect: accumula le nuvole di punti in un sweep di tilt e
le trasforma nel frame `map` di slam_toolbox. Nessuna elaborazione finche'
nessuno sweep non e' richiesto. Le mappe sono salvate come PCD binario v0.7 +
metadati YAML in `/maps/mapping3d`.

## Interfacce

| Tipo | Nome | Scopo |
|---|---|---|
| Subscribed | `/kinect/depth/points` (PointCloud2, sensor data) | Nuvole Kinect |
| Subscribed | `/kinect/tilt/state` (Float32, sensor data) | Feedback tilt; NaN = stato L2 |
| Subscribed | `/odom` (Odometry) | Rileva movimento del robot |
| Subscribed | `/teleop/enable` (Bool) | L2: interrompe lo sweep |
| Published | `/kinect/tilt/cmd` (Float32) | Comandi di tilt |
| Published | `/map3d/cloud` (PointCloud2, transient local) | Mappa accumulata |
| Service | `/map3d` (std_srvs/Trigger) | Avvia sweep con default, ritorna subito |
| Service | `/map3d/save`, `/map3d/load`, `/map3d/reset` (Map3dFile) | Salvataggio/caricamento/azzera mappa |
| Action | `/map3d/sweep` (Map3dSweep) | Sweep con progresso e cancellazione |

## Comandi

```bash
# Avvio con profilo (richiede kinect, slam, drive)
docker compose --profile map3d --profile kinect --profile nav --profile drive up -d

# Sweep con default
ros2 service call /map3d std_srvs/srv/Trigger

# Sweep con angoli personalizzati
ros2 action send_goal /map3d/sweep tondo_mapping3d_interfaces/action/Map3dSweep \
  "{tilt_angles_deg: [-15.0, 0.0, 15.0], max_frames_per_angle: 3, site_name: 'salone'}"

# Salvataggio / caricamento
ros2 service call /map3d/save tondo_mapping3d_interfaces/srv/Map3dFile "{file_name: 'salone'}"
ros2 service call /map3d/load tondo_mapping3d_interfaces/srv/Map3dFile "{file_name: 'salone'}"
```

Lo sweep si interrompe se il robot si muove, `/teleop/enable` diventa true,
`/odom` manca o va in timeout, o il feedback di tilt scade. La camera torna a
0 gradi a fine sweep e su timeout. Il tour autonomo con Nav2 si avvia con
`ros2 run tondo_mapping3d map3d_tour --ros-args -p waypoints:="['p1','p2']"`.

## Test

```bash
uvx pytest ros2_ws/src/tondo_mapping3d/test
```

Test da fare sul robot: due nuvole sintetiche a tilt diversi trasformate con
TF coerente devono cadere sullo stesso piano; salvataggio e ricaricamento deve
conservare coordinate e colori.
