# Tondo: IMU, fusione e rilevamento collisioni

## Kinect v1: accelerometro secondario, non una IMU

Il Kinect v1 ha solo un accelerometro a 3 assi e un motore di tilt, **nessun giroscopio**. Il driver attuale (`kinect_v1_node`) pubblica `/kinect/imu/accel` come `geometry_msgs/msg/Vector3Stamped` in `camera_link_optical`, con sensor-data QoS. Non esiste un topic `sensor_msgs/msg/Imu`: mancano giroscopio e quaternion.

I valori sono raw int16; la conversione interna usa `accelerometer_mks()` con `FREENECT_COUNTS_PER_G = 819.0`. La pubblicazione configurata è `state_publish_rate: 10.0`, ma la frequenza reale misurata è **circa 7,5 Hz**.

| Misura a riposo | x | y | z |
|---|---:|---:|---:|
| Media (counts) | -6,8 | 774,1 | -5,5 |
| Dev. std (counts) | 7,14 | 6,10 | 4,96 |
| Dev. std (m/s²) | 0,086 | 0,073 | 0,059 |

La conversione è circa `9,81/819 = 0,01198 m/s² per count`.

**Perché va calibrato e usato solo come sensore secondario:**

- L'accelerometro **si muove con il tilt della camera**: ignorare gli spike mentre il motore di tilt si muove e compensare il tilt durante la stima di roll/pitch del robot.
- La magnitudine media è circa **774 counts contro 819 counts/g** (≈ 9,27 m/s²): il guadagno non è calibrato.
- La frequenza bassa **rende il Kinect inadatto a rilevare urti brevi**; usarlo ora solo come **detettore di bump secondario**. Per il yaw rate serve un IMU dedicato.

## IMU dedicato: BNO085 su ESP32 dedicato

**Raccomandazione:** un **ESP32 dedicato**, connesso via USB al NUC con nome stabile `/dev/serial/by-id`, lasciando l'Arduino esistente al charging monitor (A0 = ACS712 20 A, A1 = tensione batteria, A2 = tensione caricabatterie). Alternativa: riutilizzare l'Arduino esistente con un **MPU6050** (più leggero), condividendo il link seriale.

L'Adafruit **BNO08x library richiede più RAM di quanto un Arduino Uno o Leonardo abbia**: per il BNO085 usare **ESP32 o Mega**.

| Modulo | Indirizzi I2C | Cablaggio |
|---|---|---|
| BNO085 | **0x4A** (DI low, default); **0x4B** solo con DI high | ESP32: VCC→3V3, GND→GND, SDA→GPIO21, SCL→GPIO22 |
| BMI088 | **Accelerometro 0x18/0x19 e giroscopio 0x68/0x69** (due dispositivi I2C) | Arduino A4/A5; ESP32 GPIO21/22 |
| MPU6050 | **0x68** (AD0 low) o **0x69** (AD0 high) | Stessi bus; chip 3,3 V |

Note sul cablaggio:

- **Arduino Uno/Nano:** SDA A4, SCL A5. **Mega:** SDA 20, SCL 21. Il modello esatto di Arduino è ignoto.
- Se un Arduino a 5 V pilota un modulo solo 3,3 V serve un **level shifter bidirezionale**; alcuni breakout (es. Adafruit BNO085) **integrano già** lo level shifting.
- Il breakout GY-521 (MPU6050) ha tipicamente un regolatore 3,3 V, ma **i pull-up I2C vanno verificati**.

**Posizionamento:** l'IMU va fissato **rigidamente al telaio vicino al centro di rotazione**, assi allineati a **REP-103** (x avanti, y sinistra, z su), lontano dai motori. Usare il **game rotation vector del BNO085** o il giroscopio raw per evitare interferenze magnetiche dei motori; **non serve yaw assoluto**.

## Fusione EKF: combinare velocità delle ruote e giroscopio prima di passare il TF

Usare `robot_localization` (`ekf_filter_node`), output predefinito `/odometry/filtered`. Stato a 15 elementi. Nella configurazione 2D iniziale: wheel odometry per `vx, vy, vyaw`; IMU solo per `vyaw`.

**YAML proposto** (da adattare a launch e covariances reali):

```yaml
ekf_filter_node:
  ros__parameters:
    frequency: 20.0
    sensor_timeout: 0.5
    two_d_mode: true
    publish_tf: false       # fase shadow; true dopo validazione
    map_frame: map
    odom_frame: odom
    base_link_frame: base_footprint
    world_frame: odom
    odom0: /wheel/odom
    odom0_config: [false, false, false, false, false, false,
                   true, true, false, false, false, true,
                   false, false, false]
    odom0_differential: false
    odom0_relative: false
    odom0_queue_size: 10
    imu0: /imu/data
    imu0_config: [false, false, false, false, false, false,
                  false, false, false, false, false, true,
                  false, false, false]
    imu0_queue_size: 20
```

**Covariances** (valori iniziali da tarare):

| Sorgente | Campo | Varianza iniziale |
|---|---|---|
| diff_drive_bridge | vx | 0,01 |
| diff_drive_bridge | vy | 0,01 |
| diff_drive_bridge | vyaw | 0,02 |
| IMU | vyaw | 0,01 |

`/odom` oggi ha covariances a zero: l'EKF rischierebbe di trattarle come informazione troppo precisa. Per i campi IMU non disponibili usare la convenzione `sensor_msgs/Imu`: impostare **solo i campi mancanti** a `-1`, cioè `orientation_covariance[0]`, `angular_velocity_covariance[0]` o `linear_acceleration_covariance[0]` a seconda del campo non disponibile. Non inventare covariances zero per dati assenti.

**Frame:** URDF statico proposto `base_footprint -> imu_link`; `base_link_frame: base_footprint`; catena `base_footprint -> base_link -> camera_link` (`base_camera_joint`) `-> camera_link_optical`.

**Switch:** la ridenominazione dell'odometry wheel **non è obbligatoria**. Piano più semplice:

1. Aggiungere il parametro proposto `publish_tf` a `diff_drive_bridge`.
2. Rinomare l'odometry wheel di `diff_drive` sul topic proposto `/wheel/odom`, usato come `odom0` dell'EKF.
3. Rinomare l'output EKF `/odometry/filtered` su **`/odom`**, così i consumer esistenti (`bt_navigator`, `velocity_smoother`, `controller_server`, `tag_relocalizer`, `map3d`) continuano a ricevere `/odom`.
4. **AMCL continua a pubblicare `map -> odom`**. Mai far consumare all'EKF il proprio output.
5. **Allo switch: disattivare il TF di `diff_drive_bridge` tramite il nuovo parametro `publish_tf: false` ed enable EKF `publish_tf: true`**, in modo che un solo nodo pubblichi `odom -> base_footprint`.

AMCL usa `base_frame_id: base_footprint`, `odom_frame_id: odom`, `global_frame_id: map`, `tf_broadcast: true`. L'EKF con `world_frame: odom` pubblica solo `odom -> base_footprint`.

**Test sul robot:** ferma 30 s, linea retta 2 m, rotazione 360° in entrambe le direzioni con confronto, docking. **Rollback:** ripristinare le impostazioni precedenti.

## Collisioni: più livelli complementari fermano il robot attraverso twist_mux

| Layer | Nodo | Topic di input | Topic di output | Parametri |
|---|---|---|---|---|
| Preventivo | `collision_monitor` | `/scan` | `/cmd_vel_smoothed -> /cmd_vel/nav` | `FootprintApproach` + `StopPolygon` e `SlowdownPolygon` (proposti) |
| Elettrico | `odrive_velocity_controller` | — | `/left_wheel/current`, `/right_wheel/current` (`std_msgs/msg/Float32`) → proposto `collision_detector` | — |
| Rilevamento (proposto) | `collision_detector` | `/diff_drive_controller/cmd_vel`, wheel odometry, `/imu/data` o `/kinect/imu/accel`, `/bumper` (`std_msgs/msg/Bool`, proposto) | `/safety/stop`, `/collision_detector/events` | `current_threshold_a`, `current_duration_s`, `accel_spike_threshold`, `stall_timeout_s` (proposti) |
| Mux | `twist_mux` | `/safety/stop` | — | — |
| Emergenza hardware | — | — | — | **Indipendente da ROS** |

Il node attuale `odrive_velocity_controller` usa la native ODrive Python USB API: `_read_and_publish()` gira a 10 Hz e logga le correnti solo se `status_log` è true. `docs/odrive_calibration.md` indica `current_lim = 40`, non una soglia universale. Proposto: pubblicare `/left_wheel/current` e `/right_wheel/current` a 10 Hz da `_read_and_publish()` (non esistono già).

**Correzioni sulla configurazione esistente:**

- `tondo_dock.py` **pubblica già `/cmd_vel/nav`**, che entra già in `twist_mux`: è **solo `collision_monitor` che viene bypassato dal docking**, non il mux.
- **Limiti laser:** il box configurato è `x -0.34..0.18`, `y -0.235..0.235`; `scan_min_range` espande ogni lato di `box_margin 0.02`, quindi l'area effettiva è **`x -0.36..0.20`, `y -0.255..0.255`**.

**Docking:** permettere un **poligono posteriore ridotto solo nella fase finale** del docking; tenere attivi gli stop di current, bumper e stall. Il contatto vicino al dock è **già gestito da `contact_x`**.

**Bumper:** switch **normalmente chiusi in serie** a un input digitale con pull-up, es. **ESP32 GPIO4 o Arduino D2**.

**Soglie:** tutti i valori sono **iniziali, da calibrare da rosbag**.

## Collisioni, opzioni ordinate: prima la prevenzione e la corrente dei motori

| Priorità | Opzione | Uso e limiti |
|---:|---|---|
| 1 | Nav2 `collision_monitor` | Previene il contatto rallentando o fermando il robot in base a `/scan`. Oggi la sua azione `FootprintApproach` in `ros2_ws/src/tondo_bringup/config/nav2_params.yaml` ha `enabled: false`. Entrata `/cmd_vel_smoothed`, uscita `/cmd_vel/nav`, stato `/collision_monitor_state`. |
| 2 | Corrente ODrive | Rileva presto un motore che spinge contro un ostacolo, prima che la batteria cali. |
| 3 | Paraurti | Ultima protezione fisica, anche per ostacoli bassi non visti dal LiDAR. |
| 4 | Picchi di accelerazione IMU | Secondario; con il Kinect la frequenza è bassa. |
| 5 | Stallo da comando ed encoder | Già presente solo nel docking; estenderlo a `collision_detector` usando l'odometria grezza delle ruote. |

**ODrive:** `odrive_velocity_controller` (`ros2_ws/src/odrive_pkg/odrive_pkg/odrive_vel_control_node.py`) legge già `axis.motor.current_control.Iq_measured`, `axis.motor.current_control.Iq_setpoint` e `axis.motor.config.current_lim` in `check_axis_state()`, ogni secondo e solo per i log con `status_log`. `axis0` è la ruota sinistra, `axis1` la destra. Lo stesso nodo pubblica `odrv.vbus_voltage` su `/battery/voltage`; `watchdog_timeout` ha default 0,5 s. Una tensione in calo può fare da ulteriore segnale di stop.

**Dettagli della catena di stop:** `twist_mux` è un nodo personalizzato (`ros2_ws/src/tondo_bringup/tondo_bringup/twist_mux_node.py` e `twist_mux_logic.py`) che riceve `/cmd_vel/joy` e `/cmd_vel/nav` e pubblica `/diff_drive_controller/cmd_vel`; non ha le funzioni di blocco del pacchetto standard. Va aggiunto nel codice un blocco permanente attivato da `/safety/stop` (`std_msgs/msg/Bool`, proposto): il mux pubblica velocità zero e ignora joystick, navigazione e docking fino al servizio proposto `/safety/reset` (`std_srvs/srv/Trigger`). Alla collisione vanno anche annullati gli obiettivi Nav2 e il docking (`/tondo_dock/cancel`). I comandi inviati direttamente a `/left_wheel/cmd_vel` e `/right_wheel/cmd_vel` aggirano il mux: va previsto un controllo anche in `odrive_velocity_controller` oppure va escluso quel percorso.

**Docking attuale:** sul robot, `docker/apriltag/tondo_dock.py` usa `stall_time_s` (default 1,5 s), `stall_grace_s` 2,5 s, `stall_min_move` 0,004 m, `stall_min_rot` 0,01 rad e `contact_x` 0,08 m. Mantenere questo controllo durante il contatto intenzionale con il dock.

**Kinect:** `ros2_ws/src/tondo_kinect_v1/tondo_kinect_v1/tilt.py` indica a riposo e in piano circa `(0, -g, 0)`, mentre la misura dal vivo ha y media **+774** counts. Verificare il segno prima di usare questi dati per roll e pitch.

## Rilascio e ritorno alla configurazione attuale: iniziare senza modificare i TF

1. Aggiungere `ros-jazzy-robot-localization` a `docker/base/Dockerfile`: il pacchetto è presente nel container attuale, ma non è elencato nel Dockerfile.
2. Avviare l'EKF in parallelo con `publish_tf: false`, leggendo `/odom` e pubblicando `/odometry/filtered`, dopo aver riempito le covarianze delle ruote. Registrare un rosbag e confrontare le due odometrie.
3. Solo dopo i test, fermare il robot e applicare insieme i remapping (`/wheel/odom` per le ruote, `/odom` per l'EKF) e il cambio del proprietario del TF `odom -> base_footprint`. Controllare che ci sia un solo pubblicatore di questo TF e che AMCL continui a pubblicare `map -> odom`.
4. Per tornare indietro, rimuovere i remapping, riattivare il TF di `diff_drive_bridge` e disattivare quello dell'EKF.

## Prossimi passi: iniziare dai controlli software a basso costo

| TODO proposed | Effort |
|---|---:|
| Verificare calibrazione/segno Kinect e frequenza reale | 0,5–1 giorno |
| Aggiungere dependency Docker e EKF in shadow | 1–2 giorni |
| Covariances, TF switch e test rollback | 1 giorno |
| Scegliere IMU, cablaggio e driver `/imu/data` | 1–2 giorni |
| Esporre ODrive currents e calibrare soglie | 1–2 giorni |
| Lock latched nel mux e audit dei bypass | 1–2 giorni |
| Validare box laser, abilitare collision_monitor e test docking | 1–2 giorni |
| **Totale stimato** | **≈ 7–12 giorni** |

Domande aperte per Luca:

1. Quale Arduino/ESP32 è disponibile e quali pin sono liberi?
2. BNO085 con orientation o solo gyro/accel?
3. Si usano ancora comandi wheel diretti?
4. Quale policy per le interruzioni temporanee durante il docking?
5. Quali soglie current sono sicure per il firmware ODrive installato?

File di riferimento verificati: `diff_drive_bridge.py`, `odrive_vel_control_node.py`, `twist_mux_node.py`, `twist_mux_logic.py`, `scan_min_range_node.py`, `nav2_params.yaml`, `camera.xacro`, `docker/base/Dockerfile`, `docker/apriltag/tondo_dock.py`, `docs/odrive_calibration.md`.
