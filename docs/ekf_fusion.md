# Draft EKF a 2D con `robot_localization`

Bozza locale, non attivata né validata sull'hardware. Il filtro usa `/odom` e
`/imu/data` e pubblica `odom -> base_footprint`. AMCL deve pubblicare solo
`map -> odom`.

## Dipendenze e dati

- `diff_drive_bridge` produce `/odom`, gli encoder e `base_footprint`.
- Il nodo Yahboom è solo sul ramo `feat/imu-yahboom` (`fe5411d`): per usarlo va
  integrato separatamente, non copiato qui. Pubblica `/imu/data`
  (`sensor_msgs/Imu`, QoS depth 10), frame `imu_link`, quaternion AHRS,
  velocità angolari in rad/s e accelerazioni in m/s². Le covarianze predefinite
  sono `0.01 I` per orientazione e giroscopio e `0.1 I` per accelerazione;
  vanno misurate/calibrate prima di affidarsi al filtro.
- Il ramo IMU contiene anche un TF segnaposto `base_link -> imu_link`
  all'identità. Va sostituita con la vera geometria URDF; l'EKF richiede il TF
  completo fino a `imu_link`.
- Per il draft si fondono yaw assoluto AHRS (`imu0_config[5]`) e velocità
  angolare Z (`[11]`). Il primo corregge il drift cumulativo dell'odometria;
  il secondo descrive il movimento istantaneo. Roll, pitch e accelerazione non
  entrano perché il robot opera sul piano e l'AHRS è già disponibile. Non si
  fondono yaw odometrico né accelerazione lineare.

## Attivazione (dopo l'integrazione IMU)

Sul NUC, nel container ROS Jazzy:

    cd ~/ros_jazzy_bridge
    ./shell.sh
    source /opt/ros/jazzy/setup.bash
    source /ros2_ws/install/setup.bash
    ros2 launch tondo_bringup ekf.launch.py

Nel Compose il servizio `ekf` richiede il profilo `ekf`, disattivato di default:

    PUBLISH_ODOM_TF=false docker compose --profile drive --profile ekf up -d

Il Compose non include il driver IMU: esso deve essere aggiunto dal ramo IMU.
Con EKF attivo `diff_drive` riceve `publish_odom_tf:=false`; con EKF spento il
parametro resta `true`, quindi il comportamento precedente è invariato. Non
lasciare mai due publisher sullo stesso TF.

## Geometria e integrazioni live da verificare

La geometria richiesta è raggio ruota 0,11 m, passo ruote 0,41 m e
`base_link` 0,11 m sopra `base_footprint`. La copia live contiene però anche:
raggio/passo già impostati in Compose, `base_offset_x:=0.0`, URDF con
`base_footprint -> base_link` a `xyz="0 0 0.125"` (non 0,11), Nav2
`robot_base_frame: base_footprint` (tranne `bt_navigator`, ancora `base_link`)
e una versione URDF più recente (`*_v2`, senz'IMU). Queste differenze non sono
state copiate in questo ramo.

Prima dell'attivazione occorre concordare il centro di rotazione reale,
correggere l'altezza nel TF IMU/URDF e uniformare i frame di Nav2. La catena
attesa è `map -> odom -> base_footprint -> base_link -> robot_center ->
sensori`; non aggiungere `map -> base_footprint`.

## Test sul robot (solo dopo revisione)

Con EKF attivo verificare una sola origine per `odom -> base_footprint`:

    ros2 topic echo /odom --once
    ros2 topic echo /imu/data --once
    ros2 run tf2_tools view_frames
    ros2 topic hz /tf

1. **Rotazione in luogo:** ruotare di circa 90°, fermarsi, attendere 5 s.
   Confrontare lo yaw integrato di `/odom` con yaw di `/imu/data`; l'EKF non
   deve derivare dopo la fermata. Misurare errore angolare e tempo di
   assestamento.
2. **Linea retta:** percorrere circa 1 m e fermarsi. Confrontare `/odom` grezzo,
   `/odometry/filtered` e TF; verificare assenza di deriva laterale e di salto
   quando si ferma.
3. **Odometria vs EKF vs AMCL:** con AMCL attivo (`map -> odom`), confrontare
   `map -> base_footprint` e `/odometry/filtered` durante rotation e linea
   retta. AMCL può correggere la posizione globale; l'EKF resta in `odom`.

Criteri iniziali: nessun TF duplicato, messaggi regolari, nessun salto > 0,2 m
o > 15° senza movimento, errore finale yaw entro 5° e deriva a fermo entro
2° in 10 s. Sono soglie da confermare, non un risultato già misurato.
