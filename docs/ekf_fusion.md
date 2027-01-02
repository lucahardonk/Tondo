# Draft EKF 2D con `robot_localization`

Bozza non attivata né validata sull'hardware. Il filtro usa `/odom` e `/imu/data` e pubblica `/odometry/filtered` e `odom -> base_footprint`. AMCL continua a pubblicare `map -> odom`.

## Scelta della fusione

L'EKF gira a 100 Hz con odometria ruote a 20 Hz e IMU a 100 Hz (provata sul robot: 99,9 Hz, nessun errore di checksum).

- Ruote: `vx`, `vy` e `vyaw` di `/odom`. Il `vyaw` delle ruote ha una varianza maggiore e resta utile se l'IMU si scollega.
- IMU: solo velocità angolare Z. Non si usa lo yaw assoluto dell'AHRS, perché in casa i motori e le parti metalliche disturbano il magnetometro e perché l'orientamento iniziale dell'IMU sposterebbe `odom`. L'orientamento assoluto resta compito di AMCL.
- Non si usano roll, pitch e accelerazioni lineari. Filtro in modalità 2D.
- `diff_drive_bridge` ora pubblica covarianze diverse da zero. Valori iniziali da tarare: varianza `vx` e `vy` 0,01; `vyaw` ruote 0,04; giroscopio IMU 0,01 (default di `tondo_imu`).

## Dipendenze e geometria

- Il nodo Yahboom è sul ramo separato `feat/imu-yahboom` (`fe5411d`) e va integrato prima dell'uso. Frame `imu_link`, QoS depth 10.
- `imu_link` è un segnaposto: fissare l'IMU al telaio, con gli assi REP-103, e aggiornare l'URDF. L'EKF richiede il TF fino a `imu_link`. Se il ramo IMU non contiene `imu_link` nell'URDF v2, aggiungerlo lì.
- Geometria misurata: raggio ruota 0,11 m, interasse 0,41 m, `base_link` a 0,11 m sopra `base_footprint`.
- Catena: `map -> odom -> base_footprint -> base_link -> robot_center -> sensori`.
- Nella copia live del robot, URDF v2 e `base_offset_x=0.0` sono già aggiornati. Questo ramo parte da main: al momento dell'integrazione conservare quelle modifiche live.

## Attivazione sul robot (dopo l'integrazione IMU)

Sul robot, insieme al profilo IMU:

    ./docker/tondo.sh up drive lidar kinect nav imu ekf

Con il profilo `ekf`, `docker/tondo.sh` imposta automaticamente `PUBLISH_ODOM_TF=false`, così solo l'EKF pubblica `odom -> base_footprint`. Se si usa direttamente `docker compose`, impostare la variabile a mano:

    cd docker
    PUBLISH_ODOM_TF=false docker compose --profile drive --profile imu --profile ekf up -d

Per tornare alla sola odometria delle ruote, fermare il servizio EKF e avviare senza profilo `ekf`: `publish_odom_tf` torna `true`. Il profilo `all` non attiva l'EKF.

## Test

Registrare durante le prove `/odom`, `/imu/data`, `/odometry/filtered`, `/amcl_pose`, `/tf` e `/tf_static`, per confrontare gli stessi movimenti.

Dal NUC, nel container ROS Jazzy:

    cd ~/ros_jazzy_bridge
    ./shell.sh
    source /opt/ros/jazzy/setup.bash
    ros2 topic echo /odom --once
    ros2 topic echo /imu/data --once
    ros2 topic echo /odometry/filtered --once
    ros2 topic echo /amcl_pose --once
    ros2 run tf2_ros tf2_echo map base_footprint
    ros2 run tf2_ros tf2_echo odom base_footprint

Prima di muoversi controllare con `ros2 run tf2_tools view_frames` che ci sia un solo `odom -> base_footprint`.

1. **Rotazione in luogo:** ruotare col joystick di 90° e poi di 360°, a sinistra e a destra, segnando l'orientamento iniziale e finale sul pavimento. Confrontare la variazione di yaw di ogni sorgente con quella reale e controllare che la posizione resti quasi ferma.
2. **Linea retta:** percorrere 1–2 m misurati col metro. Confrontare la distanza percorsa e la deriva laterale.
3. **Odometria vs EKF vs AMCL:** confrontare le variazioni rispetto all'inizio della registrazione. `/odom` e `/odometry/filtered` sono in `odom`; `/amcl_pose` e `map -> base_footprint` sono in `map`, quindi confrontare spostamenti e rotazioni relativi, non le coordinate assolute. In RViz lo scan del lidar deve restare fermo sui muri durante la rotazione.
4. **Da fermo:** lasciare il robot fermo 10 s e verificare che la posa non derivi.

Criteri iniziali da confermare: nessun TF duplicato, nessun salto > 0,2 m o > 15° da fermo, errore finale yaw entro 5°, deriva a fermo entro 2° in 10 s.
