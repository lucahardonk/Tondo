# Revisione del controllo di dockaggio

## Base e perimetro

La base è il file live `docker/apriltag/tondo_dock.py`, copiato e committato separatamente. `tag_pose.py`, `dock_tag.yaml` e `start_apriltag.sh` restano come riferimento: il primo e lo script sono identici, la configurazione cambia `base_link_x_offset` da 0,15 a 0,0 m e `base_rear_docked.x` da -0,550 a -0,400 m. Non sono stati copiati altri file live. La compose live contiene anche modifiche non correlate al caricabatteria e ai parametri dei motori: sono escluse da questo branch.

## Legge di controllo

Il controllore agisce su base_footprint, con v < 0:

    w = v * (k_y * e_y + k_theta * sin(e_theta))

Con r = max(x, 0.05) metri rimanenti, e_y = -y / r^2 e il guadagno di
orientamento e diviso per r. Default: approach_k_lat=12.0, approach_k_yaw=7.0.
Velocita lineare tra 0,04 e 0,12 m/s; velocita angolare massima 0,6 rad/s.
Se si limita la velocita angolare, la velocita lineare resta almeno 0,04 m/s.

Prima della retromarcia, anche dopo lo staging Nav2, serve x >= 0,25 m e
|y| <= 0,3*x per base_footprint. Una posa iniziale non adatta puo ancora usare
lo staging Nav2. Se dopo lo staging non e adatta, il robot si ferma con errore.

Al termine il robot si ferma e attende una nuova misura del tag. Accetta base_rear_footprint
entro 2 cm e 3 gradi rispetto a base_rear_docked. Tag assente o errore oltre
soglia: fallimento, nessun nuovo tentativo. Resta attiva la rilevazione di stallo.

## Integrazione

Usare insieme alla geometria e alla configurazione live docker/apriltag/dock_tag.yaml
(base_rear_footprint a -0,40 m da base_footprint). La directory docker/apriltag e montata
dal servizio apriltag, quindi dock_control.py viene trovato accanto a tondo_dock.py.
Restano invariati azioni e servizi ROS, fusione AMCL + tag, undock manuale e
arresto con L2.

## Test

Sulla VM Hermes, in un container ROS Jazzy usa e getta:

    cd docker/apriltag
    python3 -m pytest -q test_dock_control.py

Sul robot provare inizialmente con ruote sollevate e joystick pronto. Dal NUC:

    cd ~/ros_jazzy_bridge && ./shell.sh
    source /opt/ros/jazzy/setup.bash
    ros2 topic echo /tondo_dock/status
    ros2 topic echo /tondo_dock/log

Log di debug completi: avviare il nodo con --ros-args --log-level tondo_dock:=debug.
