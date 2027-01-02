# Dock — la retromarcia segue una spline fissa del punto posteriore

Codice: `docker/apriltag/tondo_dock.py` (nodo ROS) e `docker/apriltag/dock_control.py` (funzioni pure).
Il tag (36h11, id 0) è valido fino a 2,3 m. La posa di dock è salvata in `docker/apriltag/dock_tag.yaml` (registrata di nuovo dal tag il 2027-01-02 12:17).

## Sequenza — Nav2 solo fino allo staging, retromarcia con il nostro controllore

| Fase | Comportamento |
|---|---|
| Partenza | Se `base_footprint` è già nella zona fattibile (x ≥ 0,25 m, \|y\| ≤ 0,3·x, yaw entro ±0,35 rad) inizia subito la retromarcia. |
| `STAGING` | Altrimenti Nav2 porta il robot 0,70 m davanti al dock, eventualmente dopo una rilocalizzazione. |
| `WAIT_TAG` | Dopo lo staging attende una rilevazione fresca del tag, al massimo 1,5 s. |
| `APPROACHING` | Il punto posteriore segue la spline pianificata. |
| `FINAL_VERIFY` | Il robot si ferma e verifica la posa finale, senza nuovi tentativi. |
| `UNDOCKING` | Avanza dritto di 0,60 m, con una spinta iniziale per sganciare i magneti. |

Il tasto L2 del telecomando (`/teleop/enable`) interrompe subito qualsiasi movimento.

## Tag assente — niente traiettoria senza una rilevazione fresca

Una rilevazione è fresca se ha al massimo 0,8 s. Una posa propagata con l'odometria o presa da AMCL non basta per pianificare.

| Situazione | Risultato |
|---|---|
| Dock lanciato direttamente da una posa fattibile, senza tag fresco | Abort immediato. |
| Dopo lo staging Nav2 | Attesa fino a `wait_tag_timeout_s` = 1,5 s. Se il tag compare, pianifica e parte; altrimenti abort. |
| Tag perso durante la retromarcia | Continua sulla stessa traiettoria con la posa propagata dall'odometria. |

L'abort restituisce `no dock tag in view: cannot plan path` in `error_msg` del risultato dell'action. La breve attesa dopo lo staging serve perché la prima rilevazione può arrivare qualche istante dopo che Nav2 ha terminato.

## Traiettoria — spline di Hermite calcolata una sola volta

All'inizio della retromarcia il nodo calcola, nel frame `base_rear_footprint_docked`, una spline cubica di Hermite dalla posa di `base_rear_footprint` a (0, 0, 0). I punti distano 1 cm (`path_step`). Le tangenti sono lunghe metà della distanza tra gli estremi (`path_tangent_scale` = 0,5): all'inizio seguono la retromarcia del robot, alla fine l'asse del dock (−x). Con il robot allineato la traiettoria è una retta.

La traiettoria resta fissa per tutta l'avvicinamento: **non viene mai ripianificata**. Gli errori si misurano rispetto a questa traiettoria iniziale, così il controllore corregge gli scostamenti invece di ripartire da dove si trova il robot. Ogni pianificazione viene scritta nel log con la posa di partenza.

## Inseguimento — errore su `base_rear_footprint`, comando su `base_link`

Ogni 50 ms il nodo legge la posa del punto posteriore (corretta con il tag quando è visibile, propagata con l'odometria altrimenti) e cerca il punto più vicino sulla spline. L'indice del punto può solo avanzare.

| Grandezza | Definizione |
|---|---|
| `e_ct` | Errore laterale con segno: positivo se il punto è a sinistra della direzione di marcia. |
| `e_theta` | Differenza tra lo yaw del robot e lo yaw desiderato sulla tangente. |
| Velocità desiderata del posteriore | `u = v_ref · tangente − k_ct · e_ct · normale`, con `approach_k_ct` = 1,0 1/s. La correzione laterale è limitata a `v_ref`. |
| Comando alla base | `u` viene ruotato in `base_link`: `v = u_x`, `w = u_y / cp_x`, con `cp_x` = −0,40 m. |

La conversione è esatta per la guida differenziale: in `base_link` il punto posteriore ha velocità (v, w·cp_x). I comandi vanno su `/cmd_vel/nav`, con \|w\| ≤ 0,6 rad/s e variazione massima di w pari a `approach_w_accel` = 1,0 rad/s².

| Fine o interruzione | Condizione |
|---|---|
| Fine traiettoria | Distanza rimanente ≤ 1 cm (`path_end_tol`) oppure x ≤ 0,5 cm → stop e `FINAL_VERIFY`. |
| Stallo entro 8 cm dal dock | `FINAL_VERIFY`, per verificare il contatto. |
| Stallo più lontano | Abort. |
| \|e_ct\| > 10 cm (`max_cross_track`) | Abort. |
| Oltre 45 s (`approach_timeout_s`) | Abort. |

## Velocità — 0,12 m/s, poi rallenta negli ultimi 20 cm

La velocità in retromarcia è `approach_v_max` = 0,12 m/s. Negli ultimi `slow_dist` = 0,20 m scende linearmente fino a `approach_v_min` = 0,02 m/s, per arrivare al dock con meno inerzia.

## Verifica finale — posa tag + odometria entro 2 cm e 3°

Quando termina la retromarcia, o si ferma per stallo vicino al dock, il nodo salva la posa del punto posteriore usata dal controllore (tag + odometria). Dopo 0,3 s la confronta con (0, 0, 0) e scrive nel log x, y, errore di posizione e yaw.

Solo se non c'è una posa salvata, per esempio quando il dock viene chiesto con il robot già vicino al dock, usa una nuova misura del tag, attendendo al massimo 5 s. Fuori tolleranza o senza misura: fallimento, nessun nuovo tentativo.

## Topic e RViz — confrontare la traiettoria pianificata con quella reale

| Topic | Tipo | Contenuto | Display RViz (NUC `~/ros_jazzy_bridge/rviz/tondo_mapping.rviz`) |
|---|---|---|---|
| `/tondo_dock/path/rear_planned` | `nav_msgs/Path` | Spline fissa, in `base_rear_footprint_docked` | **Dock rear planned** (rosso) |
| `/tondo_dock/path/rear_actual` | `nav_msgs/Path` | Percorso reale di `base_rear_footprint`, in `base_rear_footprint_docked` | **Path** (blu) |
| `/tondo_dock/path/base_actual` | `nav_msgs/Path` | Percorso reale di `base_footprint`, in `base_footprint_docked` | Non presente nel file salvato; da aggiungere se serve |
| `/tondo_dock/tracking` | `std_msgs/Float32MultiArray` | `[e_ct (m), e_theta (rad), v (m/s), w (rad/s), indice, ultimo indice]`, a 20 Hz durante la retromarcia | — |
| `/tondo_dock/status`, `/tondo_dock/log` | `std_msgs/String` | Stato a 1 Hz (JSON) e log del nodo | — |

I percorsi vengono pubblicati a 5 Hz e azzerati a ogni nuova manovra. In `IDLE` il nodo non legge TF per i percorsi e non pianifica: ripubblica soltanto quelli memorizzati. Lo stato a 1 Hz continua a leggere la posa.

## Action e servizi

| Interfaccia | Tipo | Uso |
|---|---|---|
| `/tondo_dock/dock_robot` | action `nav2_msgs/action/DockRobot` | Dock; l'esito è in `success` ed `error_msg`. |
| `/tondo_dock/undock_robot` | action `nav2_msgs/action/UndockRobot` | Undock. |
| `/tondo_dock/dock`, `/tondo_dock/undock`, `/tondo_dock/cancel` | service `std_srvs/Trigger` | Avvio e annullamento tramite servizio. |

## Test dal NUC — action ROS 2 nel container

Tenere pronto il telecomando.

```bash
cd ~/ros_jazzy_bridge && ./shell.sh
source /opt/ros/jazzy/setup.bash

ros2 action send_goal /tondo_dock/undock_robot nav2_msgs/action/UndockRobot "{}"
ros2 action send_goal /tondo_dock/dock_robot nav2_msgs/action/DockRobot "{}"
ros2 topic echo /tondo_dock/tracking
ros2 topic echo /tondo_dock/log
ros2 service call /tondo_dock/cancel std_srvs/srv/Trigger "{}"
```

Test unitari sul robot:

```bash
docker run --rm --network none -v ~/Tondo:/repo -w /repo/docker/apriltag tondo-base:jazzy python3 -m pytest -q test_dock_control.py
```

Dopo una modifica al codice: `docker restart docker-apriltag-1` (la cartella è montata nel container).
