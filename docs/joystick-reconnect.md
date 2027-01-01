# Joystick Bluetooth reconnect — deploy e test

Branch: `feat/joystick-reconnect`. Fix non ancora validato sul controller reale.

## Fix

Il servizio conserva `/dev/input:/dev/input` e `c 13:* rmw`; aggiunge solo
`/run/udev:ro` per il database udev usato da SDL. Un supervisor avvia un solo
`joy_node` e `diff_drive_joystick` con deadman **L2 (6)**. Una sola sottoscrizione
persistente `rclpy` a `/joy` (nessun `ros2 topic echo`) monitora i messaggi.

Dopo 5 secondi di avvio senza messaggi, oppure con `/joy` fermo per oltre 2 secondi
mentre esiste un `/dev/input/jsN`, il supervisor termina il gruppo di processi di
`joy_node` e lo riavvia dopo 1 secondo. Se il controller è assente non riavvia
`joy_node` per stale `/joy`; i processi che escono in modo inatteso vengono riavviati
dopo un delay. `diff_drive_joystick` mantiene gli stessi parametri e non viene
riavviato per uno `/joy` stale. Alla terminazione vengono chiusi entrambi i gruppi di
processi. Non viene modificato `twist_mux`.

I due script Python sono mountati nel container, quindi non serve ricostruire
`tondo-base:jazzy`. Il launcher carica esplicitamente `/opt/tondo/joy_supervisor.py`,
così non può usare una copia installata più vecchia. Una ricostruzione dell'immagine
funziona ancora perché il supervisor è incluso nel package Python.

## Deploy sul robot (solo file joystick)

Non cambiare branch, non fare reset o pull e non sovrascrivere `compose.yaml`:
il robot ha modifiche non committate di mapping, navigazione e AprilTag.

Dalla worktree locale, generare un patch limitato ai file del fix:

```bash
git -C /home/jarvis/hermes-workspace/Tondo-joystick diff 3c0f86b..HEAD -- \
  docker/compose.yaml docker/joystick/start_joystick.py \
  ros2_ws/src/joystick_pkg/joystick_pkg/joy_supervisor.py \
  ros2_ws/src/joystick_pkg/setup.py \
  ros2_ws/src/joystick_pkg/test/test_joy_supervisor.py \
  ros2_ws/src/joystick_pkg/test/test_joy_processes.py \
  README.md docs/joystick-reconnect.md \
  > /home/jarvis/hermes-workspace/Tondo-joystick/joystick-reconnect.patch
```

Copiare il patch sul robot senza toccare gli altri file, ad esempio:

```bash
scp /home/jarvis/hermes-workspace/Tondo-joystick/joystick-reconnect.patch \
  tondo@192.168.9.165:/tmp/joystick-reconnect.patch
ssh tondo@192.168.9.165 'cd ~/Tondo && git apply --check /tmp/joystick-reconnect.patch && git apply /tmp/joystick-reconnect.patch'
```

Se `git apply --check` fallisce per contesto delle modifiche locali, fermarsi e
applicare manualmente **solo** gli hunks joystick; non usare `--reject`, reset,
checkout o sovrascrittura dei file esistenti.

poi, sempre prefissato da `ssh tondo@192.168.9.165`:

```bash
cd ~/Tondo/docker && TONDO_LIDAR_DEVICE=/dev/rplidar TONDO_ODRIVE_DEVICE=/dev/ttyACM0 docker compose --env-file ~/Tondo/.env -f compose.yaml --profile drive up -d --no-deps --force-recreate joystick
```

Conservare `~/Tondo/.env`: contiene `INPUT_GID=994` e gli altri settings del robot.
Verificare che il container sia nuovamente up e controllare i log:

```bash
ssh tondo@192.168.9.165 'docker ps --filter name=docker-joystick-1; docker logs --tail 50 docker-joystick-1'
```

## Test fisico di Luca

Terminale 1, dopo il deploy e con il controller connesso:

```bash
ssh tondo@192.168.9.165 "docker exec -it docker-joystick-1 bash -c 'source /opt/ros/jazzy/setup.bash; source /ros2_ws/install/setup.bash; ros2 topic hz /joy'"
```

Terminale 2:

```bash
ssh tondo@192.168.9.165 'bluetoothctl disconnect BB:B2:86:05:06:07; sleep 5; bluetoothctl connect BB:B2:86:05:06:07'
```

Atteso: `/joy` riprende da solo dopo la riconnessione, senza
`docker restart docker-joystick-1`. Verificare anche che L2 resti il deadman e che
il rilascio disattivi `/teleop/enable` come prima. Durante il test tenere le ruote
sollevate o disattivare il movimento fisico.
