# Joystick drive demo — deploy e test

## Scopo e perimetro

Questa guida documenta il deploy della catena:

`/dev/input/js0` → `joystick_pkg` → `/joy` → `/cmd_vel/joy` → `twist_mux` →
`/diff_drive_controller/cmd_vel` → `diff_drive_bridge` → `/left_wheel/cmd_vel` e
`/right_wheel/cmd_vel` → `odrive_pkg` → ODrive.

Per questa demo si usa solo il profilo `drive`: **Nav2 e SLAM sono fermati**. Il
movimento fisico non è stato validato da me; il test è affidato a Luca.

## Revisione pubblicata

Branch: `tondoV3`.

- `4a00eed` — correzione del parametro del joystick per ROS 2 Jazzy
  (`device_name` invece di `dev`) e test di regressione.
- `81ebdb4` — ODrive configurato per discovery USB e logger compatibile con
  `fibre`, con test di regressione.

## Modifiche effettuate

### Joystick

File: `ros2_ws/src/joystick_pkg/launch/joystick_launch.py`.

Il nodo ROS 2 Jazzy `joy` riceve ora:

```python
{'device_name': joystick_device, 'autorepeat_rate': 20.0}
```

Il device dentro il container è `/dev/input/tondo_joystick`; sul host Compose
mappia il device configurato da `TONDO_JOYSTICK_DEVICE`.

Il nodo `diff_drive_joystick` è già presente e implementa il deadman:

- pulsante deadman predefinito: **5**;
- mentre è premuto, pubblica `/teleop/enable` con `true` e comandi su
  `/cmd_vel/joy`;
- al rilascio pubblica `false` e un comando di stop;
- il mux accetta i comandi manuali solo quando il deadman è attivo.

Test: `ros2_ws/src/joystick_pkg/test/test_launch_config.py`.

### ODrive

File: `ros2_ws/src/odrive_pkg/odrive_pkg/odrive_vel_control_node.py`.

- Parametro `device` predefinito: `usb`.
- Discovery: `odrive.find_any(path=self.device, printer=logging.getLogger(__name__))`.
- Il logger è compatibile con l'API `fibre` installata nel container.

File: `docker/compose.yaml`.

Il servizio `odrive` avvia il nodo con `-p device:=usb`, senza più forzare il
path seriale `/dev/tondo_odrive` come parametro di discovery.

Test: `ros2_ws/src/odrive_pkg/test/test_odrive_config.py`.

## Verifiche già eseguite

- Test joystick di regressione: **1 passed**.
- Test ODrive di configurazione e cinematica: **6 passed**.
- `py_compile` dei nodi modificati e `git diff --check`: nessun errore.
- Immagine `tondo-base:jazzy` ricostruita sul robot e container `odrive`
  ricreato con il codice pubblicata.
- GitHub verificato prima di questa guida: working tree pulito e branch remoto
  `tondoV3` allineato al commit del codice.

Non sono stati eseguiti test ament lint perché i pacchetti locali `uv`
necessari non erano disponibili.

## Deploy sul robot

Eseguire sul robot `tondo@192.168.9.165`:

```bash
cd /home/tondo/Tondo
git pull --ff-only origin tondoV3

if [ -f .env ]; then ENV_FILE=.env; else ENV_FILE=.env.example; fi

docker compose --env-file "$ENV_FILE" -f docker/compose.yaml \
  --profile drive build --build-arg USER_UID=1000 --build-arg USER_GID=1000 \
  tondo_description

TONDO_JOYSTICK_DEVICE=/dev/input/js0 \
TONDO_ODRIVE_DEVICE=/dev/ttyACM0 \
docker compose --env-file "$ENV_FILE" -f docker/compose.yaml \
  --profile drive up -d --force-recreate \
  tondo_description joystick odrive diff_drive twist_mux

docker compose --env-file "$ENV_FILE" -f docker/compose.yaml \
  --profile drive ps
```

Per il joystick il device host usato nel deploy corrente è `/dev/input/js0`;
per ODrive la mappatura seriale resta disponibile, ma il nodo usa `usb`.

## Permesso USB ODrive: punto ancora aperto

Il dispositivo host `/dev/bus/usb/001/044` era `root:root` con permessi `0664`:
l'utente del container non può scrivere. La richiesta Gatekeeper **#19** è stata
approvata, ma l'esecuzione è fallita con:

```text
sudo: A terminal is required to authenticate
```

Non è stato bypassato il controllo e non è stata installata la regola udev.

Se vuoi applicare tu i permessi sul robot, i comandi da eseguire **con sudo sul
robot** sono:

```bash
sudo install -m 0644 /home/tondo/Tondo/host/udev/99-tondo.rules \
  /etc/udev/rules.d/99-tondo.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

Dopo averli applicati, ricrea il container `odrive` e controlla i log. Finché
questo passaggio non è completato, la connessione ODrive non è considerata
operativa.

## Test fisico di Luca

1. Liberare l'area e partire con velocità bassa; avere un modo rapido per
   rilasciare il deadman.
2. Controllare che i container `joystick`, `twist_mux`, `diff_drive` e `odrive`
   siano up.
3. Verificare il device e i log:

   ```bash
   docker ps --format '{{.Names}}\t{{.Status}}'
   docker logs --tail 50 docker-odrive-1 2>&1
   ```

4. Muovere il joystick e tenere premuto il pulsante **5**. Dal container del
   joystick si possono osservare i topic:

   ```bash
   docker exec docker-joystick-1 bash -lc \
     'source /opt/ros/jazzy/setup.bash; source /ros2_ws/install/setup.bash; timeout 15 ros2 topic echo /joy'

   docker exec docker-joystick-1 bash -lc \
     'source /opt/ros/jazzy/setup.bash; source /ros2_ws/install/setup.bash; timeout 15 ros2 topic echo /cmd_vel/joy'
   ```

5. Rilasciare il pulsante **5**: il nodo deve pubblicare `false` su
   `/teleop/enable` e lo stop. Non lasciare il robot con il deadman premuto se
   non si intende muoversi.

Il test `/joy` senza input fisico non ha prodotto eventi osservabili; questo non
evidenzia da solo un errore del nodo.

## Stato finale e limiti

- Codice e guida pubblicati su GitHub, branch `tondoV3`.
- Nav2 e SLAM non sono avviati per questa demo.
- Il movimento delle ruote e la connessione ODrive **non sono ancora validati**.
- Prima del test fisico servono il permesso USB ODrive e l'input reale del
  joystick.
