# ODrive watchdog

Attivo dal 2027-01-02, testato sul robot (crash con docker kill: motori in idle entro 0,5 s; riconnessione in closed loop ok).

- `docker/compose.yaml` attiva `watchdog_timeout:=0.5`: il timer del feeder
  scatta ogni 0,1 s, con margine per il timeout.
- Il feeder chiama solo `watchdog_feed()`: in idle mantiene attiva la
  connessione ma non riattiva i motori. I comandi wheel restano ignorati.
- `connect()` ri-armerà il watchdog durante la riconnessione; lo stato
  desiderato (`idle` o `closed_loop`) resta invariato.
- `stop()` arresta e attende il thread del feeder prima di azzerare le
  velocità, così lo shutdown non continua ad alimentare il watchdog.

Verifica mock locale senza hardware:

```bash
cd ~/ros_jazzy_bridge && ./shell.sh
source /opt/ros/jazzy/setup.bash
colcon test --packages-select odrive_pkg
colcon test-result --verbose
```
