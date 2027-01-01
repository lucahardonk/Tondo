# Stop del motore RPLidar allo shutdown

Il NUC puo' lasciare alimentate le USB: con questa unit il motore del lidar
si ferma quando il robot si spegne o si riavvia, invece di restare attivo
fino al Power-off.

File:
- `stop-rplidar-motor.sh`: chiama `/stop_motor` nel container
  `docker-rplidar-1` (con timeout 10 s) e, se il container e' ancora attivo,
  esegue `docker stop`.
- `tondo-lidar-shutdown.service`: unit `oneshot` con `RemainAfterExit=yes`;
  `ExecStart=/bin/true` e `ExecStop` esegue lo script di arresto.

## Bug corretti

1. La vecchia unit eseguiva lo script al boot tramite `ExecStart` ed era
   ordinata con `Before=docker.service`; allo shutdown lo script veniva
   quindi eseguito dopo che Docker era gia' stato arrestato. Ora
   `ExecStart=/bin/true`, `RemainAfterExit=yes` ed `ExecStop` esegue lo
   script, mentre `After=docker.service` garantisce che il lidar si fermi
   mentre Docker e' ancora attivo.
2. `/stop_motor` e' un servizio `std_srvs/srv/Empty`, non `Trigger`, e
   richiede l'ambiente ROS; lo script carica quindi `/opt/ros/jazzy/setup.bash`
   all'interno del container prima di chiamare il servizio.

## Installazione (comandi amministrativi che esegue Luca)

```bash
sudo install -D -m 0755 docker/lidar-shutdown/stop-rplidar-motor.sh \
  /usr/local/libexec/tondo/stop-rplidar-motor.sh
sudo install -m 0644 docker/lidar-shutdown/tondo-lidar-shutdown.service \
  /etc/systemd/system/tondo-lidar-shutdown.service
sudo systemctl daemon-reload
sudo systemctl enable --now tondo-lidar-shutdown.service
```

`install -D` crea anche la directory di destinazione
`/usr/local/libexec/tondo`.

**Attenzione:** fermare la unit con `systemctl stop
tondo-lidar-shutdown.service`, oppure disabilitarla con
`systemctl disable --now tondo-lidar-shutdown.service`, ferma il lidar.

## Verifica

```bash
systemctl stop tondo-lidar-shutdown.service
```

Questo comando ferma il container del lidar e il motore. Per ripristinarli:

```bash
docker start docker-rplidar-1 && systemctl start tondo-lidar-shutdown.service
```

## Rimozione

```bash
sudo systemctl disable --now tondo-lidar-shutdown.service
sudo rm /etc/systemd/system/tondo-lidar-shutdown.service
sudo systemctl daemon-reload
```

## Alternative

Alcuni BIOS permettono di spegnere completamente le USB in Deep S4/S5
(«Deep Sleep»); l'impostazione e' BIOS-dipendente e non e' stata verificata:
use pure quella se il tuo NUC la supporta, ma non e' necessaria per questo
script. Questa soluzione non richiede modifiche al BIOS.
