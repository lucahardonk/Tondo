# Allineamento launch / Compose — ruote e cinematica ODrive

Bozza locale, branch `feat/launch-align`. Nessun deploy, nessun contatto con il robot.

## Valori adottati (misurati)

| Parametro | Valore | Fonti allineate |
|---|---|---|
| `wheel_radius` | 0.11 m | `robot.launch.py`, Compose (`odrive`, `diff_drive`), default dei nodi |
| `wheel_separation` | 0.41 m | `robot.launch.py`, Compose (`diff_drive`), default di `diff_drive_bridge` |
| `counts_per_rev` | 1.0 | Compose (`odrive`), launch argument, `DEFAULT_COUNTS_PER_REV` |
| `max_wheel_velocity` | 5.0 | Compose (`odrive`), launch argument |

ODrive firmware 0.5.x reporta **giri (turns)**, non conteggi di encoder:
`counts_per_rev = 1.0` (un giro per rivoluzione). Il precedente default `90.0`
in `odrive_pkg/kinematics.py` era per un encoder a conteggi e non era coerente
con Compose; è stato aggiornato. I test `test_kinematics.py` sono stati
aggiornati di conseguenza.

## Scelte di default dei nodi

Per coerenza con launch e Compose sono stati aggiornati i default dei nodi:
- `diff_drive_bridge.py`: `wheel_radius` 0.125 -> 0.11, `wheel_separation` 0.42 -> 0.41.
- `odrive_vel_control_node.py`: `wheel_radius` 0.125 -> 0.11.
- `odrive_pkg/kinematics.py`: `DEFAULT_COUNTS_PER_REV` 90.0 -> 1.0.

I default di `max_wheel_velocity` nei nodi restano 20.0: launch e Compose
sovrascrivono con 5.0, quindi non serve cambiarli. Tutti i valori restano
overriddibili da launch argument (`wheel_radius`, `wheel_separation`,
`counts_per_rev`, `max_wheel_velocity`).

## Differenze live da integrare in un secondo momento

Il copy live `/home/jarvis/hermes-workspace/live-robot-20270101/` contiene
cambiamenti non coperti da questa branch (non copiati, da valutare):
- Launch e Compose di questa branch impostano base_offset_x=0.0, come sul robot live; usare questa branch con la nuova geometria URDF v2.
  del nodo resta -0.15; launch non lo espone).
- Live sposta la convenzione dei frame: `base_footprint` sul centro dell'assale
  (`base_joint` origin `0 0 0.125`), Nav2/SLAM usano `base_footprint` al posto
  di `base_link`, `base_offset_x` default 0.0 nel nodo.
- Live ha una URDF diversa (`mobile_base_v2.xacro`, `sensors_v2.xacro`) e un
  `odrive_pkg` senza `kinematics.py` (conversione diversa).
- Modifiche ad AprilTag/dock e altri file non related.

Questi punti richiedono una decisione di coordinatore prima dell'integrazione.

## Test

- `test_launch_compose_alignment.py` (nuovo): confronta i default del launch
  con i parametri Compose e i default dei nodi, via AST/shlex (nessun import ROS).
- `odrive_pkg/test/test_kinematics.py`: aggiornato per CPR = 1.0 e raggio 0.11.

Esecuzione: container Docker `tondo-base:jazzy`, `--network none`, build colcon
e `pytest` sui pacchetti toccati. Comandi esatti e risultati nel report finale.

Per test sul NUC: `cd ~/ros_jazzy_bridge && ./shell.sh`, poi
`source /opt/ros/jazzy/setup.bash`.
