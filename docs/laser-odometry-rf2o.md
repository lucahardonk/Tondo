# Odometria laser con rf2o: proposta, non implementata

Proposta derivata dalla ricerca precedente su rf2o. Non ci sono ancora codice, servizio Docker o test: serve a compensare lo slittamento delle ruote confrontando scansioni laser consecutive.

## Stato attuale: l'EKF usa due sorgenti, rf2o sarebbe la terza

Attualmente l'EKF in `ros2_ws/src/tondo_bringup/config/ekf.yaml` gira a 100 Hz in modalità 2D.

| Sorgente | Ingresso EKF | Dati fusi |
|---|---|---|
| `/odom` (ruote) | `odom0` | vx, vy |
| `/imu/data` | `imu0` | solo giroscopio z |
| `/odom_rf2o` (proposta) | `odom1` | solo vx e wz |

## Scelta: rf2o è l'alternativa più leggera

| Alternativa | Valutazione per Tondo |
|---|---|
| rf2o_laser_odometry | Proposta: leggera, accumula deriva nel tempo. Va compilata da sorgente nel Docker (branch `ros2` di MAPIRlab). |
| slam_toolbox | Disponibile su Jazzy, ma è uno SLAM completo: troppo pesante per sola odometria. |
| Scan matching ICP | Più oneroso per la CPU e privo di un pacchetto ROS 2 equivalente integrato in Nav2 Jazzy. |

Le stime iniziali indicano pochi millisecondi per scansione per rf2o, contro decine di millisecondi per ICP; non sono state misurate sul NUC7i7BNH. Un secondo EKF nel frame mappa non è necessario: complicherebbe i TF.

## Integrazione: solo velocità, TF disattivato e covarianza non nulla

| Elemento | Configurazione proposta |
|---|---|
| Topic | `laser_scan_topic: /scan` (scansione filtrata), `odom_topic: /odom_rf2o` |
| Frame | `base_frame_id: base_footprint`, `odom_frame_id: odom` |
| TF | `publish_tf: false`; il launch file upstream usa di default `true` |
| Posa iniziale | `init_pose_from_topic: ''`, per partire dall'origine |
| Frequenza | Circa 7,8 Hz, come l'RPLidar in modalità Sensitivity (~722 punti); verificare i nomi dei parametri nella versione compilata |
| Covarianza | Aggiungere con un wrapper o una patch valori non nulli: `twist.covariance[0]` (vx) 0,01–0,05 e `twist.covariance[35]` (wz) 0,005–0,02 |

rf2o lascia di default la covarianza a zero, quindi l'EKF lo considererebbe perfetto. I valori iniziali vanno tarati confrontandoli con ruote e IMU.

Aggiunta proposta all'EKF esistente:

```yaml
    odom1: /odom_rf2o
    odom1_config: [false, false, false,
                   false, false, false,
                   true,  false, false,
                   false, false, true,
                   false, false, false]
    odom1_queue_size: 10
    odom1_nodelay: true
    odom1_differential: false
    odom1_relative: false
```

I due valori `true` attivano vx e wz.

La posa assoluta di rf2o non va fusa, perché accumula una deriva propria e duplicherebbe informazioni già presenti.

## TF: ogni trasformazione ha un solo proprietario

| Trasformazione | Pubblicata da |
|---|---|
| `map -> odom` | AMCL, che corregge la posizione sulla mappa ma resta affetto da errori di mappa e di localizzazione |
| `odom -> base_footprint` | EKF; `diff_drive_bridge` con `publish_odom_tf: false` |
| `base_link -> ... -> lidar_link` | `robot_state_publisher`; verificare che sia corretta |

rf2o non pubblica TF. Non deve essere avviato con il launch file upstream senza sovrascrivere le sue impostazioni.

## Test: prima il bag offline, poi il robot

1. **Bag offline.** Registrare `/scan`, `/odom`, `/imu/data`, `/tf` e `/tf_static`. Riprodurre il bag in un dominio ROS separato da quello del robot e verificare che `/odom_rf2o` pubblichi a circa 7,8 Hz, con covarianze corrette, e che l'EKF riceva la nuova sorgente.
2. **TF sul robot.** Con rf2o attivo senza fusione, poi con fusione, controllare `/tf`: solo l'EKF pubblica `odom -> base_footprint` e solo AMCL pubblica `map -> odom`.
3. **Deriva.** Guidare in linea retta e in cerchio; confrontare la posizione misurata, le ruote, l'IMU e l'EKF con e senza rf2o. Interrompere in caso di salti, conflitti TF o covarianze anomale.
4. **CPU.** Misurare il carico del NUC. Obiettivo indicativo: meno del 5% per rf2o; interrompere se supera il 10%.

Per tornare alla configurazione attuale basta rimuovere `odom1` dall'EKF e fermare rf2o.
