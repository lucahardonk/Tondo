# Piano esecutivo: mapping 3D con sweep della Kinect

Accumuliamo le nuvole della Kinect nel frame `map` di slam_toolbox, cosi non c'e un secondo SLAM e il carico sulla CPU resta basso. Riferimento: `docs/mapping3d/RESEARCH.md`. In caso di differenze vale questo piano.

## Decisioni

| Tema | Decisione |
|---|---|
| Implementazione | Un solo nodo Python `map3d`, logica pura separata e testabile senza ROS; NumPy per decodifica, trasformazione e voxel a colori (5 cm) |
| TF | Solo TF2 alla timestamp della nuvola: `header.frame_id` -> `map`. Se manca, scarta il frame. Nessuna rotazione manuale di fallback |
| Sweep | A robot fermo, default -20, -10, 0, 10, 20 gradi, massimo 3 frame per angolo. Verificare i limiti reali del driver Kinect |
| Avvio | Action `/map3d/sweep` (progresso e cancellazione) e service std_srvs/Trigger `/map3d` per lo sweep con valori di default, ritorna subito |
| Sicurezza | Un solo sweep alla volta. `/teleop/enable` true (L2), movimento del robot, /odom assente o timeout interrompono lo sweep. Riporta la camera a 0 a fine sweep e su timeout; su L2 non inviare altri comandi |
| Avvio normale | Inattivo: nessuna elaborazione delle nuvole finche non viene richiesto uno sweep |
| Compatibilita | RTAB-Map esistente resta invariato. Nuovo servizio compose `map3d`, profilo `map3d`, stessa immagine tondo-base se NumPy e presente |
| Nav2 | Non modificare Nav2. Un orchestratore separato, solo su richiesta, visita una lista di waypoint e chiama uno sweep dopo ogni arrivo |

## File

| Percorso | Contenuto |
|---|---|
| `ros2_ws/src/tondo_mapping3d_interfaces/` | Pacchetto ament_cmake minimo con `action/Map3dSweep.action` e `srv/Map3dFile.srv` (nome file, salvataggio e caricamento), perche le interfacce non si compilano in ament_python |
| `ros2_ws/src/tondo_mapping3d/package.xml`, `setup.py`, `setup.cfg`, `resource/` | Pacchetto ament_python coerente con quelli esistenti |
| `ros2_ws/src/tondo_mapping3d/tondo_mapping3d/cloud.py` | Decodifica vettoriale PointCloud2 usando i field reali, filtro range, voxel colorati, limite di punti |
| `ros2_ws/src/tondo_mapping3d/tondo_mapping3d/sweep.py` | Macchina a stati dello sweep: angoli, attesa stabilita, cattura, timeout, cancellazione |
| `ros2_ws/src/tondo_mapping3d/tondo_mapping3d/storage.py` | Salvataggio e caricamento PCD binario e YAML atomici; accetta solo nomi semplici dentro la cartella dati |
| `ros2_ws/src/tondo_mapping3d/tondo_mapping3d/map3d_node.py` | Nodo ROS: topic, TF, action e servizi `/map3d/save`, `/map3d/load`, `/map3d/reset` |
| `ros2_ws/src/tondo_mapping3d/tondo_mapping3d/map3d_tour_node.py` | Main autonomo con --waypoints e --dry-run: Nav2 NavigateToPose + sweep; si ferma con L2 |
| `ros2_ws/src/tondo_mapping3d/config/map3d.yaml` | Parametri |
| `ros2_ws/src/tondo_mapping3d/launch/map3d.launch.py` | Avvio del nodo |
| `ros2_ws/src/tondo_mapping3d/test/` | Test unitari di cloud, sweep e storage |
| `ros2_ws/src/tondo_mapping3d/README.md` | README conciso: a che serve, tabella topic e servizi, comandi, test da fare sul robot |
| `docker/compose.yaml`, `docker/base/Dockerfile` | Nuovo servizio e dipendenze solo se necessarie; volume `../maps/mapping3d:/maps/mapping3d` |
| `docker/rviz/mapping3d.rviz` | Aggiungere `PointCloud2` su `/map3d/cloud`, oppure creare una config dedicata se il file non esiste |
| `.gitignore` | Ignorare i dati generati in `maps/mapping3d/` |

## Passi

1. Creare `feat/mapping3d` da `origin/feat/mapping3d-research` e unire `origin/feat/kinect-tilt-tf` con un merge normale.
2. Salvare questo piano in `docs/mapping3d/PLAN.md`, fare commit e push.
3. Creare le interfacce e la logica pura con i test.
4. Creare il nodo ROS, la configurazione, il launch e Docker.
5. Creare il tour con Nav2 e la visualizzazione RViz.
6. Scrivere il README, eseguire i test e fare push.

## Criteri di accettazione

- Solo frame nuovi, acquisiti dopo che il tilt e stabile, entrano nella mappa. La stabilita si verifica da `/kinect/tilt/state` con feedback fresco.
- Ridurre il carico: stride iniziale sui punti prima della trasformazione, al massimo circa 300000 voxel totali, pubblicazione di `/map3d/cloud` dopo ogni sweep e tramite topic transient local.
- Due nuvole sintetiche a tilt diversi, trasformate con TF coerenti, cadono sullo stesso piano.
- Salvataggio e ricaricamento conservano coordinate e colori.
- Tutti i test passano. Se Docker o ROS non sono disponibili per il build, dichiararlo esplicitamente.
