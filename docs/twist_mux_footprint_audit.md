# Audit twist_mux e footprint Nav2 (bozza 2027-01-01)

Solo bozza locale, nessun accesso al robot e nessuna installazione.
Riferimenti: `docker/compose.yaml`, `ros2_ws/src/tondo_bringup/` e copia live
`live-robot-20270101/`. La copia live contiene modifiche non committate e non
sono state copiate modifiche non correlate.

## Stato attuale della mux

- La mux custom è in `ros2_ws/src/tondo_bringup/tondo_bringup/twist_mux_logic.py`
  e `twist_mux_node.py`; l'avvio è in `launch/robot.launch.py` e i topic sono in
  `docker/compose.yaml`.
- Priorità attuale: deadman manuale > Nav2. Il deadman è L2, pulsante 6;
  `/teleop/enable` attiva il manuale e annulla il goal Nav2 (`_cancel_on_manual`).
  Il timeout di 0,5 s impedisce l'uso di comandi vecchi.
- La bozza aggiunge `/teleop/panic` (`std_msgs/Bool`): panic > deadman > Nav2,
  con output zero immediato e cancellazione dei goal Nav2. Il topic va collegato
  all'effettivo publisher di emergency stop; non ne è stato trovato uno nel codice.
- La mux pubblica `/diff_drive_controller/cmd_vel`. Input: `/cmd_vel/joy`,
  `/cmd_vel/nav`, `/teleop/enable`, `/teleop/panic`.

## Audit dei publisher intorno alla mux

- Docking: `docker/apriltag/tondo_dock.py` pubblica su `/cmd_vel/nav`, quindi passa
  dalla mux e può essere sovrascritto dal joystick. **Domanda per Luca:** il dock
  deve avere un ingresso dedicato, per esempio `/cmd_vel/dock`, e passare dalla mux
  con priorità sotto panic e sopra Nav2, oppure deve continuare a usare `/cmd_vel/nav`?
- Test manuali ruote: `ros2_ws/src/joystick_pkg/joystick_pkg/manual_wheels_test.py`
  pubblica `Float32` su `/left_wheel/cmd_vel` e `/right_wheel/cmd_vel`. Saltano la
  mux e raggiungono direttamente gli odrive: non vanno usati insieme alla guida
  normale. **Domanda per Luca:** questi test vanno disattivati oppure protetti da
  un enable dedicato?
- Odriv e bridge diff-drive consumano i topic delle ruote e
  `/diff_drive_controller/cmd_vel`; non sono publisher indipendenti della mux.
  Verificare che nessun altro nodo remappi o ripubblichi `/diff_drive_controller/cmd_vel`.
- Dock, manuale e Nav2 condividono comunque lo stesso output finale: la mux è il
  punto di arbitro, non una garanzia contro publisher direct alle ruote.

## Differenze live da integrare dopo il review

- Tutto deve essere integrato insieme alla nuova geometria live (URDF v2).
  In main, `base_footprint` è al centro del telaio e `base_link` è 0,15 m più
  avanti; nella geometria nuova entrambi sono sull'asse delle ruote.
- Il panic non è collegato a un pulsante esistente: definire chi pubblica
  `/teleop/panic`. Alla ripresa scarta i comandi precedenti; il docking non è
  annullato automaticamente dal panic, quindi fermare anche il dock con
  `/tondo_dock/cancel` se necessario.

## Footprint Nav2

- Tutti e quattro i costmap usano `robot_base_frame: base_footprint` e lo stesso
  poligono di 12 vertici.
- È l'inviluppo convesso di un poligono a 16 lati circoscritto al piatto
  (raggio 0,25 m + 0,02 m, centro x=-0,15) e dei rettangoli delle ruote
  (x ±0,11 m, bordo esterno y ±0,2325 m, più 0,02 m). Comprende anche le orecchie.
- `footprint_padding: 0.0` evita di aggiungere il padding predefinito di Nav2
  al margine già incluso.
- Estensione: x da -0.4205 a 0.1305,
  y ±0.2705 m.

      [[-0.4205, -0.0538], [-0.3793, -0.1532], [-0.3032, -0.2293], [-0.2038, -0.2705], [-0.0962, -0.2705], [0.1305, -0.253], [0.1305, 0.253], [-0.0962, 0.2705], [-0.2038, 0.2705], [-0.3032, 0.2293], [-0.3793, 0.1532], [-0.4205, 0.0538]]

- Test: `test/test_twist_mux_logic.py` e `test/test_nav2_footprint.py`.

## Verifica locale proposta a Luca

Dal container ROS Jazzy del NUC:

    cd ~/ros_jazzy_bridge && ./shell.sh
    source /opt/ros/jazzy/setup.bash

Poi compilare i sorgenti in un workspace temporaneo e lanciare i test; non usare
`docker exec` sul robot.
