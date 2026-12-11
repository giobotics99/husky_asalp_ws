# Cosa lanciare e dove — prove A-SALP sull'Husky A300

Promemoria pratico: quale comando, in quale terminale, su quale macchina. I nomi delle cartelle sono quelli del
robot (`robot@cpr-a300-00062`) e del NUC.

## 0. Dove gira cosa

| Macchina | Cosa ci gira | Come ci arrivi |
|---|---|---|
| **Robot** | navigazione, percezione, registrazioni (`ros2 bag`), logger del critic | `ssh robot@192.168.131.1` da NUC o da WSL |
| **NUC** (o PC con WSL) | rviz, copia dei dati, calcolo delle metriche | terminale locale |

Regola: **tutto quello che legge sensori o scrive bag gira sul robot**, così i dati non passano dal Wi-Fi. Il NUC
serve per guardare (rviz) e per analizzare dopo.

Su ogni terminale `ssh` del robot, la prima volta:

```bash
source ~/husky_asalp_ws/install/setup.bash
```

Comandi lunghi (navigazione, registrazioni) **dentro `tmux`** se il Wi-Fi è ballerino: se cade `ssh`, continuano.
`tmux new -s nav` per aprire, `Ctrl+B` poi `D` per staccarsi, `tmux attach -t nav` per rientrare.

---

## 1. Una volta per accensione del robot

**Robot**: ferma l'autonomia di Clearpath (altrimenti due Nav2 litigano). **Non** fermare `app-onav-sensors-1`:
contiene tutti i driver dei sensori.

```bash
docker stop app-onav-autonomy-1
```

Controllo veloce dei sensori:

```bash
ros2 topic hz /a300_00062/platform/odom/filtered   # ~50 Hz
ros2 topic hz /scan                                # ~6 Hz (dopo il launch della navigazione)
```

E-stop: se nulla si muove e i log sono strani, controlla che l'emergency stop non sia premuto o scarico.

---

## 2. Navigazione: le quattro configurazioni

**Robot, terminale 1.** Sempre dalla cartella dei modelli: YOLOE cerca lì i pesi e `mobileclip2_b.ts`; da un'altra
cartella prova a scaricarli da internet e il nodo di percezione muore.

```bash
cd ~/asalp/models && source ~/husky_asalp_ws/install/setup.bash
MAP=$HOME/husky_asalp_ws/src/husky_nav2/maps/lab_dic04.yaml        # <- la mappa del giorno
VOC=$HOME/asalp/vocab/site_vocabulary_pilot.yaml                    # <- il vocabolario del viewer
```

| Configurazione | Comando (stesso terminale, dopo le due righe sopra) |
|---|---|
| `geometric` (DWB senza critic semantico) | `ros2 launch husky_bringup asalp_nav2.launch.py perception:=none map:=$MAP 2>&1 \| tee ~/asalp/logs/nav_geometric.log` |
| `closed` (YOLO26s COCO + critic, **stessa memoria di A-SALP**: confronto equo) | `ros2 launch husky_bringup asalp_nav2.launch.py perception:=closed model:=yolo26s-seg.pt memory_s:=8.0 map:=$MAP 2>&1 \| tee ~/asalp/logs/nav_closed.log` |
| `asalp` (A-SALP, memoria 8 s) | `ros2 launch husky_bringup asalp_nav2.launch.py perception:=asalp memory_s:=8.0 site_vocabulary:=$VOC map:=$MAP 2>&1 \| tee ~/asalp/logs/nav_asalp.log` |
| `asalp_nomem` (ablazione, campo per frame) | `ros2 launch husky_bringup asalp_nav2.launch.py perception:=asalp memory_s:=0.0 site_vocabulary:=$VOC map:=$MAP 2>&1 \| tee ~/asalp/logs/nav_asalp_nomem.log` |

Pronto quando il log dice `Nav2 is ACTIVE: set the initial pose in rviz (2D Pose Estimate)`.

Controlli (robot, terminale 2):

```bash
grep -iE "scored on the robot|fp32|memory|Traceback" ~/asalp/logs/nav_asalp.log     # critic e percezione ok?
ros2 topic hz /perception/semantic_grid                                              # ~4-5 Hz (non in geometric)
grep "mean of 50" ~/asalp/logs/nav_asalp.log | tail -2                               # tempi, istanze, celle in memoria
```

Per cambiare configurazione: `Ctrl+C` nel terminale 1, aspetta che tutto si chiuda, rilancia l'altra riga.

---

## 3. rviz (NUC o WSL)

```bash
rviz2 -d ~/husky_asalp_ws/rviz/husky_rviz.rviz --ros-args -r __ns:=/a300_00062 -r /tf:=tf -r /tf_static:=tf_static
```

(su WSL c'è l'alias `rviz_husky`). Poi:

1. **2D Pose Estimate** sulla posizione vera del robot (la croce di nastro della partenza).
2. Controlla che il laser rosso combaci con la mappa.

---

## 4. Una prova (run) — sempre uguale

Nome della prova: `<scenario>_<configurazione>_<NN>`, es. `S1_asalp_03`. Lo stesso nome per bag e logger.

| Passo | Dove | Comando |
|---|---|---|
| 1 | robot, terminale 2 | `bash ~/husky_asalp_ws/src/perception_ai/tools/record_trial.sh S1 asalp 03` (si rifiuta se il nome esiste già) |
| 2 | robot, terminale 3 | `cd ~/husky_asalp_ws && python3 src/perception_ai/tools/critic_logger.py --name S1_asalp_03` (facoltativo: il bag ha già tutto) |
| 3 | rviz | **Nav2 Goal** sulla croce del goal (sempre la stessa per tutte le configurazioni) |
| 4 | — | e-stop in mano; aspetta arrivo, freeze o abort |
| 5 | robot, terminale 3 poi 2 | `Ctrl+C` nel logger, poi `Ctrl+C` nella registrazione |
| 6 | robot, terminale 2 | `ros2 bag info ~/asalp/trials/S1_asalp_03 \| grep -E "Duration\|evaluation\|status\|semantic_grid"` |
| 7 | quaderno / `trials.csv` | ora, esito a occhio, note (es. "ruota sopra il cavo", "persona si è mossa") |
| 8 | — | riporta il robot sulla croce di partenza, **2D Pose Estimate** di nuovo |

Prima di rilasciare l'e-stop dopo un abort: il goal deve essere finito (pannello Navigation 2 in rviz, oppure
**Cancel**).

---

## 5. Posizioni degli oggetti (ground truth)

Una volta per scenario, con gli oggetti al loro posto e la mappa del giorno caricata.

**Robot o NUC**, prima di cliccare (altrimenti il tipo del topic non è ancora noto):

```bash
ros2 topic echo /a300_00062/clicked_point geometry_msgs/msg/PointStamped --field point
```

In rviz **Publish Point** e clicca: estremi del cavo + 1-2 punti intermedi, centro della persona (dove stanno i
piedi), partenza, goal. Copia i numeri in `~/asalp/scenarios/S1.yaml` partendo da
`src/perception_ai/tools/scenario_template.yaml`. Fai anche una foto dello scenario.

---

## 6. Mappatura

**Robot, terminale 1** (dentro `tmux new -s slam`: se il PC si spegne, SLAM continua): SLAM con il solo lidar
davanti (la camera posteriore sporca la mappa). Il launch avvia anche il **ponte dell'odometria** (ruote → EKF →
`odom → base_link`): senza, non ci sono né `odom` né `map`.

```bash
source ~/husky_asalp_ws/install/setup.bash
ros2 launch husky_bringup slam_mapping.launch.py rear:=false
```

**Robot, terminale 2** (dentro `tmux new -s rec`): registrazione della mappatura per il viewer (RGB, nuvola, TF,
odometria, `/scan`). Spazio: ~3 GB ogni 6 minuti.

```bash
bash ~/husky_asalp_ws/src/perception_ai/tools/record_mapping.sh lab_piano_terra
```

Guida lento (0.2-0.3 m/s) con il joystick; cavo, sedie, scatole per terra; una persona che cammina (non ferma,
sennò finisce nella mappa); torna al punto di partenza. **Appena finito il giro, PRIMA di tutto**, robot,
terminale 3, salva la mappa:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/husky_asalp_ws/src/husky_nav2/maps/lab_piano_terra --ros-args -r __ns:=/a300_00062
ls -la ~/husky_asalp_ws/src/husky_nav2/maps/lab_piano_terra.*
```

Poi `Ctrl+C` nella registrazione e nello SLAM. Da qui in poi `MAP=.../lab_piano_terra.yaml`. La mappa sta solo
sul robot: **prima del prossimo `copia_husky`** riportala nel repo del NUC
(`rsync -av "robot@192.168.131.1:husky_asalp_ws/src/husky_nav2/maps/lab_piano_terra.*" ~/husky_asalp_ws/src/husky_nav2/maps/`).

### Frame per il viewer del vocabolario (NUC)

Copia il bag della mappatura e estrai un frame ogni cinque (paper §3.2) con i punti 3D e la posa della camera:

```bash
rsync -av --progress robot@192.168.131.1:asalp/mapping/ ~/asalp_data/mapping/
source /opt/ros/jazzy/setup.bash && source ~/husky_asalp_ws/install/setup.bash
python3 ~/husky_asalp_ws/src/perception_ai/tools/bag_to_viewer_frames.py ~/asalp_data/mapping/lab_piano_terra --out ~/asalp_data/viewer/lab_piano_terra
```

Escono `rgb/` (le immagini, cartella da dare al viewer), `points/` (per ogni frame i pixel e la posizione 3D dei
punti nel frame del robot: profondità delle maschere e filtro in altezza), `frames.csv`, `calibration.yaml`
(posa e inclinazione della camera, da confrontare con il metro).

## 7. Dopo le prove: copia e metriche (NUC)

**Copia dal robot** (rilanciabile: copia solo i file nuovi):

```bash
mkdir -p ~/asalp_data
rsync -av robot@192.168.131.1:asalp/ ~/asalp_data/
```

`~/asalp_data` sta **fuori da git**.

**Metriche** sul NUC, con ROS (consigliato: le definizioni dei messaggi vengono dai pacchetti installati):

```bash
source /opt/ros/jazzy/setup.bash && source ~/husky_asalp_ws/install/setup.bash
M="python3 $HOME/husky_asalp_ws/src/perception_ai/tools/nav_metrics.py"
$M check ~/asalp_data/trials/S1_asalp_03                                  # il bag è completo?
$M run ~/asalp_data/trials/S1_asalp_03 --scenario ~/asalp_data/scenarios/S1.yaml
$M batch ~/asalp_data/trials --scenarios ~/asalp_data/scenarios --csv ~/asalp_data/metrics.csv
$M summary ~/asalp_data/metrics.csv --out ~/asalp_data/table5.csv          # Tabella 5: media ± std, p-value
$M plot ~/asalp_data/trials/S1_* --scenario ~/asalp_data/scenarios/S1.yaml --out ~/asalp_data/S1.png
```

`summary` (p-value) e `plot` usano `scipy` e `matplotlib`: se mancano, `sudo apt install python3-scipy python3-matplotlib`
(simulare prima con `apt-get -s`).

Senza ROS (un PC qualsiasi, anche WSL senza workspace): stessa cosa con la libreria `rosbags` in un venv
(`python3 -m venv ~/venv_bags && ~/venv_bags/bin/pip install rosbags numpy pyyaml matplotlib scipy`), poi
`M="env -u PYTHONPATH $HOME/venv_bags/bin/python $HOME/husky_asalp_ws/src/perception_ai/tools/nav_metrics.py --backend rosbags"`.

`check` subito dopo ogni prova, se possibile: se dice `NOT USABLE` rifai la prova e annotalo.

---

### Posizione del cavo non misurata: stima dai bag

Se il cavo non è stato misurato con Publish Point, si stima dalla griglia semantica delle prove (il cavo come lo
ha visto il robot: è una STIMA, nel paper va dichiarata come tale). Usa solo le prove con il cavo nella stessa
posizione e con la percezione accesa (non le geometric):

```bash
python3 ~/husky_asalp_ws/src/perception_ai/tools/cable_from_bags.py ~/asalp_data/trials/S1_asalp_11* --out ~/asalp_data/scenarios/S1_estimated
# -> una stima PER PROVA (S1_estimated_<prova>.yaml/.png) e quanto differiscono tra loro;
#    sceglierne una (la prova in cui il robot ha visto meglio il cavo) e copiarla in S1.yaml
```

Guarda `S1_estimated.png` (in rosso la linea stimata): se ha preso anche sedie o altro, ripeti con
`--roi XMIN XMAX YMIN YMAX` intorno al cavo. Poi le metriche con `--scenario ~/asalp_data/scenarios/S1_estimated.yaml`
(senza goal: lo script prende la fine del piano di ogni prova).

## 7b. Rivedere una prova (cosa vedeva il robot)

**Video** della camera o dell'immagine segmentata (la cosa più veloce):

```bash
python3 ~/husky_asalp_ws/src/perception_ai/scripts/bag_to_images.py --bag ~/asalp_data/trials/S1_asalp_11_b --topics /perception/segmented_image/compressed --output ~/asalp_data/video/S1_asalp_11_b --video --fps 2
```

**Foxglove**: *Open local file* sul `.mcap` della prova (niente ROS, niente robot).

**rviz con `ros2 bag play`**, in una rete ROS **isolata** (solo il NUC): rigiocato sulla rete del robot, il bag
manderebbe i messaggi al robot vero. Non rigiocare mai `cmd_vel`. In OGNI terminale usato per rivedere:

```bash
export ROS_DOMAIN_ID=42; unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash && source ~/husky_asalp_ws/install/setup.bash
```

Terminale 1, il bag (spazio = pausa):

```bash
ros2 bag play ~/asalp_data/trials/S1_asalp_11_b --clock --topics /a300_00062/tf /a300_00062/tf_static /a300_00062/map /a300_00062/plan /a300_00062/local_plan /a300_00062/local_costmap/costmap /perception/semantic_grid /perception/semantic_grid_viz /perception/segmented_image/compressed /a300_00062/oak_d_pro_w_front/image_color/compressed
```

Terminale 2, rviz:

```bash
rviz2 -d ~/husky_asalp_ws/rviz/husky_rviz.rviz --ros-args -r __ns:=/a300_00062 -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true
```

Terminale 3, **solo per i bag registrati prima del 2026-12-11** (che non hanno la griglia `_viz`): la ricrea dalla
griglia registrata, così rviz la disegna.

```bash
python3 ~/husky_asalp_ws/src/perception_ai/tools/grid_viz.py --ros-args -p use_sim_time:=true
```

Alla fine chiudi questi terminali: le variabili valgono solo lì.

## 8. Problemi frequenti

| Sintomo | Causa | Cosa fare |
|---|---|---|
| `Download failure for ... yoloe-26s-seg.pt` | lanciato fuori da `~/asalp/models` | `cd ~/asalp/models` e rilancia |
| `PackageNotFoundError: perception-ai` | build con e senza `--symlink-install` mescolate | `rm -rf build install log && colcon build --symlink-install` |
| `Timed out waiting for transform ... map` | posa iniziale non ancora data | **2D Pose Estimate** in rviz |
| `Costmap timed out waiting for update` | sensore lento o e-stop scarico | controlla e-stop, `ros2 topic hz /scan` |
| `Failed to create plan` | partenza o goal dentro un ostacolo, goal < 1 m | sposta il goal (≥ 1-2 m), ridai la posa |
| `Failed to make progress` | robot fermo 10 s (e-stop, freeze davanti al cavo) | normale con e-stop; con il cavo: è il freeze, annotalo |
| topic visibili dal robot ma non dal NUC/PC | rete / discovery | `ros2 daemon stop; ros2 daemon start`, variabili `ROS_DISCOVERY_SERVER` |
| immagine non visibile in rviz su WSL | manca il plugin compressed | `sudo apt install ros-jazzy-image-transport-plugins` |

Dopo ogni modifica del codice: NUC `git apply ...` → `copia_husky` → robot
`cd ~/husky_asalp_ws && colcon build --symlink-install && source install/setup.bash`.
