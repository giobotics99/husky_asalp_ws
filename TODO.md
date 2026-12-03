# TODO — A-SALP sull'Husky A300, un passo alla volta

Ogni passo ha **cosa fare**, **come verificarlo** e **cosa fare se non va**. Vanno fatti in ordine: ogni passo usa il precedente. Quando un passo è fatto, spunta la casella e annota i valori trovati nella sezione "Valori da annotare" in fondo.

Convenzioni:
- `[NUC]` = terminale sul NUC;
- `[ROBOT]` = terminale SSH sul robot (`ssh administrator@192.168.131.1`, come nel README; usa l'utente con cui entri di solito);
- `[PC]` = il tuo PC;
- `[STAR]` = il server.

---

## Fase 0 — Preparazione (una volta)

### 0.1 Repo git nuovo
- [ ] [PC] Crea su GitHub il repo nuovo (es. `husky_asalp_ws`). Dentro `workspaces_ros2_SALP/husky_asalp_ws`:
  ```bash
  git init && git add . && git commit -m "A-SALP workspace: base husky_nav2_ws + A-SALP perception"
  git remote add origin <URL del tuo nuovo repo> && git branch -M main && git push -u origin main
  ```
- Verifica: su GitHub ci sono `src/` (5 pacchetti), `README.md`, `TODO.md`. **Nessun `.pt` o `.engine`** (li esclude il `.gitignore`).

### 0.2 Copia sul robot
- [ ] Il robot non ha internet: niente `git clone` diretto da GitHub. Clona sul NUC e copia:
  ```bash
  [NUC]   git clone <URL del tuo nuovo repo> ~/husky_asalp_ws
  [NUC]   scp -r ~/husky_asalp_ws administrator@192.168.131.1:~/
  ```
- Verifica: `[ROBOT] ls ~/husky_asalp_ws/src` → `husky_bringup husky_nav2 nav2_custom_plugins perception_ai salp_msgs`.
- `~/husky_nav2_ws` resta com'è: è la versione funzionante da cui siamo partiti.

### 0.3 Build
- [ ] [ROBOT]
  ```bash
  cd ~/husky_asalp_ws
  source /opt/ros/jazzy/setup.bash
  colcon build --symlink-install 2>&1 | tail -20
  source install/setup.bash
  ```
- Verifica: `Summary: 5 packages finished`, nessun `failed`.
- **Se fallisce `nav2_custom_plugins`**: incollami l'errore. Il critico è la versione nuova (TF all'istante del campo, parametri), compilata finora solo su STAR.
- **Attenzione a non mescolare i due workspace:** in un terminale fai `source` solo di `husky_asalp_ws/install/setup.bash`, non anche di `husky_nav2_ws`.

### 0.4 Ambiente Python per la percezione
- [ ] [ROBOT] La percezione usa il venv di `husky_nav2_ws` (torch 2.10 + CUDA 12.8, ultralytics 8.4.22), che il `.bashrc` mette nel `PYTHONPATH`. Verifica cosa vede ROS:
  ```bash
  python3 -c "import torch, ultralytics, cv2, numpy; print(torch.__version__, torch.cuda.is_available(), ultralytics.__version__, numpy.__version__)"
  python3 -c "import clip" && echo CLIP ok
  ```
- Atteso: `numpy 1.26.x`. `cuda False` finché manca il driver NVIDIA (passo 0.5).
- **Se manca `clip`**: servono i pacchetti `clip` (da GitHub ultralytics/CLIP), `ftfy` e `regex`, scaricati sul NUC e installati offline:
  ```bash
  [NUC]   mkdir -p ~/whl && pip download -d ~/whl ftfy regex "git+https://github.com/ultralytics/CLIP.git"
  [NUC]   scp -r ~/whl administrator@192.168.131.1:~/
  [ROBOT] ~/husky_nav2_ws/.venv/bin/pip install --no-index --find-links ~/whl ftfy regex clip
  ```
- **MobileCLIP** (encoder di testo di YOLOE-26, file `mobileclip2_b.ts`, circa 240 MB): il robot non può scaricarlo. Copialo dalla Jetson (`~/asalp_bench/mobileclip2_b.ts`) o da STAR (`~/repos/A-SALP/beap_prep/`) nella cartella da cui lanci il nodo, insieme ai pesi `yoloe-26s-seg.pt` e `yoloe-26m-seg.pt`. Mettili tutti in `~/asalp/models/`.

### 0.5 Driver NVIDIA (con il responsabile del robot)
- [ ] [ROBOT] Oggi la RTX 4060 usa `nouveau`. Serve il driver NVIDIA **≥ 570** (per CUDA 12.8 di torch 2.10). Richiede `sudo` e un riavvio, quindi va concordato.
- Verifica: `nvidia-smi` mostra la RTX 4060; `python3 -c "import torch; print(torch.cuda.is_available())"` → `True`.
- **Senza driver** si può comunque procedere: il nodo gira su CPU (più lento). Va annotato per il paper.

---

## Fase 1 — Controlli dei sensori e dei frame (prima di toccare la percezione)

`docker stop app-onav-autonomy-1` prima di tutto (vedi README).

### 1.1 Topic della camera
- [ ] [ROBOT]
  ```bash
  ros2 topic list | grep -iE "oak|camera_0|camera_1|image|pointcloud"
  ros2 topic hz /a300_00062/oak_d_pro_w_front/image_color/compressed
  ros2 topic hz /a300_00062/sensors/camera_0/pointcloud
  ```
- Annota: **frequenza dell'immagine RGB** (serve nel paper: "camera rate") e della nuvola.
- **Se i topic hanno altri nomi**: correggili in `src/perception_ai/config/asalp_perception.yaml` (`rgb_topic`, `pointcloud_topic`).

### 1.2 La nuvola è organizzata e allineata all'immagine?
- [ ] [ROBOT]
  ```bash
  ros2 topic echo --once --field height /a300_00062/sensors/camera_0/pointcloud
  ros2 topic echo --once --field width  /a300_00062/sensors/camera_0/pointcloud
  ros2 topic echo --once --field header /a300_00062/sensors/camera_0/pointcloud
  ```
  e la risoluzione dell'immagine (es. da rviz o `ros2 topic echo --once --field format` sull'immagine compressa, poi apri un frame).
- Atteso: `height > 1` (nuvola **organizzata**), con proporzioni uguali all'immagine (es. 640×400 e 1280×800). Annota il `frame_id` della nuvola.
- **Se `height == 1`** (non organizzata), o se l'inquadratura della nuvola è diversa dall'RGB, le maschere non si possono applicare pixel per pixel. Alternativa già prevista nel nodo: `geometry_source: depth` con un'immagine di profondità **allineata all'RGB** e il suo `camera_info`. Incollami cosa trovi e la configuriamo.
- **Controllo visivo**, da fare al passo 2.3: in rviz, la griglia semantica deve cadere sopra gli oggetti veri.

**Trovato sul robot:** nuvola organizzata 320×200 (16:10) nel frame `oak_d_pro_w_front_right_optical` (camera mono destra), RGB 1344×1008 (4:3) in `oak_d_pro_w_front_rgb_optical`, 3.7 cm più in là. **Non sono allineate pixel per pixel**, e non c'è un'immagine di profondità. Il nodo quindi proietta ogni punto della nuvola nell'immagine RGB (`project_to_rgb: true`) con il TF tra le due camere e la calibrazione RGB (`image_color/calibration`, `foxglove_msgs/CameraCalibration`, `rational_polynomial`, fx≈808).
- [ ] [ROBOT] Controlla la proiezione: mettiti davanti alla camera (o metti una scatola a terra) e lancia
  ```bash
  python3 ~/husky_asalp_ws/src/perception_ai/tools/check_alignment.py --out ~/asalp/check_alignment.png
  ```
  Copia il PNG sul NUC (`scp robot@192.168.131.1:~/asalp/check_alignment*.png .`) e guardalo. Tre pannelli, punti colorati per distanza (rosso vicino, blu lontano): 1 = vecchio abbinamento in proporzione, 2 = proiezione senza distorsione, 3 = proiezione con distorsione (quella usata dal nodo). **Nel pannello 3 i bordi dei colori devono seguire i bordi degli oggetti.** Se il 2 è migliore del 3, metti `use_distortion: false` in `asalp_perception.yaml`.

### 1.3 Frame del robot e altezza
- [ ] [ROBOT]
  ```bash
  ros2 run tf2_ros tf2_echo base_footprint <frame_id della nuvola> --ros-args -r /tf:=/a300_00062/tf -r /tf_static:=/a300_00062/tf_static
  ros2 run tf2_ros tf2_echo base_footprint base_link --ros-args -r /tf:=/a300_00062/tf -r /tf_static:=/a300_00062/tf_static
  ```
- Atteso: `base_footprint` esiste, ed è **sul pavimento** (la traslazione `base_footprint → base_link` ha z > 0). La camera è a circa 0.5–0.8 m di altezza.
- [ ] Misura l'**altezza massima del robot** (con l'arco dei sensori) e mettila in `robot_height` di `asalp_perception.yaml` (oggi 0.80, provvisorio).
- **Se `base_footprint` non esiste**: usa il frame a quota pavimento che c'è (annotalo) e mettilo in `robot_frame`.

### 1.4 Soglia geometrica della costmap (per lo scenario S1)
- La costmap locale usa le nuvole delle camere con `min_obstacle_height: 0.05`: **tutto ciò che è più basso di 5 cm è invisibile alla geometria**.
- [ ] Per S1 scegli un cavo o tubo **più basso di 5 cm**. Annota il diametro: va nel paper.

---

## Fase 2 — Percezione A-SALP da sola (robot fermo)

### 2.1 Prova con il modello closed-set (senza vocabolario)
- [ ] [ROBOT] Con lo stack Clearpath acceso (camera attiva):
  ```bash
  cd ~/asalp/models
  ros2 launch perception_ai asalp_perception.launch.py mode:=closed model:=yolo26s-seg.pt
  ```
- Verifica:
  - log `A-SALP perception ready: mode=closed ...`;
  - ogni 50 frame una riga `mean of 50 frames [ms]: decode … detector … field … total … age …`;
  - `ros2 topic hz /perception/semantic_grid` ≈ frequenza della camera.
- Mettiti davanti alla camera (classe *person*): in `ros2 topic echo /perception/timing` il campo `field` deve diventare > 0 ms; in rviz `/perception/segmented_image` mostra la persona.
- **Se `frame skipped: … transform`**: il TF tra la nuvola e `base_footprint` non arriva. Controlla le rimappature `/tf` nel launch (namespace `a300_00062`).

### 2.2 Giro di mappatura e vocabolario del laboratorio
- [ ] [ROBOT] Durante il giro per la mappa SLAM, registra anche la camera:
  ```bash
  ros2 bag record -s mcap -o ~/asalp/mapping_run /a300_00062/oak_d_pro_w_front/image_color/compressed /a300_00062/sensors/camera_0/pointcloud /a300_00062/tf /a300_00062/tf_static
  ```
- [ ] Estrai i frame (uno ogni 5), con lo script che avevi già:
  ```bash
  python3 ~/husky_asalp_ws/src/perception_ai/scripts/bag_to_images.py --bag ~/asalp/mapping_run --topics /a300_00062/oak_d_pro_w_front/image_color/compressed --output ~/asalp/mapping_frames
  ```
- [ ] [PC] Sessione nel viewer (`vocab_tool_en.py`) sui frame del giro, con YOLOE-26s: classi del laboratorio (cavo, persona, pallet, …), parole, esempi visivi, soglie, classi di navigazione. **Il cavo deve andare in `floor_hazard`**, il pallet in `heavy_obstacle`. Esporta `site_vocabulary_lab.yaml` e i `.npy`.
- [ ] Se userai anche altri modelli (es. 26m), ricodifica gli esempi visivi su STAR con `reencode_vocab.py`, come per la Tabella 2.
- [ ] Copia il vocabolario sul robot in `~/asalp/vocab/`, con yaml e `.npy` nella stessa cartella.

### 2.3 Prova A-SALP
- [ ] [ROBOT]
  ```bash
  cd ~/asalp/models
  python3 ~/husky_asalp_ws/src/perception_ai/tools/check_vocab.py --vocab ~/asalp/vocab/site_vocabulary_lab.yaml --model yoloe-26s-seg.pt --images ~/asalp/mapping_frames --out ~/asalp/check_vocab
  ```
  Verifica che le rilevazioni sui frame del giro siano **le stesse viste nel viewer**: questo è il controllo sulla versione di Ultralytics (8.4.22 sul robot, 8.4.192 sul PC/STAR). Se sono diverse, allinea Ultralytics alla 8.4.192.
- [ ] Poi il nodo:
  ```bash
  ros2 launch perception_ai asalp_perception.launch.py site_vocabulary:=$HOME/asalp/vocab/site_vocabulary_lab.yaml
  ```
- Verifica:
  - nel log c'è l'elenco delle classi con parole, soglie e classi di navigazione;
  - in rviz, aggiungi `/perception/semantic_grid` (o l'immagine di debug) e metti il cavo a terra davanti al robot: deve comparire una **fascia** lungo il cavo, larga circa 40 cm;
  - un pallet o una persona devono dare un **disco** con margine davanti;
  - un oggetto appeso sopra il robot **non** deve comparire (filtro in altezza).

### 2.4 (Facoltativo) TensorRT
- [ ] [ROBOT] Con il driver NVIDIA:
  ```bash
  python3 ~/husky_asalp_ws/src/perception_ai/tools/export_engine.py --model yoloe-26s-seg.pt --vocab ~/asalp/vocab/site_vocabulary_lab.yaml
  ```
  poi lancia con `model:=yoloe-26s-seg__lab.engine` (stesso `site_vocabulary`). Nei tempi, `detector` deve scendere molto.

---

## Fase 3 — Navigazione

### 3.1 Geometrico (riferimento)
- [ ] [ROBOT]
  ```bash
  ros2 launch husky_bringup asalp_nav2.launch.py perception:=none map:=$HOME/husky_asalp_ws/src/husky_nav2/maps/my_map.yaml
  ```
  Stesso comportamento di `semantic_nav2` senza il critico semantico. Manda un goal da rviz.
- Verifica: `ros2 topic echo --once /a300_00062/evaluation` mostra i critici **senza** `SemanticCritic`.

### 3.2 A-SALP
- [ ] [ROBOT]
  ```bash
  ros2 launch husky_bringup asalp_nav2.launch.py perception:=asalp site_vocabulary:=$HOME/asalp/vocab/site_vocabulary_lab.yaml map:=$HOME/husky_asalp_ws/src/husky_nav2/maps/my_map.yaml
  ```
- Verifica:
  - nel log del controller: `SemanticCritic 'SemanticCritic': topic /perception/semantic_grid, max age 3.0 s, sum, tf at grid stamp`;
  - **nessun** `no SemanticGrid received yet` ripetuto: se compare, il critico non riceve il campo (controlla il topic `/perception/semantic_grid`);
  - **nessun** `grid too old`: se compare, l'orologio o il ritardo della percezione sono un problema. Guarda `age` in `/perception/timing`;
  - in `/a300_00062/evaluation` compare `SemanticCritic` con punteggi > 0 quando c'è un oggetto davanti.
- Prova semplice: cavo a terra sul percorso. Il robot deve deviare prima del cavo, non passarci sopra.

### 3.3 Closed-set COCO
- [ ] [ROBOT] `perception:=closed model:=yolo26s-seg.pt`. Con la persona funziona, con il cavo no: atteso.

---

## Fase 4 — Prove della Tabella 3

Per ogni scenario (S1 cavo, S2 persona, S3 pallet), configurazione (`none`, `closed`, `asalp`) e ripetizione (5):
- [ ] stessa posizione di partenza e stesso goal (segna a terra la partenza; goal salvato);
- [ ] in un terminale `bash ~/husky_asalp_ws/src/perception_ai/tools/record_trial.sh S1 asalp 01` (configurazioni: `geometric`, `closed`, `asalp`);
- [ ] lancia la configurazione, manda il goal, alla fine Ctrl+C sul record;
- [ ] (opzionale) `ros2 run perception_ai metrics_logger` per i CSV dei critici, come facevi già.
- **Prima della prima prova**: `ros2 bag info` su una registrazione di test per controllare che tutti i topic ci siano (i nomi esatti di odometria, cmd_vel e `/evaluation` vanno verificati con `ros2 topic list`).

## Fase 5 — Da implementare (lato mio, quando le prove funzionano)
- [ ] Script di analisi delle registrazioni → metriche della Tabella 3: successo, attraversamento del pericolo (impronta del robot vs posizione dell'oggetto), distanza minima, tempo entro 0.5 m dalla persona, lunghezza del percorso, durata, freeze (fermo > 2 s lontano dal goal), e la **latenza a bordo** dal topic `/perception/timing` (campo `age`).
- [ ] Figura con le traiettorie sovrapposte delle tre configurazioni per scenario.
- [ ] Testo dei risultati della Tabella 3 nel paper.

---

## Valori da annotare (servono nel paper)
| Voce | Valore |
|---|---|
| Frequenza camera RGB / nuvola | 4.8 Hz / 7.4 Hz (coppie entro 43 ms) |
| Risoluzione RGB / nuvola, nuvola organizzata? | 1344×1008 / 320×200, organizzata, frame diversi (proiezione) |
| `frame_id` della camera, altezza della camera | RGB `oak_d_pro_w_front_rgb_optical`, nuvola `oak_d_pro_w_front_right_optical`; altezza: |
| Altezza massima del robot (`robot_height`) | |
| Frame a quota pavimento | |
| Diametro/altezza del cavo di S1 | |
| Driver NVIDIA installato? GPU usata? | |
| Ultralytics sul robot / esito di `check_vocab` | |
| Tempi a bordo (`/perception/timing`): detector, field, total, age | |
| Durata della sessione nel viewer per il laboratorio | |

## GPU (RTX 4060) on the robot — done 2026-12-03
- Clearpath image had no NVIDIA driver (only `nouveau`, which fails on AD107): torch saw no CUDA.
- Prebuilt `linux-modules-nvidia-*-6.8.0-110` no longer match the userspace on the mirrors (570/580/590/595
  all mismatched) -> installed the **DKMS** variant, kernel untouched:
  `nvidia-headless-580-open nvidia-utils-580` (580.196.07, `--no-install-recommends`, +dkms only).
- Robot offline: internet borrowed from the NUC with `ssh -R 1080 robot@192.168.131.1` and
  `apt-get -o Acquire::http::Proxy="socks5h://localhost:1080" ...` (always simulate with `-s` first).
- Check: `nvidia-smi`, `dkms status`, `bash src/perception_ai/tools/check_gpu.sh`.
- Do NOT `apt upgrade` the robot (1000+ pending updates, kernel included).
