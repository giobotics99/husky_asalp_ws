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

### Griglia semantica nel frame `odom` (fatto, 2026-12-04)
Prima la griglia era nel frame del robot (`base_link`): assi orientati come il robot, quindi in rviz ruotava e
"si storceva" con lui (rviz la disegna con la posa attuale, il contenuto è dell'istante dell'immagine). Il critic
invece era già corretto (usa la TF all'istante della griglia).
Ora `grid_frame: odom` (in `asalp_perception.yaml`):
- il campo si calcola **come prima, nel frame del robot** (filtro in altezza, regola C, bande, pesi e raggi);
- solo i centri dei dischi vengono portati in `odom` con la posa del robot all'istante dell'immagine;
- la griglia 6×6 m ha gli assi fissi nel mondo e l'origine che segue il robot, allineata alle celle (come la
  costmap locale "rolling");
- il `SemanticCritic` non cambia: legge il `frame_id` della griglia, e le traiettorie DWB sono già in `odom`;
- differenza rispetto al frame del robot: solo l'arrotondamento di mezza cella sul bordo dei dischi (test: 2.5%
  delle celle occupate, tutte sul bordo). `grid_frame: ''` torna al comportamento di prima.
- Da verificare sul robot: in rviz (Fixed Frame `map`) la griglia resta ferma sugli oggetti mentre il robot gira.

### Memoria breve della griglia semantica (implementata 2026-12-04, SPENTA di default)
**Perché è servita (prova S1 col cavo, 2026-12-04).**
- La geometria **non vede il cavo**, nemmeno con la STVL: lo scenario S1 è valido.
- Prova `asalp` con vocabolario pilota a solo testo (`"orange wire"`, `floor_hazard`): il robot è passato sopra il
  cavo (cavo di ~2.6 m quasi perpendicolare al percorso, nessuna via d'uscita). Dal CSV del critico: attivo in 7
  cicli su 290, comando cambiato in 0; la griglia era **vuota** proprio mentre il robot attraversava il cavo.
- Misura da fermi: la fascia del cavo sparisce quando il cavo è a **1.05 m dal paraurti** (~1.55 m dal centro del
  robot). Il cavo era ancora nell'immagine e la maschera c'era a 1 m, con confidenza molto bassa (0.05–0.09, solo
  testo): da vicino il riconoscimento cala ancora.
- Il critico DWB valuta solo il **centro** del robot lungo traiettorie di `sim_time` 2.8 s × 0.25 m/s ≈ **0.7 m**.
  → zona in cui la fascia è visibile (oltre ~1.5 m dal centro) e zona che il critico guarda (entro 0.7 m)
  **non si sovrappongono**: con un campo per singolo frame un pericolo a terra esce dal campo prima che il
  controllore lo raggiunga. È un limite del disegno, non un bug.

**Cosa fa** (`asalp_field.GridMemory`, parametro `memory_s`, launch `memory_s:=8.0`):
- solo con `grid_frame: odom` (una cella = un punto fisso del pavimento);
- campo del frame corrente **come prima** + celle delle **classi statiche** viste negli ultimi `memory_s` secondi,
  unite per massimo (stessa regola delle istanze); una cella rivista si rinfresca; oltre `memory_s` si spegne;
- classi statiche (`memory_classes`): `floor_hazard`, `heavy_obstacle`, `furniture`, `generic_obstacle`,
  `natural_obstacle`, `static_structure`. **Persone, veicoli, bici restano per singolo frame** (niente scie);
- `memory_s: 0` (default) = comportamento identico a prima (campo del paper, Tabella 2);
- il critico, Nav2 e le costmap **non cambiano**.

**Durata scelta: 8 s.** Ultima volta che il cavo è visto: ~1.55 m davanti al centro. Il critico lo raggiunge dopo
~0.65 m (2.6 s a 0.25 m/s); poi il robot deve deviare e **superarlo** (centro oltre la fascia + mezzo robot,
~2 m dall'ultima vista, ~8 s). Con meno memoria il cavo si spegne mentre il robot è ancora accanto e `PathDist`
lo riporta sul piano globale, che passa sopra il cavo. Deriva dell'odometria in 8 s: pochi cm.

**Differenza rispetto al piano scritto prima (memoria "solo fuori dal campo visivo")**: qui la memoria vale anche
dentro l'inquadratura, cioè le celle non vengono cancellate se il detector perde l'oggetto per qualche frame.
Motivo: proprio da vicino la confidenza del cavo cala e il detector lo perde *mentre è ancora inquadrato*; una
cancellazione "vedo il pavimento e non c'è niente" lo spegnerebbe nel momento peggiore.

**Contro (restano validi)**: il campo dipende dalla storia (ablazione separata, non confrontabile con la Tabella
2 se non così); i falsi positivi statici durano `memory_s`; un oggetto statico spostato lascia una cella fantasma
per al massimo `memory_s`.

**Verifica sul robot**
- [ ] log all'avvio: `semantic grid in frame odom | memory 8 s for [...]`; ogni 50 frame `| memory 8 s: N cells`;
- [ ] da fermi davanti al cavo, poi avanzando col joystick: in rviz la fascia **resta ferma sul cavo** anche
      quando il cavo esce dall'inquadratura, e si spegne ~8 s dopo l'ultima vista;
- [ ] persona che cammina davanti: **nessuna scia**.

### Altri cambiamenti del 2026-12-04 (tutti come patch, da committare quando funziona)
- **Costmap locale con STVL** (lidar 3D + camera posteriore) al posto di `voxel_layer`, inflation **dopo** gli
  ostacoli; `expected_update_rate` lidar 1.5 s (nuvola ~6 Hz con buchi fino a 0.8 s), camera posteriore 0.0
  (1.7 Hz con buchi di 2 s: senza controllo, altrimenti blocca il controller con "Costmap timed out").
- `transform_tolerance: 1.0` nelle due costmap (la TF `map→odom` di AMCL arriva 0.3–0.5 s in ritardo; il
  default 0.3 s faceva fallire i goal con "Transform data too old").
- **`nav2_DWB_geometric.yaml` allineato** a `nav2_DWB_asalp.yaml`: stesse costmap, unica differenza il critico.
- **YOLOE con vocabolario in fp32** (in fp16 Ultralytics 8.4.22 va in crash alla prima maschera). Closed-set resta fp16.
- `self_box`: i punti del robot stesso non entrano nella griglia.
- Scan posteriore (camera_1) fuso in `/scan`; per la mappa SLAM usare `rear:=false`. Mappa nuova `lab_dic04`.
- Retromarcia **tenuta** (`min_vel_x: -0.25`, uguale nelle tre configurazioni): serve per sbloccarsi. Visto però
  un ritorno di 3.6 m tutto in retromarcia (dietro: camera a 1.7 Hz, nessuna semantica). Da valutare il critico
  standard `PreferForward` (retromarcia possibile ma penalizzata), uguale nelle tre configurazioni.
- Strumenti: `tools/critic_logger.py` (CSV per ciclo DWB), `tools/analyze_critics.py` (una riga per prova),
  `tools/record_trial.sh` (registrazione della prova; il topic dell'immagine di debug ora è `/compressed`).
- Build: `perception_ai` è Python, i file in `install/` sono **copie**: dopo ogni modifica del codice o di
  `asalp_perception.yaml` → `colcon build --symlink-install --packages-select perception_ai` sul robot.
- Robot: OutdoorNav autonomy già fermo; `app-onav-sensors-1` contiene i driver di **tutti** i sensori (non
  fermarlo); lidar a ~6 Hz invece di 10 (driver al 110% di CPU).

### Da cambiare nel paper (cambiamenti sostanziali)
- [ ] **Metodo**: il campo semantico è costruito per frame e espresso nel frame `odom`; opzionalmente con
      **persistenza breve** `τ` (8 s) per le classi statiche; le classi dinamiche (persone) restano per frame.
      Motivazione: zona cieca della camera davanti al paraurti (~1 m misurato) contro l'orizzonte del controllore
      (~0.7 m dal centro). Analogia con il decadimento della STVL usato per la geometria.
- [ ] **Ablazione** nella Tabella 3 (scenario S1): `asalp` senza memoria vs `asalp` con memoria, stesse metriche.
- [ ] **Setup sperimentale**: costmap locale STVL (lidar 3D + camera posteriore) identica in tutte le
      configurazioni; DWB con retromarcia; `sim_time` 2.8 s; critico semantico `scale` 10 (somma lungo la
      traiettoria); YOLOE-26s in fp32 su RTX 4060; camera RGB 4.8 Hz; lidar ~6 Hz; camera posteriore ~1.7 Hz.
- [ ] **Limiti**: la percezione semantica vede solo davanti; il planner globale non conosce la semantica (la
      reazione è locale, del controllore); i recovery di Nav2 (spin, backup) ignorano la semantica.
- [ ] **Vocabolario**: prove pilota con solo testo (`"orange wire"`, confidenza 0.05–0.09); le prove della Tabella
      3 con il vocabolario del viewer (esempi visivi).
- [ ] Scenario S1 = **evitamento**: cavo su un lato del passaggio, spazio libero ≥ 1 m dall'altro lato.
- [ ] **§3.3, frase da correggere**: "still drives over it if no candidate is feasible, instead of freezing" è
      FALSA con il critic attuale. Visto in `S1_asalpmem_02` (2026-12-04, cavo su tutto il corridoio): la traiettoria
      scelta ha sempre costo semantico 0, quelle che toccano il cavo fino a 78 000 (geometrici ~35) → il critic fa
      da veto; poiché `J_sem` è una somma su un orizzonte in TEMPO (2.8 s), una traiettoria più lenta è più corta e
      non raggiunge la banda → il robot **rallenta (0.25 → 0.066 m/s) e si ferma davanti al cavo**; poi il progress
      checker (0.5 m in 10 s) abortisce il goal. Decisione (2026-12-09): si ACCETTA "si ferma se non esiste un
      candidato che eviti l'oggetto" (comportamento sicuro) e si riscrive la frase; il freeze diventa una metrica
      (Tabella 5, colonna Freeze) e gli scenari devono lasciare un passaggio libero.
- [ ] **Impronta del robot nel critic** (da decidere prima delle prove): `SemanticCritic` legge il campo solo sotto
      il CENTRO di ogni posa (`custom_critic.cpp`, `scoreTrajectory`) e il campo non contiene il semiasse del robot
      (banda del cavo r = 0.20 m, semiasse Husky 0.349 m) → il centro può passare a 0.21 m dal cavo senza costo
      mentre la ruota ci passa sopra: Intrusion = 0 ma Hazard crossed = 1. Per la persona: r+h = 0.75 m dal centro
      → solo ~0.25 m di lato e ~0.10 m davanti dal bordo del robot. Il geometrico invece tiene conto del robot:
      `BaseObstacle` (centro) su costmap gonfiata 0.40 m ≥ raggio inscritto 0.349 m (gli angoli, raggio
      circoscritto 0.605 m, li copre il collision monitor con il footprint).
      **Scelta (a), implementata 2026-12-09**: `SemanticCritic.use_footprint: true` in `nav2_DWB_asalp.yaml` → per
      ogni posa il massimo del campo sul centro + punti ogni 0.10 m sul bordo del footprint della costmap (35–39 punti
      sull'Husky), come `ObstacleFootprint`. Il campo resta indipendente dal robot. `use_footprint: false` = vecchio
      comportamento (centro). Paper: **Eq. 5** diventa `J_sem(T_i) = sum_k max_{q in F} S(R(θ_ik) q + (x_ik, y_ik))`
      (F = impronta del robot); le distanze r_n della Tabella 1 valgono dal BORDO del robot.
      Conseguenze: A-SALP più prudente (scansa il cavo di 0.20 m dalla ruota, la persona di 0.75 m dal paraurti) →
      negli scenari il passaggio libero dal lato opposto all'oggetto deve essere ≥ 1.5 m.
      Verifica sul robot: log `SemanticCritic: footprint of 4 vertices (perimeter ~3.4 m) -> 35-39 sample points`,
      e con `critic_logger.py` `sem_n_pos` più alto di prima a parità di scena (più candidati toccano il campo).
- [ ] **Metriche reali coerenti con il critic**: Intrusion sul robot reale = IMPRONTA del robot nell'impronta vera
      dell'oggetto (non solo il centro, come nell'Eq. 9 del replay); scriverlo nel §4.2.

### Prossimi passi
- [ ] **Tabella 5 (decisa 2026-12-10)**, generata da `nav_metrics.py summary`:
      colonne Success, Hazard crossed, Intrusion (sì/no → **conteggi k/5**, test esatto di **Fisher** contro il
      geometrico) + Clear. cable, Clear. person, t<0.5 m, Path, Duration, Freeze (media ± std, **Mann-Whitney**).
      "–" dove l'oggetto non c'è. **Success = goal raggiunto, senza abort, senza urti con ostacoli geometrici**
      (impronta nelle celle occupate della mappa oltre 5 cm); il contatto con il pericolo è SOLO in Hazard crossed
      (altrimenti in S1 le due colonne direbbero la stessa cosa). Clearance divisa per oggetto (in S3 cavo e
      persona). **Max deviation fuori dalla tabella**: ha senso solo in S0 → nel testo ("in the empty corridor,
      A-SALP deviates at most x ± y m from the geometric path"); la riga S0 resta solo con Success, Path, Duration,
      Freeze (o va tutta nel testo). Nel §4.3 aggiornare la definizione di success e scrivere i due test.
- [ ] **Mappatura del piano terra (2026-12-10)**: bag `~/asalp_data/mapping/area_piano_terra` (6 min, 2.9 GB,
      completo: RGB 4.2 Hz, nuvola 8 Hz, odometria 50 Hz, `/scan`, TF) copiato sul NUC; **mappa NON salvata** (PC
      scarico prima di `map_saver_cli`) → rifare la mappa giù (stavolta in `tmux`, salvare subito) oppure
      ricostruirla dal bag (togliere la vecchia `map → odom` dalla TF e rigiocarlo in slam_toolbox).
      `slam_mapping.launch.py` ora avvia il ponte dell'odometria (prima mancava: niente `odom`/`map`).
      Frame per il viewer: `tools/bag_to_viewer_frames.py` (1 su 5, punti 3D nel frame del robot, posa camera).
- [ ] **Prove S1 al piano terra (2026-12-11)**: `S1_geometric_11`, `S1_asalp_11` … `_11_h` (8 A-SALP).
      Log: 3 goal abortiti SUBITO per `Transform data too old when converting from odom to map` (map->odom di AMCL
      0.51 s vecchia, tolleranza del controller 0.5 s) insieme a `Robot to stop due to invalid source` del collision
      monitor (`/scan` 1.5 s in ritardo): problema di infrastruttura, non della semantica → `FollowPath.transform_tolerance`
      portata a 1.0 s (asalp e geometric). Il collision monitor si è fermato solo 4 volte, ai cambi di goal: i
      `Failed to make progress` (freeze) NON vengono da lì. Verificare con i video se sono freeze davanti al cavo.
      Le prove abortite subito vanno escluse dalle statistiche (non è un insuccesso del metodo) e rifatte.
      `record_trial.sh` registra ora anche `/perception/semantic_grid_viz`; `tools/grid_viz.py` la ricrea per i bag vecchi.
- [ ] **Memoria = parte del metodo**: §3.3 descrive il campo con persistenza breve τ (8 s) per le classi
      statiche (la frase "the field is rebuilt at every frame" va tolta, anche nei Limiti del §6). La **baseline
      closed-set usa la stessa memoria** (`perception:=closed memory_s:=8.0`, già così in `TERMINALI.md`), così la
      frase del §4.3 "runs the same semantic field and critic" resta vera anche per la memoria e il vantaggio di
      A-SALP viene solo dalla percezione. Ablazione: "A-SALP senza memoria" (`memory_s:=0.0`) solo in S1.
- [ ] Applicare `grid_memory.patch`, `colcon build` di `perception_ai`, verifica qui sopra.
- [ ] Vocabolario del laboratorio nel viewer con esempi visivi del cavo arancione (e persona, pallet).
- [ ] S1 con il cavo **di lato**: `geometric`, `asalp` (`memory_s:=0`), `asalp` (`memory_s:=8.0`), stessa
      partenza e stesso goal; `record_trial.sh` + `critic_logger.py` per ogni prova; punti del cavo con Publish Point.
- [x] `tools/nav_metrics.py` (2026-12-10): traiettoria in `map` dai bag (senza ROS, `rosbags`) + tutte le metriche
      della Tabella 5 + livello decisione da `/evaluation` + `check`, `batch`, `summary` (Mann-Whitney), `plot`.
      Collaudato su bag sintetici; da verificare sul primo run vero. Ground truth: `tools/scenario_template.yaml`.
- [ ] Decidere su `PreferForward` e sul critico valutato sull'impronta (bordo anteriore) invece che sul centro.
- [ ] **Bag**: finora le prove hanno salvato solo i CSV del critic (+ mcap di venerdì senza goal, immagini,
      clicked_point). Da qui in poi OGNI prova con `ros2 bag record` (record_trial aggiornato), anche il geometrico
      con la percezione accesa (griglia registrata, critic spento).
- [ ] `S1_asalpmem_01` (2026-12-04): `/plan`, `/local_plan`, `/evaluation` a 0 messaggi in 99 s → il planner
      globale non ha mai prodotto un percorso (recovery e abort); NON dipende dalla memoria (la griglia non entra
      nelle costmap). Controllare `Failed to create plan` nel log (partenza/goal in ostacolo o goal troppo vicino).
- [ ] Età della griglia con memoria 400–1400 ms (prima ~190) a frequenza normale (4.1 Hz) e ~1700 celle già da
      fermo: verificare con `/perception/timing` e la griglia registrata (memoria lenta? falsi positivi a soglia 0.05?).
- [x] **Prova da fermo (2026-12-10, e-stop premuta, `TEST_asalp_00`)**: critic sull'impronta caricato
      (`39 sample points`, perimetro 3.46 m con la padding); bag completo (status, RGB, griglia, evaluation).
      `semantic critic active in 0`: ATTESO, le traiettorie arrivano a ~1.2 m dal centro (0.7 m + bordo 0.5 m),
      la camera vede il cavo da ~1.55 m → da fermo il critic non può mai attivarsi; serve un run in movimento.
      Controller: 70 avvisi `missed its desired rate` su ~3100 cicli (mediana 18.4 Hz, i cali forti alle ripartenze
      del goal). Percezione con 4-5 istanze e Nav2 attivo: detector 42-51 ms, campo 52-63 ms, totale 107-125 ms,
      età 131-146 ms (da fermo, scena vuota: 16 ms). Il campo è il primo da ottimizzare se serve.
      `critic_logger.py` perde ~3 cicli su 4 (messaggi `/evaluation` grandi): per il paper usare il bag
      (`tools/nav_metrics.py`).
- [ ] **Lanciare sempre da `~/asalp/models`**: `model:=yoloe-26s-seg.pt` è un nome relativo e `mobileclip2_b.ts`
      va trovato nella cartella corrente; da un'altra cartella Ultralytics prova a scaricarli (robot offline) e il
      nodo muore (`Download failure`). Vedi `TERMINALI.md`.
- [ ] Immagine di debug: disegna tutte le istanze sopra la soglia minima del vocabolario (0.05), non solo quelle
      che entrano nel campo (soglia della loro classe) → disegnare solo quelle usate.
- [ ] Log nel critic (C++) dell'età della griglia VISTA DAL CRITIC (il logger Python dice 300-550 ms, il nodo
      ~140 ms).

---

## Valori da annotare (servono nel paper)
| Voce | Valore |
|---|---|
| Frequenza camera RGB / nuvola | 4.8 Hz / 7.4 Hz (coppie entro 43 ms) |
| Risoluzione RGB / nuvola, nuvola organizzata? | 1344×1008 / 320×200, organizzata, frame diversi (proiezione) |
| `frame_id` della camera, altezza della camera | RGB `oak_d_pro_w_front_rgb_optical`, nuvola `oak_d_pro_w_front_right_optical`; altezza: |
| Altezza massima del robot (`robot_height`) | |
| Frame a quota pavimento | |
| Diametro/altezza del cavo di S1 | cavo arancione (diametro: da misurare); invisibile alla costmap, anche con STVL |
| Driver NVIDIA installato? GPU usata? | sì, 580.196.07 (DKMS, open); RTX 4060: closed in fp16, YOLOE con vocabolario in fp32 |
| Ultralytics sul robot / esito di `check_vocab` | |
| Tempi a bordo (`/perception/timing`): detector, field, total, age | closed `yolo26s-seg`, GPU: detector ~8 ms, total ~13 ms, age 26–48 ms (field fino a ~40 ms con istanze: da guardare) |
| Durata della sessione nel viewer per il laboratorio | |
| Distanza a cui la camera perde il cavo (fascia spenta) | 1.05 m dal paraurti (~1.55 m dal centro), vocabolario solo testo |
| Tempi a bordo con navigazione e 1–3 istanze (closed) | detector 15–22 ms, field 35–60 ms, total 60–95 ms, age 80–120 ms |

## GPU (RTX 4060) on the robot — done 2026-12-03
- Clearpath image had no NVIDIA driver (only `nouveau`, which fails on AD107): torch saw no CUDA.
- Prebuilt `linux-modules-nvidia-*-6.8.0-110` no longer match the userspace on the mirrors (570/580/590/595
  all mismatched) -> installed the **DKMS** variant, kernel untouched:
  `nvidia-headless-580-open nvidia-utils-580` (580.196.07, `--no-install-recommends`, +dkms only).
- Robot offline: internet borrowed from the NUC with `ssh -R 1080 robot@192.168.131.1` and
  `apt-get -o Acquire::http::Proxy="socks5h://localhost:1080" ...` (always simulate with `-s` first).
- Check: `nvidia-smi`, `dkms status`, `bash src/perception_ai/tools/check_gpu.sh`.
- Do NOT `apt upgrade` the robot (1000+ pending updates, kernel included).
