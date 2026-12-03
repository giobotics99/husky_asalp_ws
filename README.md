# husky_asalp_ws — A-SALP sull'Husky A300

Workspace ROS 2 Jazzy per **A-SALP** sul Clearpath Husky A300 (`a300_00062`). Parte dalla navigazione già funzionante di `husky_nav2_ws` (LiDAR → scan, AMCL sulla mappa SLAM, Nav2 DWB) e aggiunge la pipeline di percezione A-SALP e il critico semantico aggiornato.

**I passi da fare sul robot, uno alla volta, sono in [`TODO.md`](TODO.md).**

## Pipeline
```
RGB (compressa) + nuvola camera_0 ──► asalp_perception (YOLOE + vocabolario del sito)
                                       │  maschere → punti 3D → filtro in altezza
                                       │  disco (regola C) o fascia (floor_hazard)
                                       ▼
                         /perception/semantic_grid (salp_msgs/SemanticGrid, base_footprint, 5 cm)
                                       ▼
            Nav2 DWB + SemanticCritic (scale 10): J = J_geometrici + 10 · J_sem
```

## Cosa cambia rispetto a husky_nav2_ws
| | husky_nav2_ws | husky_asalp_ws |
|---|---|---|
| Percezione | `segmentation_node` (YOLO11n, costi COCO, punti proiettati) | `asalp_perception_node`: YOLOE + vocabolario del sito (o closed-set COCO), classi di navigazione, disco con regola C / fascia, filtro in altezza |
| Campo semantico | indice `costs[gx,gy]`, TF all'istante più recente | indice `gy*width+gx`, TF all'istante dell'immagine |
| Critico | `CustomCritic`, scale 5.0 | stesso plugin (alias `SemanticCritic`), scale 10.0, controllo età del campo, TF all'istante del campo, `short_circuit_trajectory_evaluation: false` |
| Config Nav2 | `nav2_DWB_semantic.yaml` | `nav2_DWB_asalp.yaml` (A-SALP / closed) e `nav2_DWB_geometric.yaml` (senza critico) |

Tutto il resto (launch `husky_nav2`, `semantic_nav2`, mappe, `metrics_logger`, `bag_to_images.py`, il vecchio `segmentation_node`) è rimasto com'era.

## File nuovi
- `src/perception_ai/perception_ai/asalp_field.py` — costruzione del campo (identica a quella del replay offline).
- `src/perception_ai/perception_ai/asalp_perception_node.py` — nodo ROS (`mode: asalp | closed`).
- `src/perception_ai/config/` — `asalp_perception.yaml` (topic, frame, `robot_height`), `nav_classes.yaml` (peso, raggio, margine per classe), `coco_to_nav.yaml` (per il closed-set).
- `src/perception_ai/launch/asalp_perception.launch.py` — solo percezione.
- `src/husky_bringup/launch/asalp_nav2.launch.py` — tutto: `perception:=asalp | closed | none`.
- `src/perception_ai/tools/` — `check_vocab.py` (controllo del vocabolario sui frame del giro), `export_engine.py` (TensorRT), `record_trial.sh` (registrazione delle prove).

## Uso rapido
```bash
# sul robot, prima di tutto
docker stop app-onav-autonomy-1
cd ~/husky_asalp_ws && colcon build --symlink-install && source install/setup.bash
cd ~/asalp/models     # pesi .pt e mobileclip2_b.ts qui

# solo percezione
ros2 launch perception_ai asalp_perception.launch.py site_vocabulary:=$HOME/asalp/vocab/site_vocabulary_lab.yaml

# navigazione completa
ros2 launch husky_bringup asalp_nav2.launch.py perception:=asalp site_vocabulary:=$HOME/asalp/vocab/site_vocabulary_lab.yaml map:=<mappa.yaml>
ros2 launch husky_bringup asalp_nav2.launch.py perception:=closed model:=yolo26s-seg.pt map:=<mappa.yaml>
ros2 launch husky_bringup asalp_nav2.launch.py perception:=none map:=<mappa.yaml>
```
Monitoraggio: `ros2 topic hz /perception/semantic_grid`, `ros2 topic echo /perception/timing` (decode, detector, field, total, age in ms), `/perception/segmented_image` in rviz (transport hint `compressed`), `/a300_00062/evaluation` per i punteggi dei critici.

**Python:** il nodo usa il Python di sistema con il venv di `husky_nav2_ws` nel `PYTHONPATH` (riga del `.bashrc`). I pesi (`*.pt`, `*.engine`) non sono nel repo.

---

# Base: Husky Nav2 (dal workspace husky_nav2_ws)

This workspace provides a complete setup for SLAM, autonomous navigation, and **Semantic-Aware Local Planning (SALP)** for the **Clearpath Husky AMP A300** robot. It integrates a **Luxonis Oak-D Pro W PoE** camera with **YOLOv11** segmentation to recognize and intelligently avoid specific obstacles (like people) using a custom **Nav2 DWB Critic**.

## 🚀 Key Features

*   **Autonomous Navigation**: Full Nav2 stack integrated with AMCL and SLAM Toolbox.
*   **Real-time YOLOv11 Segmentation**: Processes RGB-D data to identify semantic classes.
*   **Semantic Grid Mapping**: Projects 2D masks into a 2D local costmap (`salp_msgs/SemanticGrid`).
*   **Custom Nav2 Plugin**: A C++ DWB Trajectory Critic that scores paths based on semantic risk.
*   **A300 Optimized**: Tailored for the Husky A300 (a300_00062) sensor and motor configuration.


This workspace provides a complete setup for SLAM (Simultaneous Localization and Mapping) and autonomous navigation for the Husky A300 robot using ROS 2.

## Table of Contents
1. [Prerequisites](#prerequisites)
2. [Laptop Setup (Terminal Environment)](#laptop-setup-terminal-environment)
3. [Robot Setup (SSH - Disable Autonomy)](#robot-setup-ssh---disable-autonomy)
4. [Bringup Launch Files](#bringup-launch-files)
5. [Advanced Launch (husky_nav2)](#advanced-launch-husky_nav2)
6. [Visualization](#visualization)
7. [Semantic Navigation Configuration](#semantic-navigation-configuration)

---

## Prerequisites

- **ROS 2 Jazzy** (Standard for Husky A300)
- **Husky A300 Robot** (Physical or Simulation)
- Necessary ROS 2 packages: `nav2_bringup`, `slam_toolbox`, `pointcloud_to_laserscan`.

---

## 🏗 System Architecture

```mermaid
graph TD
    A[Robot Sensors / Camera] -->|RGB/Depth| B[Perception AI Node]
    A -->|3D Lidar| F[Pointcloud to Scan]
    F -->|/scan| C[Nav2 Controller Server]
    B -->|SemanticGrid| C
    C -->|CustomCritic Plugin| E[Motor Commands /cmd_vel]
    
    subgraph "perception_ai"
        B
    end
    
    subgraph "nav2_custom_plugins"
        C
    end
```

---

## Laptop Setup (Terminal Environment)

To connect correctly to the robot from your laptop, run the following commands in every new terminal:

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DISCOVERY_SERVER=192.168.131.1:11811
export ROS_SUPER_CLIENT=TRUE
unset ROS_AUTOMATIC_DISCOVERY_RANGE
unset ROS_LOCALHOST_ONLY

# Refresh ROS 2 daemon
ros2 daemon stop
rm -rf ~/.ros
ros2 daemon start
```

## Robot Setup (SSH - Disable Autonomy)

> [!IMPORTANT]
> Before running your own navigation stack, you **must** stop the robot's default autonomy service. These commands must be executed **via SSH on the Husky robot**.

1. **SSH into the robot** (replace with robot's IP):
   ```bash
   ssh administrator@192.168.131.1
   ```

2. **Stop the autonomy container:**
   ```bash
   docker stop app-onav-autonomy-1
   ```

3. **Check active containers:**
   Verify that the container is stopped and check for active services:
   ```bash
   docker ps
   ```   

## 📦 Workspace Packages

| Package | Description |
| :--- | :--- |
| [**husky_bringup**](file:///c:/Users/Giovi/Desktop/husky_nav2_ws/src/husky_bringup) | Top-level launch files for SLAM, Navigation, and Semantic Nav. |
| [**husky_nav2**](file:///c:/Users/Giovi/Desktop/husky_nav2_ws/src/husky_nav2) | Core Nav2 configurations, parameter files, and saved maps. |
| [**perception_ai**](file:///c:/Users/Giovi/Desktop/husky_nav2_ws/src/perception_ai) | Python node for YOLOv11 inference and 3D-to-2D grid projection. |
| [**nav2_custom_plugins**](file:///c:/Users/Giovi/Desktop/husky_nav2_ws/src/nav2_custom_plugins) | C++ implementation of the `SemanticCritic` for the DWB controller. |
| [**salp_msgs**](file:///c:/Users/Giovi/Desktop/husky_nav2_ws/src/salp_msgs) | Custom message definitions (e.g., `SemanticGrid`). |

---

## 🛠 Prerequisites & Installation

### 1. Hardware
*   **Husky A300** mobile base.
*   **Luxonis Oak-D Pro W PoE** (already running on robot system).

### 2. Software
*   **ROS 2 Humble / Jazzy**
*   **Ultralytics YOLO**: `pip install ultralytics`
*   **depthai-ros** drivers.

### 3. Build the Workspace
```bash
cd ~/husky_nav2_ws
colcon build --symlink-install
source install/setup.bash
```

---

## Bringup Launch Files

The `husky_bringup` package contains streamlined launch files for common use cases. All launches automatically handle the 3D Lidar conversion to 2D Laserscan.

### 1. Mapping and Navigation (SLAM)
Use this if you don't have a map and want to build one while navigating.
    ```bash
ros2 launch husky_bringup slam_navigation.launch.py \
    slam_params_file:=/path/to/slam_config.yaml \
    nav2_params_file:=/path/to/nav2_config.yaml
    ```
- **What it does:** Starts `pointcloud_to_laserscan`, `slam_toolbox` (online sync), and `nav2`.
- **Use case:** Exploring a new environment and creating a `.yaml` map.

### 2. Navigation with Existing Map (Localization)
Use this if you already have a map saved.
```bash
ros2 launch husky_bringup nav2_localization.launch.py \
    map:=/path/to/your_map.yaml \
    nav2_params_file:=/path/to/nav2_config.yaml
```
- **What it does:** Starts `pointcloud_to_laserscan`, `map_server`, `amcl` (localization), and `nav2`.
- **Use case:** Autonomous navigation in a known, mapped environment. Auto-start is enabled by default.

### 3. Semantic Navigation (SALP)
Launch the full semantic-aware stack. This starts AMCL localization, YOLO perception, and Nav2 with the custom `SemanticCritic` plugin enabled:
```bash
ros2 launch husky_bringup semantic_nav2.launch.py \
    map:=/path/to/your_map.yaml
```
- **What it does:** Starts `pointcloud_to_laserscan`, `AMCL`, `segmentation_node`, and `nav2` using the `nav2_DWB_semantic.yaml` configuration.
- **Note:** This assumes the Oak-D camera is already launched by the robot bringup. Topics (`image_topic`, `pointcloud_topic`) can be overridden via launch arguments if necessary.

---

## Advanced Launch (husky_nav2)

The `husky_nav2` package provides the core logic and a flexible "all-in-one" launch file.

### All-in-One Navigation
You can switch between SLAM and Localization using a single argument:
```bash
# SLAM mode
ros2 launch husky_nav2 navigation.launch.py use_slam:=true

# Localization mode
ros2 launch husky_nav2 navigation.launch.py use_slam:=false map:=/path/to/map.yaml
```

### Individual Components
If you need to run components separately:
- `pointcloud_to_scan.launch.py`: Converts 3D Lidar to 2D `/scan`.
- `slam.launch.py`: Runs `slam_toolbox` in the robot namespace.
- `localization.launch.py`: Runs AMCL and Map Server.
- `nav2.launch.py`: Runs the Nav2 stack (Planner, Controller, Recoveries, etc.).

---

## Visualization

To visualize the robot, map, and navigation costmaps, run RViz2 on your local machine:
```bash
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix husky_nav2)/share/husky_nav2/rviz/nav2.rviz
```
*(Ensure your laptop environment is correctly set up as shown in Section 2.)*

---

## ⚙️ Semantic Navigation Configuration

### YOLO Class Costs
You can modify the "risk" level for different object classes in `perception_ai/segmentation_node.py` (scale 0-100):
*   **100.0 (Lethal)**: Treated as a solid wall.
*   **20.0 - 50.0 (Cautionary)**: The robot will prefer to avoid these areas but can pass if no other path exists.

### DWB Critic Tuning
The sensitivity to semantic obstacles is controlled by the `scale` parameter in `husky_nav2/config/nav2_DWB_semantic.yaml`:
```yaml
SemanticCritic:
  plugin: "nav2_custom_plugins/CustomCritic"
  scale: 5.0 # Increase for stricter avoidance
```

---

## 📊 Debugging Topics
When running `semantic_nav2`, you can monitor these topics in RViz:
*   `/perception/segmented_image`: RGB image with YOLO overlays.
*   `/perception/semantic_grid`: The grid projected into the costmap for the `SemanticCritic`.