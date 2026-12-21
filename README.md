# AKSA – Arama Kurtarma Sabit Kanatlı Sistem

Autonomous fixed-wing search-and-rescue UAV, **simulation only** (BLM3010 project, Yıldız Technical University,
advisor Dr. Furkan Çakmak).

A PX4 fixed-wing plane flies a lawnmower search over a forest in Gazebo. A gimballed thermal + RGB camera
finds warm spots; a small YOLO classifier labels them `human`, `animal` or `other`; detections are
geolocated, tracked and sent to an operator ground station. The operator can order the plane to follow
(circle) a target, continue the search, return home or search a new area.

```
Gazebo Harmonic ──cameras──> gz_camera_bridge ──> perception_node ──/aksa/detections──> ground_station (PyQt5)
      │                                              ▲                                     │ commands / acks
   PX4 SITL <──uXRCE-DDS──> mission_manager <────────┘ (tracks)   <────────────────────────┘
 (rc_cessna)                 (search, follow, return, new area; gimbal look-at)
```

## Packages (`ros2_ws/src`)
| package | what it does |
|---|---|
| `aksa_bringup` | worlds and their generators, people/animal models, launch file, camera bridge, gimbal controller, entity mover, PX4 patches |
| `aksa_core` | `mission_manager` (state machine, polygon lawnmower planner, FOLLOW orbit), `mission_command` CLI |
| `aksa_perception` | `perception_node`: thermal candidates, ONNX classifier, georeferencing on the terrain, tracker; training and evaluation tools |
| `aksa_interfaces` | messages: `Detection`, `MissionCommand`, `CommandAck`, `MissionStatus` |
| `aksa_ground_station` | operator window: map, detections, camera views, commands with acknowledgements |

## Requirements
- Linux host with Docker and, for usable speed, an NVIDIA GPU with the NVIDIA Container Toolkit.
- About 15 GB of disk for the image. At least 8 GB RAM (the full simulation uses ~6 GB; run headless on small machines).

## Build
```bash
git clone https://github.com/UnOSdev/AKSA aksa && cd aksa
docker build -f docker/Dockerfile -t aksa .          # about 1 hour the first time
```
The image pins every version the results were measured with: PX4 `0a441d9443` (+ 3 local patches in
`ros2_ws/src/aksa_bringup/patches/`), px4_msgs `6bcc947`, Micro XRCE-DDS Agent v3.0.1, ROS 2 Humble,
Gazebo Harmonic, NumPy 1.26 (must stay below 2), onnxruntime 1.23.2.

## Run
```bash
bash docker/run.sh ros2 launch aksa_bringup simulation.launch.py                      # everything with windows
bash docker/run.sh ros2 launch aksa_bringup simulation.launch.py headless:=true ground_station:=true   # lighter
```
The plane takes off by itself, flies the search and reports detections in the ground station window.
QGroundControl is not needed (a stand-in heartbeat lets PX4 arm; QGC on the host can still connect on UDP 14550).

| launch argument | default | meaning |
|---|---|---|
| `world` | `aksa_forest` | `aksa_forest`, `aksa_forest_unseen` (people never seen in training), `aksa_forest_mixed` (prone survivor, 10 animals), `aksa_forest_hills`, `aksa_campus` |
| `headless` | `false` | no Gazebo window (recommended on a 2 GB GPU) |
| `rviz` | `true` | RViz with path, markers and camera views |
| `ground_station` | `auto` | operator window: on unless headless; `true`/`false` force it |
| `perception` | `true` | detection pipeline |
| `area` | empty | search polygon `x,y;x,y;...` (NED metres from spawn); empty = 300 x 300 m rectangle; can also be drawn in the ground station or RViz |
| `gimbal` | `nadir` | `nadir` (stabilised) or `fixed` |
| `site` | `campus_lawn` | real place of the spawn point for the map background (`aksa_ground_station/sites.json`), `none` = PX4 default |
| `gcs_heartbeat` | `true` | stand-in ground-station heartbeat for PX4 |
| `gui_args` | empty | extra options for the Gazebo window, e.g. `--render-engine-gui ogre` (saves ~0.4 GB GPU memory) |

Commands without the window: `ros2 run aksa_core mission_command continue|return|follow ID|area now|queue|reset "x,y;..."`.

## Results (simulation)
Measured with this code (summaries and score logs in `test_results/`; `21_final_scenarios`, `20_command_benchmark`, `22_takeoff_fix` are the final runs):
- three scenarios, 600 s each: all 16 people and 26 animals found, 200 tracks, **0 false**, all labels correct; position error median 1.36–1.52 m;
- area coverage 100 % by the end of the first pass;
- ground-station commands: 42 of 42 successful, acknowledgement median 0.8 ms (software latency, one machine);
- classifier: 98.5 % on held-out test crops.
Limits: simulation only; the classifier was trained on images from the same simulator, so real-world performance is untested.

## Training the classifier
The model in `aksa_perception/models/` was trained on Colab with `aksa_perception/training/train_classifier.py`
(Ultralytics YOLO classification, exported to ONNX) on a dataset made by `aksa_perception/tools/generate_dataset.py`.
Training is not part of the image.

## Licence and credits
AKSA's own code: **GNU AGPL-3.0** (`LICENSE`); the training script uses Ultralytics (AGPL-3.0).
Third-party material keeps its own licence:
- PX4-Autopilot and px4_msgs: BSD-3-Clause (fetched at build time; our patches modify PX4 files).
- People and animal models from Gazebo Fuel: CC0 / CC-BY 4.0, see `ros2_ws/src/aksa_bringup/models/ATTRIBUTION.md`.
- Campus world data: © OpenStreetMap contributors, ODbL.
- Map tiles: © OpenStreetMap contributors, SRTM | style © OpenTopoMap, CC-BY-SA (`aksa_ground_station/map_tiles/ATTRIBUTION.md`).
