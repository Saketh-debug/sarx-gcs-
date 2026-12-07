# Drone Project File Structure Audit & Decluttering Report

This report catalogs all **65 files** in the project, details their exact function, classifies them into functional tiers, and highlights the **dead-weight / redundant files** proposed for cleanup.

---

## 1. Executive Summary & Architecture Tiers

The project currently contains files from three distinct phases of development:

1. **Initial Hardware Scripts**: Direct Pixhawk motor and telemetry tests written in October.
2. **Offline Simulation & Geometry Math**: KML lawnmower simulator, camera angle visualizer, and synthetic math unit tests.
3. **Pi-Ready Embedded Pipeline**: The current real-time, threaded, ONNX-optimized detection and geotagging system.

```mermaid
flowchart TD
    subgraph Tier1 ["Tier 1: Pi Embedded Production (Upload to Drone)"]
        P1["pi_scout_runner.py"]
        P2["config/scout_config.yaml"]
        P3["src/ (camera, detection, geometry, geotagging, telemetry, tracking)"]
        P4["models/yolo11n_480.onnx (or 640)"]
        P5["setup_pi.sh & requirements_pi.txt"]
    end

    subgraph Tier2 ["Tier 2: Desktop Offline & Simulation Tools"]
        S1["run_simulation.py (KML lawnmower survey simulator)"]
        S2["run_video_pipeline.py (PyTorch desktop video runner)"]
        S3["tools/desktop_simulator.py (Pygame interactive 2D/3D visualizer)"]
        S4["tools/analyze_camera_angles.py (Matplotlib tilt angle tradeoffs)"]
        S5["tests/ (test_geometry_math.py, test_dedup.py)"]
    end

    subgraph Tier3 ["Tier 3: Pixhawk Direct Scripts (Bench Testing)"]
        H1["check_telem.py (Quick UART attitude check)"]
        H2["auto_takeoff.py (Guided mode takeoff & land)"]
        H3["test_motors.py (Motor arming check)"]
    end

    subgraph Tier4 ["Tier 4: Dead Weight & Redundant Files (To Remove)"]
        D1["yolo11n.pt in root (Duplicate of models/yolo11n.pt)"]
        D2["data/drone_aerial_sample.mp4 (0 detections, poor quality)"]
        D3["data/people_sample.mp4 (5s clip, superseded by real videos)"]
        D4["output/*.jpg & legacy *.mp4 (Temporary frame captures & old test runs)"]
    end
```

---

## 2. Complete File-by-File Catalog

### A. Root Directory Files

| File | Size | Role / Function | Status |
| --- | --- | --- | --- |
| `pi_scout_runner.py` | 22 KB | **Main companion computer runner** for Raspberry Pi. Threaded camera, MAVLink reader, ONNX detector, raycast engine, and dedup exporter. | **KEEP (Production Core)** |
| `PI_DEPLOYMENT_GUIDE.md` | 4.3 KB | Complete deployment, wiring, parameter setup, and operating guide for Raspberry Pi + Cube Orange. | **KEEP (Docs)** |
| `setup_pi.sh` | 1.7 KB | Bash setup script for Raspberry Pi OS to install dependencies and configure UART. | **KEEP (Production)** |
| `requirements_pi.txt` | 256 B | Lightweight Pi requirements (`onnxruntime`, `opencv-headless`, `pymavlink`, `pyserial`, `pyyaml`, `numpy`). | **KEEP (Production)** |
| `nidar_scout.service` | 414 B | Linux systemd service to auto-start the scout runner on drone boot. | **KEEP (Production)** |
| `Project_Background.md` | 5.4 KB | Official problem statement (NIDAR RescueSwarm, 10-hectare flood, scout + delivery drones). | **KEEP (Specs)** |
| `check_telem.py` | 1.1 KB | Basic test script to verify Pixhawk UART connection and stream ATTITUDE. | **KEEP (Utility)** |
| `auto_takeoff.py` | 2.6 KB | MAVLink test script for GUIDED mode takeoff, hover 10s, and land. | **KEEP (Utility)** |
| `test_motors.py` | 1.3 KB | MAVLink script to verify motor arming. | **KEEP (Utility)** |
| `run_simulation.py` | 11.3 KB | Offline simulation runner generating synthetic drone flights and survivors across a flood zone. | **KEEP (Desktop Sim)** |
| `run_video_pipeline.py` | 9.0 KB | Desktop-only video pipeline runner using heavy PyTorch YOLO11. | **KEEP (Desktop PC)** |
| `yolo11n.pt` *(in root)* | 5.6 MB | Duplicate PyTorch weight file. | ⚠️ **DEAD WEIGHT** *(Already in `models/`)* |

---

### B. `config/` Directory

| File | Size | Role / Function | Status |
|---|---|---|---|
| `scout_config.yaml` | 3.5 KB | **Single source of truth** for all flight, camera, connection, detection, and geotagging parameters. | **KEEP (Production Core)** |

---

### C. `models/` Directory

| File | Size | Role / Function | Status |
| --- | --- | --- | --- |
| `yolo11n_480.onnx` | 10.7 MB | **Optimized Pi model ($480 \times 480$)**: Fastest inference, lower CPU load, protects Pi from overheating. | **KEEP (Production Pi)** |
| `yolo11n_640.onnx` | 10.7 MB | **Standard Pi model ($640 \times 640$)**: Higher resolution for detecting distant/smaller survivors at higher altitudes. | **KEEP (Production Pi)** |
| `yolo11n.pt` | 5.6 MB | Master PyTorch weights used if fine-tuning or running on GPU workstations. | **KEEP (Archival)** |

---

### D. `src/` Code Modules (The Core Library)

| Subfolder | File | Role / Function | Status |
| --- | --- | --- | --- |
| `src/camera/` | `threaded_capture.py` | Decoupled background thread that flushes V4L2/USB buffers to guarantee **zero camera lag**. | **KEEP (Production Core)** |
| | `__init__.py` | Module exports. | **KEEP** |
| `src/core/` | `types.py` | Dataclasses: `Telemetry`, `BoundingBox`, `Detection`, `Geotag`, `SurvivorTarget`. | **KEEP (Production Core)** |
| | `__init__.py` | Module exports. | **KEEP** |
| `src/detection/` | `onnx_detector.py` | Pure ONNX Runtime person detector with SIMD thread tuning and class-0 pre-filtering. | **KEEP (Production Core)** |
| | `yolo_detector.py` | Ultralytics PyTorch wrapper (used by desktop scripts). | **KEEP (Desktop)** |
| | `base.py` | Abstract BaseDetector interface. | **KEEP** |
| | `__init__.py` | Module exports. | **KEEP** |
| `src/geometry/` | `camera.py` | Pinhole camera intrinsics and projection matrix. | **KEEP (Production Core)** |
| | `raycast.py` | 3D Ray-to-ground plane intersection, coordinate conversions, and WGS84 GPS calculations. | **KEEP (Production Core)** |
| | `transform.py` | Euler 3D rotation matrices (roll, pitch, yaw) in NED/FRD frames. | **KEEP (Production Core)** |
| | `__init__.py` | Module exports. | **KEEP** |
| `src/geotagging/` | `dedup_table.py` | Global deduplication registry, spatial clustering (12m radius), and centroid EMA averaging. | **KEEP (Production Core)** |
| | `__init__.py` | Module exports. | **KEEP** |
| `src/telemetry/` | `mavlink_reader.py` | Background thread reading MAVLink from Cube Orange/Pixhawk at 20 Hz into thread-safe cache. | **KEEP (Production Core)** |
| | `srt_parser.py` | DJI video SRT subtitle telemetry parser (for DJI drone test videos). | **KEEP (Offline Test)** |
| | `synthetic.py` | Synthetic flight telemetry generator (for bench testing without drone). | **KEEP (Offline Test)** |
| | `base.py` | Abstract BaseTelemetryReader interface. | **KEEP** |
| | `__init__.py` | Module exports. | **KEEP** |
| `src/tracking/` | `tracker.py` | Multi-object IoU tracker that smooths foot coordinates over consecutive frames. | **KEEP (Production Core)** |

---

### E. `tools/` and `tests/` Directory

| File | Size | Role / Function | Status |
| --- | --- | --- | --- |
| `tools/desktop_simulator.py` | 25.8 KB | Interactive visual simulator rendering drone flight path, camera frustum, and survivor detections. | **KEEP (Simulator)** |
| `tools/analyze_camera_angles.py` | 9.7 KB | Generates math curves comparing camera tilt angles (-15° to -60°) vs ground coverage and range error. | **KEEP (Analysis)** |
| `tests/test_geometry_math.py` | 6.6 KB | Unit tests for camera projection, rotation matrices, and raycasting math. | **KEEP (Tests)** |
| `tests/test_dedup.py` | 4.6 KB | Unit tests for spatial clustering and deduplication logic. | **KEEP (Tests)** |

---

### F. `data/` Directory (Test Datasets)

| File | Size | Role / Function | Status |
| --- | --- | --- | --- |
| `test_people.mp4` | 22.8 MB | **High-value test video**: 604 frames, 7 people walking, clear perspective. | **KEEP (Test Dataset)** |
| `people_outdoor_walking.mp4` | 5.5 MB | **High-value test video**: 596 frames, outdoor pedestrians walking. | **KEEP (Test Dataset)** |
| `worker_zone.mp4` | 12.6 MB | Outdoor industrial work zone footage with workers. | **KEEP (Test Dataset)** |
| `person_bicycle_car.mp4` | 6.0 MB | Mixed traffic/pedestrian clip. | **KEEP / OPTIONAL** |
| `dji_mavic_2.srt` | 61 KB | Real flight telemetry log (DJI format). | **KEEP (Telemetry Test)** |
| `dji_matrice_300.srt` | 38 KB | Real flight telemetry log. | **KEEP (Telemetry Test)** |
| `dji_p4_rtk.srt` | 14 KB | RTK-accurate drone telemetry log. | **KEEP (Telemetry Test)** |
| `dji_mavic3.srt` | 3.6 MB | Massive SRT log (thousands of entries). | **OPTIONAL** |
| `drone_aerial_sample.mp4` | 1.7 MB | 5-second sample clip that had **0 person detections**. | ⚠️ **DEAD WEIGHT (Recommend Delete)** |
| `people_sample.mp4` | 358 KB | 5-second sample clip with only 2 detections. | ⚠️ **DEAD WEIGHT (Recommend Delete)** |

---

### G. `output/` Directory (Generated Artifacts)

| File | Size | Role / Function | Status |
| --- | --- | --- | --- |
| `survivors_live.json` | 708 B | Current confirmed survivor targets in JSON format. | **KEEP (Active Result)** |
| `survivors_live.csv` | 202 B | Current confirmed survivor targets in CSV format. | **KEEP (Active Result)** |
| `pi_test_run.mp4` | 26.9 MB | Verification video generated by `pi_scout_runner.py` on `test_people.mp4`. | **KEEP (Verification)** |
| `pi_test_outdoor.mp4` | 4.4 MB | Verification video generated on `people_outdoor_walking.mp4`. | **KEEP (Verification)** |
| `annotated_test_people.mp4` | 43.6 MB | Video generated by earlier PyTorch script run. | ⚠️ **REDUNDANT (Can Delete)** |
| `annotated_people.mp4` | 5.9 MB | Video of old 5s sample. | ⚠️ **DEAD WEIGHT (Can Delete)** |
| `annotated_video.mp4` | 5.9 MB | Exact duplicate of `annotated_people.mp4`. | ⚠️ **DEAD WEIGHT (Can Delete)** |
| `annotated_frame_sample.jpg` | 154 KB | Old intermediate screenshot. | ⚠️ **DEAD WEIGHT (Can Delete)** |
| `drone_aerial_sample.mp4_preview.jpg` | 409 KB | Intermediate debug frame. | ⚠️ **DEAD WEIGHT (Can Delete)** |
| `people_sample.mp4_preview.jpg` | 143 KB | Intermediate debug frame. | ⚠️ **DEAD WEIGHT (Can Delete)** |
| `test_people_frame0.jpg` | 260 KB | Intermediate debug frame. | ⚠️ **DEAD WEIGHT (Can Delete)** |
| `survivors_from_video.geojson` | 11 KB | Old GeoJSON export from PyTorch runner. | ⚠️ **REDUNDANT (Can Delete)** |
| `survivors_detected.geojson` | 3.1 KB | Old GeoJSON from simulation. | ⚠️ **REDUNDANT (Can Delete)** |
| `camera_angle_tradeoffs.png` | 446 KB | Plot generated by `analyze_camera_angles.py`. | **KEEP (Analysis plot)** |
| `survey_simulation_map.png` | 190 KB | Plot generated by `run_simulation.py`. | **KEEP (Sim plot)** |

---

## 3. Summary of Proposed Removals

If we clean up the dead weight and redundant files identified above:

- **Files to Remove**: 12 files
- **Storage Freed**: ~65 MB
- **Result**: Clean, uncluttered repository where every file has a single, unambiguous purpose.
