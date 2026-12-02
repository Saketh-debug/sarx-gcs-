**PROJECT BACKGROUND**

We are building a drone swarm for the NIDAR RescueSwarm problem statement. The scenario is a flash flood over a 10-hectare area with up to 10 survivors. There is one ground control system, no external network, and minimal human intervention.

- One scout drone flies a path-mapped KML route over the whole field without stopping. It detects humans and geotags them.
- Two delivery drones then fly to the scout-tagged locations and drop kits. They center precisely on the survivor before dropping, so the scout's location estimate only needs to be approximate.
- The scout must never flag the same survivor twice, either within one path or across different paths.
- Scout camera: normal RGB, forward-looking, tilted 30° below the horizon, 120° FOV. Roll and pitch should be included in the geotag calculation.

**GOAL OF THIS TASK**

Implement and test the geotagging pipeline offline on random online video, since we have no real drone footage yet. For each frame we have the image plus the GPS position where it was taken. The pipeline should detect humans and estimate each person's approximate GPS location.

**PIPELINE TO IMPLEMENT**

1. **Input:** video frames plus a telemetry stream per frame (lat, lon, altitude above ground, heading, pitch, roll).
2. **Detection:** pretrained lightweight YOLO (nano or small), person class only, no training. Keep the detector behind a clean interface so it can be swapped for a fine-tuned model later.
3. **Pixel to ground location:**
   - Use the bottom-center of the bounding box (the feet), not the box center.
   - Convert the pixel to a viewing ray using the camera FOV and intrinsics.
   - Rotate the ray by the camera mount tilt (30° down) and the drone's heading, pitch and roll.
   - Intersect the ray with a flat ground plane at the drone's height above ground.
   - Get a metric offset east/north from the drone, then add it to the drone GPS to get the person's lat/lon.
   - Discard rays at or above the horizon, since they never hit the ground.
4. **Tracking:** track each person across frames (ByteTrack or similar). Fuse the per-frame location estimates for each track by averaging, which cuts noise a lot.
5. **Deduplication:** keep a global table of confirmed geotags. A new track is merged into an existing entry if it falls within a radius tuned to the expected localization error. It is inserted only if it is new.
6. **Output:** a list of unique survivor locations with confidence, plus a debug visualization (annotated video and a map plot).

**TESTING WITHOUT REAL TELEMETRY**

- **Prefer footage that comes with real telemetry:** DJI videos often ship with an SRT file containing GPS and altitude per frame.
- **Aerial datasets with people:** HERIDAL, SARD and VisDrone are search-and-rescue or drone datasets, and are more realistic than generic video.
- **Otherwise simulate telemetry:** generate a fake flight path (a lawnmower pattern like the KML path), with assumed altitude, heading, pitch and roll, and attach it to the frames.
- **Validate the geometry in layers:**
  - Math unit tests first: project a known ground point into a pixel, then back-project it, and confirm it recovers the original.
  - Then simulation (Gazebo, ArduPilot SITL or AirSim) with person models at known GPS positions. This is the only way to get true localization error.
  - Online footage mainly tests the detector and the plumbing.
  - Real field test later: a person standing at a surveyed GPS point.

**KNOWN PITFALLS TO HANDLE**

- **Small people:** from altitude, people are tiny and COCO-YOLO misses them at default resolution. Try a higher input size or tiled inference (SAHI), and consider VisDrone-pretrained weights. Lying or half-submerged people will likely need fine-tuning on SARD or HERIDAL.
- **Lens distortion:** a 120° FOV lens is heavily distorted, so calibrate it or model it.
- **Range error:** localization error grows quickly at shallow angles (far from the drone). Consider limiting the usable detection range or weighting by distance.
- **Sync and compass:** GPS, attitude and frame timestamps must be synchronized. Heading errors directly shift every location.
- **Terrain:** the flat-ground assumption is acceptable for now. Altitude must be above ground level, not above sea level.
- **Dedup radius:** it must be larger than the localization error, but small enough not to merge two close survivors. Tune it from measured error. Merge into a running average rather than first-detection-wins.
- **False positives:** require a minimum number of consecutive frames before confirming a track.

**METRICS TO REPORT**

- Detection precision and recall.
- Localization error in meters (needs ground truth).
- Duplicate rate (same person flagged twice).
- Missed-person count.
- Inference speed, since this must eventually run onboard (plan ONNX or TensorRT export later).

**DELIVERABLES**

- A modular codebase: telemetry loader, detector, geometry module, tracker, dedup table, visualizer.
- A short run script for a video plus telemetry file.
- A results summary with the metrics above and the main error sources observed.

**ASSUMPTIONS TO CONFIRM BEFORE STARTING**

- Camera FOV values (horizontal and vertical) and image resolution.
- Whether the footage is oblique or top-down. The geometry module must match the 30° forward tilt for our real setup.

---
