# Geotagging audit: what changed, why, and how far it is proven

Status as of 23 December 2026. Nothing here has run on the Pi or with a Pixhawk. All results come from the unit tests and from replaying three recorded flights on a laptop. Nothing is committed to git yet.

## 1. Summary

| Question | Answer |
|---|---|
| Biggest geotagging fix | Camera angle: the config said -90° (straight down); the recorded flights used -60° |
| Biggest detection fix | `yolo26s` at 640 instead of `yolo26n` at 640 |
| Proven | The code behaves as designed in tests and replay; detection rates on three flights |
| Not proven | True position accuracy in metres. No surveyed point has been compared yet |
| Must settle before flying | Image orientation (test 1) and Pi frame rate with `yolo26s` (test 3) |

## 2. What changed

| # | Change | Before | Effect on geotagging | How it was checked | Still unproven |
|---|---|---|---|---|---|
| 1 | Camera requests the 1920×1080 sensor mode | The mode was left to the camera library | The calibration only applies in this mode | Unit tests with a fake camera | On the real camera |
| 2 | Loads `camera_calibration_new.yaml`, rescaled and flip-adjusted | Field of view typed as 94.4°, lens distortion ignored | Correct ray for each pixel | Unit test: flipped frames give mirrored rays | Against measured markers (test 4) |
| 3 | No tags from default GPS, height or attitude | Tags could be computed from made-up values | No false positions indoors or during GPS loss | Code path and log test | Bench run (test 3) |
| 4 | `anchor_mode: auto` (feet at -60°, box centre only near straight down) | Feet | Avoids about 0.5 to 1 m of overshoot that `center` causes at 20 m | Geometry and replay | Against a surveyed point |
| 5 | Every detection logged to `detections.jsonl` | Only confirmed survivors saved | Errors can be traced after a flight | Unit test and replay | |
| 6 | Frame-to-frame matching in ground metres | Box overlap in pixels | Small or fast-moving people keep one identity | Unit tests | In fast real flight |
| 7 | Tag uses the current frame's pixel | A smoothed older pixel was combined with the current drone pose | Removes a lag error while moving | Code review | Size of the gain was not measured |
| 8 | `mount_pitch_deg` -60 (config and launcher default) | -90 | Large: see section 3 | Your statement, fit and replay | Exact value, mount roll and yaw |
| 9 | Velocity (north, east, down) added to telemetry | Speed only | Needed to measure timing later | Code review | |
| 10 | Frames are timed from the camera sensor (mid-exposure) and telemetry is interpolated to that time | Arrival time and nearest sample | Less error while moving or turning | Unit tests | On the Pi; remaining delay (test 8) |
| 11 | Each tag gets an estimated error; survivor positions are weighted by it | Weighted by viewing angle only | Better tags count for more; the output says how far to trust a position | Unit tests and replay | The assumed error sizes |

Also: one unit test that hung forever was fixed, and two out-of-date assertions were updated. All 47 tests pass.

**New tools:** `compare_models.py`, `replay_flight.py`, `ground_test.py`, `tag_report.py` and `fit_mount_angle.py`, all in `tools/`.

## 3. Evidence

### Camera angle

| Flight | Check | Result |
|---|---|---|
| 18 Dec | Scatter on one standing person, -90° → -60° (`yolo26n`) | 2.6 m → 1.0 m median |
| 18 Dec | Free fit of angle and field of view | -48° to -61° depending on the segment |
| 14 Dec | Scatter at -30 / -50 / -60 / -90° | 3.18 / 0.47 / 0.62 / 0.71 m |

You told me the angle was 60°. The footage agrees roughly but cannot pin it down to better than about 10°. **Scatter is consistency between frames, not error.** A wrong but steady value can still scatter very little.

### Detection, NCNN format, confidence 0.25

| Model and input | 17 + 18 Dec found | 14 Dec found (hazy) | Time per frame, laptop CPU |
|---|---|---|---|
| `yolo26n` 640 (old) | 57% | 77% | 50 ms |
| `yolo26n` 960 | 77% | 91% | 124 ms |
| `yolo26n` 1280 | 83% | 91% | 222 ms |
| **`yolo26s` 640** | **81%** | **98%** | 113 ms |

By height on 18 December:

| Height | `yolo26n` 640 | `yolo26n` 960 | `yolo26s` 640 |
|---|---|---|---|
| 3–15 m | 98–100% | 100% | 100% |
| 15–25 m | 30% | 62% | 68% |

False boxes were at most 0.03 per frame for all four models.

Five models (`yolo26n`, `yolo11n`, `yolo11s`, `yolo26s`, `yolo26m`) were also run at three sizes in PyTorch. `yolo26x` served only as the reference for the answer key.

**How the answer key was made:** boxes from `yolo26x`, plus my visual check of doubtful ones. It is not an independent survey, and a person every model missed could be absent from it. The flights show a few people, mostly standing, in daylight. They say little about people lying down or partly hidden.

### Duplicate entries (replay, `yolo26s` 640)

| Flight | `--dedup 2 --min-det 2` | `--dedup 4 --min-det 3` | People or places seen |
|---|---|---|---|
| 18 Dec | 15 | 8 | about 7 |
| 14 Dec | 5 | 5 | 3 |

On 14 December two people appear a second time, 15–27 m away, after the drone turned from a heading of about 290° to 154°. The video cannot show whether they walked or the positions are wrong. Test 5 should settle it. The cost of `--dedup 4`: two people closer than 4 m become one entry.

## 4. Grazing angle

**It is already calculated during flight, for every detection.** `src/geometry/raycast.py` does this:

1. Turn the pixel into a ray, using the calibration.
2. Rotate it by the fixed mount angles and by the Pixhawk's live roll, pitch and yaw.
3. `grazing angle = asin(downward part of the unit ray)`.
4. `ground distance = height / tan(grazing angle)`.

The values are saved in the survivor JSON as `grazing_angle_deg` and `ground_range_m`. So it changes with drone attitude and with where the person is in the image.

What is **fixed** is the rejection limit: `min_grazing_angle_by_tilt` gives 30° for a -60° camera. **Watch out:** if you set a tilt more than 2° from -90, -60 or -30 (say -50), the limit falls back to 45° and the far part of the image is silently rejected.

**Each tag now carries an estimated error** (`src/geotagging/uncertainty.py`). The angle tells you how sensitive a tag is. At 20 m height:

| Error source | Near image centre (60°) | Far edge (41°) |
|---|---|---|
| 1° of pitch, tilt or roll (forward-back case) | 0.47 m | 0.81 m |
| 1 m of height | 0.58 m | 1.15 m |
| 5° of compass heading | 1.0 m | 2.0 m |
| 0.1 s unmatched delay at 5 m/s | 0.5 m | 0.5 m |

These are calculated from geometry, not measured. They are combined with GPS error into `estimated_error_m` (CSV, JSON and `detections.jsonl`), which also weights the average. It is a one-sigma figure: expect some tags to be further off. It does not shrink with more sightings, because compass, mount and height errors do not average out. The assumed sizes are in the `uncertainty` section of the config; replace them with what your tests measure. The fixed rejection limit still applies.

The camera's mount angle itself cannot come from the Pixhawk, because the camera is fixed to the frame. Measure it once per mounting (tests 4 and 9).

## 5. Test instructions

Pi commands run from `geotag_vid_detection/`. Laptop commands run in PowerShell from the same folder.

### Before the first test

1. Copy the updated code and `models/yolo26s_640_ncnn_model` to the Pi.
2. On the Pi, check the software: `python3 -c "import ncnn, cv2, pymavlink, yaml; print('ok')"`
3. In the ground launcher, set `--model models/yolo26s_640_ncnn_model`, and tick `--dedup` = 4 and `--min-det` = 3.

`check_telem.py` is not used below: it assumes a fixed port and baud rate, and prints radians.

### Test 1: image orientation

```
python3 pi_scout_runner.py --model models/yolo26s_640_ncnn_model
```

Hold a sheet with FRONT at the far end and RIGHT on the drone's right. Stop with Ctrl+C and open `output/<run>/<run>_raw.mp4`.

- **Pass:** text reads normally, FRONT is at the top, RIGHT is on the right.
- **Mirrored or upside down:** send me the frame. The code can only flip top-to-bottom today; a camera mounted upside down also needs a left-right flip, which I would add.

### Test 3: bench run (props off)

```
python3 pi_scout_runner.py --port auto --model models/yolo26s_640_ncnn_model
```

- The status line shows `TAGGING OFF` indoors.
- Nose up makes pitch positive; right side down makes roll positive.
- **Note the FPS.** 3 or more is good. Below 2, fly lower or slower, or use `yolo26n` 960.
- No tags are written.

### Test 4: ground projection (balcony or stand, 3 m or higher)

```
python3 tools/ground_test.py --height 3.2
python3 tools/ground_test.py --height 3.2 --pixhawk auto --markers 1.0,0 2.0,0 3.0,0 2.0,-1.0 2.0,1.0
```

The first command shows where markers will be visible. Each marker is `forward,right` in metres from the point below the lens. SPACE freezes the picture, click markers in order, U undoes, ENTER finishes.

- **Pass:** every error under 3% of height (10 cm at 3.2 m). Measure to within a couple of centimetres.

### Test 5: compass and heading

One person stands completely still. Fly past on three or four headings, **hovering** briefly on each.

```
python3 tools/tag_report.py output/<run>
```

- **Pass:** the centres for different headings agree within about 2 m.
- If they differ and rotate with heading: compass, mount angles or timing.

### Test 6: GPS scatter

Drone outdoors, not moving, for 5 minutes with the runner on.

```
python3 tools/tag_report.py output/<run> --still
```

This is roughly the best tag accuracy you can expect. It shows wander, not offset from the true position.

### Test 7: height

Start the runner on the ground, hover at two or three known heights (tape or pole), and land.

```
grep -o '"altitude_agl_m": [0-9.]*' output/<run>/altitude.jsonl | awk 'NR%30==0'
```

- **Pass:** within about 0.5 m of the known height, and back near 0 after landing. Otherwise consider a rangefinder.

### Test 8: camera-to-telemetry delay

Over one still person:

1. Hover facing them from two opposite headings. This gives the offset from mount and compass errors alone.
2. Fly over them in both directions at 5 m/s.

```
python3 tools/tag_report.py output/<run>
```

The **extra** separation in step 2, divided by 10 m/s (twice the speed), is the delay in seconds. Keep the two steps in separate runs. Put the result in `camera.time_offset_s`: positive if tags land **ahead of** the person in the direction of flight, negative if behind.

### Test 9: calibration flight (mount angle)

One still person. Climb from 5 m to 20 m above the same spot and come down again, keeping the heading fixed. Copy the run folder into `output/` on the laptop. Find in the raw video the frame ranges where only that person is visible.

```
C:\NIDAR\eval-venv\Scripts\python.exe tools/compare_models.py --models C:/NIDAR/eval-venv/weights/yolo26m.pt --sizes 1280 --videos "output/<run>/*_raw.mp4" --out output/model_compare_<run>
C:\NIDAR\eval-venv\Scripts\python.exe tools/fit_mount_angle.py --detections output/model_compare_<run>/yolo26m_1280.json --flight <run> --frames 200-300 450-550 --hfov 62.7
```

Limits of this tool: it assumes mount roll and yaw are zero and ignores lens distortion.

### Test 10: validation flight (true accuracy)

Survey one spot (average a good GPS there for several minutes, or mark it on imagery you trust). A person stands on it. Fly your normal mission.

```
python3 tools/tag_report.py output/<run> --truth 17.5194000,78.3666000
```

This is the first number that means real accuracy. Repeat for two or three spots and heights.

### Test 11: detection and duplicates

People standing, sitting, lying and partly under trees, at counted and measured spots, some closer than 4 m apart. Then on the laptop:

```
C:\NIDAR\eval-venv\Scripts\python.exe tools/compare_models.py --models C:/NIDAR/eval-venv/weights/yolo26s.pt --sizes 640 --videos "output/<run>/*_raw.mp4" --out output/model_compare_<run>
C:\NIDAR\eval-venv\Scripts\python.exe tools/replay_flight.py --flight <run> --detections output/model_compare_<run>/yolo26s_640.json --dedup 4 --min-det 3
```

Compare the entries with your count. A recall figure also needs an answer key for the new video, which I built by hand so far.

### Unit tests (laptop, after any code change)

```
$env:PYTHONPATH="."; C:\NIDAR\eval-venv\Scripts\python.exe -m unittest discover -s tests
```

## 6. Suggestions, in the order I would do them

1. **Run tests 1, 3, 4 and 5.** They can expose errors far larger than any algorithm change will recover.
2. **Confirm before delivery.** Have the mission script return to each candidate, lower and slower, and replace the first estimate with that one.
3. **Multi-view solve after the flight.** Fit each survivor's position to all their rays from different drone positions. This reduces dependence on height.
4. **Height source.** Height is relative to the take-off point, so uneven ground shifts tags. A downward rangefinder (`DISTANCE_SENSOR`) or ArduPilot terrain data (`TERRAIN_REPORT`) would help. Neither is read today.
5. **Detection of small people.** Try running two overlapping crops of the frame at 640, if the Pi has time to spare.
6. **Train on your own data** once test 11 footage exists. Public aerial datasets can supplement it.
7. **Better GPS (RTK)** only if test 6 shows GPS is the largest error left.

## 7. Known gaps

- `invert_vertical` only flips top-to-bottom (test 1).
- Mount roll and yaw are assumed to be 0.
- Frame time comes from the sensor only with Picamera2; the fallback camera path still uses arrival time. Rolling shutter is ignored.
- MAVLink samples are timed when they reach the Pi.
- Flat ground is assumed.
- `run_video_pipeline.py`, `run_simulation.py` and the desktop simulator were not updated.
- The calibration's image centre remains uncertain (about 1 m on the ground at 20 m, your estimate).
- The new model folders are not in git; copy or commit them.
