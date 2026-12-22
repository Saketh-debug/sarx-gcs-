# SARX — NIDAR RescueSwarm

Scout drone that flies a KML route, detects and geotags survivors, and is controlled from a Windows ground station over a DroneBridge ESP32 link.

## Layout

| Folder | Contents |
| --- | --- |
| `ground_station/` | Windows launcher UI and web/CLI launcher |
| `pi_scripts/` | Pi command bridge, mission scripts, KML routes, systemd and mavlink-router configs |
| `pi_scripts/bench/` | Small hardware checks: telemetry, motors, servos, takeoff |
| `pi_scripts/autonomy/` | Older autonomy daemon |
| `geotag_vid_detection/` | Detection and geotagging pipeline: runner, `src/`, models, config, tools, tests |
| `common/` | MAVLink TUNNEL protocol shared by the Pi and the ground station |
| `docs/` | [Project background](docs/project_background.md), [Pi deployment](docs/pi_deployment_guide.md), [remote launcher](docs/remote_launcher_architecture.md) |

The `bench/` scripts command real hardware. Remove propellers before running motor or servo checks.
