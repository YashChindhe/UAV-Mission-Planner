# System Architecture — Tactical UAV Mission Planner

## 1. Dual-Stack Execution Model
The system separates **real-time flight-critical autonomy** (C++20) from **ROS 2 hardware/SITL bridging, offline verification, and advisory LLM parsing** (Python):

- **Primary Live Flight Loop (`onboard_cpp/`, C++20 on `:8000`):**
  - `AgentOrchestrator::step` executes `Planner → Perception → SafetyVerifier → MissionStateMachine → Executor` deterministically with **zero blocking I/O** (no synchronous `popen`/HTTP/LLM calls inside the control step).
  - `uav_onboard` (`main.cpp`) exposes HTTP/SSE endpoints (`/api/health`, `/api/stream`, `/api/missions/parse_intent`, `/api/missions/start`, `/api/faults/inject`) consumed by the React GCS.
  - `run_all.ps1` automatically rebuilds `/onboard_cpp/build` via `cmake` inside `uav_px4_ros2` and restarts `uav_onboard` on every launch.

- **ROS 2 Humble ↔ PX4 SITL Bridge (`ros2_ws/src/uav_bridge/`):**
  - `perception_node.py`: Subscribes to `/camera/depth/image_raw` (`sensor_msgs/Image`, `32FC1`/`16UC1`) and `/scan` (`sensor_msgs/LaserScan`) plus `/uav/fault_inject` (`Float32`), publishing live obstacle distance, confidence, and `frame_drop_active` on `/uav/perception` at 10 Hz.
  - `world_state_bridge.py`: Thread-safe (`threading.Lock`) bridge subscribing to PX4 `/fmu/out/vehicle_local_position` (`xy_valid`/`z_valid` → `ekf_healthy`), `/fmu/out/vehicle_global_position` (`lat_lon_valid` + 15 m EKF-vs-GPS divergence → `gnss_spoof_detected`), `/fmu/out/battery_status`, `/fmu/out/vehicle_status`, and `/fmu/out/vehicle_command_ack`. Enforces `BRIDGE_WS_TOKEN` Bearer auth on `ws://0.0.0.0:8765` and supports SROS2 (`ROS_SECURITY_ENABLE`, `ROS_SECURITY_STRATEGY`, `ROS_SECURITY_KEYSTORE`) in `docker-compose.yml`.

- **Python Reference, Geodesy, Terrain & Audit (`agents/`, `backend/`):**
  - `agents/pathfinder.py`: 3D `(N, E, D)` A\* with polygon-edge clearance, diagonal segment-NFZ checks, 3D obstacle sphere avoidance (`obstacles_ned`), Theta\*-style `_smooth_path_3d`, and fail-closed `[]` return on unsolvable routes.
  - `agents/terrain.py`: `TerrainMap` bilinear DTED/SRTM elevation lookup in local NED.
  - `agents/geodesy.py`: `wgs84_to_ned` tangent-plane geodetic converter.
  - `agents/safety_verifier.py`: Segment-level NFZ checks, EKF/GNSS-spoof gating, DTED terrain-adjusted AGL floor (`MIN_ALTITUDE_NED_Z - terrain_elevation_m`), wind-compensated Bingo-Fuel RTB, and configurable `LostLinkPolicy` (`RTB` / `HOLD` / `CONTINUE`).
  - `agents/commander_intent.py`: Fail-closed LLM intent parser (`valid=False` / HTTP `422` when `allow_default=False`).
  - `backend/db.py` & `backend/main.py`: `AuditLog` SHA-256 hash-chained Black-Box FDR, `TrialRecord` persistence, `C2_API_KEY`, and HMAC-SHA256 (`C2_HMAC_SECRET`) verification.

- **3D DEM Terrain GCS (`frontend/src/`):**
  - `TerrainViewport3D.jsx`: HiDPI HTML5 Canvas 3D DEM terrain mesh (`devicePixelRatio` scaled) with 360° free-orbit mouse drag, scroll zoom, auto-bounded & intent-seeded relief, extruded 3D NFZ prisms, 3D waypoints with terrain-to-waypoint altitude stems, and live 3D flight trail.
  - `App.jsx`: `Expand 3D` (`1024×620` HiDPI subwindow with `Start Mission`, `Inject Drop`, `Reset`, `Close`) and granular GNC/EW hyperparameters.
