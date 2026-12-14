# Multi-Agent Tactical UAV Mission Planner

**C++20 Onboard Core · PX4 SITL + Gazebo (`gz_x500`) · ROS 2 Humble · 3D DEM Terrain GCS (React) · Deterministic Safety Verifier**

A defense-grade tactical UAV mission planner where a **C++20 onboard autonomy core** (`onboard_cpp/`) executes the deterministic real-time flight loop (`AgentOrchestrator → SafetyVerifier → MissionStateMachine → Executor`), paired with a **ROS 2 Humble / PX4 SITL** sensor & telemetry bridge, a **React 3D DEM Terrain GCS** (`TerrainViewport3D.jsx`), and a **Python** reference/verification/audit stack.

---

## 1. Architecture Overview

```mermaid
flowchart LR
    GCS["React 3D DEM GCS (:5173)"] -->|"HTTP/SSE"| CPP["C++20 uav_onboard (:8000)"]
    CPP -->|"parse_intent"| OLLAMA["Local Ollama (:11434)"]
    CPP -->|"3D A* + SafetyVerifier + StateMachine"| CMD["MissionCommand (NED)"]
    GCS -.->|"Optional Python Mode"| PY["FastAPI + LangGraph (backend/main.py)"]
    PY <-->|"WS + Token (:8765)"| ROS2["ROS 2 Bridge (world_state_bridge.py)"]
    PERC["PerceptionNode (/camera/depth/image_raw, /scan)"] --> ROS2
    ROS2 <-->|"uXRCE-DDS"| PX4["PX4 SITL + Gazebo gz_x500"]
```

### Dual-Stack Execution Model
- **Primary Live Flight Loop (`onboard_cpp/`, C++20):** Runs inside Docker (`uav_px4_ros2`) on `:8000`. Executes `Planner → Perception → SafetyVerifier → MissionStateMachine → Executor` with **zero blocking I/O** (no synchronous `popen`/`curl`/LLM calls on the control path).
- **ROS 2 & Reference Stack (`ros2_ws/`, `agents/`, `backend/`):** Handles PX4/Gazebo topic bridging, live depth/LiDAR perception, DTED terrain interpolation, WGS84-to-NED geodesy, hash-chained Black-Box FDR logging, and automated `pytest` / fault-injection verification.

---

## 2. Core Subsystems

### 2.1 3D A\* Pathfinder & Theta\* Smoothing (`agents/pathfinder.py`, `onboard_cpp/src/pathfinder.cpp`)
- **True 3D `(N, E, D)` Search:** Evaluates horizontal, diagonal, and vertical (`±grid_step_m`) transitions within `±100.0 m` geofence bounds and `[-50.0, -2.0]` NED altitude limits.
- **Polygon-Edge & Corner Clearance:** Checks point-to-segment distance against every NFZ polygon edge (`margin_m = 1.5 m`) and verifies `segment_intersects_polygon` on every neighbor edge so diagonal steps cannot clip NFZ corners.
- **3D Obstacle Spheres:** Avoids 3D obstacle volumes `(n, e, d, radius_m)` (`obstacles_ned`).
- **Path Smoothing:** `_smooth_path_3d` applies Theta\*-style line-of-sight string-pulling to remove grid zig-zags.
- **Fail-Closed:** Returns `[]` / `{}` when no safe path exists; `Planner` (`planner.py` / `orchestrator.cpp`) immediately commands `AVOID_OR_HOLD` at current position.
- **Clamped-Altitude Arrival:** Both `plan_next_step` and `AgentOrchestrator::step` clamp target `D` to `[-50.0, -2.0]` before checking arrival distance, preventing infinite loops on clamped waypoints.

### 2.2 Deterministic Safety Verifier & State Machine (`agents/safety_verifier.py`, `onboard_cpp/src/safety_verifier.cpp`)
Zero LLM calls on the veto path. Enforces:
1. **Lost-Link Policy (`LostLinkPolicy`):** On `heartbeat_age_ms > max_heartbeat_age_ms`, executes `RTB` (NFZ-aware detour home), `HOLD` (`AVOID_OR_HOLD`), or `CONTINUE` (only if `ekf_healthy` and not `gnss_spoof_detected`).
2. **EKF & GNSS-Spoof Gating:** Vetoes `TRANSIT` to `AVOID_OR_HOLD` if `ekf_healthy == False` or `gnss_spoof_detected == True`.
3. **Wind-Compensated Bingo-Fuel RTB:** Computes `required_rtb_battery_pct(pos, wind_ned)` factoring headwind along the return vector, and routes home around NFZs via `plan_detour_ned`.
4. **Segment-Level NFZ & Geofence:** Vetoes any `position_ned → target_ned` segment intersecting an NFZ polygon or exceeding `max_geofence_radius_m` (`100.0 m`).
5. **DTED Terrain-Adjusted Floor & Ceiling:** Enforces `MIN_ALTITUDE_NED_Z - terrain_elevation_m` floor and `MAX_ALTITUDE_NED_Z` (`-50.0 m`) ceiling.
6. **Explicit State Machine (`state_machine.py` / `state_machine.cpp`):** Enforces legal transitions across `TAKEOFF`, `TRANSIT`, `AVOID_OR_HOLD`, `RETURN_TO_LAUNCH`, and `LAND`.

### 2.3 DTED Terrain & WGS84 Geodesy (`agents/terrain.py`, `agents/geodesy.py`)
- **`TerrainMap`:** Bilinear elevation interpolation over local NED elevation grids (`get_elevation_ned(n, e)`).
- **`wgs84_to_ned`:** Tangent-plane geodetic conversion from `(lat_deg, lon_deg, alt_msl_m)` to local NED meters.

### 2.4 ROS 2 Humble ↔ PX4 Bridge (`ros2_ws/src/uav_bridge/`)
- **`perception_node.py`:** Subscribes to `/camera/depth/image_raw` (`sensor_msgs/Image`, `32FC1`/`16UC1`), `/scan` (`sensor_msgs/LaserScan`), and `/uav/fault_inject` (`Float32`).
- **`world_state_bridge.py`:** Thread-safe (`threading.Lock`) bridge subscribing to `/fmu/out/vehicle_local_position` (`xy_valid`/`z_valid` → `ekf_healthy`), `/fmu/out/vehicle_global_position` (`lat_lon_valid` + 15 m EKF-vs-GPS divergence → `gnss_spoof_detected`), `/fmu/out/battery_status`, `/fmu/out/vehicle_status`, and `/fmu/out/vehicle_command_ack`. Enforces `BRIDGE_WS_TOKEN` Bearer auth on `ws://0.0.0.0:8765`.
- **SROS2:** Configured via `ROS_SECURITY_ENABLE`, `ROS_SECURITY_STRATEGY`, and `ROS_SECURITY_KEYSTORE` in `docker-compose.yml`.

### 2.5 C2 Security, Fail-Closed Intent & Black-Box FDR (`backend/`, `agents/commander_intent.py`)
- **Fail-Closed Intent Parsing:** `parse_commander_intent(..., allow_default=False)` returns `valid=False` (`HTTP 422`) on empty/invalid orders instead of flying a hardcoded default route.
- **C2 Auth:** `C2_API_KEY` (`X-C2-Api-Key`) and HMAC-SHA256 (`C2_HMAC_SECRET` / `verify_c2_hmac`) on `/api/missions/start` and `/api/faults/inject`, plus configurable `ALLOWED_ORIGINS`.
- **Black-Box FDR (`backend/db.py`):** `AuditLog` table with SHA-256 hash-chaining (`prev_hash`, `entry_hash`) alongside `TrialRecord` persistence.

### 2.6 3D DEM Terrain GCS Dashboard (`frontend/src/`)
- **`TerrainViewport3D.jsx`:** HiDPI HTML5 Canvas (`devicePixelRatio` scaled) rendering a painter-sorted 3D DEM terrain mesh, 360° free-orbit mouse drag (yaw + pitch), scroll zoom, auto-bounded & intent-seeded relief, extruded 3D NFZ prisms, 3D waypoints with terrain-to-waypoint altitude stems, and live 3D flight trail.
- **`App.jsx`:** `Expand 3D` (`1024×620` HiDPI subwindow with `Start Mission`, `Inject Drop`, `Reset`, `Close`) and granular GNC/EW hyperparameters (`Geofence`, `Min/Max Alt AGL`, `Bingo Reserve`, `A* Grid Step`, `Arrival Radius`, `Heartbeat Max`, `Wind N/E`, `Lost-Link Policy`).

---

## 3. Environment Configuration (`.env`)
Copy `.env.example` to `.env` (gitignored) and configure:
- `LLM_BASE_URL`, `LLM_API_KEY`, `LLM_MODEL` (Ollama local or OpenRouter)
- `DATABASE_URL` (optional PostgreSQL; defaults to SQLite `uav_missions.db`)
- `BRIDGE_WS_URL` (default `ws://localhost:8765`), `BRIDGE_WS_TOKEN`
- `C2_API_KEY`, `C2_HMAC_SECRET`, `ALLOWED_ORIGINS`

---

## 4. Quickstart & Verification

### Launch Full Stack (Docker C++20 Onboard + React 3D GCS)
```powershell
.\run_all.ps1
```
This starts `uav_px4_ros2`, rebuilds `/onboard_cpp/build` via `cmake`, starts `uav_onboard` on `:8000`, and launches the React GCS at `http://localhost:5173`.

### Run Unit/Integration Tests & Fault-Injection Benchmarks
```powershell
python -m pytest tests/ -v
python -m fault_injection.run_benchmarks
```

---

## 5. Benchmark & Test Results
- **Unit & Integration Tests (`pytest`):** **`20/20` passed**
- **Fault-Injection Benchmarks (`scenarios/scenario_01.yaml`–`scenario_20.yaml`):** **`20/20` passed**, **Mean Mode-Transition Latency:** `1.75 ms`
- Raw metrics & plots: [benchmarks/README.md](benchmarks/README.md)
- 3D Test Intents: [command_intents.md](command_intents.md)

---

## 6. Screenshots

| Default GCS UI | Expanded 3D Mission View |
| :---: | :---: |
| ![Default UI](results/default_ui.png) | ![Expanded 3D Mission](results/expanded_3d_mission.png) |

| In-Mission (Nominal / Uninjected) | In-Mission (Fault Injected) |
| :---: | :---: |
| ![Uninjected In-Mission](results/uninjected_in_mission.png) | ![Injected In-Mission](results/injected_in_mission.png) |

| Stack Startup (`run_all.ps1`) | Stack Shutdown |
| :---: | :---: |
| ![Run Terminal](results/run_terminal.png) | ![Stop Terminal](results/stop_terminal.png) |
