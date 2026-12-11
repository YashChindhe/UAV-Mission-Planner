# Project Memory & Context

## 1. Project Identity
- **Name:** Multi-Agent Tactical UAV Mission Planner
- **Core Stack:** PX4 SITL + Gazebo (`gz_x500`) | ROS 2 (`rclpy` + `MicroXRCEAgent`) | LangGraph + Pydantic | FastAPI + SSE | React + Tailwind | Neon PostgreSQL | `pytest`
- **Primary Fault Mode:** Camera frame delay/drop (`0.5–2.0s`) during `TRANSIT`.

---

## 2. Repository Layout (Target)
- `sim/` — PX4 SITL launch configs, Gazebo worlds
- `ros2_ws/` — ROS 2 perception node & `WorldState` bridge node
- `agents/` — `schemas.py`, `planner.py`, `perception_interpreter.py`, `safety_verifier.py`, `state_machine.py`, `executor.py`, `graph.py`
- `backend/` — FastAPI REST + SSE server, Neon PostgreSQL client
- `frontend/` — React + Tailwind live dashboard
- `scenarios/` — 15–25 seeded YAML/JSON mission scenarios
- `fault_injection/` — Scripted 20–50 trial benchmark runner
- `benchmarks/` — Trial CSVs, JSONs, matplotlib plots, ROS 2 bags, `README.md`
- `tests/` — `pytest` suite (schemas, safety verifier, state machine)

---

## 3. Settled Architectural Decisions
- **Bridge Seam:** `WorldState` JSON over local socket/queue decouples LangGraph from ROS 2.
- **Safety:** Deterministic Python `SafetyVerifier` vetoes LLM proposals on battery `< 20%`, altitude floor (`z > -2.0` NED), NFZ polygon violation, heartbeat `> 1500 ms`, or active frame-drop during `TRANSIT`.
- **State Machine:** `TAKEOFF → TRANSIT → AVOID_OR_HOLD → RETURN_TO_LAUNCH / LAND` enforced outside LangGraph.
- **Dataset:** No external downloads; 100% synthetic, seeded `scenarios/*.yaml` + runtime fault logs + ROS 2 bags.

---

## 4. Current Status
- Git repository initialized with `.gitignore`.
- `CommonDocumentation/` populated (`prd.md`, `architecture.md`, `design.md`, `phases.md`, `rules.md`, `memory.md`).
- **Next Step:** Begin **Phase 0** (PX4 SITL + Gazebo `gz_x500` + hardcoded offboard waypoint loop).


## Recent Hardening & 3D Upgrades (Dec 2026)
- **Safety & Pathfinding:** Fixed A* polygon-edge clipping, diagonal NFZ corner cutting, fail-closed `[]` return, segment-level NFZ verification, clamped-altitude waypoint arrival deadlock (`planner.py` & `orchestrator.cpp`), and stripped synchronous `popen(curl)` from `AgentOrchestrator::step`.
- **3D & Sensors:** Upgraded `plan_detour_ned` to 3D `(N, E, D)` A* + `_smooth_path_3d`, added `TerrainMap` (`agents/terrain.py`), `wgs84_to_ned` (`agents/geodesy.py`), `obstacles_ned`, `gps_position_wgs84`, `ekf_healthy`, `gnss_spoof_detected`, `wind_ned`, and `LostLinkPolicy`.
- **ROS 2 & C2 Security:** Hooked `perception_node.py` to `/camera/depth/image_raw` & `/scan`, `world_state_bridge.py` to `VehicleStatus`, `VehicleCommandAck`, `VehicleGlobalPosition`, `BRIDGE_WS_TOKEN`, and SROS2 env vars; added `AuditLog` hash-chained FDR and `C2_API_KEY` / HMAC-SHA256 in `backend/main.py`.
- **3D GCS UI:** Added `TerrainViewport3D.jsx` (360° orbit 3D DEM terrain mesh, extruded 3D NFZs, `Expand 3D` HiDPI subwindow) and granular GNC/EW hyperparameters in `App.jsx`.
- **Verification:** `20/20` `pytest` tests and `20/20` fault-injection benchmarks passing.
