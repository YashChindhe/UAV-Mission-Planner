# Multi-Agent Tactical UAV Mission Planner

**PX4 SITL + Gazebo (`gz_x500`) · ROS 2 Humble · LangGraph · Deterministic Safety Verifier · FastAPI + SSE · React**

A multi-agent UAV mission planner where a LangGraph state machine commands a simulated PX4 quadrotor via ROS 2, guarded by a **pure-Python deterministic safety verifier** and validated by a **scripted fault-injection benchmark suite**.

---

## Architecture Highlights
- **ROS 2 ↔ Python Bridge (`ws://localhost:8765`):** Isolates LangGraph from `rclpy` via strict `WorldState` and `MissionCommand` Pydantic v2 schemas.
- **Deterministic Safety Verifier (`agents/safety_verifier.py`):** Zero LLM calls on the veto path. Enforces heartbeat staleness (`> 1500 ms`), battery floor (`< 20%`), NED altitude floor (`z > -2.0`), No-Fly Zone (NFZ) polygons, and active perception frame-drop during `TRANSIT`.
- **Explicit Mission State Machine (`agents/state_machine.py`):** Agents *propose* transitions; the state machine *enforces* legal transitions (`TAKEOFF → TRANSIT → AVOID_OR_HOLD → RETURN_TO_LAUNCH / LAND`).
- **NED Coordinates:** All setpoints use North-East-Down (`z < 0` is altitude above home).

---

## Quickstart

### 1. Simulation (Docker: PX4 SITL + Gazebo + ROS 2)
```powershell
docker compose up --build -d
```

### 2. Backend & React Dashboard (Host)
```powershell
pip install -r requirements.txt
uvicorn backend.main:app --reload --port 8000
```
```powershell
cd frontend
npm install
npm run dev
```

### 3. Tests & Fault-Injection Benchmarks
```powershell
python -m pytest tests/ -v
python -m fault_injection.run_benchmarks
```

---

## Benchmark Summary
Across 20 seeded trials (`scenarios/scenario_01.yaml`–`scenario_20.yaml`) injecting `0.5–2.0s` camera frame-drops during `TRANSIT`:
- **Passed:** `17/20`
- **Mean Mode-Transition Latency:** `1.49 ms`
- Full raw metrics and plots: [benchmarks/README.md](benchmarks/README.md)

---

## Future Work
- GPS/odometry noise injection
- Multi-UAV / multi-obstacle swarm coordination
- Advanced SLAM / onboard depth-to-occupancy mapping
