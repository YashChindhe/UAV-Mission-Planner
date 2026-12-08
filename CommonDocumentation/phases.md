# Implementation Phases & Milestones

Work incrementally. Do not proceed to the next phase until the current phase's verification gate passes.

---

## Phase 0: Simulation & Offboard Control Baseline
- **Goal:** PX4 SITL + Gazebo (`gz_x500`) + `MicroXRCEAgent` running with a hardcoded offboard waypoint loop.
- **Deliverables:** `sim/` launch configs; minimal `rclpy` node streaming `offboard_control_mode` + `trajectory_setpoint` in NED.
- **Verification Gate:** Vehicle arms, takes off, flies hardcoded waypoints, and lands in Gazebo GUI.

## Phase 1: ROS 2 Perception & Bridge
- **Goal:** Obstacle detection node and `WorldState` bridge operational.
- **Deliverables:** `ros2_ws/` perception node (depth-threshold obstacle detector + frame-drop/latency flag) and ROS 2 ↔ Python bridge node.
- **Verification Gate:** Live `WorldState` JSON updates observed with valid NED coordinates, battery, and obstacle distance.

## Phase 2: Deterministic Core & Unit Tests
- **Goal:** Pydantic schemas, deterministic `SafetyVerifier`, and `MissionStateMachine` implemented and tested offline.
- **Deliverables:** `agents/schemas.py`, `agents/safety_verifier.py`, `agents/state_machine.py`, and `tests/`.
- **Verification Gate:** `pytest` passes 100% of schema, safety-veto, and state-machine transition tests.

## Phase 3: LangGraph Multi-Agent Orchestration
- **Goal:** `Planner`, `Perception-Interpreter`, `Safety Verifier`, and `Executor` wired in LangGraph and connected to the bridge.
- **Deliverables:** `agents/planner.py`, `agents/perception_interpreter.py`, `agents/executor.py`, `agents/graph.py`.
- **Verification Gate:** End-to-end simulated flight driven by LangGraph agents completes a `scenarios/*.yaml` mission.

## Phase 4: Backend, Neon Postgres & React Dashboard
- **Goal:** Real-time observability and manual fault-injection UI.
- **Deliverables:** `backend/` (FastAPI + SSE + Neon PostgreSQL persistence) and `frontend/` (React + Tailwind dashboard).
- **Verification Gate:** Dashboard renders live mission state, scrolling agent reasoning chain, 2D map/telemetry, and triggers fault injection.

## Phase 5: Fault-Injection Harness & Benchmarks
- **Goal:** Quantified robustness evaluation across 20–50 scripted trials.
- **Deliverables:** `fault_injection/` runner, `scenarios/*.yaml` (15–25 scenarios), `benchmarks/` (CSV, JSON, matplotlib plots, ROS 2 bags, and honest `benchmarks/README.md`).
- **Verification Gate:** All 20–50 trials executed; exact pass/fail counts and failure modes documented in `benchmarks/README.md`.
