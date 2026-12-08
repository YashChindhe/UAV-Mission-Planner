# System Architecture: Multi-Agent Tactical UAV Mission Planner

## 1. Architectural Overview
The system separates **real-time flight control & perception** (PX4 SITL + Gazebo + ROS 2) from **cognitive mission orchestration** (LangGraph + FastAPI + React) via a strict **ROS 2 ↔ Python Bridge** seam.

```
┌─────────────────────────────────────────────────────────────────┐
│                         SIMULATION LAYER                         │
│  Gazebo (gz_x500) ── PX4 SITL ── MicroXRCEAgent                 │
│    ├── Camera/Depth topics ──▶ ROS 2 Perception Node            │
│    └── px4_msgs (odometry, battery, GPS) ──▶ State Estimation   │
└───────────────┬───────────────────────────────────┬─────────────┘
                │                                   │
                ▼                                   ▼
┌─────────────────────────────────────────────────────────────────┐
│                    ROS 2 <-> PYTHON BRIDGE                       │
│  rclpy node aggregating topics into structured WorldState JSON   │
│  exposing a local socket / in-process queue + accepting commands │
└───────────────────────────────┬─────────────────────────────────┘
                                │
                                ▼
┌─────────────────────────────────────────────────────────────────┐
│               AGENT ORCHESTRATION LAYER (LangGraph)              │
│  Planner ──▶ Perception-Interpreter ──▶ Safety Verifier (Pure)  │
│     ▲                                          │                │
│     │                                          ▼                │
│     └────── Mission State Machine ◀────── Executor              │
└───────────────────────────────┬─────────────────────────────────┘
                                │
                                ▼
┌─────────────────────────────────────────────────────────────────┐
│                   APPLICATION & STORAGE LAYER                    │
│  FastAPI (REST + SSE) ──▶ React + Tailwind Dashboard             │
│         └── Neon PostgreSQL (mission logs, trial results)        │
└─────────────────────────────────────────────────────────────────┘
```

---

## 2. Layer Responsibilities

| Layer | Technology | Responsibility |
|---|---|---|
| **Simulation** | PX4 SITL, Gazebo (`gz_x500`), `MicroXRCEAgent` | Physics, flight dynamics, sensor simulation, and DDS-to-ROS 2 bridging. |
| **Perception** | ROS 2 (`rclpy`) | Depth-threshold or lightweight detector on simulated camera; publishes obstacle distance/confidence and frame-drop/latency flags. |
| **Bridge** | ROS 2 (`rclpy`) ↔ Python | Isolates LangGraph from ROS 2 internals. Publishes `WorldState` JSON; translates `MissionCommand` into `offboard_control_mode` + `trajectory_setpoint`. |
| **Orchestration** | LangGraph + Pydantic | `Planner` (waypoints), `Perception-Interpreter` (threat/go-no-go), `Safety Verifier` (deterministic veto), `Executor` (setpoint command). |
| **State Machine** | Pure Python | Enforces legal transitions (`TAKEOFF → TRANSIT → AVOID_OR_HOLD → RETURN_TO_LAUNCH / LAND`). |
| **Backend & DB** | FastAPI, SSE, Neon PostgreSQL | Streams reasoning/telemetry via SSE; manages scenario starts, fault triggers, and trial persistence. |
| **Frontend** | React, Tailwind CSS | Live mission state, scrolling reasoning chain, 2D map/telemetry, fault-injection controls. |

---

## 3. Key Architectural Decisions & Seams
1. **ROS 2 ↔ Python Bridge Isolation:** LangGraph never imports `rclpy` or subscribes to ROS topics directly. All communication is via `WorldState` and `MissionCommand` Pydantic schemas, enabling offline unit testing with mocked `WorldState` fixtures.
2. **Deterministic Safety Verifier:** Implemented as pure Python code, never an LLM call. Guarantees bounded latency and 100% deterministic enforcement of battery, altitude, NFZ, and heartbeat rules.
3. **State Machine Separation:** The mission state machine sits outside the LLM graph. Agents *propose* transitions; the state machine *validates and executes* only legal transitions.
4. **Explicit NED Coordinate Convention:** All PX4/ROS 2 setpoints and `WorldState` positions use North-East-Down (`z < 0` is altitude above home). Conversions are handled strictly at the bridge boundary.
