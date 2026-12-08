# Multi-Agent Tactical UAV Mission Planner
### (PX4 SITL + ROS 2 + LangGraph Multi-Agent Orchestration + Live React/SSE Dashboard)

---

## 1. One-line pitch
A LangGraph-style multi-agent state machine commands a simulated UAV (PX4 SITL via ROS 2), reasoning over live perception/telemetry to plan, replan, and abort missions safely under fault injection (GPS degradation, perception dropout, obstacles) — with every agent's reasoning streamed live to a React dashboard, and a fault-injection test suite producing quantified robustness numbers instead of a single lucky demo video.

This is a direct re-skin of your Smart Earnings Call Auditor architecture (LangGraph state machine + FastAPI + SSE React dashboard + self-correction guardrails) pointed at a physical/simulated control problem instead of a document-auditing problem.

---

## 2. System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                         SIMULATION LAYER                         │
│  Gazebo (gz_x500 airframe) ── PX4 SITL ── MicroXRCEAgent bridge  │
│         │                                         │              │
│         ▼                                         ▼              │
│   Camera/Depth topics                      px4_msgs (ROS 2)      │
│   (RGB + simulated depth)              (odometry, battery, GPS)  │
└───────────────┬───────────────────────────────────┬─────────────┘
                │                                     │
                ▼                                     ▼
┌─────────────────────────────┐       ┌──────────────────────────────┐
│   PERCEPTION NODE (ROS 2)    │       │   STATE ESTIMATION / EKF      │
│  - Obstacle/clutter detector │       │  - Pose fusion                │
│  - Confidence scoring        │       │  - GPS/odometry health flags  │
│  - Frame-drop/latency flags  │       │  - Drift estimate              │
└───────────────┬───────────────┘       └───────────────┬──────────────┘
                │                                        │
                └────────────────┬───────────────────────┘
                                 ▼
                 ┌───────────────────────────────┐
                 │   ROS 2 <-> Python Bridge      │
                 │   (rclpy node, publishes a     │
                 │   structured "WorldState" JSON │
                 │   over a local socket/queue)   │
                 └───────────────┬────────────────┘
                                 ▼
┌──────────────────────────────────────────────────────────────────┐
│                  AGENT ORCHESTRATION LAYER (LangGraph)            │
│                                                                     │
│   ┌─────────────┐   ┌──────────────────┐   ┌───────────────────┐ │
│   │  PLANNER     │──▶│ PERCEPTION-       │──▶│  CONSTRAINT /     │ │
│   │  AGENT       │   │ INTERPRETER AGENT │   │  SAFETY VERIFIER  │ │
│   │ (mission     │   │ (turns raw percep-│   │  AGENT (hard      │ │
│   │  decomp,     │   │  tion into threat/│   │  rules: no-fly    │ │
│   │  waypoints)  │   │  go/no-go signal) │   │  zones, battery,  │ │
│   └─────────────┘   └──────────────────┘   │  altitude floor)  │ │
│          ▲                                   └─────────┬─────────┘ │
│          │                                             ▼           │
│          │                                   ┌───────────────────┐│
│          │                                   │  EXECUTOR AGENT    ││
│          │                                   │  (emits concrete   ││
│          │                                   │  offboard setpoint ││
│          │                                   │  / mode command)   ││
│          │                                   └─────────┬─────────┘│
│          │                                             ▼           │
│          │                                   ┌───────────────────┐│
│          └───────────────────────────────────│  STATE MACHINE     ││
│                     (replan trigger)          │  TAKEOFF→TRANSIT→  ││
│                                                │  AVOID/HOLD→RTL/   ││
│                                                │  LAND               ││
│                                                └───────────────────┘│
└───────────────────────────┬────────────────────────────────────────┘
                            ▼
                 ┌─────────────────────────┐
                 │   FastAPI backend        │
                 │  - SSE stream of agent   │
                 │    reasoning + state     │
                 │  - REST: mission control │
                 └───────────┬─────────────┘
                             ▼
                 ┌─────────────────────────┐
                 │  React Dashboard (SSE)   │
                 │  - Live mission state    │
                 │  - Agent reasoning chain │
                 │  - Map/telemetry panel   │
                 │  - Fault-injection panel │
                 └─────────────────────────┘
```

### Why this shape
- The **ROS 2 ↔ Python bridge** is the critical seam: it isolates your agent/LLM logic from the robotics stack, so LangGraph never talks to ROS directly — it only consumes/produces a clean JSON `WorldState` / `MissionCommand` schema. This is what keeps the project debuggable and testable.
- The **Constraint/Safety Verifier agent is deterministic code, not an LLM call** — hard checks (battery %, altitude floor, no-fly zone polygon, heartbeat staleness) that veto anything the Planner proposes. This mirrors your "self-correction guardrails" from the Earnings Auditor and is the single most important thing that makes this look like a *safety-aware* system to a defence reviewer rather than a toy LLM demo.
- The **mission state machine** (TAKEOFF → TRANSIT → AVOID_OR_HOLD → RTL/LAND) is separate from the agent graph itself — agents *propose* transitions, the state machine *enforces* legal transitions only.

---

## 3. Tech Stack (mapped to what you already know)

| Layer | Tool | Maps to your existing skill |
|---|---|---|
| Simulation | PX4 SITL + Gazebo (`gz_x500`) | New, but well-documented; no hardware needed |
| Middleware | ROS 2 (rclpy) + MicroXRCEAgent | New — budget real learning time here |
| Agent orchestration | LangGraph | Direct reuse from Earnings Auditor |
| Backend/API | FastAPI + Server-Sent Events | Direct reuse |
| Frontend | React + Tailwind, SSE consumer | Direct reuse |
| Database | Neon PostgreSQL (mission logs, trial results) | Direct reuse |
| Guardrails | Custom Pydantic schema validation + rule engine | Direct reuse pattern from self-correction guardrails |
| LLM | Any via OpenRouter / LangSmith tracing | Direct reuse |
| Testing | `pytest` + scripted Gazebo fault-injection runner | Reuse your Pytest/CI background from Parallel Wireless internship |

---

## 4. "Dataset" — what you actually need here
This is a simulation-driven project, not a static-dataset project, which is a feature (no dataset-licensing or quality headaches). You need three synthetic data sources, all generator-produced, not scraped:

1. **Scenario corpus** (you write this): 15–25 YAML/JSON mission scenario files — start point, waypoints, no-fly-zone polygons, obstacle placements, weather/wind params, battery start %. This is your "dataset" — version it in a `scenarios/` folder.
2. **Fault-injection event logs**: generated at runtime by your test harness (GPS noise injection schedule, frame-drop schedule, obstacle spawn timing) — logged per trial as JSON, 20–50 trials.
3. **ROS 2 bag recordings**: raw recorded telemetry/perception topics per trial, for replay and for your `benchmarks/` folder evidence.

No external dataset download needed — this is a strength, mention it explicitly in interviews ("the dataset is the simulation itself, fully reproducible, seeded").

---

## 5. Fault-Injection "No-Faking" Test Suite (keep this, scope it down)
Pick **one primary fault mode** to do rigorously rather than three shallowly:
- **Recommended primary:** Perception dropout (camera frame delay/drop 0.5–2.0s during TRANSIT) — cleanest to implement, directly tests your agent graph's replanning logic, doesn't require you to simulate convincing sensor noise models.
- Secondary (if time remains): GPS/odometry noise injection.
- For each trial, log: mode-transition latency, minimum obstacle clearance, whether RTL/HOLD triggered correctly, false-positive avoid triggers.
- Output: CSV/JSON summary + matplotlib plots + a `benchmarks/README.md` stating failure cases honestly (e.g., "3/20 trials: avoid-trigger latency exceeded 1.2s under simultaneous frame-drop + lateral obstacle").

---

## 6. Suggested repo structure
```
uav-mission-planner/
├── sim/                  # PX4 SITL launch configs, Gazebo worlds
├── ros2_ws/              # ROS 2 workspace: perception node, bridge node
├── agents/               # LangGraph agent graph, Pydantic schemas
│   ├── planner.py
│   ├── perception_interpreter.py
│   ├── safety_verifier.py
│   ├── executor.py
│   └── graph.py
├── backend/              # FastAPI + SSE
├── frontend/             # React dashboard
├── scenarios/            # mission scenario YAML/JSON files
├── fault_injection/       # test harness scripts
├── benchmarks/            # trial CSVs, plots, bag files, README
└── tests/                 # pytest suite
```

---

## 7. MASTER PROMPT (hand this to Claude Code / a coding agent to scaffold the project)

```
You are helping me build a portfolio-grade engineering project: a Multi-Agent Tactical
UAV Mission Planner. I have a B.Tech in AI & Data Science and an M.Tech in Defence
Technologies, and prior professional experience building LangGraph multi-agent systems,
FastAPI backends, and React+SSE dashboards (see my resume context below). This project
must demonstrate: (a) real simulated robotics competence (PX4/ROS2), (b) genuine
multi-agent LLM orchestration with deterministic safety guardrails (not just a chat
loop), and (c) rigorous, honestly-reported fault-injection testing — not a cherry-picked
demo.

GOAL: Scaffold the full repository structure, working PX4 SITL + Gazebo (gz_x500)
simulation bridged via ROS 2 (rclpy + MicroXRCEAgent) to a Python backend.

REQUIREMENTS:
1. Set up PX4 SITL + Gazebo with offboard control mode streaming continuous
   offboard_control_mode + trajectory_setpoint messages, explicit NED coordinate
   handling (negative z = up).
2. Build a ROS 2 perception node that detects obstacles (use a simple depth-threshold
   or YOLO-on-sim-camera detector — do not over-engineer this part, it is not the
   focus), and publishes an obstacle/confidence topic, plus a frame-drop/latency flag
   for fault injection.
3. Build a ROS2<->Python bridge node that converts live ROS2 topics (odometry,
   battery, obstacle/perception, heartbeat) into a single structured WorldState
   Pydantic JSON object, exposed over a local socket or in-process queue.
4. Build a LangGraph agent graph with four roles:
   - Planner agent: decomposes mission scenario into waypoint sequence.
   - Perception-Interpreter agent: converts WorldState into a threat/go-no-go signal
     with a confidence score.
   - Constraint/Safety Verifier: PURE DETERMINISTIC CODE (no LLM call) enforcing
     battery floor, altitude floor, no-fly-zone polygon checks, and heartbeat
     staleness — must be able to veto or override the Planner's proposed action.
   - Executor agent: converts the verified plan into a concrete offboard setpoint
     command sent back through the bridge to ROS2/PX4.
   All inter-agent messages must use strict Pydantic schemas, not free-form text.
5. Implement an explicit mission state machine (TAKEOFF -> TRANSIT -> AVOID_OR_HOLD
   -> RETURN_TO_LAUNCH / LAND) as separate deterministic code from the agent graph;
   agents may only PROPOSE transitions, the state machine enforces legality.
6. Build a FastAPI backend exposing: (a) an SSE endpoint streaming each agent's
   reasoning step and the current mission/world state in real time, (b) REST
   endpoints to start a scenario, trigger fault injection, and fetch a trial's
   stored result from Postgres (Neon).
7. Build a React + Tailwind dashboard (reuse patterns from a LangGraph SSE agent
   dashboard) showing: live mission state, a scrolling agent-reasoning chain panel,
   a simple 2D map/telemetry panel, and a fault-injection control panel.
8. Build a fault-injection test harness (Python script, not a notebook) that:
   - Runs 20-50 scripted trials across seeds/scenarios defined in scenarios/*.yaml.
   - Primary fault mode: inject 0.5-2.0s camera frame delay/drop during TRANSIT.
   - Logs per-trial: mode-transition latency, minimum obstacle clearance,
     correct/incorrect AVOID or RTL trigger, false positives.
   - Outputs a CSV + JSON summary + matplotlib plots into benchmarks/, and records
     ROS2 bag files per trial.
   - Writes benchmarks/README.md stating failure cases HONESTLY with real numbers,
     e.g. "failed 3/20 trials under X condition" -- do not let me fabricate or
     round these to look better.
9. Write a pytest suite under tests/ covering the Pydantic schema validation, the
   deterministic safety verifier logic (unit tests with constructed WorldState
   fixtures), and the state machine's legal-transition enforcement.
10. Do NOT implement GPS-noise injection, multi-obstacle swarms, or advanced SLAM —
    keep scope to the single primary fault mode above plus basic static obstacle
    avoidance. Flag anything out of scope as "future work" in the README rather than
    half-implementing it.

Work incrementally: first get PX4 SITL + Gazebo + offboard control looping
reliably with hardcoded waypoints (no agents yet), verify it in the Gazebo GUI,
THEN layer in the perception node, THEN the agent graph, THEN the dashboard, THEN
the fault-injection harness. At each stage, tell me explicitly what is verified
working vs. assumed working, and never claim something passes tests it hasn't
actually been run against.
```
