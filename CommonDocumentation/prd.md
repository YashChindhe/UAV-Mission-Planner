# Product Requirements Document (PRD): Multi-Agent Tactical UAV Mission Planner

## 1. Problem Statement & Vision
Autonomous UAVs operating in contested or cluttered environments must reason over noisy perception, enforce hard flight-safety constraints, and react deterministically to sensor degradation. Standard LLM-agent demos lack deterministic safety boundaries and rigorous failure testing.

**Vision:** Deliver a portfolio-grade, simulation-driven UAV mission planner where a LangGraph multi-agent system commands a simulated PX4 quadrotor (`gz_x500`) via ROS 2, guarded by deterministic safety verification and validated by a scripted fault-injection benchmark suite that reports quantified robustness metrics honestly.

---

## 2. Target Audience & Use Cases
- **Defence / Robotics Reviewers & Interviewers:** Evaluating real PX4/ROS 2 competence, deterministic safety guardrails around LLM agents, and honest empirical benchmarking.
- **Developers / Researchers:** Testing multi-agent replanning under controlled perception dropout.

---

## 3. Functional Requirements (FR)

| ID | Requirement | Priority |
|---|---|---|
| **FR-1** | **PX4 SITL + Gazebo Offboard Loop:** Stream continuous `offboard_control_mode` and `trajectory_setpoint` messages in explicit NED coordinates (`z < 0` is up) to `gz_x500`. | P0 |
| **FR-2** | **ROS 2 Perception Node:** Detect static obstacles from simulated camera/depth topics and publish obstacle distance/bearing, confidence score, and frame-drop/latency flags. | P0 |
| **FR-3** | **ROS 2 ↔ Python Bridge:** Aggregate odometry, battery, obstacle/perception, and heartbeat into a single structured `WorldState` JSON/Pydantic object over a local socket or in-process queue. | P0 |
| **FR-4** | **LangGraph Multi-Agent Orchestration:** Implement 4 distinct roles (`Planner`, `Perception-Interpreter`, `Constraint/Safety Verifier`, `Executor`) communicating exclusively via strict Pydantic schemas. | P0 |
| **FR-5** | **Deterministic Safety Verifier:** Pure Python rule engine (no LLM) enforcing battery floor, altitude floor, no-fly-zone (NFZ) polygon containment, and heartbeat staleness; capable of vetoing or overriding `Planner` proposals. | P0 |
| **FR-6** | **Explicit Mission State Machine:** Enforce legal transitions across `TAKEOFF → TRANSIT → AVOID_OR_HOLD → RETURN_TO_LAUNCH / LAND`. Agents propose transitions; the state machine enforces legality. | P0 |
| **FR-7** | **FastAPI Backend & SSE:** Stream live agent reasoning steps and `WorldState` via Server-Sent Events (SSE); expose REST endpoints to start scenarios, trigger fault injection, and query Neon PostgreSQL trial results. | P1 |
| **FR-8** | **React + Tailwind Dashboard:** Display live mission state, scrolling agent-reasoning chain, 2D map/telemetry panel, and fault-injection controls. | P1 |
| **FR-9** | **Fault-Injection Test Harness:** Run 20–50 scripted trials from `scenarios/*.yaml`, inject 0.5–2.0s camera frame delay/drop during `TRANSIT`, record ROS 2 bags, and output CSV/JSON summaries, matplotlib plots, and an honest `benchmarks/README.md`. | P0 |
| **FR-10** | **Automated Unit Test Suite:** `pytest` coverage for Pydantic schema validation, deterministic safety verifier rules, and state machine transition legality. | P0 |

---

## 4. Non-Functional Requirements (NFR)
- **Safety Determinism:** Safety checks must execute in `< 5 ms` with zero LLM calls on the critical veto path.
- **Reproducibility:** All scenarios and fault-injection schedules must be seeded and versioned in `scenarios/` (no external dataset downloads).
- **Observability:** Every agent reasoning step, veto, and state transition must be logged with timestamps and persisted to Neon PostgreSQL.
- **Honesty in Reporting:** Benchmark outputs must report exact pass/fail counts and failure modes without rounding or cherry-picking.

---

## 5. Scope & Out-of-Scope ("Future Work")
- **In Scope:** Single `gz_x500` UAV, static obstacle avoidance, single primary fault mode (camera frame delay/drop 0.5–2.0s during `TRANSIT`), 15–25 YAML/JSON scenarios.
- **Out of Scope (Future Work):** GPS/odometry noise injection, multi-UAV/multi-obstacle swarms, advanced SLAM, hardware-in-the-loop (HIL) deployment.

---

## 6. Success Metrics
1. **End-to-End SITL Stability:** Hardcoded offboard waypoint loop flies reliably in Gazebo GUI.
2. **Safety Veto Accuracy:** 100% of unit-tested NFZ, battery, altitude, and heartbeat violations are vetoed by the deterministic verifier.
3. **Benchmark Completeness:** 20–50 fault-injection trials completed with mode-transition latency, minimum obstacle clearance, RTL/HOLD trigger accuracy, and false-positive rates published in `benchmarks/README.md`.


## Updated Acceptance Criteria (v2.0)
- **3D Navigation:** 100% of NFZ edges, diagonal steps, and 3D obstacle spheres avoided; zero NFZ corner clipping.
- **Fail-Closed Safety:** Invalid/empty commander intents return `HTTP 422`; unsolvable A* detours command `AVOID_OR_HOLD`.
- **EW & Terrain:** `SafetyVerifier` enforces DTED terrain-adjusted floor, EKF/GNSS-spoof gating, wind-adjusted Bingo-Fuel, and `LostLinkPolicy`.
- **Verification:** `20/20` `pytest` unit/integration tests and `20/20` fault-injection benchmark trials passing.
