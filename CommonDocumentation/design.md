# Technical Design: Multi-Agent Tactical UAV Mission Planner

## 1. Core Pydantic Schemas (`agents/schemas.py`)
All inter-agent and bridge communication uses strict Pydantic v2 models; free-form text is prohibited on control paths.

- **`WorldState`** (ROS 2 Bridge → Agents):
  - `timestamp_ms: int`
  - `position_ned: tuple[float, float, float]` (`x`: North, `y`: East, `z`: Down; `z < 0` is up)
  - `velocity_ned: tuple[float, float, float]`
  - `battery_pct: float` (`0.0–100.0`)
  - `heartbeat_age_ms: int`
  - `obstacle_detected: bool`
  - `obstacle_distance_m: float | None`
  - `perception_confidence: float` (`0.0–1.0`)
  - `frame_drop_active: bool`
  - `current_mode: MissionMode`
- **`MissionMode` (Enum):** `TAKEOFF`, `TRANSIT`, `AVOID_OR_HOLD`, `RETURN_TO_LAUNCH`, `LAND`
- **`AgentProposal`** (`Planner` / `Perception-Interpreter` → `Safety Verifier`):
  - `proposed_mode: MissionMode`
  - `target_ned: tuple[float, float, float]`
  - `yaw_rad: float`
  - `rationale: str` (logged/streamed to UI only, never parsed for control)
- **`SafetyDecision`** (`Safety Verifier` → `Executor`):
  - `approved: bool`
  - `enforced_mode: MissionMode`
  - `enforced_target_ned: tuple[float, float, float]`
  - `veto_reason: str | None`
- **`MissionCommand`** (`Executor` → ROS 2 Bridge):
  - `mode: MissionMode`
  - `setpoint_ned: tuple[float, float, float]`
  - `yaw_rad: float`

---

## 2. Deterministic Safety Verifier Rules (`agents/safety_verifier.py`)
Pure Python function `verify(world: WorldState, proposal: AgentProposal, nfz_polygons: list) -> SafetyDecision`:
1. **Heartbeat Staleness:** If `world.heartbeat_age_ms > 1500` → veto, enforce `AVOID_OR_HOLD` (hover).
2. **Battery Floor:** If `world.battery_pct < 20.0` → veto, enforce `RETURN_TO_LAUNCH`.
3. **Altitude Floor (NED):** If `proposal.target_ned[2] > -2.0` (i.e., below 2 m AGL during `TRANSIT`/`AVOID_OR_HOLD`) → veto, clamp `z = -2.0` or enforce `AVOID_OR_HOLD`.
4. **No-Fly Zone (NFZ):** Point-in-polygon check on `(target_ned[0], target_ned[1])`; if inside any NFZ → veto, enforce `AVOID_OR_HOLD`.
5. **Perception Dropout:** If `world.frame_drop_active` during `TRANSIT` → veto forward transit, enforce `AVOID_OR_HOLD`.

---

## 3. Mission State Machine (`agents/state_machine.py`)
Validates proposed transitions against the legal transition table:

| Current State | Legal Next States |
|---|---|
| `TAKEOFF` | `TRANSIT`, `AVOID_OR_HOLD`, `RETURN_TO_LAUNCH`, `LAND` |
| `TRANSIT` | `AVOID_OR_HOLD`, `RETURN_TO_LAUNCH`, `LAND` |
| `AVOID_OR_HOLD` | `TRANSIT`, `RETURN_TO_LAUNCH`, `LAND` |
| `RETURN_TO_LAUNCH` | `LAND` |
| `LAND` | *(terminal)* |

Illegal transitions raise/log a `TransitionError` and hold the current state.

---

## 4. FastAPI & SSE Endpoints (`backend/`)
- `GET /api/stream` — SSE stream emitting `world_state`, `agent_step`, `safety_veto`, and `mode_transition` events.
- `POST /api/missions/start` — Accepts `scenario_id`, starts mission loop.
- `POST /api/faults/inject` — Triggers camera frame-drop (`duration_s: 0.5–2.0`) during `TRANSIT`.
- `GET /api/trials/{trial_id}` — Fetches stored trial metrics from Neon PostgreSQL.

---

## 5. Scenario & Benchmark Formats
- **Scenarios (`scenarios/*.yaml`):** `id`, `seed`, `start_ned`, `waypoints_ned`, `nfz_polygons`, `obstacles`, `initial_battery_pct`.
- **Benchmarks (`benchmarks/`):** Per-trial JSON + aggregated CSV (`trial_id`, `scenario_id`, `fault_duration_s`, `transition_latency_ms`, `min_clearance_m`, `rtl_or_hold_correct`, `false_positive_avoid`), matplotlib plots, ROS 2 bags, and `benchmarks/README.md`.


## 3D Autonomy, EW Resilience & C2 Security Design
- **Non-Blocking C++20 Loop:** `AgentOrchestrator::step` must never perform synchronous network or `popen()` I/O; all safety checks execute deterministically in bounded time.
- **Fail-Closed Guarantees:** `plan_detour_ned` returns `[]` when blocked (triggering `AVOID_OR_HOLD`), and `parse_commander_intent(..., allow_default=False)` rejects malformed orders (`HTTP 422`) rather than flying a hardcoded route.
- **3D Arrival Clamping:** `plan_next_step` and `AgentOrchestrator::step` clamp target `D` to `[-50.0, -2.0]` before computing arrival distance so clamped waypoints never cause infinite loops.
- **3D DEM Viewport:** `TerrainViewport3D.jsx` renders a painter-sorted 3D elevation mesh scaled by `window.devicePixelRatio` with 360° yaw/pitch orbit and `Expand 3D` HiDPI modal.
