# Engineering, Safety & Quality Rules

## 1. Non-Negotiable Safety & Architecture Rules
1. **Deterministic Safety Verifier:** `SafetyVerifier` must be 100% deterministic Python code. Never replace, augment, or bypass it with an LLM call.
2. **Strict Pydantic Contracts:** All inter-agent messages and bridge payloads must use Pydantic schemas (`WorldState`, `AgentProposal`, `SafetyDecision`, `MissionCommand`). Free-form text is forbidden on control paths.
3. **State Machine Authority:** Agents may only *propose* mode transitions. `MissionStateMachine` is the sole authority that validates and executes legal transitions.
4. **ROS 2 ↔ Python Isolation:** LangGraph agents must never import `rclpy` or subscribe to ROS 2 topics directly; all robotics I/O goes through the bridge.
5. **Explicit NED Coordinates:** All positions and setpoints use North-East-Down (`z < 0` is up). Never mix ENU and NED without explicit conversion at the bridge boundary.

---

## 2. Testing & Honesty Rules
1. **No Fabricated Benchmarks:** Report exact trial counts, latencies, clearances, and failure modes in `benchmarks/README.md` (e.g., `"3/20 trials failed under simultaneous frame-drop + lateral obstacle"`). Never round, omit, or cherry-pick results.
2. **Verified vs. Assumed:** Explicitly distinguish what has been run and verified in Gazebo/pytest from what is assumed working. Never claim tests pass without running them after the final edit.
3. **Unit Tests First:** Every new safety rule or state transition must have a corresponding `pytest` case using constructed `WorldState` fixtures.

---

## 3. Scope Guardrails
- **Do NOT implement:** GPS/odometry noise injection, multi-UAV/multi-obstacle swarms, or advanced SLAM. Document these strictly as **Future Work** in the root `README.md`.
- **Keep Perception Simple:** Use a depth-threshold or lightweight detector; perception is not the core contribution.
- **Scripted Harness:** Fault-injection benchmarks must be reproducible Python scripts under `fault_injection/`, not ad-hoc Jupyter notebooks.


## Hardened Operational Rules
- Never call `popen()`, `curl`, or any LLM/SLM synchronously inside `AgentOrchestrator::step`.
- Never return `[goal_ned]` as a fallback when A* fails; always fail-closed (`[]` → `AVOID_OR_HOLD`).
- Never silently substitute `DEFAULT_INTENT` in production (`allow_default=False` → `HTTP 422`).
- Always rebuild `onboard_cpp` (`.\run_all.ps1`) after modifying C++20 sources.
