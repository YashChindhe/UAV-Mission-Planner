"""LangGraph Multi-Agent Orchestration Graph.

Flow:
  planner -> perception_interpreter -> safety_verifier (deterministic)
          -> state_machine (deterministic) -> executor
"""

from typing import Sequence, TypedDict
from langgraph.graph import END, StateGraph

from agents.executor import execute_decision
from agents.perception_interpreter import interpret_perception
from agents.planner import plan_next_step
from agents.safety_verifier import Polygon2D, verify_safety
from agents.schemas import (
    AgentProposal,
    MissionCommand,
    MissionMode,
    SafetyDecision,
    WorldState,
)
from agents.state_machine import MissionStateMachine, TransitionError


class MissionGraphState(TypedDict, total=False):
    world: WorldState
    waypoints_ned: Sequence[tuple[float, float, float]]
    waypoint_idx: int
    nfz_polygons: Sequence[Polygon2D]
    proposal: AgentProposal
    safety_decision: SafetyDecision
    enforced_mode: MissionMode
    command: MissionCommand
    reasoning_log: list[str]


def _planner_node(state: MissionGraphState) -> MissionGraphState:
    proposal, next_idx = plan_next_step(
        state["world"],
        state["waypoints_ned"],
        state.get("waypoint_idx", 0),
        state.get("nfz_polygons", ()),
    )
    log = list(state.get("reasoning_log", []))
    log.append(f"[Planner] {proposal.rationale}")
    return {"proposal": proposal, "waypoint_idx": next_idx, "reasoning_log": log}


def _perception_node(state: MissionGraphState) -> MissionGraphState:
    updated = interpret_perception(state["world"], state["proposal"])
    log = list(state.get("reasoning_log", []))
    if updated.proposed_mode != state["proposal"].proposed_mode:
        log.append(f"[PerceptionInterpreter] {updated.rationale}")
    return {"proposal": updated, "reasoning_log": log}


def _safety_node(state: MissionGraphState) -> MissionGraphState:
    decision = verify_safety(
        state["world"],
        state["proposal"],
        state.get("nfz_polygons", ()),
    )
    log = list(state.get("reasoning_log", []))
    if not decision.approved:
        log.append(f"[SafetyVerifier VETO] {decision.veto_reason}")
    else:
        log.append(f"[SafetyVerifier] Approved {decision.enforced_mode.value}")
    return {"safety_decision": decision, "reasoning_log": log}


def _state_machine_node(state: MissionGraphState) -> MissionGraphState:
    sm = MissionStateMachine(state["world"].current_mode)
    target_mode = state["safety_decision"].enforced_mode
    log = list(state.get("reasoning_log", []))
    try:
        enforced = sm.transition(target_mode)
    except TransitionError as exc:
        enforced = sm.current_mode
        log.append(f"[StateMachine BLOCKED] {exc}; holding {enforced.value}")
    return {"enforced_mode": enforced, "reasoning_log": log}


def _executor_node(state: MissionGraphState) -> MissionGraphState:
    decision = state["safety_decision"]
    if state.get("enforced_mode") and state["enforced_mode"] != decision.enforced_mode:
        decision = SafetyDecision(
            approved=False,
            enforced_mode=state["enforced_mode"],
            enforced_target_ned=state["world"].position_ned,
            veto_reason=decision.veto_reason,
        )
    cmd = execute_decision(decision, yaw_rad=state["proposal"].yaw_rad)
    log = list(state.get("reasoning_log", []))
    log.append(f"[Executor] Command {cmd.mode.value} -> {cmd.setpoint_ned}")
    return {"command": cmd, "reasoning_log": log}


def build_mission_graph():
    """Compile and return the LangGraph StateGraph."""
    graph = StateGraph(MissionGraphState)
    graph.add_node("planner", _planner_node)
    graph.add_node("perception_interpreter", _perception_node)
    graph.add_node("safety_verifier", _safety_node)
    graph.add_node("state_machine", _state_machine_node)
    graph.add_node("executor", _executor_node)

    graph.set_entry_point("planner")
    graph.add_edge("planner", "perception_interpreter")
    graph.add_edge("perception_interpreter", "safety_verifier")
    graph.add_edge("safety_verifier", "state_machine")
    graph.add_edge("state_machine", "executor")
    graph.add_edge("executor", END)

    return graph.compile()
