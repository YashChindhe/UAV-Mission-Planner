"""Integration tests for the LangGraph multi-agent orchestration graph."""

from agents.graph import build_mission_graph
from agents.schemas import MissionMode, WorldState


def test_langgraph_nominal_transit():
    app = build_mission_graph()
    world = WorldState(
        timestamp_ms=1000,
        position_ned=(0.0, 0.0, -5.0),
        battery_pct=90.0,
        heartbeat_age_ms=50,
        current_mode=MissionMode.TRANSIT,
    )
    result = app.invoke(
        {
            "world": world,
            "waypoints_ned": [(10.0, 0.0, -5.0), (10.0, 10.0, -5.0)],
            "waypoint_idx": 0,
            "nfz_polygons": [],
        }
    )
    assert result["command"].mode == MissionMode.TRANSIT
    assert result["command"].setpoint_ned == (10.0, 0.0, -5.0)
    assert any("[SafetyVerifier] Approved" in line for line in result["reasoning_log"])


def test_langgraph_frame_drop_triggers_avoid_or_hold():
    app = build_mission_graph()
    world = WorldState(
        timestamp_ms=2000,
        position_ned=(5.0, 0.0, -5.0),
        battery_pct=85.0,
        heartbeat_age_ms=50,
        frame_drop_active=True,
        current_mode=MissionMode.TRANSIT,
    )
    result = app.invoke(
        {
            "world": world,
            "waypoints_ned": [(10.0, 0.0, -5.0)],
            "waypoint_idx": 0,
            "nfz_polygons": [],
        }
    )
    assert result["command"].mode == MissionMode.AVOID_OR_HOLD
    assert result["command"].setpoint_ned == (5.0, 0.0, -5.0)
