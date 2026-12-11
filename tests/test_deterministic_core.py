"""Unit tests for Pydantic schemas, deterministic SafetyVerifier, and MissionStateMachine."""

import pytest
from pydantic import ValidationError

from agents.commander_intent import parse_commander_intent
from agents.geodesy import wgs84_to_ned
from agents.pathfinder import plan_detour_ned, segment_intersects_polygon
from agents.safety_verifier import required_rtb_battery_pct, verify_safety
from agents.schemas import AgentProposal, LostLinkPolicy, MissionMode, WorldState
from agents.state_machine import MissionStateMachine, TransitionError
from agents.terrain import TerrainMap
from backend.main import verify_c2_hmac


def _make_world(**overrides) -> WorldState:
    defaults = dict(
        timestamp_ms=1000,
        position_ned=(0.0, 0.0, -5.0),
        velocity_ned=(0.0, 0.0, 0.0),
        battery_pct=85.0,
        heartbeat_age_ms=50,
        obstacle_detected=False,
        obstacle_distance_m=None,
        perception_confidence=1.0,
        frame_drop_active=False,
        current_mode=MissionMode.TRANSIT,
    )
    defaults.update(overrides)
    return WorldState(**defaults)


def _make_proposal(**overrides) -> AgentProposal:
    defaults = dict(
        proposed_mode=MissionMode.TRANSIT,
        target_ned=(10.0, 0.0, -5.0),
        yaw_rad=0.0,
        rationale="Proceeding to waypoint 1",
    )
    defaults.update(overrides)
    return AgentProposal(**defaults)


def test_world_state_validation():
    with pytest.raises(ValidationError):
        _make_world(battery_pct=150.0)
    with pytest.raises(ValidationError):
        _make_world(perception_confidence=-0.1)


def test_safety_approves_nominal_transit():
    decision = verify_safety(_make_world(), _make_proposal())
    assert decision.approved is True
    assert decision.enforced_mode == MissionMode.TRANSIT
    assert decision.veto_reason is None


def test_safety_vetoes_stale_heartbeat():
    decision = verify_safety(
        _make_world(heartbeat_age_ms=2000, lost_link_policy=LostLinkPolicy.HOLD),
        _make_proposal(),
    )
    assert decision.approved is False
    assert decision.enforced_mode == MissionMode.AVOID_OR_HOLD
    assert "Heartbeat stale" in (decision.veto_reason or "")


def test_safety_vetoes_low_battery():
    decision = verify_safety(_make_world(position_ned=(20.0, 0.0, -5.0), battery_pct=20.0), _make_proposal())
    assert decision.approved is False
    assert decision.enforced_mode == MissionMode.RETURN_TO_LAUNCH


def test_safety_vetoes_frame_drop_during_transit():
    decision = verify_safety(_make_world(frame_drop_active=True), _make_proposal())
    assert decision.approved is False
    assert decision.enforced_mode == MissionMode.AVOID_OR_HOLD


def test_safety_vetoes_nfz_violation():
    nfz = [[(5.0, -5.0), (15.0, -5.0), (15.0, 5.0), (5.0, 5.0)]]
    decision = verify_safety(_make_world(), _make_proposal(target_ned=(10.0, 0.0, -5.0)), nfz)
    assert decision.approved is False
    assert decision.enforced_mode == MissionMode.AVOID_OR_HOLD
    assert "No-Fly Zone" in (decision.veto_reason or "")


def test_safety_clamps_altitude_floor():
    decision = verify_safety(_make_world(), _make_proposal(target_ned=(10.0, 0.0, -0.5)))
    assert decision.approved is False
    assert decision.enforced_target_ned[2] == -2.0


def test_state_machine_legal_and_illegal_transitions():
    sm = MissionStateMachine(MissionMode.TAKEOFF)
    assert sm.transition(MissionMode.TRANSIT) == MissionMode.TRANSIT
    assert sm.transition(MissionMode.AVOID_OR_HOLD) == MissionMode.AVOID_OR_HOLD
    assert sm.transition(MissionMode.RETURN_TO_LAUNCH) == MissionMode.RETURN_TO_LAUNCH

    with pytest.raises(TransitionError):
        sm.transition(MissionMode.TRANSIT)

    assert sm.transition(MissionMode.LAND) == MissionMode.LAND
    with pytest.raises(TransitionError):
        sm.transition(MissionMode.TAKEOFF)


def test_safety_vetoes_segment_crossing_nfz():
    nfz = [[(4.0, -4.0), (8.0, -4.0), (8.0, 4.0), (4.0, 4.0)]]
    # Target (12, 0) is outside NFZ, but path from (0, 0) -> (12, 0) crosses it
    decision = verify_safety(_make_world(position_ned=(0.0, 0.0, -5.0)), _make_proposal(target_ned=(12.0, 0.0, -5.0)), nfz)
    assert decision.approved is False
    assert decision.enforced_mode == MissionMode.AVOID_OR_HOLD
    assert "intersects No-Fly Zone" in (decision.veto_reason or "")


def test_safety_vetoes_ekf_unhealthy_and_gnss_spoof():
    d_ekf = verify_safety(_make_world(ekf_healthy=False), _make_proposal())
    assert d_ekf.approved is False
    assert d_ekf.enforced_mode == MissionMode.AVOID_OR_HOLD

    d_spoof = verify_safety(_make_world(gnss_spoof_detected=True), _make_proposal())
    assert d_spoof.approved is False
    assert d_spoof.enforced_mode == MissionMode.AVOID_OR_HOLD


def test_wind_compensated_bingo_fuel():
    calm = required_rtb_battery_pct((20.0, 0.0, -5.0), wind_ned=(0.0, 0.0, 0.0))
    # Headwind blowing North (+5 m/s) while UAV must return South (-1, 0)
    headwind = required_rtb_battery_pct((20.0, 0.0, -5.0), wind_ned=(5.0, 0.0, 0.0))
    assert headwind > calm


def test_pathfinder_fails_closed_when_blocked():
    # Completely enclose start in an NFZ box
    nfz = [[(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)]]
    path = plan_detour_ned((0.0, 0.0, -5.0), (15.0, 0.0, -5.0), nfz)
    assert path == []
    assert segment_intersects_polygon((0.0, 0.0), (15.0, 0.0), nfz[0]) is True


def test_commander_intent_fails_closed_on_empty():
    parsed = parse_commander_intent("   ", allow_default=False)
    assert parsed.valid is False
    assert parsed.waypoints_ned == []


def test_dted_terrain_floor_and_lost_link_rtb():
    # Terrain is +10m above home -> effective floor is -12.0m NED
    d_terr = verify_safety(
        _make_world(terrain_elevation_m=10.0),
        _make_proposal(target_ned=(10.0, 0.0, -5.0)),
    )
    assert d_terr.approved is False
    assert d_terr.enforced_target_ned[2] == -12.0

    # Lost-link with RTB policy
    d_rtb = verify_safety(
        _make_world(heartbeat_age_ms=2000, lost_link_policy=LostLinkPolicy.RTB),
        _make_proposal(),
    )
    assert d_rtb.approved is False
    assert d_rtb.enforced_mode == MissionMode.RETURN_TO_LAUNCH


def test_wgs84_to_ned_and_c2_hmac():
    n, e, d = wgs84_to_ned(28.6139, 77.2090, 220.0, 28.6139, 77.2090, 200.0)
    assert (n, e, d) == (0.0, 0.0, -20.0)

    import hashlib, hmac
    payload = b'{"scenario_id":"test"}'
    secret = "defense-secret"
    sig = hmac.new(secret.encode(), payload, hashlib.sha256).hexdigest()
    assert verify_c2_hmac(payload, sig, secret) is True
    assert verify_c2_hmac(payload, "bad-sig", secret) is False


def test_3d_astar_routes_over_3d_obstacle():
    # Obstacle blocking direct path at (6, 0, -5) with radius 2.5m
    obs = [(6.0, 0.0, -5.0, 2.5)]
    path = plan_detour_ned((0.0, 0.0, -5.0), (12.0, 0.0, -5.0), obstacles_ned=obs)
    assert len(path) > 1
    # Ensure no waypoint is inside the 3D obstacle sphere
    for px, py, pz in path:
        dist = ((px - 6.0) ** 2 + py ** 2 + (pz + 5.0) ** 2) ** 0.5
        assert dist > 2.5


def test_terrain_map_bilinear_interpolation():
    tm = TerrainMap(origin_n=0.0, origin_e=0.0, cell_size_m=10.0, grid=[[0.0, 10.0], [20.0, 30.0]])
    assert tm.get_elevation_ned(0.0, 0.0) == 0.0
    assert tm.get_elevation_ned(5.0, 5.0) == 15.0


def test_planner_advances_past_clamped_altitude_waypoint():
    from agents.planner import plan_next_step
    # Waypoint has underground z=+6.0, UAV is at clamped floor (12, 12, -2.0)
    w = _make_world(position_ned=(12.0, 12.0, -2.0))
    wps = [(12.0, 12.0, 6.0), (0.0, 12.0, -5.0)]
    prop, next_idx = plan_next_step(w, wps, 0)
    assert next_idx == 1
    assert prop.target_ned == (0.0, 12.0, -5.0)
