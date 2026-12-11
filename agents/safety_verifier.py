"""Pure deterministic safety verifier (no LLM calls).

Enforces hard aerospace safety constraints:
1. Heartbeat staleness (> 1500 ms -> AVOID_OR_HOLD)
2. Bingo-Fuel RTB margin: battery_pct < required_rtb_pct(pos) -> RETURN_TO_LAUNCH
3. 3D Geofence: max range radius (100m), ceiling (-50m NED), floor (-2m NED)
4. No-Fly Zone (NFZ) polygon containment -> AVOID_OR_HOLD
5. Active perception frame-drop during TRANSIT -> AVOID_OR_HOLD
"""

import math
from typing import Sequence
from agents.schemas import AgentProposal, LostLinkPolicy, MissionMode, SafetyDecision, WorldState

Point2D = tuple[float, float]
Polygon2D = Sequence[Point2D]

MAX_HEARTBEAT_AGE_MS = 1500
MIN_RESERVE_BATTERY_PCT = 15.0
BATTERY_BURN_PCT_PER_M = 0.35
MIN_ALTITUDE_NED_Z = -2.0   # 2m AGL floor
MAX_ALTITUDE_NED_Z = -50.0  # 50m AGL ceiling
MAX_GEOFENCE_RADIUS_M = 100.0


def required_rtb_battery_pct(
    position_ned: tuple[float, float, float],
    wind_ned: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> float:
    """Compute Bingo-Fuel battery % required to safely return to home (0,0) + reserve,
    accounting for headwind along the return vector.
    """
    dist_home = math.hypot(position_ned[0], position_ned[1])
    if dist_home <= 1e-6:
        return MIN_RESERVE_BATTERY_PCT
    # Unit vector from current position toward home (0,0)
    ux, uy = -position_ned[0] / dist_home, -position_ned[1] / dist_home
    tailwind = wind_ned[0] * ux + wind_ned[1] * uy
    headwind = max(0.0, -tailwind)
    wind_factor = 1.0 + min(1.0, headwind / 10.0)
    return round(MIN_RESERVE_BATTERY_PCT + dist_home * BATTERY_BURN_PCT_PER_M * wind_factor, 2)


def _point_in_polygon(point: Point2D, polygon: Polygon2D) -> bool:
    """Ray-casting point-in-polygon check in 2D (North, East)."""
    x, y = point
    n = len(polygon)
    if n < 3:
        return False
    inside = False
    px1, py1 = polygon[0]
    for i in range(1, n + 1):
        px2, py2 = polygon[i % n]
        if min(py1, py2) < y <= max(py1, py2) and x <= max(px1, px2):
            if py1 != py2:
                x_inters = (y - py1) * (px2 - px1) / (py2 - py1) + px1
            else:
                x_inters = px1
            if px1 == px2 or x <= x_inters:
                inside = not inside
        px1, py1 = px2, py2
    return inside


def verify_safety(
    world: WorldState,
    proposal: AgentProposal,
    nfz_polygons: Sequence[Polygon2D] = (),
) -> SafetyDecision:
    """Deterministically verify an AgentProposal against WorldState, EKF, Bingo-Fuel, Geofence, and NFZs."""
    if world.heartbeat_age_ms > MAX_HEARTBEAT_AGE_MS:
        if world.lost_link_policy == LostLinkPolicy.RTB and proposal.proposed_mode != MissionMode.LAND:
            from agents.pathfinder import plan_detour_ned
            safe_z = min(world.position_ned[2], MIN_ALTITUDE_NED_Z - world.terrain_elevation_m)
            rtb_path = plan_detour_ned(world.position_ned, (0.0, 0.0, safe_z), nfz_polygons)
            return SafetyDecision(
                approved=False,
                enforced_mode=MissionMode.RETURN_TO_LAUNCH,
                enforced_target_ned=rtb_path[0] if rtb_path else world.position_ned,
                veto_reason=f"Lost-link RTB ({world.heartbeat_age_ms} ms > {MAX_HEARTBEAT_AGE_MS} ms)",
            )
        if world.lost_link_policy == LostLinkPolicy.HOLD or not world.ekf_healthy or world.gnss_spoof_detected:
            return SafetyDecision(
                approved=False,
                enforced_mode=MissionMode.AVOID_OR_HOLD,
                enforced_target_ned=world.position_ned,
                veto_reason=f"Heartbeat stale ({world.heartbeat_age_ms} ms > {MAX_HEARTBEAT_AGE_MS} ms)",
            )

    if (not world.ekf_healthy or world.gnss_spoof_detected) and proposal.proposed_mode == MissionMode.TRANSIT:
        reason = "GNSS spoofing detected" if world.gnss_spoof_detected else "EKF unhealthy"
        return SafetyDecision(
            approved=False,
            enforced_mode=MissionMode.AVOID_OR_HOLD,
            enforced_target_ned=world.position_ned,
            veto_reason=f"{reason} during TRANSIT; holding position",
        )

    bingo_pct = required_rtb_battery_pct(world.position_ned, world.wind_ned)
    if world.battery_pct < bingo_pct and proposal.proposed_mode not in (
        MissionMode.RETURN_TO_LAUNCH,
        MissionMode.LAND,
    ):
        from agents.pathfinder import plan_detour_ned
        safe_z = min(world.position_ned[2], MIN_ALTITUDE_NED_Z)
        home_target = (0.0, 0.0, safe_z)
        rtb_path = plan_detour_ned(world.position_ned, home_target, nfz_polygons)
        enforced_rtb = rtb_path[0] if rtb_path else world.position_ned
        return SafetyDecision(
            approved=False,
            enforced_mode=MissionMode.RETURN_TO_LAUNCH,
            enforced_target_ned=enforced_rtb,
            veto_reason=f"Bingo-Fuel RTB triggered ({world.battery_pct:.1f}% < {bingo_pct:.1f}% required)",
        )

    if world.frame_drop_active and proposal.proposed_mode == MissionMode.TRANSIT:
        return SafetyDecision(
            approved=False,
            enforced_mode=MissionMode.AVOID_OR_HOLD,
            enforced_target_ned=world.position_ned,
            veto_reason="Perception frame-drop active during TRANSIT; holding position",
        )

    tx, ty, tz = proposal.target_ned
    if math.hypot(tx, ty) > MAX_GEOFENCE_RADIUS_M:
        return SafetyDecision(
            approved=False,
            enforced_mode=MissionMode.AVOID_OR_HOLD,
            enforced_target_ned=world.position_ned,
            veto_reason=f"Target ({tx:.1f}, {ty:.1f}) exceeds {MAX_GEOFENCE_RADIUS_M}m geofence",
        )

    from agents.pathfinder import segment_intersects_polygon
    start_2d = (world.position_ned[0], world.position_ned[1])
    for idx, poly in enumerate(nfz_polygons):
        if _point_in_polygon((tx, ty), poly) or segment_intersects_polygon(start_2d, (tx, ty), poly):
            return SafetyDecision(
                approved=False,
                enforced_mode=MissionMode.AVOID_OR_HOLD,
                enforced_target_ned=world.position_ned,
                veto_reason=f"Path/Target ({tx:.1f}, {ty:.1f}) intersects No-Fly Zone #{idx}",
            )

    effective_floor_z = MIN_ALTITUDE_NED_Z - world.terrain_elevation_m
    if proposal.proposed_mode in (MissionMode.TRANSIT, MissionMode.AVOID_OR_HOLD):
        if tz > effective_floor_z:
            return SafetyDecision(
                approved=False,
                enforced_mode=proposal.proposed_mode,
                enforced_target_ned=(tx, ty, effective_floor_z),
                veto_reason=f"Target altitude z={tz:.2f} violates terrain-adjusted floor ({effective_floor_z:.2f} NED); clamped",
            )
        if tz < MAX_ALTITUDE_NED_Z:
            return SafetyDecision(
                approved=False,
                enforced_mode=proposal.proposed_mode,
                enforced_target_ned=(tx, ty, MAX_ALTITUDE_NED_Z),
                veto_reason=f"Target altitude z={tz:.2f} violates ceiling ({MAX_ALTITUDE_NED_Z} NED); clamped",
            )

    return SafetyDecision(
        approved=True,
        enforced_mode=proposal.proposed_mode,
        enforced_target_ned=proposal.target_ned,
        veto_reason=None,
    )
