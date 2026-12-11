"""Planner Agent: proposes next waypoint, using A* detouring around NFZs."""

import math
from typing import Sequence
from agents.pathfinder import plan_detour_ned, segment_intersects_polygon
from agents.safety_verifier import Polygon2D
from agents.schemas import AgentProposal, MissionMode, WorldState


def _dist_ned(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def plan_next_step(
    world: WorldState,
    waypoints_ned: Sequence[tuple[float, float, float]],
    waypoint_idx: int,
    nfz_polygons: Sequence[Polygon2D] = (),
    arrival_radius_m: float = 1.5,
) -> tuple[AgentProposal, int]:
    """Advance waypoints or compute A* detour around NFZ polygons."""
    if not waypoints_ned or waypoint_idx >= len(waypoints_ned):
        return (
            AgentProposal(
                proposed_mode=MissionMode.LAND,
                target_ned=(world.position_ned[0], world.position_ned[1], 0.0),
                rationale="All waypoints reached; proposing LAND.",
            ),
            waypoint_idx,
        )

    target = waypoints_ned[waypoint_idx]
    # Clamp target altitude to legal NED envelope [-50.0, -2.0] so arrival check never deadlocks on clamped waypoints
    clamped_z = max(-50.0, min(-2.0, target[2]))
    target = (target[0], target[1], clamped_z)
    if world.current_mode == MissionMode.TAKEOFF and abs(world.position_ned[2] - target[2]) > 1.0:
        return (
            AgentProposal(
                proposed_mode=MissionMode.TAKEOFF,
                target_ned=(world.position_ned[0], world.position_ned[1], target[2]),
                rationale=f"Climbing to takeoff altitude z={target[2]:.1f}m NED.",
            ),
            waypoint_idx,
        )

    if _dist_ned(world.position_ned, target) <= arrival_radius_m:
        next_idx = waypoint_idx + 1
        if next_idx >= len(waypoints_ned):
            return (
                AgentProposal(
                    proposed_mode=MissionMode.LAND,
                    target_ned=(world.position_ned[0], world.position_ned[1], 0.0),
                    rationale=f"Reached final waypoint {waypoint_idx}; proposing LAND.",
                ),
                next_idx,
            )
        waypoint_idx = next_idx
        target = waypoints_ned[waypoint_idx]
    # Clamp target altitude to legal NED envelope [-50.0, -2.0] so arrival check never deadlocks on clamped waypoints
    clamped_z = max(-50.0, min(-2.0, target[2]))
    target = (target[0], target[1], clamped_z)

    # Check if direct segment crosses an NFZ -> compute A* detour
    start_2d = (world.position_ned[0], world.position_ned[1])
    target_2d = (target[0], target[1])
    if any(segment_intersects_polygon(start_2d, target_2d, poly) for poly in nfz_polygons) or world.obstacles_ned:
        detour = plan_detour_ned(
            world.position_ned,
            target,
            nfz_polygons,
            obstacles_ned=world.obstacles_ned,
        )
        if not detour:
            return (
                AgentProposal(
                    proposed_mode=MissionMode.AVOID_OR_HOLD,
                    target_ned=world.position_ned,
                    rationale="NFZ conflict detected and no safe A* detour found; holding position.",
                ),
                waypoint_idx,
            )
        next_pt = detour[0]
        return (
            AgentProposal(
                proposed_mode=MissionMode.TRANSIT,
                target_ned=next_pt,
                rationale=f"NFZ conflict detected; A* detouring via {next_pt}.",
            ),
            waypoint_idx,
        )

    return (
        AgentProposal(
            proposed_mode=MissionMode.TRANSIT,
            target_ned=target,
            rationale=f"Transiting to waypoint {waypoint_idx} {target}.",
        ),
        waypoint_idx,
    )
