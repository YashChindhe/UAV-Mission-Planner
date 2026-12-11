"""Perception-Interpreter Agent: converts WorldState perception into threat/go-no-go signal."""

import math
from agents.schemas import AgentProposal, MissionMode, WorldState

OBSTACLE_CLEARANCE_M = 4.0
MAX_DECEL_MPS2 = 2.5


def interpret_perception(world: WorldState, proposal: AgentProposal) -> AgentProposal:
    """Evaluate obstacle, braking-distance, & confidence signals; propose AVOID_OR_HOLD on close threat."""
    if world.frame_drop_active:
        return AgentProposal(
            proposed_mode=MissionMode.AVOID_OR_HOLD,
            target_ned=world.position_ned,
            yaw_rad=proposal.yaw_rad,
            rationale="Perception frame-drop active; holding position.",
        )

    speed = math.hypot(world.velocity_ned[0], world.velocity_ned[1])
    dynamic_clearance_m = max(OBSTACLE_CLEARANCE_M, (speed * speed) / (2.0 * MAX_DECEL_MPS2) + 1.5)

    if (
        world.obstacle_detected
        and world.obstacle_distance_m is not None
        and world.obstacle_distance_m < dynamic_clearance_m
        and world.perception_confidence >= 0.5
    ):
        # Step perpendicular to intended transit vector (or hold if stationary)
        dx = proposal.target_ned[0] - world.position_ned[0]
        dy = proposal.target_ned[1] - world.position_ned[1]
        norm = math.hypot(dx, dy)
        if norm > 1e-3:
            perp_n, perp_e = -dy / norm * 2.0, dx / norm * 2.0
        else:
            perp_n, perp_e = 0.0, 0.0
        avoid_target = (
            world.position_ned[0] + perp_n,
            world.position_ned[1] + perp_e,
            min(world.position_ned[2], -3.0),
        )
        return AgentProposal(
            proposed_mode=MissionMode.AVOID_OR_HOLD,
            target_ned=avoid_target,
            yaw_rad=proposal.yaw_rad,
            rationale=(
                f"Obstacle at {world.obstacle_distance_m:.1f}m < {dynamic_clearance_m:.1f}m "
                f"(conf={world.perception_confidence:.2f}); proposing perpendicular AVOID_OR_HOLD."
            ),
        )

    return proposal
