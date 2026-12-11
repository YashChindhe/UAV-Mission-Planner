"""Executor Agent: converts verified SafetyDecision into concrete MissionCommand."""

from agents.schemas import MissionCommand, SafetyDecision


def execute_decision(decision: SafetyDecision, yaw_rad: float = 0.0) -> MissionCommand:
    """Produce the final MissionCommand sent to the ROS 2 bridge."""
    return MissionCommand(
        mode=decision.enforced_mode,
        setpoint_ned=decision.enforced_target_ned,
        yaw_rad=yaw_rad,
    )
