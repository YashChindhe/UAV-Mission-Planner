"""Strict Pydantic v2 schemas for inter-agent and ROS 2 bridge communication."""

from enum import Enum
from typing import Optional
from pydantic import BaseModel, Field


class MissionMode(str, Enum):
    TAKEOFF = "TAKEOFF"
    TRANSIT = "TRANSIT"
    AVOID_OR_HOLD = "AVOID_OR_HOLD"
    RETURN_TO_LAUNCH = "RETURN_TO_LAUNCH"
    LAND = "LAND"


class LostLinkPolicy(str, Enum):
    HOLD = "HOLD"
    RTB = "RTB"
    CONTINUE = "CONTINUE"


class WorldState(BaseModel):
    """Structured telemetry & perception snapshot emitted by the ROS 2 bridge."""

    timestamp_ms: int = Field(..., ge=0)
    position_ned: tuple[float, float, float]
    velocity_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
    wind_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
    battery_pct: float = Field(..., ge=0.0, le=100.0)
    heartbeat_age_ms: int = Field(..., ge=0)
    ekf_healthy: bool = True
    gnss_spoof_detected: bool = False
    terrain_elevation_m: float = 0.0
    gps_position_wgs84: Optional[tuple[float, float, float]] = None
    gps_fix_type: int = 0
    gps_satellites: int = 0
    obstacles_ned: list[tuple[float, float, float, float]] = Field(default_factory=list)
    obstacle_detected: bool = False
    obstacle_distance_m: Optional[float] = Field(default=None, ge=0.0)
    perception_confidence: float = Field(default=1.0, ge=0.0, le=1.0)
    frame_drop_active: bool = False
    current_mode: MissionMode = MissionMode.TAKEOFF
    lost_link_policy: LostLinkPolicy = LostLinkPolicy.RTB


class AgentProposal(BaseModel):
    """Proposed mode transition and target setpoint from Planner/Interpreter."""

    proposed_mode: MissionMode
    target_ned: tuple[float, float, float]
    yaw_rad: float = 0.0
    rationale: str = Field(..., min_length=1)


class SafetyDecision(BaseModel):
    """Deterministic output of SafetyVerifier."""

    approved: bool
    enforced_mode: MissionMode
    enforced_target_ned: tuple[float, float, float]
    veto_reason: Optional[str] = None


class MissionCommand(BaseModel):
    """Concrete setpoint command sent from Executor to the ROS 2 bridge."""

    mode: MissionMode
    setpoint_ned: tuple[float, float, float]
    yaw_rad: float = 0.0
