"""Explicit deterministic mission state machine.

Agents may only PROPOSE transitions; this state machine enforces legality.
"""

from agents.schemas import MissionMode


class TransitionError(ValueError):
    """Raised when an illegal mission mode transition is attempted."""


LEGAL_TRANSITIONS: dict[MissionMode, set[MissionMode]] = {
    MissionMode.TAKEOFF: {
        MissionMode.TAKEOFF,
        MissionMode.TRANSIT,
        MissionMode.AVOID_OR_HOLD,
        MissionMode.RETURN_TO_LAUNCH,
        MissionMode.LAND,
    },
    MissionMode.TRANSIT: {
        MissionMode.TRANSIT,
        MissionMode.AVOID_OR_HOLD,
        MissionMode.RETURN_TO_LAUNCH,
        MissionMode.LAND,
    },
    MissionMode.AVOID_OR_HOLD: {
        MissionMode.AVOID_OR_HOLD,
        MissionMode.TRANSIT,
        MissionMode.RETURN_TO_LAUNCH,
        MissionMode.LAND,
    },
    MissionMode.RETURN_TO_LAUNCH: {
        MissionMode.RETURN_TO_LAUNCH,
        MissionMode.LAND,
    },
    MissionMode.LAND: {
        MissionMode.LAND,
    },
}


class MissionStateMachine:
    """Enforces legal mode transitions outside the LLM agent graph."""

    def __init__(self, initial_mode: MissionMode = MissionMode.TAKEOFF) -> None:
        self._mode = initial_mode

    @property
    def current_mode(self) -> MissionMode:
        return self._mode

    def can_transition(self, target: MissionMode) -> bool:
        return target in LEGAL_TRANSITIONS[self._mode]

    def transition(self, target: MissionMode) -> MissionMode:
        if not self.can_transition(target):
            raise TransitionError(
                f"Illegal transition: {self._mode.value} -> {target.value}"
            )
        self._mode = target
        return self._mode
