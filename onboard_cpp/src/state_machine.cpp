#include "uav/state_machine.hpp"

namespace uav {

bool MissionStateMachine::can_transition(MissionMode target) const {
    if (mode_ == target) return true;
    switch (mode_) {
        case MissionMode::TAKEOFF:
            return target == MissionMode::TRANSIT ||
                   target == MissionMode::AVOID_OR_HOLD ||
                   target == MissionMode::RETURN_TO_LAUNCH ||
                   target == MissionMode::LAND;
        case MissionMode::TRANSIT:
            return target == MissionMode::AVOID_OR_HOLD ||
                   target == MissionMode::RETURN_TO_LAUNCH ||
                   target == MissionMode::LAND;
        case MissionMode::AVOID_OR_HOLD:
            return target == MissionMode::TRANSIT ||
                   target == MissionMode::RETURN_TO_LAUNCH ||
                   target == MissionMode::LAND;
        case MissionMode::RETURN_TO_LAUNCH:
            return target == MissionMode::LAND;
        case MissionMode::LAND:
            return false;
    }
    return false;
}

bool MissionStateMachine::transition(MissionMode target) {
    if (!can_transition(target)) return false;
    mode_ = target;
    return true;
}

}  // namespace uav
