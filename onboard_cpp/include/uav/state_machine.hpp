#pragma once

#include "uav/schemas.hpp"

namespace uav {

class MissionStateMachine {
public:
    explicit MissionStateMachine(MissionMode initial = MissionMode::TAKEOFF)
        : mode_(initial) {}

    MissionMode current_mode() const { return mode_; }
    bool can_transition(MissionMode target) const;
    bool transition(MissionMode target);

private:
    MissionMode mode_;
};

}  // namespace uav
