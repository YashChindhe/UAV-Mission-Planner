#pragma once

#include <string>
#include <vector>
#include "uav/safety_verifier.hpp"
#include "uav/schemas.hpp"
#include "uav/state_machine.hpp"

namespace uav {

struct OrchestratorStepResult {
    MissionCommand command;
    size_t next_waypoint_idx{0};
    double bingo_fuel_pct{15.0};
    std::vector<std::string> reasoning_log;
};

class AgentOrchestrator {
public:
    OrchestratorStepResult step(
        const WorldState& world,
        const std::vector<Vec3>& waypoints_ned,
        size_t waypoint_idx,
        const std::vector<Polygon2D>& nfz_polygons,
        const SafetyConfig& cfg = {}
    );
};

}  // namespace uav
