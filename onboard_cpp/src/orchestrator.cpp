#include "uav/orchestrator.hpp"
#include <cmath>
#include <sstream>
#include "uav/pathfinder.hpp"
#include "uav/slm_client.hpp"

namespace uav {

namespace {
double dist_ned(const Vec3& a, const Vec3& b) {
    return std::sqrt(
        (a[0] - b[0]) * (a[0] - b[0]) +
        (a[1] - b[1]) * (a[1] - b[1]) +
        (a[2] - b[2]) * (a[2] - b[2])
    );
}
}  // namespace

OrchestratorStepResult AgentOrchestrator::step(
    const WorldState& world,
    const std::vector<Vec3>& waypoints_ned,
    size_t waypoint_idx,
    const std::vector<Polygon2D>& nfz_polygons,
    const SafetyConfig& cfg
) {
    std::vector<std::string> log;
    AgentProposal proposal;

    // 1. Planner Agent
    if (waypoints_ned.empty() || waypoint_idx >= waypoints_ned.size()) {
        proposal = {MissionMode::LAND, {world.position_ned[0], world.position_ned[1], 0.0}, 0.0,
                    "All waypoints reached; proposing LAND."};
    } else {
        Vec3 target = waypoints_ned[waypoint_idx];
        target[2] = std::max(cfg.max_altitude_ned_z, std::min(cfg.min_altitude_ned_z, target[2]));
        if (world.current_mode == MissionMode::TAKEOFF &&
            std::abs(world.position_ned[2] - target[2]) > 1.0) {
            proposal = {MissionMode::TAKEOFF,
                        {world.position_ned[0], world.position_ned[1], target[2]},
                        0.0,
                        "Climbing to takeoff altitude."};
        } else {
            if (dist_ned(world.position_ned, target) <= 1.5) {
                ++waypoint_idx;
                if (waypoint_idx >= waypoints_ned.size()) {
                    proposal = {MissionMode::LAND,
                                {world.position_ned[0], world.position_ned[1], 0.0},
                                0.0,
                                "Reached final waypoint; proposing LAND."};
                } else {
                    target = waypoints_ned[waypoint_idx];
                }
            }
            if (proposal.proposed_mode != MissionMode::LAND) {
                bool nfz_hit = false;
                for (double t : {0.2, 0.4, 0.6, 0.8, 1.0}) {
                    Point2D sample{
                        world.position_ned[0] + t * (target[0] - world.position_ned[0]),
                        world.position_ned[1] + t * (target[1] - world.position_ned[1])
                    };
                    for (const auto& poly : nfz_polygons) {
                        if (point_in_polygon(sample, poly)) {
                            nfz_hit = true;
                            break;
                        }
                    }
                    if (nfz_hit) break;
                }
                if (nfz_hit) {
                    auto detour = plan_detour_ned(world.position_ned, target, nfz_polygons);
                    if (detour.empty()) {
                        proposal = {MissionMode::AVOID_OR_HOLD, world.position_ned, 0.0,
                                    "NFZ conflict detected and no safe A* detour; holding."};
                    } else {
                        proposal = {MissionMode::TRANSIT, detour.front(), 0.0,
                                    "NFZ conflict detected; A* detouring."};
                    }
                } else {
                    proposal = {MissionMode::TRANSIT, target, 0.0,
                                "Transiting to waypoint."};
                }
            }
        }
    }
    log.push_back("[C++ Planner] " + proposal.rationale);

    // 2. Perception-Interpreter Agent
    if (world.frame_drop_active) {
        proposal.proposed_mode = MissionMode::AVOID_OR_HOLD;
        proposal.target_ned = world.position_ned;
        proposal.rationale = "Perception frame-drop active; holding position.";
        log.push_back("[C++ Perception] " + proposal.rationale);
    }

    // 3. Deterministic Safety Verifier (strictly non-blocking; zero SLM/network I/O)
    SafetyDecision decision = verify_safety(world, proposal, nfz_polygons, cfg);
    if (!decision.approved) {
        log.push_back("[C++ SafetyVerifier VETO] " + decision.veto_reason.value_or("Vetoed"));
    } else {
        log.push_back("[C++ SafetyVerifier] Approved " + to_string(decision.enforced_mode));
    }

    // 4. Explicit State Machine
    MissionStateMachine sm(world.current_mode);
    MissionMode enforced = decision.enforced_mode;
    if (!sm.transition(enforced)) {
        enforced = sm.current_mode();
        log.push_back("[C++ StateMachine BLOCKED] Holding " + to_string(enforced));
    }

    // 5. Executor Agent
    MissionCommand cmd{enforced, decision.enforced_target_ned, proposal.yaw_rad};
    std::ostringstream oss;
    oss << "[C++ Executor] " << to_string(cmd.mode) << " -> ("
        << cmd.setpoint_ned[0] << ", " << cmd.setpoint_ned[1] << ", " << cmd.setpoint_ned[2] << ")";
    log.push_back(oss.str());

    return {cmd, waypoint_idx, required_rtb_battery_pct(world.position_ned, cfg), log};
}

}  // namespace uav
