#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace uav {

enum class MissionMode {
    TAKEOFF,
    TRANSIT,
    AVOID_OR_HOLD,
    RETURN_TO_LAUNCH,
    LAND
};

inline std::string to_string(MissionMode mode) {
    switch (mode) {
        case MissionMode::TAKEOFF: return "TAKEOFF";
        case MissionMode::TRANSIT: return "TRANSIT";
        case MissionMode::AVOID_OR_HOLD: return "AVOID_OR_HOLD";
        case MissionMode::RETURN_TO_LAUNCH: return "RETURN_TO_LAUNCH";
        case MissionMode::LAND: return "LAND";
    }
    return "UNKNOWN";
}

using Vec3 = std::array<double, 3>;
using Point2D = std::array<double, 2>;

enum class LostLinkPolicy {
    HOLD,
    RTB,
    CONTINUE
};

struct WorldState {
    uint64_t timestamp_ms{0};
    Vec3 position_ned{0.0, 0.0, 0.0};
    Vec3 velocity_ned{0.0, 0.0, 0.0};
    Vec3 wind_ned{0.0, 0.0, 0.0};
    double battery_pct{100.0};
    uint64_t heartbeat_age_ms{0};
    bool ekf_healthy{true};
    bool gnss_spoof_detected{false};
    double terrain_elevation_m{0.0};
    std::optional<Vec3> gps_position_wgs84{std::nullopt};
    int gps_fix_type{0};
    int gps_satellites{0};
    bool obstacle_detected{false};
    std::optional<double> obstacle_distance_m{std::nullopt};
    double perception_confidence{1.0};
    bool frame_drop_active{false};
    MissionMode current_mode{MissionMode::TAKEOFF};
    LostLinkPolicy lost_link_policy{LostLinkPolicy::RTB};
};

struct AgentProposal {
    MissionMode proposed_mode{MissionMode::TRANSIT};
    Vec3 target_ned{0.0, 0.0, -5.0};
    double yaw_rad{0.0};
    std::string rationale;
};

struct SafetyDecision {
    bool approved{false};
    MissionMode enforced_mode{MissionMode::AVOID_OR_HOLD};
    Vec3 enforced_target_ned{0.0, 0.0, -5.0};
    std::optional<std::string> veto_reason{std::nullopt};
};

struct MissionCommand {
    MissionMode mode{MissionMode::AVOID_OR_HOLD};
    Vec3 setpoint_ned{0.0, 0.0, -5.0};
    double yaw_rad{0.0};
};

}  // namespace uav
