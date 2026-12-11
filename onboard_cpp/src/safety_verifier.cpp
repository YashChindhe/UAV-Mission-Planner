#include "uav/safety_verifier.hpp"
#include "uav/pathfinder.hpp"
#include <algorithm>
#include <cmath>

namespace uav {

double required_rtb_battery_pct(const Vec3& position_ned, const SafetyConfig& cfg) {
    const double dist_home = std::hypot(position_ned[0], position_ned[1]);
    return cfg.min_reserve_battery_pct + dist_home * cfg.battery_burn_pct_per_m;
}

bool point_in_polygon(const Point2D& pt, const Polygon2D& poly) {
    const size_t n = poly.size();
    if (n < 3) return false;
    bool inside = false;
    double px1 = poly[0][0];
    double py1 = poly[0][1];
    for (size_t i = 1; i <= n; ++i) {
        const double px2 = poly[i % n][0];
        const double py2 = poly[i % n][1];
        if (std::min(py1, py2) < pt[1] && pt[1] <= std::max(py1, py2) &&
            pt[0] <= std::max(px1, px2)) {
            const double x_inters = (py1 != py2)
                ? (pt[1] - py1) * (px2 - px1) / (py2 - py1) + px1
                : px1;
            if (px1 == px2 || pt[0] <= x_inters) {
                inside = !inside;
            }
        }
        px1 = px2;
        py1 = py2;
    }
    return inside;
}

SafetyDecision verify_safety(
    const WorldState& world,
    const AgentProposal& proposal,
    const std::vector<Polygon2D>& nfz_polygons,
    const SafetyConfig& cfg
) {
    if (world.heartbeat_age_ms > cfg.max_heartbeat_age_ms) {
        return {false, MissionMode::AVOID_OR_HOLD, world.position_ned,
                "Heartbeat stale (> max_heartbeat_age_ms)"};
    }

    if ((!world.ekf_healthy || world.gnss_spoof_detected) &&
        proposal.proposed_mode == MissionMode::TRANSIT) {
        return {false, MissionMode::AVOID_OR_HOLD, world.position_ned,
                world.gnss_spoof_detected ? "GNSS spoofing detected during TRANSIT"
                                          : "EKF unhealthy during TRANSIT"};
    }

    const double bingo_pct = required_rtb_battery_pct(world.position_ned, cfg);
    if (world.battery_pct < bingo_pct &&
        proposal.proposed_mode != MissionMode::RETURN_TO_LAUNCH &&
        proposal.proposed_mode != MissionMode::LAND) {
        const Vec3 home_target{0.0, 0.0, std::min(world.position_ned[2], cfg.min_altitude_ned_z)};
        auto rtb_path = plan_detour_ned(world.position_ned, home_target, nfz_polygons);
        const Vec3 enforced_rtb = rtb_path.empty() ? world.position_ned : rtb_path.front();
        return {false, MissionMode::RETURN_TO_LAUNCH, enforced_rtb,
                "Bingo-Fuel RTB triggered"};
    }

    if (world.frame_drop_active && proposal.proposed_mode == MissionMode::TRANSIT) {
        return {false, MissionMode::AVOID_OR_HOLD, world.position_ned,
                "Perception frame-drop active during TRANSIT"};
    }

    const auto& [tx, ty, tz] = proposal.target_ned;
    if (std::hypot(tx, ty) > cfg.max_geofence_radius_m) {
        return {false, MissionMode::AVOID_OR_HOLD, world.position_ned,
                "Target exceeds 3D geofence radius"};
    }

    const Point2D start_2d{world.position_ned[0], world.position_ned[1]};
    for (const auto& poly : nfz_polygons) {
        if (point_in_polygon({tx, ty}, poly) || segment_intersects_polygon(start_2d, {tx, ty}, poly)) {
            return {false, MissionMode::AVOID_OR_HOLD, world.position_ned,
                    "Path/Target intersects No-Fly Zone"};
        }
    }

    const double effective_floor_z = cfg.min_altitude_ned_z - world.terrain_elevation_m;
    if (proposal.proposed_mode == MissionMode::TRANSIT ||
        proposal.proposed_mode == MissionMode::AVOID_OR_HOLD) {
        if (tz > effective_floor_z) {
            return {false, proposal.proposed_mode, {tx, ty, effective_floor_z},
                    "Target altitude violates terrain-adjusted floor; clamped"};
        }
        if (tz < cfg.max_altitude_ned_z) {
            return {false, proposal.proposed_mode, {tx, ty, cfg.max_altitude_ned_z},
                    "Target altitude violates ceiling; clamped"};
        }
    }

    return {true, proposal.proposed_mode, proposal.target_ned, std::nullopt};
}

}  // namespace uav
