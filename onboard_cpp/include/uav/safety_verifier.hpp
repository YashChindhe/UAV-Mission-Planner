#pragma once

#include <vector>
#include "uav/schemas.hpp"

namespace uav {

using Polygon2D = std::vector<Point2D>;

struct SafetyConfig {
    uint64_t max_heartbeat_age_ms{1500};
    double min_reserve_battery_pct{15.0};
    double battery_burn_pct_per_m{0.35};
    double min_altitude_ned_z{-2.0};
    double max_altitude_ned_z{-50.0};
    double max_geofence_radius_m{100.0};
};

double required_rtb_battery_pct(const Vec3& position_ned, const SafetyConfig& cfg = {});
bool point_in_polygon(const Point2D& pt, const Polygon2D& poly);

SafetyDecision verify_safety(
    const WorldState& world,
    const AgentProposal& proposal,
    const std::vector<Polygon2D>& nfz_polygons = {},
    const SafetyConfig& cfg = {}
);

}  // namespace uav
