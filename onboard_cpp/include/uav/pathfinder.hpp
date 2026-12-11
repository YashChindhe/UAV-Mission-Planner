#pragma once

#include <vector>
#include "uav/safety_verifier.hpp"
#include "uav/schemas.hpp"

namespace uav {

bool segment_intersects_polygon(const Point2D& a, const Point2D& b, const Polygon2D& poly);

std::vector<Vec3> plan_detour_ned(
    const Vec3& start_ned,
    const Vec3& goal_ned,
    const std::vector<Polygon2D>& nfz_polygons,
    double grid_step_m = 2.0,
    double max_bound_m = 100.0
);

}  // namespace uav
