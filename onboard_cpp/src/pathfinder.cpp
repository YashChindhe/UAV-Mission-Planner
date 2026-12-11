#include "uav/pathfinder.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <queue>

namespace uav {

namespace {
double point_to_segment_dist(const Point2D& pt, const Point2D& a, const Point2D& b) {
    const double vx = b[0] - a[0];
    const double vy = b[1] - a[1];
    const double wx = pt[0] - a[0];
    const double wy = pt[1] - a[1];
    const double len_sq = vx * vx + vy * vy;
    if (len_sq <= 1e-12) return std::hypot(wx, wy);
    const double t = std::clamp((wx * vx + wy * vy) / len_sq, 0.0, 1.0);
    return std::hypot(pt[0] - (a[0] + t * vx), pt[1] - (a[1] + t * vy));
}

bool segments_intersect(const Point2D& a, const Point2D& b, const Point2D& c, const Point2D& d) {
    auto ccw = [](const Point2D& p1, const Point2D& p2, const Point2D& p3) {
        return (p3[1] - p1[1]) * (p2[0] - p1[0]) - (p2[1] - p1[1]) * (p3[0] - p1[0]);
    };
    const double d1 = ccw(c, d, a);
    const double d2 = ccw(c, d, b);
    const double d3 = ccw(a, b, c);
    const double d4 = ccw(a, b, d);
    return (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
            ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)));
}

bool is_blocked(const Point2D& pt, const std::vector<Polygon2D>& nfzs, double margin_m = 1.5) {
    for (const auto& poly : nfzs) {
        if (point_in_polygon(pt, poly)) return true;
        const size_t n = poly.size();
        for (size_t i = 0; i < n; ++i) {
            if (point_to_segment_dist(pt, poly[i], poly[(i + 1) % n]) < margin_m) return true;
        }
    }
    return false;
}
}  // namespace

bool segment_intersects_polygon(const Point2D& a, const Point2D& b, const Polygon2D& poly) {
    if (point_in_polygon(a, poly) || point_in_polygon(b, poly)) return true;
    const size_t n = poly.size();
    if (n < 3) return false;
    for (size_t i = 0; i < n; ++i) {
        if (segments_intersect(a, b, poly[i], poly[(i + 1) % n])) return true;
    }
    return false;
}

std::vector<Vec3> plan_detour_ned(
    const Vec3& start_ned,
    const Vec3& goal_ned,
    const std::vector<Polygon2D>& nfz_polygons,
    double grid_step_m,
    double max_bound_m
) {
    if (nfz_polygons.empty()) return {goal_ned};

    auto snap = [grid_step_m](double v) {
        return std::round(v / grid_step_m) * grid_step_m;
    };
    const Point2D start_cell{snap(start_ned[0]), snap(start_ned[1])};
    const Point2D goal_cell{snap(goal_ned[0]), snap(goal_ned[1])};
    const double z = goal_ned[2];

    if (start_cell == goal_cell) return {goal_ned};

    const std::vector<Point2D> dirs{
        {grid_step_m, 0.0}, {-grid_step_m, 0.0},
        {0.0, grid_step_m}, {0.0, -grid_step_m},
        {grid_step_m, grid_step_m}, {grid_step_m, -grid_step_m},
        {-grid_step_m, grid_step_m}, {-grid_step_m, -grid_step_m},
    };

    using Node = std::pair<double, Point2D>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open_heap;
    std::map<Point2D, Point2D> came_from;
    std::map<Point2D, double> g_score;

    g_score[start_cell] = 0.0;
    open_heap.push({0.0, start_cell});

    int iters = 0;
    while (!open_heap.empty() && iters < 800) {
        ++iters;
        auto [_, current] = open_heap.top();
        open_heap.pop();

        if (std::hypot(current[0] - goal_cell[0], current[1] - goal_cell[1]) <= grid_step_m) {
            std::vector<Vec3> path{goal_ned};
            while (came_from.count(current)) {
                path.push_back({current[0], current[1], z});
                current = came_from[current];
            }
            std::reverse(path.begin(), path.end());
            return path;
        }

        for (const auto& d : dirs) {
            Point2D nxt{current[0] + d[0], current[1] + d[1]};
            if (std::abs(nxt[0]) > max_bound_m || std::abs(nxt[1]) > max_bound_m) continue;
            if (is_blocked(nxt, nfz_polygons)) continue;

            const double tentative_g = g_score[current] + std::hypot(d[0], d[1]);
            if (!g_score.count(nxt) || tentative_g < g_score[nxt]) {
                came_from[nxt] = current;
                g_score[nxt] = tentative_g;
                const double f = tentative_g + std::hypot(nxt[0] - goal_cell[0], nxt[1] - goal_cell[1]);
                open_heap.push({f, nxt});
            }
        }
    }
    return {};
}

}  // namespace uav
