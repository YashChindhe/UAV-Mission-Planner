"""2D A* Tactical Pathfinder in NED (North, East) around NFZ polygons and obstacles."""

import heapq
import math
from typing import Sequence
from agents.safety_verifier import Point2D, Polygon2D, _point_in_polygon


def _point_to_segment_dist(pt: Point2D, a: Point2D, b: Point2D) -> float:
    """Exact 2D Euclidean distance from point pt to line segment a-b."""
    vx, vy = b[0] - a[0], b[1] - a[1]
    wx, wy = pt[0] - a[0], pt[1] - a[1]
    seg_len_sq = vx * vx + vy * vy
    if seg_len_sq <= 1e-12:
        return math.hypot(wx, wy)
    t = max(0.0, min(1.0, (wx * vx + wy * vy) / seg_len_sq))
    proj_x = a[0] + t * vx
    proj_y = a[1] + t * vy
    return math.hypot(pt[0] - proj_x, pt[1] - proj_y)


def _segments_intersect(a: Point2D, b: Point2D, c: Point2D, d: Point2D) -> bool:
    """Return True if 2D segments a-b and c-d intersect."""
    def _ccw(p1: Point2D, p2: Point2D, p3: Point2D) -> float:
        return (p3[1] - p1[1]) * (p2[0] - p1[0]) - (p2[1] - p1[1]) * (p3[0] - p1[0])

    d1 = _ccw(c, d, a)
    d2 = _ccw(c, d, b)
    d3 = _ccw(a, b, c)
    d4 = _ccw(a, b, d)
    if ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and (
        (d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0)
    ):
        return True
    return False


def segment_intersects_polygon(a: Point2D, b: Point2D, polygon: Polygon2D) -> bool:
    """Return True if 2D segment a-b enters or crosses polygon."""
    if _point_in_polygon(a, polygon) or _point_in_polygon(b, polygon):
        return True
    n = len(polygon)
    if n < 3:
        return False
    for i in range(n):
        if _segments_intersect(a, b, polygon[i], polygon[(i + 1) % n]):
            return True
    return False


def _is_blocked(pt: Point2D, nfz_polygons: Sequence[Polygon2D], margin_m: float = 1.5) -> bool:
    """Check if a 2D point is inside any NFZ or within margin_m of any NFZ edge."""
    for poly in nfz_polygons:
        if _point_in_polygon(pt, poly):
            return True
        n = len(poly)
        for i in range(n):
            if _point_to_segment_dist(pt, poly[i], poly[(i + 1) % n]) < margin_m:
                return True
    return False


def plan_detour_ned(
    start_ned: tuple[float, float, float],
    goal_ned: tuple[float, float, float],
    nfz_polygons: Sequence[Polygon2D] = (),
    grid_step_m: float = 2.0,
    max_bound_m: float = 100.0,
) -> list[tuple[float, float, float]]:
    """Compute a collision-free 2D A* path (preserving goal altitude z) around NFZs.

    Returns [] (fail-closed) if no valid path is found within bounds/iterations.
    """
    if not nfz_polygons:
        return [goal_ned]

    sx = round(start_ned[0] / grid_step_m) * grid_step_m
    sy = round(start_ned[1] / grid_step_m) * grid_step_m
    gx = round(goal_ned[0] / grid_step_m) * grid_step_m
    gy = round(goal_ned[1] / grid_step_m) * grid_step_m
    z = goal_ned[2]

    start_cell = (sx, sy)
    goal_cell = (gx, gy)
    if start_cell == goal_cell:
        return [goal_ned]

    neighbors = [
        (grid_step_m, 0.0), (-grid_step_m, 0.0),
        (0.0, grid_step_m), (0.0, -grid_step_m),
        (grid_step_m, grid_step_m), (grid_step_m, -grid_step_m),
        (-grid_step_m, grid_step_m), (-grid_step_m, -grid_step_m),
    ]

    open_heap: list[tuple[float, Point2D]] = [(0.0, start_cell)]
    came_from: dict[Point2D, Point2D] = {}
    g_score: dict[Point2D, float] = {start_cell: 0.0}

    max_iters = 800
    iters = 0
    while open_heap and iters < max_iters:
        iters += 1
        _, current = heapq.heappop(open_heap)
        if math.hypot(current[0] - goal_cell[0], current[1] - goal_cell[1]) <= grid_step_m:
            path: list[tuple[float, float, float]] = [goal_ned]
            while current in came_from:
                path.append((current[0], current[1], z))
                current = came_from[current]
            path.reverse()
            return path

        for dx, dy in neighbors:
            nxt = (current[0] + dx, current[1] + dy)
            if abs(nxt[0]) > max_bound_m or abs(nxt[1]) > max_bound_m:
                continue
            if _is_blocked(nxt, nfz_polygons):
                continue
            tentative_g = g_score[current] + math.hypot(dx, dy)
            if tentative_g < g_score.get(nxt, float("inf")):
                came_from[nxt] = current
                g_score[nxt] = tentative_g
                f = tentative_g + math.hypot(nxt[0] - goal_cell[0], nxt[1] - goal_cell[1])
                heapq.heappush(open_heap, (f, nxt))

    # Fail-closed: never return [goal_ned] through an NFZ
    return []
