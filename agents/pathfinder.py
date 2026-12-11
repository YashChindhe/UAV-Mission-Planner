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


def _is_blocked_3d(
    pt: tuple[float, float, float],
    nfz_polygons: Sequence[Polygon2D],
    obstacles_ned: Sequence[tuple[float, float, float, float]] = (),
    margin_m: float = 1.5,
) -> bool:
    """Check if a 3D NED point is inside any NFZ, within margin_m of an NFZ edge, or inside a 3D obstacle."""
    if _is_blocked((pt[0], pt[1]), nfz_polygons, margin_m=margin_m):
        return True
    for ox, oy, oz, r in obstacles_ned:
        if math.sqrt((pt[0] - ox) ** 2 + (pt[1] - oy) ** 2 + (pt[2] - oz) ** 2) <= (r + margin_m):
            return True
    return False


def plan_detour_ned(
    start_ned: tuple[float, float, float],
    goal_ned: tuple[float, float, float],
    nfz_polygons: Sequence[Polygon2D] = (),
    grid_step_m: float = 2.0,
    max_bound_m: float = 100.0,
    obstacles_ned: Sequence[tuple[float, float, float, float]] = (),
    min_z_ned: float = -50.0,
    max_z_ned: float = -2.0,
) -> list[tuple[float, float, float]]:
    """Compute a collision-free 3D A* path in NED around NFZs and 3D obstacles.

    Returns [] (fail-closed) if no valid path is found within bounds/iterations.
    """
    if not nfz_polygons and not obstacles_ned:
        return [goal_ned]

    sx = round(start_ned[0] / grid_step_m) * grid_step_m
    sy = round(start_ned[1] / grid_step_m) * grid_step_m
    sz = max(min_z_ned, min(max_z_ned, round(start_ned[2] / grid_step_m) * grid_step_m))
    gx = round(goal_ned[0] / grid_step_m) * grid_step_m
    gy = round(goal_ned[1] / grid_step_m) * grid_step_m
    gz = max(min_z_ned, min(max_z_ned, round(goal_ned[2] / grid_step_m) * grid_step_m))

    start_cell = (sx, sy, sz)
    goal_cell = (gx, gy, gz)
    if start_cell == goal_cell:
        return [goal_ned]

    neighbors = [
        (grid_step_m, 0.0, 0.0), (-grid_step_m, 0.0, 0.0),
        (0.0, grid_step_m, 0.0), (0.0, -grid_step_m, 0.0),
        (grid_step_m, grid_step_m, 0.0), (grid_step_m, -grid_step_m, 0.0),
        (-grid_step_m, grid_step_m, 0.0), (-grid_step_m, -grid_step_m, 0.0),
        (0.0, 0.0, grid_step_m), (0.0, 0.0, -grid_step_m),
    ]

    open_heap: list[tuple[float, tuple[float, float, float]]] = [(0.0, start_cell)]
    came_from: dict[tuple[float, float, float], tuple[float, float, float]] = {}
    g_score: dict[tuple[float, float, float], float] = {start_cell: 0.0}

    max_iters = 1200
    iters = 0
    while open_heap and iters < max_iters:
        iters += 1
        _, current = heapq.heappop(open_heap)
        if math.sqrt((current[0] - goal_cell[0]) ** 2 + (current[1] - goal_cell[1]) ** 2 + (current[2] - goal_cell[2]) ** 2) <= grid_step_m:
            path: list[tuple[float, float, float]] = [goal_ned]
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.reverse()
            return _smooth_path_3d(path, nfz_polygons, obstacles_ned)

        for dx, dy, dz in neighbors:
            nxt = (current[0] + dx, current[1] + dy, current[2] + dz)
            if abs(nxt[0]) > max_bound_m or abs(nxt[1]) > max_bound_m:
                continue
            if nxt[2] < min_z_ned or nxt[2] > max_z_ned:
                continue
            if _is_blocked_3d(nxt, nfz_polygons, obstacles_ned):
                continue
            if any(
                segment_intersects_polygon((current[0], current[1]), (nxt[0], nxt[1]), poly)
                for poly in nfz_polygons
            ):
                continue
            tentative_g = g_score[current] + math.sqrt(dx * dx + dy * dy + dz * dz)
            if tentative_g < g_score.get(nxt, float("inf")):
                came_from[nxt] = current
                g_score[nxt] = tentative_g
                h = math.sqrt((nxt[0] - goal_cell[0]) ** 2 + (nxt[1] - goal_cell[1]) ** 2 + (nxt[2] - goal_cell[2]) ** 2)
                heapq.heappush(open_heap, (tentative_g + h, nxt))

    # Fail-closed: never return [goal_ned] through an NFZ/obstacle
    return []


def _smooth_path_3d(
    path: list[tuple[float, float, float]],
    nfz_polygons: Sequence[Polygon2D],
    obstacles_ned: Sequence[tuple[float, float, float, float]],
) -> list[tuple[float, float, float]]:
    """Theta*-style line-of-sight string-pulling to remove unnecessary grid zig-zags."""
    if len(path) <= 2:
        return path
    smoothed = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1:
            p1, p2 = path[i], path[j]
            nfz_hit = any(segment_intersects_polygon((p1[0], p1[1]), (p2[0], p2[1]), poly) for poly in nfz_polygons)
            if not nfz_hit and not obstacles_ned:
                break
            j -= 1
        smoothed.append(path[j])
        i = j
    return smoothed
