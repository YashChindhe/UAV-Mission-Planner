"""Terrain elevation (DTED/SRTM-style) grid loader with bilinear interpolation."""

import math
from typing import Sequence


class TerrainMap:
    """2D elevation grid in local NED (meters) with bilinear interpolation."""

    def __init__(
        self,
        origin_n: float = 0.0,
        origin_e: float = 0.0,
        cell_size_m: float = 10.0,
        grid: Sequence[Sequence[float]] = ((0.0,),),
    ) -> None:
        self.origin_n = origin_n
        self.origin_e = origin_e
        self.cell_size_m = max(0.1, cell_size_m)
        self.grid = [list(row) for row in grid]
        self.rows = len(self.grid)
        self.cols = len(self.grid[0]) if self.rows > 0 else 0

    def get_elevation_ned(self, n: float, e: float) -> float:
        """Return interpolated terrain elevation (meters above home datum) at (n, e)."""
        if self.rows == 0 or self.cols == 0:
            return 0.0
        fi = (n - self.origin_n) / self.cell_size_m
        fj = (e - self.origin_e) / self.cell_size_m
        i0 = max(0, min(self.rows - 1, int(math.floor(fi))))
        j0 = max(0, min(self.cols - 1, int(math.floor(fj))))
        i1 = min(self.rows - 1, i0 + 1)
        j1 = min(self.cols - 1, j0 + 1)
        di = max(0.0, min(1.0, fi - i0))
        dj = max(0.0, min(1.0, fj - j0))
        z00 = self.grid[i0][j0]
        z01 = self.grid[i0][j1]
        z10 = self.grid[i1][j0]
        z11 = self.grid[i1][j1]
        return round(
            z00 * (1 - di) * (1 - dj)
            + z01 * (1 - di) * dj
            + z10 * di * (1 - dj)
            + z11 * di * dj,
            3,
        )
