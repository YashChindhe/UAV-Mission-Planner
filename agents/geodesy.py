"""WGS84 geodetic to local NED (North, East, Down) coordinate conversion."""

import math

_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)


def wgs84_to_ned(
    lat_deg: float,
    lon_deg: float,
    alt_msl_m: float,
    origin_lat_deg: float,
    origin_lon_deg: float,
    origin_alt_msl_m: float = 0.0,
) -> tuple[float, float, float]:
    """Convert WGS84 (lat, lon, alt_msl) to local tangent-plane NED (meters)."""
    lat0 = math.radians(origin_lat_deg)
    d_lat = math.radians(lat_deg - origin_lat_deg)
    d_lon = math.radians(lon_deg - origin_lon_deg)

    sin_lat0 = math.sin(lat0)
    denom = math.sqrt(1.0 - _WGS84_E2 * sin_lat0 * sin_lat0)
    r_n = _WGS84_A / denom
    r_m = _WGS84_A * (1.0 - _WGS84_E2) / (denom ** 3)

    north_m = d_lat * r_m
    east_m = d_lon * r_n * math.cos(lat0)
    down_m = -(alt_msl_m - origin_alt_msl_m)
    return (round(north_m, 3), round(east_m, 3), round(down_m, 3))
