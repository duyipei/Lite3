"""WGS84 geodetic <-> ECEF <-> local ENU conversions (numpy only)."""
import math
import numpy as np

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)
WGS84_B = WGS84_A * (1.0 - WGS84_F)
WGS84_REFERENCE_EPOCH = '2005.0'  # service-marked reference epoch (from RTK config)


def _check_geodetic(lat_deg, lon_deg):
    lat = float(lat_deg)
    lon = float(lon_deg)
    if not (math.isfinite(lat) and math.isfinite(lon)):
        raise ValueError('non-finite latitude/longitude')
    if lat < -90.0 or lat > 90.0:
        raise ValueError('latitude out of range: %r' % lat)
    if lon < -180.0 or lon > 180.0:
        raise ValueError('longitude out of range: %r' % lon)
    return lat, lon


def geodetic_to_ecef(lat_deg, lon_deg, height_m):
    lat, lon = _check_geodetic(lat_deg, lon_deg)
    h = float(height_m)
    if not math.isfinite(h):
        raise ValueError('non-finite height')
    phi = math.radians(lat)
    lam = math.radians(lon)
    sin_phi = math.sin(phi)
    cos_phi = math.cos(phi)
    N = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_phi * sin_phi)
    x = (N + h) * cos_phi * math.cos(lam)
    y = (N + h) * cos_phi * math.sin(lam)
    z = (N * (1.0 - WGS84_E2) + h) * sin_phi
    return np.array([x, y, z], dtype=float)


def ecef_to_geodetic(ecef):
    x, y, z = [float(v) for v in np.asarray(ecef, dtype=float).reshape(3)]
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    if p < 1e-9:
        lat = math.copysign(math.pi / 2.0, z)
        h = abs(z) - WGS84_B
        return math.degrees(lat), math.degrees(lon), h
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    for _ in range(12):
        sin_lat = math.sin(lat)
        N = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        h = p / math.cos(lat) - N if abs(math.cos(lat)) > 1e-12 else abs(z) / abs(sin_lat) - N * (1.0 - WGS84_E2)
        new_lat = math.atan2(z + WGS84_E2 * N * sin_lat, p)
        if abs(new_lat - lat) < 1e-14:
            lat = new_lat
            break
        lat = new_lat
    sin_lat = math.sin(lat)
    N = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    h = p / math.cos(lat) - N if abs(math.cos(lat)) > 1e-12 else abs(z) / abs(sin_lat) - N * (1.0 - WGS84_E2)
    return math.degrees(lat), math.degrees(lon), h


def ecef_to_enu_rotation(lat_deg, lon_deg):
    """Rotation matrix R_enu_ecef mapping ECEF vectors to local ENU."""
    lat, lon = _check_geodetic(lat_deg, lon_deg)
    phi = math.radians(lat)
    lam = math.radians(lon)
    sin_phi, cos_phi = math.sin(phi), math.cos(phi)
    sin_lam, cos_lam = math.sin(lam), math.cos(lam)
    return np.array([
        [-sin_lam, cos_lam, 0.0],
        [-sin_phi * cos_lam, -sin_phi * sin_lam, cos_phi],
        [cos_phi * cos_lam, cos_phi * sin_lam, sin_phi],
    ], dtype=float)


def ecef_to_enu(ecef, origin_geodetic):
    lat0, lon0, h0 = origin_geodetic
    origin_ecef = geodetic_to_ecef(lat0, lon0, h0)
    delta = np.asarray(ecef, dtype=float).reshape(3) - origin_ecef
    return ecef_to_enu_rotation(lat0, lon0) @ delta


def enu_to_ecef(enu, origin_geodetic):
    lat0, lon0, h0 = origin_geodetic
    origin_ecef = geodetic_to_ecef(lat0, lon0, h0)
    R = ecef_to_enu_rotation(lat0, lon0)
    return origin_ecef + R.T @ np.asarray(enu, dtype=float).reshape(3)


def geodetic_to_enu(lat_deg, lon_deg, height_m, origin_geodetic):
    return ecef_to_enu(geodetic_to_ecef(lat_deg, lon_deg, height_m), origin_geodetic)


def enu_to_geodetic(enu, origin_geodetic):
    return ecef_to_geodetic(enu_to_ecef(enu, origin_geodetic))
