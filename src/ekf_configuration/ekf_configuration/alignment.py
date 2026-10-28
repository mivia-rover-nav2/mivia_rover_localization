"""
UWB map <-> GNSS alignment math (no ROS dependencies).

The UWB map frame is defined by how the anchors were deployed, so its origin
and orientation relative to the Earth are unknown. Given the same stretch of
trajectory seen by both systems - UWB positions u_i in the map frame and GNSS
positions g_i converted to a local East-North frame - this module estimates
the 2D rigid transform that maps one onto the other:

    u_i ~= R(theta) g_i + t

and turns it into the datum navsat_transform_node expects: the lat/lon of the
map origin plus the ENU heading of the map's X axis.

Local East-North coordinates are a tangent plane at a reference point (exact
ECEF rotation, WGS84), which is accurate to well under a centimetre over the
few hundred metres a rover covers.
"""

from dataclasses import dataclass
import math

import numpy as np


# WGS84 ellipsoid
_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)


@dataclass
class AlignmentResult:
    """ENU -> map transform: u = R(theta) g + t."""

    theta: float          # rad, rotation from ENU to map (CCW)
    tx: float             # m, map coordinates of the ENU reference point
    ty: float
    rms_residual: float   # m, weighted RMS of u - (R g + t), per axis
    max_residual: float   # m, largest |u - (R g + t)|
    normalized_residual: float  # residuals / their stated sigmas: ~1 when consistent
    sigma_theta: float    # rad, 1-sigma estimate from the point weights and spread
    n_points: int
    path_length: float    # m, along the GNSS track


# ---- geodetic <-> local East-North-Up ----

def _geodetic_to_ecef(lat_deg, lon_deg, alt):
    lat = np.radians(lat_deg)
    lon = np.radians(lon_deg)
    sin_lat = np.sin(lat)
    n = _WGS84_A / np.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
    x = (n + alt) * np.cos(lat) * np.cos(lon)
    y = (n + alt) * np.cos(lat) * np.sin(lon)
    z = (n * (1.0 - _WGS84_E2) + alt) * sin_lat
    return x, y, z


def _ecef_to_geodetic(x, y, z):
    # Bowring's method followed by two fixed-point refinements: sub-millimetre
    # for points near the Earth's surface.
    lon = np.arctan2(y, x)
    p = np.hypot(x, y)
    lat = np.arctan2(z, p * (1.0 - _WGS84_E2))
    for _ in range(3):
        sin_lat = np.sin(lat)
        n = _WGS84_A / np.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
        alt = p / np.cos(lat) - n
        lat = np.arctan2(z, p * (1.0 - _WGS84_E2 * n / (n + alt)))
    sin_lat = np.sin(lat)
    n = _WGS84_A / np.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
    alt = p / np.cos(lat) - n
    return np.degrees(lat), np.degrees(lon), alt


def _enu_rotation(lat0_deg, lon0_deg):
    lat0 = math.radians(lat0_deg)
    lon0 = math.radians(lon0_deg)
    sl, cl = math.sin(lat0), math.cos(lat0)
    so, co = math.sin(lon0), math.cos(lon0)
    # Rows: East, North, Up expressed in ECEF.
    return np.array([
        [-so, co, 0.0],
        [-sl * co, -sl * so, cl],
        [cl * co, cl * so, sl],
    ])


def geodetic_to_enu(lat_deg, lon_deg, alt, lat0_deg, lon0_deg, alt0):
    """Geodetic (deg, deg, m) -> East, North, Up (m) around a reference point."""
    lat, lon, h = np.broadcast_arrays(np.asarray(lat_deg, float), np.asarray(lon_deg, float),
                                      np.asarray(alt, float))
    x, y, z = _geodetic_to_ecef(lat, lon, h)
    x0, y0, z0 = _geodetic_to_ecef(lat0_deg, lon0_deg, alt0)
    d = np.stack([x - x0, y - y0, z - z0])
    e, n, u = _enu_rotation(lat0_deg, lon0_deg) @ d.reshape(3, -1)
    return e.reshape(lat.shape), n.reshape(lat.shape), u.reshape(lat.shape)


def enu_to_geodetic(east, north, up, lat0_deg, lon0_deg, alt0):
    """East, North, Up (m) around a reference point -> geodetic (deg, deg, m)."""
    e, n, u = np.broadcast_arrays(np.asarray(east, float), np.asarray(north, float),
                                  np.asarray(up, float))
    d = _enu_rotation(lat0_deg, lon0_deg).T @ np.stack([e, n, u]).reshape(3, -1)
    x0, y0, z0 = _geodetic_to_ecef(lat0_deg, lon0_deg, alt0)
    lat, lon, alt = _ecef_to_geodetic(d[0] + x0, d[1] + y0, d[2] + z0)
    return lat.reshape(e.shape), lon.reshape(e.shape), alt.reshape(e.shape)


# ---- rigid 2D alignment ----

def path_length(points):
    """Length (m) of the polyline through an (N, 2) array of points."""
    points = np.asarray(points, float)
    if len(points) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(points, axis=0), axis=1)))


def fit_rigid_2d(enu_xy, map_xy, sigmas=None):
    """
    Weighted least-squares fit of map_xy ~= R(theta) enu_xy + t (2D Kabsch).

    enu_xy, map_xy: (N, 2) arrays of matched points, N >= 2.
    sigmas: optional (N,) 1-sigma position uncertainty per pair (m); points
    are weighted by 1/sigma^2. Without it all points weigh the same and
    sigma_theta is reported from the residuals.
    """
    g = np.asarray(enu_xy, float)
    u = np.asarray(map_xy, float)
    if g.shape != u.shape or g.ndim != 2 or g.shape[1] != 2:
        raise ValueError("enu_xy and map_xy must be matching (N, 2) arrays")
    if len(g) < 2:
        raise ValueError("at least two point pairs are needed")

    if sigmas is None:
        w = np.ones(len(g))
    else:
        s = np.asarray(sigmas, float)
        if s.shape != (len(g),) or np.any(s <= 0.0):
            raise ValueError("sigmas must be (N,) and strictly positive")
        w = 1.0 / (s * s)

    g_bar = np.average(g, axis=0, weights=w)
    u_bar = np.average(u, axis=0, weights=w)
    gc = g - g_bar
    uc = u - u_bar

    cross = np.sum(w * (gc[:, 0] * uc[:, 1] - gc[:, 1] * uc[:, 0]))
    dot = np.sum(w * (gc[:, 0] * uc[:, 0] + gc[:, 1] * uc[:, 1]))
    spread = np.sum(w * np.sum(gc * gc, axis=1))
    if spread <= 0.0:
        raise ValueError("the GNSS points do not span any distance")

    theta = math.atan2(cross, dot)
    rot = _rot(theta)
    t = u_bar - rot @ g_bar

    residuals = np.linalg.norm(u - (g @ rot.T + t), axis=1)
    # Per axis, so that it compares directly with a per-axis sigma: a perfect
    # fit on points with 0.3 m of noise per axis gives ~0.3 here (0.42 as a
    # 2D distance).
    rms = float(math.sqrt(np.sum(w * residuals ** 2) / np.sum(w) / 2.0))
    # Chi-square style consistency: sum of squared residuals in units of the
    # stated sigmas over the degrees of freedom (2N - 3). ~1 when the sigmas are
    # honest and the two tracks are the same rigid shape; well above 1 when
    # they are not (multipath, wrong anchor coordinates, a moved anchor).
    dof = max(2 * len(g) - 3, 1)
    normalized = (float(math.sqrt(np.sum(w * residuals ** 2) / dof))
                  if sigmas is not None else float("nan"))

    # Small-angle 1-sigma of theta: var(theta) ~= 1 / sum(w_i |g_i - g_bar|^2)
    # with w = 1/sigma^2. Without sigmas, scale by the observed residual
    # variance (per axis) instead.
    if sigmas is None:
        dof = max(2 * len(g) - 3, 1)
        sigma_point2 = float(np.sum(residuals ** 2)) / dof
        sigma_theta = math.sqrt(sigma_point2 / spread)
    else:
        sigma_theta = math.sqrt(1.0 / spread)

    return AlignmentResult(
        theta=theta,
        tx=float(t[0]),
        ty=float(t[1]),
        rms_residual=rms,
        max_residual=float(np.max(residuals)),
        normalized_residual=normalized,
        sigma_theta=sigma_theta,
        n_points=len(g),
        path_length=path_length(g),
    )


def _rot(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def enu_to_map(result, enu_xy):
    """Apply a fitted transform to (N, 2) ENU points."""
    return np.asarray(enu_xy, float) @ _rot(result.theta).T + np.array([result.tx, result.ty])


def map_to_enu(result, map_xy):
    """Inverse of enu_to_map."""
    return (np.asarray(map_xy, float) - np.array([result.tx, result.ty])) @ _rot(result.theta)


def map_origin_datum(result, lat0_deg, lon0_deg, alt0):
    """
    Datum for navsat_transform_node from a fitted transform.

    navsat_transform_node maps the datum's lat/lon to the origin of its world
    frame and reads the datum's heading as the ENU yaw (0 = East, CCW) of that
    frame's X axis. Returns (lat_deg, lon_deg, alt_m, heading_rad) for the map
    frame, given the ENU reference point used for the fit.
    """
    east, north = map_to_enu(result, [[0.0, 0.0]])[0]
    lat, lon, _ = enu_to_geodetic(east, north, 0.0, lat0_deg, lon0_deg, alt0)
    heading = math.atan2(-math.sin(result.theta), math.cos(result.theta))  # -theta, wrapped
    return float(lat), float(lon), float(alt0), heading
