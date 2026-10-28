import math

import numpy as np
import pytest

from ekf_configuration.alignment import (
    enu_to_geodetic,
    enu_to_map,
    fit_rigid_2d,
    geodetic_to_enu,
    map_origin_datum,
    path_length,
)

# Reference point near the test area in Fisciano (UNISA campus).
LAT0, LON0, ALT0 = 40.772722, 14.789850, 335.0


def _l_shaped_path(length=15.0, step=0.25):
    """Rover track: `length` m along X, then `length` m along Y."""
    a = np.arange(0.0, length, step)
    leg1 = np.column_stack([a, np.zeros_like(a)])
    leg2 = np.column_stack([np.full_like(a, length), a])
    return np.vstack([leg1, leg2])


def _rot(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def _angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


# ---- geodetic <-> ENU ----

def test_enu_axes_point_east_and_north():
    lat_n, lon_n, _ = enu_to_geodetic(0.0, 100.0, 0.0, LAT0, LON0, ALT0)
    assert lat_n > LAT0 and lon_n == pytest.approx(LON0, abs=1e-9)
    e, n, _ = geodetic_to_enu(LAT0, LON0 + 0.001, ALT0, LAT0, LON0, ALT0)
    assert e == pytest.approx(84.4, abs=0.2)  # 0.001 deg of longitude at 40.77 N
    assert n == pytest.approx(0.0, abs=0.01)


def test_geodetic_enu_round_trip_is_millimetric():
    rng = np.random.default_rng(0)
    east, north = rng.uniform(-300.0, 300.0, (2, 50))
    up = rng.uniform(-5.0, 5.0, 50)
    lat, lon, alt = enu_to_geodetic(east, north, up, LAT0, LON0, ALT0)
    e2, n2, u2 = geodetic_to_enu(lat, lon, alt, LAT0, LON0, ALT0)
    assert np.max(np.abs(e2 - east)) < 1e-3
    assert np.max(np.abs(n2 - north)) < 1e-3
    assert np.max(np.abs(u2 - up)) < 1e-3


# ---- rigid fit ----

def test_fit_recovers_exact_transform():
    g = _l_shaped_path()
    theta, t = 0.6, np.array([3.0, -2.0])
    u = g @ _rot(theta).T + t
    r = fit_rigid_2d(g, u)
    assert r.theta == pytest.approx(theta, abs=1e-9)
    assert (r.tx, r.ty) == pytest.approx(tuple(t), abs=1e-9)
    assert r.rms_residual < 1e-9
    assert r.path_length == pytest.approx(path_length(g))


def test_fit_with_float_level_noise_is_within_one_degree():
    # 30 cm of GNSS noise on a 15 m + 15 m track: the angle stays within ~1 deg.
    rng = np.random.default_rng(1)
    g_true = _l_shaped_path()
    theta, t = -1.2, np.array([-4.0, 7.5])
    u = g_true @ _rot(theta).T + t + rng.normal(0.0, 0.05, g_true.shape)
    g = g_true + rng.normal(0.0, 0.3, g_true.shape)
    r = fit_rigid_2d(g, u, sigmas=np.full(len(g), math.hypot(0.3, 0.05)))
    assert abs(math.degrees(_angle_diff(r.theta, theta))) < 1.0
    assert math.hypot(r.tx - t[0], r.ty - t[1]) < 0.3
    assert 0.2 < r.rms_residual < 0.4           # ~0.3 m per axis
    assert 0.7 < r.normalized_residual < 1.3    # consistent with the stated sigmas


def test_normalized_residual_flags_inconsistent_tracks():
    # A track bent by 1 m halfway (e.g. a moved anchor) does not fit a rigid
    # transform: residuals far above the stated 5 cm accuracy.
    g = _l_shaped_path()
    u = g.copy()
    u[len(u) // 2:] += np.array([0.0, 1.0])
    r = fit_rigid_2d(g, u, sigmas=np.full(len(g), 0.05))
    assert r.normalized_residual > 5.0


def test_sigma_theta_matches_the_observed_spread():
    rng = np.random.default_rng(2)
    g_true = _l_shaped_path()
    sigma = 0.3
    errors, reported = [], []
    for _ in range(200):
        g = g_true + rng.normal(0.0, sigma, g_true.shape)
        r = fit_rigid_2d(g, g_true, sigmas=np.full(len(g), sigma))
        errors.append(_angle_diff(r.theta, 0.0))
        reported.append(r.sigma_theta)
    observed = float(np.std(errors))
    assert 0.5 * observed < float(np.mean(reported)) < 2.0 * observed


def test_fit_rejects_bad_input():
    with pytest.raises(ValueError):
        fit_rigid_2d([[0.0, 0.0]], [[1.0, 1.0]])
    with pytest.raises(ValueError):
        fit_rigid_2d([[0.0, 0.0], [1.0, 0.0]], [[0.0, 0.0]])
    with pytest.raises(ValueError):
        fit_rigid_2d([[1.0, 1.0], [1.0, 1.0]], [[0.0, 0.0], [0.0, 0.0]])
    with pytest.raises(ValueError):
        fit_rigid_2d([[0.0, 0.0], [1.0, 0.0]], [[0.0, 0.0], [1.0, 0.0]], sigmas=[0.1, 0.0])


# ---- datum for navsat_transform ----

@pytest.mark.parametrize("heading_deg", [0.0, 37.0, -85.7, 180.0])
def test_datum_is_the_map_origin_and_x_axis_heading(heading_deg):
    # Ground truth: the UWB map origin sits 40 m East / 25 m South of the GNSS
    # reference point and its X axis points `heading_deg` CCW from East.
    origin_lat, origin_lon, _ = enu_to_geodetic(40.0, -25.0, 0.0, LAT0, LON0, ALT0)
    heading = math.radians(heading_deg)

    u = _l_shaped_path() + np.array([2.5, 1.5])          # rover track in the map
    e_origin = u @ _rot(heading).T                        # ENU around the map origin
    lat, lon, alt = enu_to_geodetic(e_origin[:, 0], e_origin[:, 1], 0.0,
                                    float(origin_lat), float(origin_lon), ALT0)
    ge, gn, _ = geodetic_to_enu(lat, lon, alt, LAT0, LON0, ALT0)  # what the rover sees

    r = fit_rigid_2d(np.column_stack([ge, gn]), u)
    d_lat, d_lon, _, d_heading = map_origin_datum(r, LAT0, LON0, ALT0)

    de, dn, _ = geodetic_to_enu(d_lat, d_lon, ALT0, float(origin_lat), float(origin_lon), ALT0)
    assert math.hypot(float(de), float(dn)) < 0.01
    assert abs(math.degrees(_angle_diff(d_heading, heading))) < 0.01
    # Applying the transform to the GNSS track puts it back on the UWB track.
    assert np.max(np.linalg.norm(enu_to_map(r, np.column_stack([ge, gn])) - u, axis=1)) < 0.01
