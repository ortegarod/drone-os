"""Unit tests for fence_stop_analysis on synthetic arrays and fake ULog readers."""

import math
import os
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import fence_stop_analysis as fsa  # noqa: E402

M_PER_DEG = 111320.0


def _latlon_from_ne(north_m, east_m, origin=(0.0, 0.0)):
    lat = origin[0] + north_m / M_PER_DEG
    lon = origin[1] + east_m / (M_PER_DEG * math.cos(math.radians(origin[0])))
    return (lat, lon)


def _poly_latlon(corners_ne, origin=(0.0, 0.0)):
    return [_latlon_from_ne(n, e, origin) for n, e in corners_ne]


def test_signed_distance_square_polygon():
    square = [(-100.0, -100.0), (100.0, -100.0), (100.0, 100.0), (-100.0, 100.0)]

    assert fsa.signed_distance_outside((0.0, 0.0), square) == pytest.approx(-100.0)
    assert fsa.signed_distance_outside((85.0, 10.0), square) == pytest.approx(-15.0)
    assert fsa.signed_distance_outside((100.0, 0.0), square) == pytest.approx(0.0)
    assert fsa.signed_distance_outside((118.5, 10.0), square) == pytest.approx(18.5)
    assert fsa.signed_distance_outside((103.0, 104.0), square) == pytest.approx(5.0)


def test_signed_distance_l_shaped_polygon():
    # L-shape in local (north, east) metres with concave notch in north-east quadrant
    l_poly = [
        (0.0, 0.0),
        (100.0, 0.0),
        (100.0, 40.0),
        (40.0, 40.0),
        (40.0, 100.0),
        (0.0, 100.0),
    ]

    assert fsa.signed_distance_outside((70.0, 20.0), l_poly) == pytest.approx(-20.0)
    assert fsa.signed_distance_outside((20.0, 70.0), l_poly) == pytest.approx(-20.0)
    assert fsa.signed_distance_outside((30.0, 30.0), l_poly) == pytest.approx(-math.hypot(10.0, 10.0))
    # Point inside the concave notch is outside the polygon, 15 m from the horizontal inner edge
    assert fsa.signed_distance_outside((60.0, 55.0), l_poly) == pytest.approx(15.0)
    assert fsa.signed_distance_outside((-12.0, 50.0), l_poly) == pytest.approx(12.0)


def test_horizontal_crossing_latency_hold_and_property_margin():
    px4_square_ne = [(-100.0, -100.0), (100.0, -100.0), (100.0, 100.0), (-100.0, 100.0)]
    prop_square_ne = [(-130.0, -130.0), (130.0, -130.0), (130.0, 130.0), (-130.0, 130.0)]
    px4_poly = _poly_latlon(px4_square_ne)
    prop_poly = _poly_latlon(prop_square_ne)

    # Position samples every 0.25 s; crosses north edge (100 m) at t = 5.0 s
    pos_t = [3.0, 4.0, 4.75, 5.0, 5.25, 5.5, 7.0, 10.15, 12.0]
    north_m = [84.0, 92.0, 98.0, 100.5, 102.5, 104.5, 118.4, 117.0, 95.0]
    east_m = [0.0] * len(pos_t)
    alt_m = [30.0, 30.0, 30.0, 30.1, 30.2, 30.35, 30.6, 30.2, 30.0]
    lats = [_latlon_from_ne(n, e)[0] for n, e in zip(north_m, east_m)]
    lons = [_latlon_from_ne(n, e)[1] for n, e in zip(north_m, east_m)]

    lp_t = [2.5, 3.5, 4.5, 5.0, 5.35, 6.0, 10.0, 12.0]
    lp_vx = [8.0, 8.1, 8.2, 8.15, 8.05, 5.0, 0.0, -6.0]
    lp_vy = [0.0] * len(lp_t)
    lp_vz = [0.0] * len(lp_t)

    ff_t = [0.0, 4.9, 5.30, 12.0]
    ff_breached = [0, 0, 1, 0]

    # Mode changes from OFFBOARD (14) to AUTO_LOITER (4) at t = 5.35 s, then AUTO_RTL (5) at 10.35 s
    vs_t = [0.0, 5.35, 10.35]
    nav_state = [14, 4, 5]

    data = {
        "gp_t": pos_t,
        "gp_lat": lats,
        "gp_lon": lons,
        "gp_alt_agl": alt_m,
        "lp_t": lp_t,
        "lp_vx": lp_vx,
        "lp_vy": lp_vy,
        "lp_vz": lp_vz,
        "ff_t": ff_t,
        "geofence_breached": ff_breached,
        "vs_t": vs_t,
        "nav_state": nav_state,
    }

    res = fsa.analyze_horizontal(
        data,
        px4_fence_latlon=px4_poly,
        property_latlon=prop_poly,
        acc_hor=3.0,
        jerk_auto=4.0,
        com_fail_act_t=5.0,
    )

    assert res["t_cross"] == pytest.approx(5.0)
    assert res["v_cross"] == pytest.approx(8.15)
    assert res["v_peak"] == pytest.approx(8.2)
    assert res["t_flag"] == pytest.approx(5.30)
    assert res["t_mode"] == pytest.approx(5.35)
    assert res["latency_flag_s"] == pytest.approx(0.30)
    assert res["latency_mode_s"] == pytest.approx(0.35)
    assert res["d_max_m"] == pytest.approx(18.4, abs=1e-3)
    # t_mode + COM_FAIL_ACT_T - 0.2 = 5.35 + 5.0 - 0.2 = 10.15 s -> north 117.0 m -> 17.0 m outside
    assert res["d_hold_m"] == pytest.approx(17.0, abs=1e-3)
    assert res["alt_rise_m"] == pytest.approx(0.5)
    # Closest to ±130 m property is at north 118.4 m -> +11.6 m inside
    assert res["margin_to_property_m"] == pytest.approx(11.6, abs=1e-3)

    # When property equals PX4 fence, margin_to_property_m is negative (-d_max_m)
    same_res = fsa.analyze_horizontal(
        data,
        px4_fence_latlon=px4_poly,
        property_latlon=px4_poly,
        acc_hor=3.0,
        jerk_auto=4.0,
        com_fail_act_t=5.0,
    )
    assert same_res["margin_to_property_m"] == pytest.approx(-18.4, abs=1e-3)


def test_v_peak_window_bounds():
    square = [(-100.0, -100.0), (100.0, -100.0), (100.0, 100.0), (-100.0, 100.0)]
    px4_poly = _poly_latlon(square)

    # Crossing at t = 10.0 s, mode change at t = 10.4 s -> window is [8.0, 10.4]
    pos_t = [7.0, 9.9, 10.0, 12.0]
    north_m = [75.0, 99.2, 100.2, 118.0]
    lats = [_latlon_from_ne(n, 0.0)[0] for n in north_m]
    lons = [_latlon_from_ne(n, 0.0)[1] for n in north_m]

    # Spikes at t = 7.9 s (before window) and t = 10.5 s (after t_mode) must be ignored
    lp_t = [7.9, 8.0, 9.2, 10.0, 10.4, 10.5]
    lp_vx = [15.0, 8.0, 8.35, 8.2, 8.1, 14.0]
    lp_vy = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    data = {
        "gp_t": pos_t,
        "gp_lat": lats,
        "gp_lon": lons,
        "gp_alt_agl": [30.0] * len(pos_t),
        "lp_t": lp_t,
        "lp_vx": lp_vx,
        "lp_vy": lp_vy,
        "lp_vz": [0.0] * len(lp_t),
        "ff_t": [0.0, 10.2],
        "geofence_breached": [0, 1],
        "vs_t": [0.0, 10.4],
        "nav_state": [14, 4],
    }

    res = fsa.analyze_horizontal(data, px4_fence_latlon=px4_poly, property_latlon=px4_poly)
    assert res["v_peak"] == pytest.approx(8.35)


def test_horizontal_model_and_residual_values():
    # Case 1: a/(2j) = 3/8 = 0.375 < 0.6 -> delay term uses 0.6 s
    v = 8.0
    lat_s = 0.35
    a, j = 3.0, 4.0
    expected_1 = v * lat_s + (v * v) / (2.0 * a) + v * 0.6
    assert fsa.horizontal_model_distance(v, lat_s, a, j) == pytest.approx(expected_1)

    # Case 2: a/(2j) = 5/4 = 1.25 > 0.6 -> delay term uses a/(2j)
    expected_2 = v * lat_s + (v * v) / (2.0 * 5.0) + v * (5.0 / (2.0 * 2.0))
    assert fsa.horizontal_model_distance(v, lat_s, 5.0, 2.0) == pytest.approx(expected_2)

    square = _poly_latlon([(-100.0, -100.0), (100.0, -100.0), (100.0, 100.0), (-100.0, 100.0)])
    data = {
        "gp_t": [0.0, 1.0, 3.0],
        "gp_lat": [_latlon_from_ne(95.0, 0.0)[0], _latlon_from_ne(100.1, 0.0)[0], _latlon_from_ne(120.0, 0.0)[0]],
        "gp_lon": [0.0, 0.0, 0.0],
        "gp_alt_agl": [30.0, 30.0, 30.0],
        "lp_t": [0.0, 1.0, 1.35, 3.0],
        "lp_vx": [8.0, 8.0, 8.0, 0.0],
        "lp_vy": [0.0, 0.0, 0.0, 0.0],
        "lp_vz": [0.0, 0.0, 0.0, 0.0],
        "ff_t": [0.0, 1.25],
        "geofence_breached": [0, 1],
        "vs_t": [0.0, 1.35],
        "nav_state": [14, 4],
    }
    res = fsa.analyze_horizontal(data, px4_fence_latlon=square, property_latlon=square, acc_hor=a, jerk_auto=j)
    assert res["model_m"] == pytest.approx(expected_1)
    assert res["residual_m"] == pytest.approx(20.0 - expected_1, abs=1e-3)


def test_vertical_crossing_model_and_residual():
    # Climb across 50 m ceiling at t = 4.0 s, mode changes at t = 4.30 s, max alt 53.8 m
    gp_t = [1.5, 3.5, 4.0, 4.3, 5.2, 7.0]
    alt_agl = [42.5, 48.5, 50.1, 51.0, 53.8, 51.0]
    lats = [0.0] * len(gp_t)
    lons = [0.0] * len(gp_t)

    # NED vz is negative while climbing; spike at t = 1.5 s (outside [2.0, 4.3]) must be ignored
    lp_t = [1.5, 2.2, 3.5, 4.0, 4.3, 4.6]
    lp_vz = [-6.0, -3.0, -3.15, -3.1, -3.05, -5.0]

    data = {
        "gp_t": gp_t,
        "gp_lat": lats,
        "gp_lon": lons,
        "gp_alt_agl": alt_agl,
        "lp_t": lp_t,
        "lp_vx": [0.0] * len(lp_t),
        "lp_vy": [0.0] * len(lp_t),
        "lp_vz": lp_vz,
        "ff_t": [0.0, 4.20],
        "geofence_breached": [0, 1],
        "vs_t": [0.0, 4.30],
        "nav_state": [14, 4],
    }

    res = fsa.analyze_vertical(
        data,
        ceiling_m=50.0,
        property_ceiling_m=57.0,
        acc_down_max=3.0,
        jerk_auto=4.0,
    )

    assert res["t_cross"] == pytest.approx(4.0)
    assert res["w_peak"] == pytest.approx(3.15)
    assert res["t_flag"] == pytest.approx(4.20)
    assert res["t_mode"] == pytest.approx(4.30)
    assert res["latency_flag_s"] == pytest.approx(0.20)
    assert res["latency_mode_s"] == pytest.approx(0.30)
    assert res["z_over_m"] == pytest.approx(3.8)

    expected_model_v = 3.15 * 0.30 + (3.15 ** 2) / (2.0 * 3.0) + 3.15 * 3.0 / (2.0 * 4.0)
    assert res["model_v_m"] == pytest.approx(expected_model_v)
    assert res["residual_v_m"] == pytest.approx(3.8 - expected_model_v)
    assert res["margin_to_property_ceiling_m"] == pytest.approx(3.2)


def _make_fake_ulog(omit_topic=None, extra_failsafe=None):
    datasets = {
        "vehicle_global_position": SimpleNamespace(
            name="vehicle_global_position",
            multi_id=0,
            data={
                "timestamp": [1_000_000, 2_000_000, 3_000_000],
                "lat": [0.0, _latlon_from_ne(101.0, 0.0)[0], _latlon_from_ne(115.0, 0.0)[0]],
                "lon": [0.0, 0.0, 0.0],
                "alt": [10.0, 40.0, 40.0],
            },
        ),
        "vehicle_local_position": SimpleNamespace(
            name="vehicle_local_position",
            multi_id=0,
            data={
                "timestamp": [1_000_000, 2_000_000, 3_000_000],
                "vx": [0.0, 8.0, 0.0],
                "vy": [0.0, 0.0, 0.0],
                "vz": [0.0, 0.0, 0.0],
                "z": [0.0, -30.0, -30.0],
                "ref_alt": [10.0, 10.0, 10.0],
            },
        ),
        "failsafe_flags": SimpleNamespace(
            name="failsafe_flags",
            multi_id=0,
            data={
                "timestamp": [1_000_000, 2_200_000, 3_000_000],
                "geofence_breached": [0, 1, 1],
                "auto_mission_missing": [1, 1, 1],
                "manual_control_signal_lost": [1, 1, 1],
                "offboard_control_signal_lost": [0, 0, 1],
                "gcs_connection_lost": [0, 1 if extra_failsafe == "gcs_connection_lost" else 0, 0],
            },
        ),
        "vehicle_status": SimpleNamespace(
            name="vehicle_status",
            multi_id=0,
            data={
                "timestamp": [1_000_000, 2_250_000, 3_000_000],
                "nav_state": [14, 4, 5],
                "arming_state": [2, 2, 2],
            },
        ),
    }
    if omit_topic is not None:
        datasets.pop(omit_topic)
    return SimpleNamespace(
        data_list=list(datasets.values()),
        initial_parameters={"COM_RC_IN_MODE": 4, "MPC_ACC_HOR": 3.0, "MPC_ACC_DOWN_MAX": 3.0, "MPC_JERK_AUTO": 4.0},
        changed_parameters=[],
    )


@pytest.mark.parametrize(
    "missing_topic",
    [
        "vehicle_global_position",
        "vehicle_local_position",
        "failsafe_flags",
        "vehicle_status",
    ],
)
def test_loader_missing_topic_raises_with_topic_name(missing_topic):
    reader = _make_fake_ulog(omit_topic=missing_topic)
    with pytest.raises(ValueError) as exc_info:
        fsa.load_ulog(reader)
    assert missing_topic in str(exc_info.value)


def test_loader_extracts_arrays_and_detects_non_geofence_failsafe():
    clean_reader = _make_fake_ulog()
    loaded = fsa.load_ulog(clean_reader)
    assert loaded["other_failsafes"] == []

    square = _poly_latlon([(-100.0, -100.0), (100.0, -100.0), (100.0, 100.0), (-100.0, 100.0)])
    res = fsa.analyze_horizontal(loaded, px4_fence_latlon=square, property_latlon=square)
    assert res["t_cross"] == pytest.approx(2.0)
    assert res["latency_flag_s"] == pytest.approx(0.20)
    assert res["latency_mode_s"] == pytest.approx(0.25)

    dirty_reader = _make_fake_ulog(extra_failsafe="gcs_connection_lost")
    dirty_loaded = fsa.load_ulog(dirty_reader)
    assert "gcs_connection_lost" in dirty_loaded["other_failsafes"]


def test_loader_drops_invalid_global_positions_px4_v1_18():
    # PX4 v1.18 also logs vehicle_global_position while invalid (lat_lon_valid / alt_valid false); such rows are
    # not positions and must not reach the crossing analysis.
    reader = _make_fake_ulog()
    for ds in reader.data_list:
        if ds.name == "vehicle_global_position":
            ds.data["timestamp"] = [500_000] + ds.data["timestamp"]
            ds.data["lat"] = [_latlon_from_ne(500.0, 0.0)[0]] + ds.data["lat"]
            ds.data["lon"] = [0.0] + ds.data["lon"]
            ds.data["alt"] = [999.0] + ds.data["alt"]
            ds.data["lat_lon_valid"] = [0, 1, 1, 1]
            ds.data["alt_valid"] = [0, 1, 1, 1]
    loaded = fsa.load_ulog(reader)
    assert loaded["gp_t"][0] == pytest.approx(1.0)
    assert max(loaded["gp_alt_agl"]) == pytest.approx(30.0)
    square = _poly_latlon([(-100.0, -100.0), (100.0, -100.0), (100.0, 100.0), (-100.0, 100.0)])
    assert fsa.analyze_horizontal(loaded, px4_fence_latlon=square, property_latlon=square)["t_cross"] == pytest.approx(2.0)

    for ds in reader.data_list:
        if ds.name == "vehicle_global_position":
            ds.data["lat_lon_valid"] = [0, 0, 0, 0]
    with pytest.raises(ValueError, match="no valid vehicle_global_position"):
        fsa.load_ulog(reader)


def test_loader_uses_time_matched_home_alt_ignoring_post_disarm_update():
    reader = _make_fake_ulog()
    # Replace global alt & add home_position that shifts +1.5 m after disarm (t = 5.0 s)
    for ds in reader.data_list:
        if ds.name == "vehicle_global_position":
            ds.data["timestamp"] = [1_000_000, 2_000_000, 3_000_000]
            ds.data["alt"] = [140.0, 150.2, 152.5]
        elif ds.name == "vehicle_status":
            ds.data["timestamp"] = [1_000_000, 2_250_000, 3_000_000, 4_500_000]
            ds.data["nav_state"] = [14, 4, 5, 5]
            ds.data["arming_state"] = [2, 2, 2, 1]
    reader.data_list.append(
        SimpleNamespace(
            name="home_position",
            multi_id=0,
            data={
                "timestamp": [500_000, 5_000_000],
                "alt": [100.0, 101.5],
                "valid_alt": [1, 1],
            },
        )
    )
    loaded = fsa.load_ulog(reader)
    res = fsa.analyze_vertical(loaded, ceiling_m=50.0)
    assert res["t_cross"] == pytest.approx(2.0)
    assert res["z_over_m"] == pytest.approx(2.5)
    assert res["latency_flag_s"] == pytest.approx(0.20)


def test_closed_ring_polygon_and_empty_topic_validation():
    closed_square = [
        (-50.0, -50.0),
        (50.0, -50.0),
        (50.0, 50.0),
        (-50.0, 50.0),
        (-50.0, -50.0),
    ]
    assert fsa.signed_distance_outside((0.0, 0.0), closed_square) == pytest.approx(-50.0)
    assert fsa.signed_distance_outside((62.0, 0.0), closed_square) == pytest.approx(12.0)

    with pytest.raises(ValueError):
        fsa.horizontal_model_distance(8.0, 0.2, 0.0, 4.0)

    reader = _make_fake_ulog()
    for ds in reader.data_list:
        if ds.name == "vehicle_local_position":
            for k in ds.data:
                ds.data[k] = []
    with pytest.raises(ValueError) as exc_info:
        fsa.load_ulog(reader)
    assert "vehicle_local_position" in str(exc_info.value)
