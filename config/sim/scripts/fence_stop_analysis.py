#!/usr/bin/env python3
"""Pure geofence stopping analysis functions and thin PX4 ULog loader."""

import bisect
import math
from pathlib import Path

M_PER_DEG = 111320.0
HOLD_STOP_DELAY_S = 0.6
HOLD_SAMPLE_LEAD_S = 0.2
PEAK_WINDOW_PRE_S = 2.0
FLAG_CROSS_TOL_S = 0.05

NAV_STATE_AUTO_MISSION = 3
NAV_STATE_AUTO_LOITER = 4
NAV_STATE_AUTO_RTL = 5
NAV_STATE_OFFBOARD = 14
ARMING_STATE_ARMED = 2
RC_IN_MODE_DISABLED = 4

REQUIRED_TOPICS = (
    "vehicle_global_position",
    "vehicle_local_position",
    "failsafe_flags",
    "vehicle_status",
)

NON_GEOFENCE_FAILSAFE_FIELDS = (
    "angular_velocity_invalid",
    "attitude_invalid",
    "local_altitude_invalid",
    "local_position_invalid",
    "local_position_invalid_relaxed",
    "local_velocity_invalid",
    "global_position_invalid",
    "auto_mission_missing",
    "offboard_control_signal_lost",
    "home_position_invalid",
    "manual_control_signal_lost",
    "gcs_connection_lost",
    "battery_warning",
    "battery_low_remaining_time",
    "battery_unhealthy",
    "mission_failure",
    "vtol_fixed_wing_system_failure",
    "wind_limit_exceeded",
    "flight_time_limit_exceeded",
    "global_position_invalid_relaxed",
    "position_accuracy_low",
    "navigator_failure",
    "parachute_unhealthy",
    "remote_id_unhealthy",
    "gnss_lost",
    "fd_critical_failure",
    "fd_esc_arming_failure",
    "fd_imbalanced_prop",
    "fd_motor_failure",
    "fd_alt_loss",
)


def to_ne(origin, lat, lon):
    """Project (lat, lon) degrees to planar (north_m, east_m) relative to origin (lat, lon)."""
    return (
        (float(lat) - float(origin[0])) * M_PER_DEG,
        (float(lon) - float(origin[1])) * M_PER_DEG * math.cos(math.radians(float(origin[0]))),
    )


def to_latlon(origin, north_m, east_m):
    """Inverse of to_ne: planar (north_m, east_m) relative to origin -> (lat, lon) degrees."""
    return (
        float(origin[0]) + float(north_m) / M_PER_DEG,
        float(origin[1]) + float(east_m) / (M_PER_DEG * math.cos(math.radians(float(origin[0])))),
    )


def open_polygon(poly):
    """Return open list of (x, y) float tuples, stripping a closing duplicate vertex if present."""
    pts = [(float(p[0]), float(p[1])) for p in poly]
    if len(pts) >= 2 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if len(pts) < 3:
        raise ValueError(f"polygon needs at least 3 vertices, got {len(pts)}")
    return pts


def polygon_centroid(poly):
    """Area-weighted centroid of a polygon (falls back to vertex average if degenerate)."""
    pts = open_polygon(poly)
    area2 = 0.0
    cx = 0.0
    cy = 0.0
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        cross = x0 * y1 - x1 * y0
        area2 += cross
        cx += (x0 + x1) * cross
        cy += (y0 + y1) * cross
    if abs(area2) < 1e-18:
        return (sum(p[0] for p in pts) / n, sum(p[1] for p in pts) / n)
    return (cx / (3.0 * area2), cy / (3.0 * area2))


def project_polygon_and_points(poly_latlon, lats, lons):
    """Project polygon and lat/lon arrays into the local metric frame at the polygon centroid."""
    origin = polygon_centroid(poly_latlon)
    poly_ne = [to_ne(origin, lat, lon) for lat, lon in open_polygon(poly_latlon)]
    pts_ne = [to_ne(origin, lat, lon) for lat, lon in zip(lats, lons)]
    return poly_ne, pts_ne


def edge_distance(pt, poly):
    """Minimum perpendicular/endpoint Euclidean distance from planar pt to polygon boundary."""
    pts = open_polygon(poly)
    px, py = float(pt[0]), float(pt[1])
    best = float("inf")
    n = len(pts)
    for i in range(n):
        ax, ay = pts[i]
        bx, by = pts[(i + 1) % n]
        dx, dy = bx - ax, by - ay
        seg_len_sq = dx * dx + dy * dy
        if seg_len_sq == 0.0:
            t = 0.0
        else:
            t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg_len_sq))
        best = min(best, math.hypot(px - (ax + t * dx), py - (ay + t * dy)))
    return best


def inside_polygon(pt, poly):
    """Even-odd ray casting point-in-polygon in planar coordinates."""
    pts = open_polygon(poly)
    x, y = float(pt[0]), float(pt[1])
    hit = False
    j = len(pts) - 1
    for i in range(len(pts)):
        xi, yi = pts[i]
        xj, yj = pts[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            hit = not hit
        j = i
    return hit


def signed_distance_outside(pt, poly):
    """Signed distance outside a planar polygon: negative inside, 0 on boundary, positive outside."""
    d = edge_distance(pt, poly)
    if d <= 1e-12:
        return 0.0
    return -d if inside_polygon(pt, poly) else d


def horizontal_model_distance(v_peak, latency_mode_s, acc_hor, jerk_auto):
    """PX4 horizontal stopping model: reaction + braking + max(0.6 s hold delay, jerk ramp)."""
    v = float(v_peak)
    lat = float(latency_mode_s)
    a = float(acc_hor)
    j = float(jerk_auto)
    if a <= 0.0 or j <= 0.0:
        raise ValueError("acc_hor and jerk_auto must be positive")
    return v * lat + (v * v) / (2.0 * a) + v * max(HOLD_STOP_DELAY_S, a / (2.0 * j))


def vertical_model_distance(w_peak, latency_mode_s, acc_down_max, jerk_auto):
    """PX4 vertical stopping model against ceiling: reaction + braking + jerk ramp."""
    w = float(w_peak)
    lat = float(latency_mode_s)
    b = float(acc_down_max)
    j = float(jerk_auto)
    if b <= 0.0 or j <= 0.0:
        raise ValueError("acc_down_max and jerk_auto must be positive")
    return w * lat + (w * w) / (2.0 * b) + w * b / (2.0 * j)


def _interp_1d(ts, ys, t):
    if not ts:
        raise ValueError("cannot interpolate empty series")
    if t <= ts[0]:
        return float(ys[0])
    if t >= ts[-1]:
        return float(ys[-1])
    idx = bisect.bisect_right(ts, t)
    t0, t1 = float(ts[idx - 1]), float(ts[idx])
    y0, y1 = float(ys[idx - 1]), float(ys[idx])
    if t1 <= t0:
        return y1
    alpha = (t - t0) / (t1 - t0)
    return y0 + alpha * (y1 - y0)


def _active_value_at(ts, vals, t):
    idx = bisect.bisect_right(ts, t) - 1
    if idx < 0:
        idx = 0
    return vals[idx]


def first_rising_time(ts, flag, min_t_s=None):
    """Return timestamp of first 0 -> non-zero transition in flag (optionally at/after min_t_s)."""
    if len(ts) != len(flag) or not ts:
        raise ValueError("flag series must be non-empty and match timestamps")
    for i in range(1, len(ts)):
        t = float(ts[i])
        if min_t_s is not None and t < min_t_s:
            continue
        if int(flag[i - 1]) == 0 and int(flag[i]) != 0:
            return t
    raise ValueError("geofence_breached never rose")


def first_mode_change_time(ts, nav_state, after_t_s):
    """Return (t_mode, mode_at_cross, mode_after_cross, rtl_after_hold) for first change after after_t_s."""
    if len(ts) != len(nav_state) or not ts:
        raise ValueError("nav_state series must be non-empty and match timestamps")
    mode_at_cross = int(_active_value_at(ts, nav_state, after_t_s))
    for i, (t_raw, m_raw) in enumerate(zip(ts, nav_state)):
        t = float(t_raw)
        m = int(m_raw)
        if t >= after_t_s and m != mode_at_cross:
            rtl_after = any(int(x) == NAV_STATE_AUTO_RTL for x in nav_state[i + 1:])
            return t, mode_at_cross, m, rtl_after
    raise ValueError("nav_state never changed after crossing")


def analyze_horizontal(
    data,
    px4_fence_latlon=None,
    property_latlon=None,
    *,
    px4_fence_ne=None,
    property_ne=None,
    acc_hor=3.0,
    jerk_auto=4.0,
    com_fail_act_t=5.0,
):
    """Analyse a horizontal fence breach run from plain arrays."""
    if px4_fence_ne is not None:
        pos_t = [float(t) for t in data["pos_t"]]
        px4_poly_ne = open_polygon(px4_fence_ne)
        px4_pts_ne = [(float(n), float(e)) for n, e in zip(data["pos_n"], data["pos_e"])]
    elif px4_fence_latlon is not None:
        pos_t = [float(t) for t in data["gp_t"]]
        px4_poly_ne, px4_pts_ne = project_polygon_and_points(px4_fence_latlon, data["gp_lat"], data["gp_lon"])
    else:
        raise ValueError("px4_fence_latlon or px4_fence_ne is required")

    if property_ne is not None:
        prop_poly_ne = open_polygon(property_ne)
        prop_pts_ne = [(float(n), float(e)) for n, e in zip(data["pos_n"], data["pos_e"])]
    elif property_latlon is not None:
        prop_poly_ne, prop_pts_ne = project_polygon_and_points(property_latlon, data["gp_lat"], data["gp_lon"])
    else:
        prop_poly_ne, prop_pts_ne = px4_poly_ne, px4_pts_ne

    alt_series = [float(a) for a in data["gp_alt_agl"]]
    lp_t = [float(t) for t in data["lp_t"]]
    lp_vh = [math.hypot(float(vx), float(vy)) for vx, vy in zip(data["lp_vx"], data["lp_vy"])]
    ff_t = [float(t) for t in data["ff_t"]]
    ff_breached = [int(v) for v in data["geofence_breached"]]
    vs_t = [float(t) for t in data["vs_t"]]
    nav_state = [int(v) for v in data["nav_state"]]

    dists_px4 = [signed_distance_outside(pt, px4_poly_ne) for pt in px4_pts_ne]
    idx_cross = next((i for i, d in enumerate(dists_px4) if d > 0.0), None)
    if idx_cross is None:
        raise ValueError("trajectory never crossed the PX4 fence polygon")

    t_cross = pos_t[idx_cross]
    v_cross = _interp_1d(lp_t, lp_vh, t_cross)
    t_flag = first_rising_time(ff_t, ff_breached, min_t_s=t_cross - FLAG_CROSS_TOL_S)
    t_mode, mode_at_cross, mode_after_cross, rtl_after_hold = first_mode_change_time(vs_t, nav_state, t_cross)

    latency_flag_s = t_flag - t_cross
    latency_mode_s = t_mode - t_cross

    win_start = t_cross - PEAK_WINDOW_PRE_S - 1e-9
    win_end = t_mode + 1e-9
    win_speeds = [v for t, v in zip(lp_t, lp_vh) if win_start <= t <= win_end]
    v_peak = max(win_speeds) if win_speeds else v_cross

    d_max_m = max(dists_px4[idx_cross:])

    t_hold_eval = t_mode + float(com_fail_act_t) - HOLD_SAMPLE_LEAD_S
    n_hold = _interp_1d(pos_t, [p[0] for p in px4_pts_ne], t_hold_eval)
    e_hold = _interp_1d(pos_t, [p[1] for p in px4_pts_ne], t_hold_eval)
    d_hold_m = signed_distance_outside((n_hold, e_hold), px4_poly_ne)

    alt_rise_m = max(alt_series[idx_cross:]) - alt_series[idx_cross]
    model_m = horizontal_model_distance(v_peak, latency_mode_s, acc_hor, jerk_auto)
    residual_m = d_max_m - model_m
    margin_to_property_m = min(-signed_distance_outside(pt, prop_poly_ne) for pt in prop_pts_ne)

    return {
        "t_cross": t_cross,
        "v_cross": v_cross,
        "v_peak": v_peak,
        "t_flag": t_flag,
        "t_mode": t_mode,
        "latency_flag_s": latency_flag_s,
        "latency_mode_s": latency_mode_s,
        "d_max_m": d_max_m,
        "d_hold_m": d_hold_m,
        "alt_rise_m": alt_rise_m,
        "model_m": model_m,
        "residual_m": residual_m,
        "margin_to_property_m": margin_to_property_m,
        "mode_at_cross": mode_at_cross,
        "mode_after_cross": mode_after_cross,
        "rtl_after_hold": rtl_after_hold,
    }


def analyze_vertical(
    data,
    ceiling_m,
    property_ceiling_m=None,
    *,
    acc_down_max=3.0,
    jerk_auto=4.0,
    property_latlon=None,
    property_ne=None,
):
    """Analyse a vertical ceiling breach run from plain arrays."""
    ceil = float(ceiling_m)
    prop_ceil = ceil if property_ceiling_m is None else float(property_ceiling_m)

    gp_t = [float(t) for t in data["gp_t"]]
    alt_agl = [float(a) for a in data["gp_alt_agl"]]
    lp_t = [float(t) for t in data["lp_t"]]
    lp_w = [-float(vz) for vz in data["lp_vz"]]
    ff_t = [float(t) for t in data["ff_t"]]
    ff_breached = [int(v) for v in data["geofence_breached"]]
    vs_t = [float(t) for t in data["vs_t"]]
    nav_state = [int(v) for v in data["nav_state"]]

    idx_cross = next((i for i, a in enumerate(alt_agl) if a > ceil), None)
    if idx_cross is None:
        raise ValueError("trajectory never crossed the PX4 ceiling")

    t_cross = gp_t[idx_cross]
    w_cross = _interp_1d(lp_t, lp_w, t_cross)
    t_flag = first_rising_time(ff_t, ff_breached, min_t_s=t_cross - FLAG_CROSS_TOL_S)
    t_mode, mode_at_cross, mode_after_cross, rtl_after_hold = first_mode_change_time(vs_t, nav_state, t_cross)

    latency_flag_s = t_flag - t_cross
    latency_mode_s = t_mode - t_cross

    win_start = t_cross - PEAK_WINDOW_PRE_S - 1e-9
    win_end = t_mode + 1e-9
    win_climbs = [w for t, w in zip(lp_t, lp_w) if win_start <= t <= win_end]
    w_peak = max(win_climbs) if win_climbs else w_cross

    z_over_m = max(alt_agl[idx_cross:]) - ceil
    model_v_m = vertical_model_distance(w_peak, latency_mode_s, acc_down_max, jerk_auto)
    residual_v_m = z_over_m - model_v_m
    margin_to_property_ceiling_m = prop_ceil - max(alt_agl)

    out = {
        "w_peak": w_peak,
        "t_cross": t_cross,
        "t_flag": t_flag,
        "t_mode": t_mode,
        "latency_flag_s": latency_flag_s,
        "latency_mode_s": latency_mode_s,
        "z_over_m": z_over_m,
        "model_v_m": model_v_m,
        "residual_v_m": residual_v_m,
        "margin_to_property_ceiling_m": margin_to_property_ceiling_m,
        "mode_at_cross": mode_at_cross,
        "mode_after_cross": mode_after_cross,
        "rtl_after_hold": rtl_after_hold,
    }

    if "lp_vx" in data and "lp_vy" in data:
        lp_vh = [math.hypot(float(vx), float(vy)) for vx, vy in zip(data["lp_vx"], data["lp_vy"])]
        win_vh = [v for t, v in zip(lp_t, lp_vh) if win_start <= t <= win_end]
        out["v_peak"] = max(win_vh) if win_vh else _interp_1d(lp_t, lp_vh, t_cross)

    if property_ne is not None:
        prop_poly_ne = open_polygon(property_ne)
        prop_pts_ne = [(float(n), float(e)) for n, e in zip(data["pos_n"], data["pos_e"])]
        out["margin_to_property_m"] = min(-signed_distance_outside(pt, prop_poly_ne) for pt in prop_pts_ne)
    elif property_latlon is not None and "gp_lat" in data and "gp_lon" in data:
        prop_poly_ne, prop_pts_ne = project_polygon_and_points(property_latlon, data["gp_lat"], data["gp_lon"])
        out["margin_to_property_m"] = min(-signed_distance_outside(pt, prop_poly_ne) for pt in prop_pts_ne)

    return out


def _pick_dataset(data_list, topic_name):
    matches = [d for d in data_list if getattr(d, "name", None) == topic_name]
    if not matches:
        return None
    matches.sort(key=lambda d: int(getattr(d, "multi_id", 0)))
    return matches[0]


def _slice_continuous(ts, arrays, t_start, t_end):
    i0 = bisect.bisect_left(ts, t_start)
    i1 = bisect.bisect_right(ts, t_end)
    return ts[i0:i1], [arr[i0:i1] for arr in arrays]


def _slice_state(ts, arrays, t_start, t_end):
    """Slice state/flag series to [t_start, t_end), carrying forward the active sample at t_start."""
    if not ts:
        return [], [[] for _ in arrays]
    pre_idx = bisect.bisect_right(ts, t_start) - 1
    i0 = bisect.bisect_left(ts, t_start)
    i1 = bisect.bisect_left(ts, t_end)
    out_t = list(ts[i0:i1])
    out_arrs = [list(arr[i0:i1]) for arr in arrays]
    if pre_idx >= 0 and (not out_t or out_t[0] > t_start):
        out_t.insert(0, t_start)
        for dst, src in zip(out_arrs, arrays):
            dst.insert(0, src[pre_idx])
    elif not out_t:
        out_t = [ts[0]]
        out_arrs = [[src[0]] for src in arrays]
    return out_t, out_arrs


def _extract_params(ulog):
    params = dict(getattr(ulog, "initial_parameters", None) or {})
    for item in getattr(ulog, "changed_parameters", None) or ():
        if isinstance(item, (tuple, list)) and len(item) >= 3:
            params[str(item[1])] = item[2]
    return params


def load_ulog(source):
    """Load required ULog topics into plain Python lists, raising ValueError naming any missing topic."""
    if isinstance(source, (str, Path)):
        import pyulog

        ulog = pyulog.ULog(str(source))
    else:
        ulog = source

    data_list = getattr(ulog, "data_list", None)
    if data_list is None:
        raise ValueError(f"missing required ULog topics: {', '.join(REQUIRED_TOPICS)}")

    missing = [name for name in REQUIRED_TOPICS if _pick_dataset(data_list, name) is None]
    if missing:
        raise ValueError(f"missing required ULog topic(s): {', '.join(missing)}")

    gp_ds = _pick_dataset(data_list, "vehicle_global_position").data
    lp_ds = _pick_dataset(data_list, "vehicle_local_position").data
    ff_ds = _pick_dataset(data_list, "failsafe_flags").data
    vs_ds = _pick_dataset(data_list, "vehicle_status").data
    hp_ds_obj = _pick_dataset(data_list, "home_position")
    hp_ds = hp_ds_obj.data if hp_ds_obj is not None else None

    for topic_name, ds, fields in (
        ("vehicle_global_position", gp_ds, ("timestamp", "lat", "lon", "alt")),
        ("vehicle_local_position", lp_ds, ("timestamp", "vx", "vy", "vz", "z")),
        ("failsafe_flags", ff_ds, ("timestamp", "geofence_breached")),
        ("vehicle_status", vs_ds, ("timestamp", "nav_state")),
    ):
        for field in fields:
            if field not in ds:
                raise ValueError(f"missing required ULog field: {topic_name}.{field}")
        if len(ds["timestamp"]) == 0:
            raise ValueError(f"empty required ULog topic: {topic_name}")

    params = _extract_params(ulog)

    # PX4 v1.18 publishes vehicle_global_position also while it is invalid, with the validity in lat_lon_valid /
    # alt_valid (msg/versioned/VehicleGlobalPosition.msg:18-19, src/modules/ekf2/EKF2.cpp:1328-1342); v1.15.4
    # published valid positions only. Keep the valid rows (logs without the flags are taken as they are).
    gp_keep = range(len(gp_ds["timestamp"]))
    if "lat_lon_valid" in gp_ds:
        gp_keep = [
            i for i in gp_keep
            if int(gp_ds["lat_lon_valid"][i]) and ("alt_valid" not in gp_ds or int(gp_ds["alt_valid"][i]))
        ]
        if not gp_keep:
            raise ValueError("no valid vehicle_global_position samples (lat_lon_valid/alt_valid never set)")
    gp_t_all = [float(gp_ds["timestamp"][i]) * 1e-6 for i in gp_keep]
    gp_alt_raw = [float(gp_ds["alt"][i]) for i in gp_keep]
    lp_t_all = [float(t) * 1e-6 for t in lp_ds["timestamp"]]
    ff_t_all = [float(t) * 1e-6 for t in ff_ds["timestamp"]]
    vs_t_all = [float(t) * 1e-6 for t in vs_ds["timestamp"]]

    # Determine the armed flight window if arming_state transitions are logged
    t_start = min(gp_t_all[0], lp_t_all[0], ff_t_all[0], vs_t_all[0])
    t_end = max(gp_t_all[-1], lp_t_all[-1], ff_t_all[-1], vs_t_all[-1]) + 1e-6
    if "arming_state" in vs_ds:
        arm_vals = [int(a) for a in vs_ds["arming_state"]]
        armed_segments = []
        seg_start = None
        for t, a in zip(vs_t_all, arm_vals):
            if a == ARMING_STATE_ARMED and seg_start is None:
                seg_start = t
            elif a != ARMING_STATE_ARMED and seg_start is not None:
                armed_segments.append((seg_start, t))
                seg_start = None
        if seg_start is not None:
            armed_segments.append((seg_start, t_end))
        if armed_segments:
            t_start, t_end = armed_segments[-1]

    # Resolve Home AMSL altitude at each global-position timestamp (PX4 updates home_position on disarm/baro reset,
    # so post-flight samples at the end of home_position must not shift earlier in-flight altitudes).
    hp_valid_t = []
    hp_valid_alt = []
    if hp_ds is not None and "alt" in hp_ds and "timestamp" in hp_ds and len(hp_ds["alt"]) > 0:
        hp_t_raw = [float(t) * 1e-6 for t in hp_ds["timestamp"]]
        hp_a_raw = [float(a) for a in hp_ds["alt"]]
        if "valid_alt" in hp_ds:
            for t_h, a_h, v_h in zip(hp_t_raw, hp_a_raw, hp_ds["valid_alt"]):
                if int(v_h) != 0 and math.isfinite(a_h):
                    hp_valid_t.append(t_h)
                    hp_valid_alt.append(a_h)
        else:
            for t_h, a_h in zip(hp_t_raw, hp_a_raw):
                if math.isfinite(a_h):
                    hp_valid_t.append(t_h)
                    hp_valid_alt.append(a_h)

    fallback_home_alt = None
    if not hp_valid_t:
        if "ref_alt" in lp_ds and len(lp_ds["ref_alt"]) > 0:
            idx_ref = min(bisect.bisect_left(lp_t_all, t_start), len(lp_t_all) - 1)
            ref_alt = float(lp_ds["ref_alt"][idx_ref])
            if math.isfinite(ref_alt):
                fallback_home_alt = ref_alt
        if fallback_home_alt is None:
            idx_gp0 = min(bisect.bisect_left(gp_t_all, t_start), len(gp_t_all) - 1)
            fallback_home_alt = gp_alt_raw[idx_gp0]

    gp_lat_all = [float(gp_ds["lat"][i]) for i in gp_keep]
    gp_lon_all = [float(gp_ds["lon"][i]) for i in gp_keep]
    if hp_valid_t:
        gp_alt_agl_all = [
            v - float(_active_value_at(hp_valid_t, hp_valid_alt, t_g))
            for t_g, v in zip(gp_t_all, gp_alt_raw)
        ]
    else:
        gp_alt_agl_all = [v - fallback_home_alt for v in gp_alt_raw]
    gp_t, (gp_lat, gp_lon, gp_alt_agl) = _slice_continuous(
        gp_t_all, [gp_lat_all, gp_lon_all, gp_alt_agl_all], t_start, t_end
    )

    lp_vx_all = [float(v) for v in lp_ds["vx"]]
    lp_vy_all = [float(v) for v in lp_ds["vy"]]
    lp_vz_all = [float(v) for v in lp_ds["vz"]]
    lp_z_all = [float(v) for v in lp_ds["z"]]
    lp_t, (lp_vx, lp_vy, lp_vz, lp_z) = _slice_continuous(
        lp_t_all, [lp_vx_all, lp_vy_all, lp_vz_all, lp_z_all], t_start, t_end
    )

    vs_nav_all = [int(v) for v in vs_ds["nav_state"]]
    vs_t, (nav_state,) = _slice_state(vs_t_all, [vs_nav_all], t_start, t_end)

    ff_present_fields = ["geofence_breached"] + [f for f in NON_GEOFENCE_FAILSAFE_FIELDS if f in ff_ds]
    ff_raw_arrays = [[int(v) for v in ff_ds[f]] for f in ff_present_fields]
    ff_t, ff_sliced_arrays = _slice_state(ff_t_all, ff_raw_arrays, t_start, t_end)
    ff_by_name = dict(zip(ff_present_fields, ff_sliced_arrays))

    rc_disabled = int(params.get("COM_RC_IN_MODE", RC_IN_MODE_DISABLED)) == RC_IN_MODE_DISABLED
    other_fs = set()
    for k_idx, t in enumerate(ff_t):
        cur_nav = int(_active_value_at(vs_t, nav_state, t))
        for fname in NON_GEOFENCE_FAILSAFE_FIELDS:
            arr = ff_by_name.get(fname)
            if arr is None or arr[k_idx] == 0:
                continue
            if fname == "auto_mission_missing" and cur_nav != NAV_STATE_AUTO_MISSION:
                continue
            if fname == "offboard_control_signal_lost" and cur_nav != NAV_STATE_OFFBOARD:
                continue
            if fname == "manual_control_signal_lost" and rc_disabled:
                continue
            # PX4 v1.18 sets remote_id_unhealthy whenever no Open Drone ID system reports and acts on it only while
            # armed with COM_ARM_ODID >= 3 (openDroneIDCheck.cpp:39-41, failsafe.cpp:633-636).
            if fname == "remote_id_unhealthy" and int(params.get("COM_ARM_ODID", 3)) < 3:
                continue
            other_fs.add(fname)

    return {
        "gp_t": gp_t,
        "gp_lat": gp_lat,
        "gp_lon": gp_lon,
        "gp_alt_agl": gp_alt_agl,
        "lp_t": lp_t,
        "lp_vx": lp_vx,
        "lp_vy": lp_vy,
        "lp_vz": lp_vz,
        "lp_z": lp_z,
        "ff_t": ff_t,
        "geofence_breached": ff_by_name["geofence_breached"],
        "vs_t": vs_t,
        "nav_state": nav_state,
        "params": params,
        "other_failsafes": sorted(other_fs),
    }
