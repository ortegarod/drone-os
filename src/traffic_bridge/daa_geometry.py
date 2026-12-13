"""Shared detect-and-avoid geometry and altitude-datum selection (pure Python, no ROS).

Used identically by `traffic_bridge` onboard and `fleet_api` on the ground so both sides share
one datum conversion, one relative-velocity well-clear interval test, and one golden vector suite.

Altitude datums (never compare AMSL with ADS-B baro or geometric altitude):
  1. DATUM_PRESSURE: aircraft `alt_pressure_m` (ADS-B `alt_baro`, ISA 1013.25 hPa) minus ownship
     standard pressure altitude from PX4's raw static pressure (MAVLink `SCALED_PRESSURE.press_abs`,
     `pressure_alt_from_pressure`).
  2. DATUM_HAE: aircraft `alt_hae_m` (ADS-B `alt_geom`, height above WGS84 ellipsoid) minus ownship
     `vehicle_global_position.alt_ellipsoid`.
  3. DATUM_UNKNOWN: no common datum valid -> fail closed as co-altitude (`rel_alt_m` None / NaN).
"""

import math

EARTH_R = 6371000.0
NM = 1852.0
RADIUS_NM = 15.0
STD_PRESSURE_HPA = 1013.25
UNKNOWN_SPEED_MPS = 70.0

DEFAULT_H_WC_M = 610.0
DEFAULT_V_WC_M = 76.0
DEFAULT_LOOKAHEAD_S = 45.0

TIER_NONE = 0
TIER_ADVISORY = 1
TIER_CAUTION = 2
TIER_WARNING = 3
TIER_NAMES = ("none", "advisory", "caution", "warning")
TIER_BY_NAME = {name: idx for idx, name in enumerate(TIER_NAMES)}

DATUM_UNKNOWN = 0
DATUM_PRESSURE = 1
DATUM_HAE = 2
DATUM_NAMES = ("unknown", "pressure", "hae")
DATUM_BY_NAME = {name: idx for idx, name in enumerate(DATUM_NAMES)}

# Vertical measurement uncertainty added to the vertical well-clear threshold per datum (m).
DATUM_MARGIN_M = {
    DATUM_UNKNOWN: 0.0,
    DATUM_PRESSURE: 15.0,
    DATUM_HAE: 30.0,
}


def clean_float(val):
    """Return finite float, or None for None/bool/NaN/Inf/non-numeric."""
    if isinstance(val, bool) or val is None:
        return None
    try:
        f = float(val)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


_ISA_K = 2.25577e-5
_ISA_EXP = 5.25588


def pressure_alt_from_pressure(pressure_hpa):
    """Standard pressure altitude (m, ISA, referenced to 1013.25 hPa) of a static pressure in hPa:
      h_std = (1 - (p / 1013.25) ** (1 / 5.25588)) / 2.25577e-5
    None for a missing or non-positive pressure."""
    p = clean_float(pressure_hpa)
    if p is None or p <= 0.0:
        return None
    return (1.0 - ((p / STD_PRESSURE_HPA) ** (1.0 / _ISA_EXP))) / _ISA_K


def pressure_from_pressure_alt(pressure_alt_m):
    """Inverse of pressure_alt_from_pressure: ISA static pressure (hPa) at a standard pressure altitude."""
    h = clean_float(pressure_alt_m)
    if h is None or 1.0 - _ISA_K * h <= 0.0:
        return None
    return STD_PRESSURE_HPA * (1.0 - _ISA_K * h) ** _ISA_EXP


def pressure_alt_from_baro_alt(baro_alt_m, qnh_hpa=STD_PRESSURE_HPA):
    """Recover standard pressure altitude (referenced to 1013.25 hPa) from a PX4 baro_alt_meter and SENS_BARO_QNH.

    PX4 computes `baro_alt_meter` (`ALTITUDE.altitude_monotonic`) against `SENS_BARO_QNH` with the ISA
    troposphere relation (VehicleAirData.cpp):
      p = QNH * (1 - 2.25577e-5 * h) ** 5.25588
      h_std = (1 - (p / 1013.25) ** (1 / 5.25588)) / 2.25577e-5
    Only valid while PX4's baro calibration offset is zero: PX4 v1.17+ with SENS_BAR_AUTOCAL=1 (default) shifts
    that offset so baro_alt_meter matches GNSS altitude (v1.18 VehicleAirData.cpp:263-264, 484-569), so
    traffic_bridge no longer uses this for the ownship (it reads SCALED_PRESSURE instead).
    """
    h = clean_float(baro_alt_m)
    qnh = clean_float(qnh_hpa)
    if h is None or qnh is None or qnh <= 0.0:
        return None
    if abs(qnh - STD_PRESSURE_HPA) < 1e-6:
        return h
    k = 2.25577e-5
    exp = 5.25588
    base = 1.0 - k * h
    if base <= 0.0:
        return None
    p = qnh * (base ** exp)
    if p <= 0.0:
        return None
    return (1.0 - ((p / STD_PRESSURE_HPA) ** (1.0 / exp))) / k


def ne_offset_m(lat0, lon0, lat, lon):
    """Local tangent-plane (north_m, east_m) of (lat, lon) relative to (lat0, lon0)."""
    dn = math.radians(lat - lat0) * EARTH_R
    de = math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0))
    return dn, de


def latlon_offset(lat0, lon0, dn, de):
    """Offset (lat0, lon0) by (dn, de) metres north/east on the local tangent plane."""
    cos_lat = math.cos(math.radians(lat0))
    dlat = math.degrees(dn / EARTH_R)
    dlon = math.degrees(de / (EARTH_R * cos_lat)) if abs(cos_lat) > 1e-12 else 0.0
    return lat0 + dlat, lon0 + dlon


def dead_reckon_track(ac, dt_s):
    """Extrapolate aircraft dict forward by `dt_s` seconds along course/heading, ground speed, and datum rates."""
    dt = max(0.0, clean_float(dt_s) or 0.0)
    out = dict(ac)
    lat = clean_float(ac.get("lat"))
    lon = clean_float(ac.get("lon"))
    course = clean_float(ac.get("course_deg"))
    if course is None:
        course = clean_float(ac.get("heading_deg"))
    gs = clean_float(ac.get("ground_speed_mps"))
    if dt > 0.0 and lat is not None and lon is not None and course is not None and gs is not None and gs >= 0.0:
        rad = math.radians(course)
        out["lat"], out["lon"] = latlon_offset(lat, lon, gs * dt * math.cos(rad), gs * dt * math.sin(rad))

    vr_gen = clean_float(ac.get("vertical_rate_mps"))
    vr_baro = clean_float(ac.get("baro_rate_mps"))
    vr_geom = clean_float(ac.get("geom_rate_mps"))
    alt_p = clean_float(ac.get("alt_pressure_m"))
    alt_h = clean_float(ac.get("alt_hae_m"))

    if alt_p is not None:
        rate_p = vr_baro if vr_baro is not None else (vr_gen if vr_gen is not None else 0.0)
        out["alt_pressure_m"] = round(alt_p + rate_p * dt, 2) if dt > 0.0 else alt_p
    if alt_h is not None:
        rate_h = vr_geom if vr_geom is not None else (vr_gen if vr_gen is not None else 0.0)
        out["alt_hae_m"] = round(alt_h + rate_h * dt, 2) if dt > 0.0 else alt_h
    return out


def select_datum(own, ac):
    """Pick the highest-priority valid common altitude datum.

    Returns (datum_code, rel_alt_m_or_None, ac_vertical_rate_mps).
    Never reads AMSL (`alt_m` / `altitude`).
    """
    own_p_ok = own.get("own_pressure_valid", True) is not False
    own_h_ok = own.get("own_hae_valid", True) is not False
    own_p = clean_float(own.get("own_alt_pressure_m")) if own_p_ok else None
    if own_p is None and own_p_ok:
        own_p = clean_float(own.get("alt_pressure_m"))
    own_h = clean_float(own.get("own_alt_hae_m")) if own_h_ok else None
    if own_h is None and own_h_ok:
        own_h = clean_float(own.get("alt_hae_m"))

    ac_p = clean_float(ac.get("alt_pressure_m"))
    ac_h = clean_float(ac.get("alt_hae_m"))
    vr_gen = clean_float(ac.get("vertical_rate_mps"))

    if own_p is not None and ac_p is not None:
        vr_p = clean_float(ac.get("baro_rate_mps"))
        vr = vr_p if vr_p is not None else (vr_gen if vr_gen is not None else 0.0)
        return DATUM_PRESSURE, ac_p - own_p, vr

    if own_h is not None and ac_h is not None:
        vr_h = clean_float(ac.get("geom_rate_mps"))
        vr = vr_h if vr_h is not None else (vr_gen if vr_gen is not None else 0.0)
        return DATUM_HAE, ac_h - own_h, vr

    vr = vr_gen if vr_gen is not None else 0.0
    return DATUM_UNKNOWN, None, vr


def _horizontal_wc_interval(rx, ry, vx, vy, h_lim):
    """Interval [t0, t1] where |(rx, ry) + (vx, vy)*t| < h_lim (inclusive at entry along closing tracks)."""
    a = vx * vx + vy * vy
    c = rx * rx + ry * ry - h_lim * h_lim
    if a < 1e-12:
        return (-math.inf, math.inf) if c <= 0.0 else None
    b = 2.0 * (rx * vx + ry * vy)
    disc = b * b - 4.0 * a * c
    if disc <= 0.0:
        # Either never reaches h_lim (disc < 0) or grazes tangentially at a single point with c > 0.
        return (-math.inf, math.inf) if c <= 0.0 else None
    sq = math.sqrt(disc)
    return ((-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a))


def _vertical_wc_interval(dz, vz, v_lim):
    """Interval [t0, t1] where |dz + vz*t| <= v_lim."""
    if abs(vz) < 1e-9:
        return (-math.inf, math.inf) if abs(dz) <= v_lim else None
    t1 = (-v_lim - dz) / vz
    t2 = (v_lim - dz) / vz
    return (min(t1, t2), max(t1, t2))


def loss_of_wc_time(rx, ry, dz, vx, vy, vz, h_lim, v_lim, lookahead_s):
    """Start time in [0, lookahead_s] of joint horizontal + vertical loss of well clear, or None."""
    hi_int = _horizontal_wc_interval(rx, ry, vx, vy, h_lim)
    if hi_int is None:
        return None
    vi_int = _vertical_wc_interval(dz, vz, v_lim)
    if vi_int is None:
        return None
    lo = max(0.0, hi_int[0], vi_int[0])
    hi = min(lookahead_s, hi_int[1], vi_int[1])
    if lo > hi:
        return None
    return 0.0 if lo <= 1e-9 else lo


def thresholds_from_params(params=None):
    """Extract (h_wc_m, v_wc_m, lookahead_s) from a PX4 params dict, falling back to ASTM F3442 defaults."""
    p = params if isinstance(params, dict) else {}
    h = clean_float(p.get("NAV_TRAFF_A_HOR"))
    v = clean_float(p.get("NAV_TRAFF_A_VER"))
    t = clean_float(p.get("NAV_TRAFF_COLL_T"))
    return (
        h if (h is not None and h > 0.0) else DEFAULT_H_WC_M,
        v if (v is not None and v > 0.0) else DEFAULT_V_WC_M,
        t if (t is not None and t > 0.0) else DEFAULT_LOOKAHEAD_S,
    )


def evaluate_aircraft(own, ac, params=None):
    """Evaluate one aircraft against `own` state on the local tangent plane.

    `own`: {lat, lon, own_alt_pressure_m/alt_pressure_m, own_pressure_valid,
            own_alt_hae_m/alt_hae_m, own_hae_valid, vn, ve, vd}
           Note: `vd` is NED positive-down; vertical separation and `vertical_rate_mps` are up-positive.
    `ac`:  {lat, lon, alt_pressure_m, alt_hae_m, course_deg/heading_deg, ground_speed_mps,
            vertical_rate_mps, baro_rate_mps, geom_rate_mps, age_s/position_age_s, icao, callsign, ...}

    Returns a dict suitable for both ROS `TrafficConflict` construction and fleet API JSON responses,
    or None if coordinates are missing/invalid.
    """
    lat0, lon0 = clean_float(own.get("lat")), clean_float(own.get("lon"))
    alat, alon = clean_float(ac.get("lat")), clean_float(ac.get("lon"))
    if None in (lat0, lon0, alat, alon):
        return None
    if not (-90.0 <= lat0 <= 90.0 and -180.0 <= lon0 <= 180.0 and -90.0 <= alat <= 90.0 and -180.0 <= alon <= 180.0):
        return None

    h_wc, v_wc, lookahead_s = thresholds_from_params(params)
    rx, ry = ne_offset_m(lat0, lon0, alat, alon)
    range_m = math.hypot(rx, ry)
    bearing_deg = (math.degrees(math.atan2(ry, rx)) + 360.0) % 360.0 if range_m > 1e-6 else 0.0

    datum, rel_alt_m, ac_vr_up = select_datum(own, ac)
    dz = 0.0 if datum == DATUM_UNKNOWN else rel_alt_m
    margin = DATUM_MARGIN_M[datum]

    own_vn = clean_float(own.get("vn")) or 0.0
    own_ve = clean_float(own.get("ve")) or 0.0
    own_vd = clean_float(own.get("vd")) or 0.0
    own_vu = -own_vd  # NED down -> up positive
    vz = ac_vr_up - own_vu

    course = clean_float(ac.get("course_deg"))
    if course is None:
        course = clean_float(ac.get("heading_deg"))
    gs_raw = clean_float(ac.get("ground_speed_mps"))
    gs_valid = gs_raw if (gs_raw is not None and gs_raw >= 0.0) else None

    if course is not None and gs_valid is not None:
        kinematics_assumed = False
        rad = math.radians(course)
        ac_vn = gs_valid * math.cos(rad)
        ac_ve = gs_valid * math.sin(rad)
    else:
        kinematics_assumed = True
        assumed_gs = gs_valid if gs_valid is not None else UNKNOWN_SPEED_MPS
        if range_m > 1e-6:
            ac_vn = -assumed_gs * (rx / range_m)
            ac_ve = -assumed_gs * (ry / range_m)
        else:
            ac_vn, ac_ve = 0.0, 0.0

    vx = ac_vn - own_vn
    vy = ac_ve - own_ve

    rv2 = vx * vx + vy * vy
    rv_h = math.sqrt(rv2)
    receding_horizontally = (rv_h > 0.5) and ((rx * vx + ry * vy) > 0.0)

    t_warn = loss_of_wc_time(rx, ry, dz, vx, vy, vz, h_wc, v_wc + margin, lookahead_s)
    t_caut = (
        None
        if receding_horizontally
        else loss_of_wc_time(rx, ry, dz, vx, vy, vz, 2.0 * h_wc, 2.0 * v_wc + margin, 2.0 * lookahead_s)
    )

    if t_warn is not None:
        tier = TIER_WARNING
        t_lowc = t_warn
    elif t_caut is not None:
        tier = TIER_CAUTION
        t_lowc = t_caut
    elif range_m <= RADIUS_NM * NM:
        tier = TIER_ADVISORY
        t_lowc = None
    else:
        tier = TIER_NONE
        t_lowc = None

    t_cpa_s = max(0.0, -(rx * vx + ry * vy) / rv2) if rv2 > 1e-9 else 0.0
    hmd_m = math.hypot(rx + vx * t_cpa_s, ry + vy * t_cpa_s)
    vmd_m = abs(dz + vz * t_cpa_s) if datum != DATUM_UNKNOWN else None

    if kinematics_assumed:
        range_rate_mps = None
        closing_mps = None
    else:
        range_rate_mps = ((rx * vx + ry * vy) / range_m) if range_m > 1e-6 else math.hypot(vx, vy)
        closing_mps = -range_rate_mps

    age_raw = clean_float(ac.get("position_age_s"))
    if age_raw is None:
        age_raw = clean_float(ac.get("age_s"))
    pos_age_s = max(0.0, age_raw or 0.0)

    return {
        "icao": ac.get("icao"),
        "callsign": ac.get("callsign"),
        "tier_code": tier,
        "tier": TIER_NAMES[tier],
        "alt_datum_code": datum,
        "alt_datum": DATUM_NAMES[datum],
        "range_m": round(range_m, 1),
        "bearing_deg": round(bearing_deg, 1),
        "rel_alt_m": round(rel_alt_m, 1) if rel_alt_m is not None else None,
        "vertical_rate_mps": round(vz, 2),
        "range_rate_mps": round(range_rate_mps, 2) if range_rate_mps is not None else None,
        "closing_mps": round(closing_mps, 2) if closing_mps is not None else None,
        "time_to_loss_of_wc_s": round(t_lowc, 2) if t_lowc is not None else None,
        "ttc_s": round(t_lowc, 1) if t_lowc is not None else None,
        "t_cpa_s": round(t_cpa_s, 1),
        "hmd_m": round(hmd_m, 1),
        "cpa_m": round(hmd_m, 1),
        "vmd_m": round(vmd_m, 1) if vmd_m is not None else None,
        "position_age_s": round(pos_age_s, 2),
        "kinematics_assumed": kinematics_assumed,
        "stale": bool(ac.get("stale", False)),
    }
