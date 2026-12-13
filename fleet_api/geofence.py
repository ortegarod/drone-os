"""Property geofence and SORA 2.5 flight geography: polygons, cruise floor, and backup landing spots.

One fence for the site: an inclusion polygon (property boundary), optional exclusion polygons (stay out:
the house, a neighbour's yard), a property ceiling (`max_altitude_m`), an optional above-tree cruise
floor (`min_cruise_altitude_m`), a return-home ceiling (`rtl_return_alt_m`), and optional backup
landing spots (`rally_points` -> PX4 `MAV_MISSION_TYPE_RALLY` with `RTL_TYPE = 0`).

The operator's boundary is the outer edge of the JARUS SORA 2.5 contingency volume; the fence PX4
enforces is the flight geography inside it (boundary inset by `horizontal_m`, exclusions grown by
`horizontal_m`, ceiling lowered by `vertical_m`), computed deterministically from the active release
manifest. Everything DroneOS plans is checked against the flight geography.

PX4 v1.18.0 references:
  - Fence polygons & ceiling: `src/modules/mavlink/mavlink_mission.cpp:1254-1282, 1622-1626`,
    `src/modules/dataman/dataman.h:73` (`DM_KEY_FENCE_POINTS_MAX = 64`), `GF_MAX_VER_DIST`, `GF_ACTION = 3`.
  - Hold braking-stop point: `Navigator::preproject_stop_point`, `src/modules/navigator/navigator_main.cpp:1619-1633`,
    `src/lib/mathlib/math/TrajMath.hpp:107-111` (`HOLD_STOP_DELAY_S = 0.6`). (GF_PREDICT, the experimental
    pre-breach trigger, was removed in v1.18; the fence acts after the crossing.)
  - Rally points (`MAV_MISSION_TYPE_RALLY`, `MAV_CMD_NAV_RALLY_POINT = 5100`, `frame = 3`):
    `src/modules/mavlink/mavlink_mission.cpp:1284-1288, 1634-1636`, `dataman.h:71`
    (`DM_KEY_SAFE_POINTS_MAX = 32`), `src/modules/navigator/rtl.cpp:54, 422-475, 565-590, 601-640` (`alt_m` is ground
    elevation relative to Home; return climb ceiling is `rtl_position.alt + RTL_RETURN_ALT`).
"""

import json
import logging
import math
import os
import tempfile
import threading
import time
from pathlib import Path

log = logging.getLogger("geofence")

M_PER_DEG = 111320.0
MARGIN_M = 3.0               # targets and rally spots this close to a flight-area/exclusion edge are refused
PAD_RADIUS_M = 10.0          # vertical pad cylinder around Home & Rally Points; must match RTL_MIN_DIST in config/bvlos_release.json
RTL_CEILING_MARGIN_M = 5.0   # headroom below flight-area ceiling so PX4's strict fence never trips on RTL climb
MAX_FENCE_ITEMS = 64         # PX4 dataman DM_KEY_FENCE_POINTS_MAX
MAX_RALLY_POINTS = 32        # PX4 dataman DM_KEY_SAFE_POINTS_MAX
HOLD_STOP_DELAY_S = 0.6      # PX4 navigator braking-stop delay (navigator_main.cpp:1619-1633, TrajMath.hpp:107-111)
G = 9.80665                  # standard gravity (m/s^2) for SORA multirotor kinetic-energy altitude term V0^2/(2g)
EXCL_CORNER_SEGMENTS = 4     # quarter-circle segments (<= 8 per corner; chord-safe via 1/cos(pi/(4*N)))
_QUANT_PAD_M = 0.05          # keeps rounded 7-decimal lat/lon vertices strictly >= whole-metre margin

FENCE_MARGIN_KEYS = (
    "reaction_time_s",
    "gnss_error_m",
    "position_hold_error_m",
    "map_error_m",
    "altitude_error_m",
    "overspeed_mps",
    "climb_overspeed_mps",
)


class FenceError(ValueError):
    pass


def to_ne(home, lat, lon):
    return ((lat - home[0]) * M_PER_DEG, (lon - home[1]) * M_PER_DEG * math.cos(math.radians(home[0])))


def to_latlon(home, n, e):
    return (home[0] + n / M_PER_DEG, home[1] + e / (M_PER_DEG * math.cos(math.radians(home[0]))))


def inside(pt, poly):
    """Point in polygon (ray casting); pt and poly in the same planar coordinates."""
    x, y = pt
    hit = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            hit = not hit
        j = i
    return hit


def edge_distance(pt, poly):
    best = float("inf")
    for i in range(len(poly)):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % len(poly)]
        dx, dy = bx - ax, by - ay
        L = dx * dx + dy * dy
        t = 0.0 if L == 0 else max(0.0, min(1.0, ((pt[0] - ax) * dx + (pt[1] - ay) * dy) / L))
        best = min(best, math.hypot(pt[0] - (ax + t * dx), pt[1] - (ay + t * dy)))
    return best


def _finite_float(v, what):
    if isinstance(v, bool):
        raise FenceError(f"{what}: a number")
    try:
        f = float(v)
    except (TypeError, ValueError):
        raise FenceError(f"{what}: a number")
    if not math.isfinite(f):
        raise FenceError(f"{what}: must be finite")
    return f


def _poly(v, what):
    if not isinstance(v, (list, tuple)):
        raise FenceError(f"{what}: a list of [lat, lon] points")
    pts = []
    for item in v:
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            raise FenceError(f"{what}: a list of [lat, lon] points")
        pts.append((_finite_float(item[0], what), _finite_float(item[1], what)))
    if len(pts) < 3:
        raise FenceError(f"{what}: at least 3 points")
    if len(pts) > MAX_FENCE_ITEMS:
        raise FenceError(f"{what}: at most {MAX_FENCE_ITEMS} points")
    if any(not (-90 <= a <= 90 and -180 <= b <= 180) for a, b in pts):
        raise FenceError(f"{what}: lat/lon out of range")
    return [[round(a, 7), round(b, 7)] for a, b in pts]


def _clean_num(v):
    iv = int(round(v))
    return iv if abs(v - iv) <= 1e-9 else round(v, 4)


def _ceil_int(v):
    iv = int(round(v))
    if abs(v - iv) <= 1e-9:
        return iv
    return int(math.ceil(v))


def _pin_missing(param):
    raise FenceError(f"release manifest does not pin {param}: cannot size the fence margin")


def _speed_pin(pins, param):
    spec = pins.get(param) if isinstance(pins, dict) else None
    if isinstance(spec, dict):
        hi = spec.get("max")
        lo = spec.get("min")
        if hi is None or isinstance(hi, bool):
            _pin_missing(param)
        try:
            val = float(hi)
        except (TypeError, ValueError):
            _pin_missing(param)
        if not math.isfinite(val) or val <= 0:
            _pin_missing(param)
        if lo is not None:
            if isinstance(lo, bool):
                _pin_missing(param)
            try:
                lo_f = float(lo)
            except (TypeError, ValueError):
                _pin_missing(param)
            if not math.isfinite(lo_f) or lo_f > val:
                _pin_missing(param)
        return val
    if spec is None or isinstance(spec, bool):
        _pin_missing(param)
    try:
        val = float(spec)
    except (TypeError, ValueError):
        _pin_missing(param)
    if not math.isfinite(val) or val <= 0:
        _pin_missing(param)
    return val


def _exact_pin(pins, param):
    spec = pins.get(param) if isinstance(pins, dict) else None
    if spec is None or isinstance(spec, (bool, dict)):
        _pin_missing(param)
    try:
        val = float(spec)
    except (TypeError, ValueError):
        _pin_missing(param)
    if not math.isfinite(val) or val <= 0:
        _pin_missing(param)
    return val


def contingency_margins(px4_pins, fence_margin):
    """Pure SORA 2.5 + PX4 contingency-volume margins (whole metres, rounded up) from manifest pins and terms."""
    v_pin = _speed_pin(px4_pins, "MPC_XY_VEL_MAX")
    a = _exact_pin(px4_pins, "MPC_ACC_HOR")
    j = _exact_pin(px4_pins, "MPC_JERK_AUTO")
    w_pin = _speed_pin(px4_pins, "MPC_Z_VEL_MAX_UP")
    b = _exact_pin(px4_pins, "MPC_ACC_DOWN_MAX")

    if not isinstance(fence_margin, dict):
        raise FenceError("release manifest missing/unreadable: invalid fence_margin")
    fm = {}
    for k in FENCE_MARGIN_KEYS:
        raw = fence_margin.get(k)
        if raw is None or isinstance(raw, bool):
            raise FenceError(f"release manifest missing/unreadable: invalid fence_margin.{k}")
        try:
            vf = float(raw)
        except (TypeError, ValueError):
            raise FenceError(f"release manifest missing/unreadable: invalid fence_margin.{k}")
        if not math.isfinite(vf) or (vf <= 0 if k == "reaction_time_s" else vf < 0):
            raise FenceError(f"release manifest missing/unreadable: invalid fence_margin.{k}")
        fm[k] = vf
    for k, raw in fence_margin.items():
        if k in FENCE_MARGIN_KEYS:
            continue
        if raw is None or isinstance(raw, bool):
            raise FenceError(f"release manifest missing/unreadable: invalid fence_margin.{k}")
        try:
            vf = float(raw)
        except (TypeError, ValueError):
            raise FenceError(f"release manifest missing/unreadable: invalid fence_margin.{k}")
        if not math.isfinite(vf) or vf < 0:
            raise FenceError(f"release manifest missing/unreadable: invalid fence_margin.{k}")

    t_r = fm["reaction_time_s"]
    s_gnss = fm["gnss_error_m"]
    s_pos = fm["position_hold_error_m"]
    s_k = fm["map_error_m"]
    h_am = fm["altitude_error_m"]
    dv = fm["overspeed_mps"]
    dw = fm["climb_overspeed_mps"]

    v0 = v_pin + dv
    w = w_pin + dw

    reaction_m = v0 * t_r
    stop_m = (v0 * v0) / (2.0 * a) + v0 * max(HOLD_STOP_DELAY_S, a / (2.0 * j))
    h_raw = s_gnss + s_pos + s_k + reaction_m + stop_m

    climb_m = w * t_r + (w * w) / (2.0 * b) + (w * b) / (2.0 * j)
    energy_m = (v0 * v0) / (2.0 * G)
    v_raw = h_am + max(climb_m, energy_m)

    horizontal_m = _ceil_int(h_raw)
    vertical_m = _ceil_int(v_raw)

    terms = {
        "gnss_m": _clean_num(s_gnss),
        "position_hold_m": _clean_num(s_pos),
        "map_m": _clean_num(s_k),
        "reaction_m": round(reaction_m, 3),
        "stop_m": round(stop_m, 3),
        "altitude_error_m": _clean_num(h_am),
        "climb_m": round(climb_m, 3),
        "energy_m": round(energy_m, 3),
    }
    basis = {
        "v0_mps": _clean_num(v0),
        "MPC_XY_VEL_MAX": _clean_num(v_pin),
        "MPC_ACC_HOR": _clean_num(a),
        "MPC_JERK_AUTO": _clean_num(j),
        "w_mps": _clean_num(w),
        "MPC_Z_VEL_MAX_UP": _clean_num(w_pin),
        "MPC_ACC_DOWN_MAX": _clean_num(b),
        "reaction_time_s": _clean_num(t_r),
        "gnss_error_m": _clean_num(s_gnss),
        "position_hold_error_m": _clean_num(s_pos),
        "map_error_m": _clean_num(s_k),
        "altitude_error_m": _clean_num(h_am),
        "overspeed_mps": _clean_num(dv),
        "climb_overspeed_mps": _clean_num(dw),
    }
    return {
        "horizontal_m": horizontal_m,
        "vertical_m": vertical_m,
        "terms": terms,
        "basis": basis,
    }


def _default_manifest():
    import preflight as preflightmod

    return preflightmod._load_manifest_file(preflightmod.BUNDLED, "config/bvlos_release.json")


def px4_block(manifest):
    """The optional "px4" block of /<drone>/geofence: the PX4 params the drone's fence loader sets, taken from the
    active release manifest. GF_ACTION and RTL_TYPE come from exact integer pins; GF_MAX_VER_DIST_cleared (the
    ceiling written when the fence is cleared) from the GF_MAX_VER_DIST pin, its value or the max of {min, max}.
    A param without such a pin is left out, and the loader leaves it as PX4 has it."""
    if not isinstance(manifest, dict) or manifest.get("_error"):
        return {}
    pins = manifest.get("px4_params")
    if not isinstance(pins, dict):
        return {}

    def num(v):
        return None if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) else v

    out = {}
    for name in ("GF_ACTION", "RTL_TYPE"):
        v = num(pins.get(name))
        if v is not None and v == int(v):
            out[name] = int(v)
    ver = pins.get("GF_MAX_VER_DIST")
    ver = num(ver.get("max")) if isinstance(ver, dict) else num(ver)
    if ver is not None and ver > 0:
        out["GF_MAX_VER_DIST_cleared"] = float(ver)
    return out


def _margins_from_manifest(manifest):
    m = _default_manifest() if manifest is None else manifest
    if not isinstance(m, dict) or not m:
        raise FenceError("release manifest missing/unreadable")
    if m.get("_error"):
        raise FenceError(str(m["_error"]))
    return contingency_margins(m.get("px4_params"), m.get("fence_margin"))


def _fmt_shortfall(dist_m, required_m):
    if abs(dist_m - round(dist_m)) < 0.05 and round(dist_m) < required_m:
        return f"{int(round(dist_m))}"
    floored = math.floor(max(0.0, dist_m) * 10.0) / 10.0
    if floored >= required_m:
        floored = round(required_m - 0.1, 1)
    return f"{floored:g}"


def _ring_to_latlon(origin, coords):
    raw_pts = list(coords)[:-1]
    cleaned_xy = []
    for x, y in raw_pts:
        if not cleaned_xy or math.hypot(x - cleaned_xy[-1][0], y - cleaned_xy[-1][1]) >= 1e-3:
            cleaned_xy.append((x, y))
    if len(cleaned_xy) >= 2 and math.hypot(cleaned_xy[0][0] - cleaned_xy[-1][0], cleaned_xy[0][1] - cleaned_xy[-1][1]) < 1e-3:
        cleaned_xy.pop()
    out = []
    for e, n in cleaned_xy:
        lat, lon = to_latlon(origin, n, e)
        pt = [round(lat, 7), round(lon, 7)]
        if not out or pt != out[-1]:
            out.append(pt)
    if len(out) >= 2 and out[0] == out[-1]:
        out.pop()
    return out


def _poly_parts(geom):
    from shapely.geometry import Polygon

    if geom.is_empty:
        return []
    if isinstance(geom, Polygon):
        return [geom] if geom.area > 1e-4 else []
    return [g for g in getattr(geom, "geoms", ()) if isinstance(g, Polygon) and g.area > 1e-4]


def _build_flight_area(inc, exc, alt_r, h_margin, v_margin):
    from shapely.geometry import Polygon
    from shapely.ops import unary_union

    origin = (sum(p[0] for p in inc) / len(inc), sum(p[1] for p in inc) / len(inc))

    def to_xy(lat, lon):
        n, e = to_ne(origin, lat, lon)
        return (e, n)

    inc_poly = Polygon([to_xy(a, b) for a, b in inc])
    if not inc_poly.is_valid or inc_poly.is_empty or inc_poly.area <= 0:
        raise FenceError("inclusion polygon is self-intersecting or degenerate")

    fa_poly = inc_poly.buffer(-(h_margin + _QUANT_PAD_M), join_style="mitre", mitre_limit=50.0)
    if fa_poly.is_empty or fa_poly.area < 1.0:
        raise FenceError(f"property is too small for the {h_margin} m stopping margin (flight area is empty)")
    if not isinstance(fa_poly, Polygon) or len(fa_poly.interiors) > 0:
        raise FenceError(f"flight area is not a single polygon after {h_margin} m inset")

    # Scale rounded exclusion buffer by 1/cos(pi/(4*N)) so chords between arc vertices also stay >= h_margin out.
    exc_grow = (h_margin + _QUANT_PAD_M) / math.cos(math.pi / (4.0 * EXCL_CORNER_SEGMENTS))
    raw_exc_polys = []
    grown_polys = []
    clipped_with_idx = []
    for idx, x in enumerate(exc):
        x_poly = Polygon([to_xy(a, b) for a, b in x])
        if not x_poly.is_valid or x_poly.is_empty or x_poly.area <= 0:
            raise FenceError(f"exclusion {idx + 1} polygon is self-intersecting or degenerate")
        raw_exc_polys.append(x_poly)
        x_grown = x_poly.buffer(exc_grow, quad_segs=EXCL_CORNER_SEGMENTS, join_style="round")
        grown_polys.append(x_grown)
        x_clip = x_grown.intersection(fa_poly)
        for part in _poly_parts(x_clip):
            if len(part.interiors) > 0:
                raise FenceError(f"exclusion {idx + 1} encloses an island inside the flight area")
            clipped_with_idx.append((idx, part))

    if grown_polys:
        flyable = fa_poly.difference(unary_union(grown_polys))
        if flyable.is_empty or flyable.area < 1.0:
            raise FenceError(f"flight area is empty after growing exclusions by {h_margin} m")
        if not isinstance(flyable, Polygon):
            raise FenceError(f"flight area splits into multiple polygons after growing exclusions by {h_margin} m")

    fa_inc_ll = _ring_to_latlon(origin, fa_poly.exterior.coords)
    if len(fa_inc_ll) < 3:
        raise FenceError(f"property is too small for the {h_margin} m stopping margin (flight area collapsed)")

    fa_check_poly = Polygon([to_xy(a, b) for a, b in fa_inc_ll])
    if (not fa_check_poly.is_valid or not inc_poly.contains(fa_check_poly)
            or inc_poly.exterior.distance(fa_check_poly) < h_margin):
        raise FenceError(f"flight area could not maintain the {h_margin} m margin from the boundary")

    fa_exc_ll = []
    fa_exc_idx = []
    fa_exc_check_polys = []
    for idx, part in clipped_with_idx:
        ring_ll = _ring_to_latlon(origin, part.exterior.coords)
        if len(ring_ll) >= 3:
            rp_poly = Polygon([to_xy(a, b) for a, b in ring_ll])
            if not rp_poly.is_valid:
                raise FenceError(f"exclusion {idx + 1} became invalid after rounding")
            fa_exc_ll.append(ring_ll)
            fa_exc_idx.append(idx)
            fa_exc_check_polys.append(rp_poly)

    if raw_exc_polys:
        flyable_check = (
            fa_check_poly.difference(unary_union(fa_exc_check_polys)) if fa_exc_check_polys else fa_check_poly
        )
        if flyable_check.is_empty or flyable_check.area < 1.0:
            raise FenceError(f"flight area is empty after growing exclusions by {h_margin} m")
        if not isinstance(flyable_check, Polygon):
            raise FenceError(f"flight area splits into multiple polygons after growing exclusions by {h_margin} m")
        for idx, x_poly in enumerate(raw_exc_polys):
            if flyable_check.distance(x_poly) < h_margin:
                raise FenceError(f"flight area could not maintain the {h_margin} m margin from exclusion {idx + 1}")

    fa_total = len(fa_inc_ll) + sum(len(x) for x in fa_exc_ll)
    if fa_total > MAX_FENCE_ITEMS:
        raise FenceError(f"flight area fence vertices ({fa_total}) exceeds PX4 limit of {MAX_FENCE_ITEMS}")

    fa_alt = round(alt_r - v_margin, 2)
    if fa_alt < 2.0:
        raise FenceError(
            f"max_altitude_m ({alt_r:g} m) minus {v_margin} m vertical margin leaves {fa_alt:g} m (needs >= 2 m)"
        )

    return {
        "inclusion": fa_inc_ll,
        "exclusions": fa_exc_ll,
        "max_altitude_m": fa_alt,
    }, fa_exc_idx, origin


def validate(body, *, manifest=None, homes=None):
    """The fence as sent by an operator -> the validated form with flight_area and margin; FenceError if invalid."""
    if not isinstance(body, dict):
        raise FenceError("geofence: expected a JSON object")
    inc = _poly(body.get("inclusion"), "inclusion")
    exc_raw = body.get("exclusions") or []
    if not isinstance(exc_raw, (list, tuple)):
        raise FenceError("exclusions: a list of polygons")
    exc = [_poly(p, f"exclusion {i + 1}") for i, p in enumerate(exc_raw)]
    total_pts = len(inc) + sum(len(x) for x in exc)
    if total_pts > MAX_FENCE_ITEMS:
        raise FenceError(f"total fence vertices ({total_pts}) exceeds PX4 limit of {MAX_FENCE_ITEMS}")

    alt = _finite_float(body.get("max_altitude_m", 60), "max_altitude_m")
    if not 5 <= alt <= 120:
        raise FenceError("max_altitude_m: 5-120 m")

    min_raw = body.get("min_cruise_altitude_m")
    min_alt = 0.0 if min_raw is None else _finite_float(min_raw, "min_cruise_altitude_m")
    if min_alt < 0 or min_alt >= alt:
        raise FenceError(f"min_cruise_altitude_m: must be >= 0 and below max_altitude_m ({alt:g} m)")

    rtl_raw = body.get("rtl_return_alt_m")
    rtl_explicit = None if rtl_raw is None else _finite_float(rtl_raw, "rtl_return_alt_m")
    if rtl_explicit is not None:
        if rtl_explicit < 2.0 or rtl_explicit > alt:
            raise FenceError(f"rtl_return_alt_m: must be between 2 m and max_altitude_m ({alt:g} m)")
        if min_alt > 0 and rtl_explicit < min_alt:
            raise FenceError(f"rtl_return_alt_m ({rtl_explicit:g} m) must be >= min_cruise_altitude_m ({min_alt:g} m)")

    c = inc[0]
    inc_ne = [to_ne(c, a, b) for a, b in inc]
    span = max(math.hypot(p[0] - q[0], p[1] - q[1]) for p in inc_ne for q in inc_ne)
    if span > 2000:
        raise FenceError("inclusion polygon spans more than 2 km: is a point misplaced?")

    margin = _margins_from_manifest(manifest)
    h_margin = margin["horizontal_m"]
    v_margin = margin["vertical_m"]

    alt_r = round(alt, 2)
    min_alt_r = round(min_alt, 2)
    flight_area, fa_exc_idx, origin = _build_flight_area(inc, exc, alt_r, h_margin, v_margin)
    fa_alt = flight_area["max_altitude_m"]
    if min_alt_r >= fa_alt:
        raise FenceError(
            f"min_cruise_altitude_m ({min_alt_r:g} m) must be below flight area ceiling "
            f"({fa_alt:g} m = max_altitude_m {alt_r:g} m - {v_margin} m margin)"
        )

    for dname, home in (homes or ()):
        if home is None:
            continue
        b_inc_h = [to_ne(home, a, b) for a, b in inc]
        if not inside((0.0, 0.0), b_inc_h):
            continue
        for x_idx, x in enumerate(exc):
            x_h = [to_ne(home, a, b) for a, b in x]
            if inside((0.0, 0.0), x_h):
                raise FenceError(
                    f"{dname}'s Home is inside a no-fly area (exclusion {x_idx + 1}); "
                    "PX4 rejects a fence with Home in an exclusion"
                )
        for part_i, fa_x in enumerate(flight_area["exclusions"]):
            orig_idx = fa_exc_idx[part_i]
            if inside((0.0, 0.0), [to_ne(home, a, b) for a, b in fa_x]):
                raw_x_h = [to_ne(home, a, b) for a, b in exc[orig_idx]]
                d_exc = _fmt_shortfall(edge_distance((0.0, 0.0), raw_x_h), h_margin)
                raise FenceError(
                    f"{dname}'s Home is {d_exc} m from exclusion {orig_idx + 1} "
                    f"(inside a no-fly area's {h_margin} m margin); it must be at least {h_margin} m clear "
                    "(PX4 rejects a fence with Home in an exclusion)"
                )
        for x_idx, x in enumerate(exc):
            x_h = [to_ne(home, a, b) for a, b in x]
            dist_x = edge_distance((0.0, 0.0), x_h)
            if dist_x < h_margin:
                d_exc = _fmt_shortfall(dist_x, h_margin)
                raise FenceError(
                    f"{dname}'s Home is {d_exc} m from exclusion {x_idx + 1} "
                    f"(inside a no-fly area's {h_margin} m margin); it must be at least {h_margin} m clear "
                    "(PX4 rejects a fence with Home in an exclusion)"
                )
        fa_inc_h = [to_ne(home, a, b) for a, b in flight_area["inclusion"]]
        if not inside((0.0, 0.0), fa_inc_h):
            d_bnd = _fmt_shortfall(edge_distance((0.0, 0.0), b_inc_h), h_margin)
            raise FenceError(
                f"{dname}'s Home is {d_bnd} m from the property boundary; "
                f"it must be at least {h_margin} m inside (PX4 rejects a fence without Home)"
            )

    fa_inc_ne = [to_ne(origin, a, b) for a, b in flight_area["inclusion"]]
    exc_ne = [[to_ne(origin, a, b) for a, b in p] for p in exc]
    fa_exc_ne = [[to_ne(origin, a, b) for a, b in p] for p in flight_area["exclusions"]]
    raw_rallies = body.get("rally_points")
    if raw_rallies is None:
        raw_rallies = []
    if not isinstance(raw_rallies, list):
        raise FenceError("rally_points: a list of backup landing spots")
    if len(raw_rallies) > MAX_RALLY_POINTS:
        raise FenceError(f"rally_points: at most {MAX_RALLY_POINTS} spots")

    rallies = []
    seen_names = set()
    for idx, item in enumerate(raw_rallies):
        if not isinstance(item, dict):
            raise FenceError(f"rally_points[{idx}]: expected an object")
        name = str(item.get("name") or "").strip() or f"R{idx + 1}"
        if len(name) > 40:
            raise FenceError(f"rally point '{name[:20]}...': name exceeds 40 characters")
        if name in seen_names:
            raise FenceError(f"duplicate rally point name '{name}'")
        seen_names.add(name)

        lat = _finite_float(item.get("lat"), f"rally point '{name}' lat")
        lon = _finite_float(item.get("lon"), f"rally point '{name}' lon")
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise FenceError(f"rally point '{name}': lat/lon out of range")
        alt_m = 0.0 if item.get("alt_m") is None else _finite_float(item.get("alt_m"), f"rally point '{name}' alt_m")
        if not (-100.0 <= alt_m <= 120.0):
            raise FenceError(f"rally point '{name}': alt_m must be between -100 m and 120 m")

        lat_r, lon_r = round(lat, 7), round(lon, 7)
        rp_ne = to_ne(origin, lat_r, lon_r)
        if not inside(rp_ne, fa_inc_ne):
            raise FenceError(f"rally point '{name}' is outside the flight area")
        if edge_distance(rp_ne, fa_inc_ne) < MARGIN_M:
            raise FenceError(f"rally point '{name}' is within {MARGIN_M:g} m of the flight area edge")
        for x_idx, x_ne in enumerate(exc_ne):
            if inside(rp_ne, x_ne):
                raise FenceError(f"rally point '{name}' is inside exclusion {x_idx + 1} (no-fly area)")
        for part_i, x_ne in enumerate(fa_exc_ne):
            orig_idx = fa_exc_idx[part_i]
            if inside(rp_ne, x_ne):
                raise FenceError(f"rally point '{name}' is inside exclusion {orig_idx + 1} (no-fly area, flight area)")
            if edge_distance(rp_ne, x_ne) < MARGIN_M:
                raise FenceError(
                    f"rally point '{name}' is within {MARGIN_M:g} m of exclusion {orig_idx + 1} (no-fly area, flight area)"
                )

        rallies.append({"name": name, "lat": lat_r, "lon": lon_r, "alt_m": round(alt_m, 2)})

    max_rally_alt = max((0.0, *(r["alt_m"] for r in rallies)))
    rtl_limit = round(fa_alt - RTL_CEILING_MARGIN_M, 2)
    if rtl_explicit is None:
        rtl_alt = round(max(min_alt_r, min(rtl_limit - max_rally_alt, 30.0)), 2)
        if rtl_alt < 2.0 and fa_alt >= 2.0:
            rtl_alt = 2.0
    else:
        rtl_alt = round(rtl_explicit, 2)
    if rtl_alt < 2.0 or rtl_alt > fa_alt:
        raise FenceError(
            f"rtl_return_alt_m: must be between 2 m and flight area ceiling ({fa_alt:g} m, max_altitude_m {alt_r:g} m)"
        )
    if min_alt_r > 0 and rtl_alt < min_alt_r:
        raise FenceError(f"rtl_return_alt_m ({rtl_alt:g} m) must be >= min_cruise_altitude_m ({min_alt_r:g} m)")
    rtl_climb = round(rtl_alt + max_rally_alt, 2)
    if rtl_climb > rtl_limit + 1e-9:
        if max_rally_alt > 0:
            raise FenceError(
                f"return climb {rtl_climb:g} m (rtl_return_alt_m {rtl_alt:g} m + highest rally alt_m "
                f"{max_rally_alt:g} m) exceeds flight area ceiling {fa_alt:g} m - {RTL_CEILING_MARGIN_M:g} m "
                f"({rtl_limit:g} m, max_altitude_m {alt_r:g} m)"
            )
        raise FenceError(
            f"rtl_return_alt_m ({rtl_alt:g} m) exceeds flight area ceiling {fa_alt:g} m - {RTL_CEILING_MARGIN_M:g} m "
            f"({rtl_limit:g} m, max_altitude_m {alt_r:g} m)"
        )

    return {
        "inclusion": inc,
        "exclusions": exc,
        "max_altitude_m": alt_r,
        "min_cruise_altitude_m": min_alt_r,
        "rtl_return_alt_m": rtl_alt,
        "rally_points": rallies,
        "flight_area": flight_area,
        "margin": margin,
    }


def _copy_fence(f):
    if not f:
        return None
    return json.loads(json.dumps(f))


class Geofence:
    def __init__(self, path, manifest_fn=None):
        self.path = Path(path).expanduser()
        self._manifest_fn = manifest_fn or _default_manifest
        self._lock = threading.RLock()
        self._stored_boundary = None
        self._file_error = None
        self.raw = None
        self._cache_key = None
        self._cached_fence = None
        self._cached_error = None
        try:
            text = self.path.read_text(encoding="utf-8")
        except FileNotFoundError:
            if self.path.is_symlink():
                self._file_error = f"broken symlink {self.path}"
                log.error("stored geofence %s invalid: %s", self.path, self._file_error)
        except (OSError, UnicodeDecodeError) as e:
            self._file_error = str(e)
            log.error("stored geofence %s invalid: %s", self.path, self._file_error)
        else:
            try:
                raw = json.loads(text)
            except ValueError as e:
                self.raw = text
                self._file_error = str(e)
                log.error("stored geofence %s invalid: %s", self.path, self._file_error)
            else:
                if not isinstance(raw, dict):
                    self.raw = raw
                    self._file_error = "geofence: expected a JSON object"
                    log.error("stored geofence %s invalid: %s", self.path, self._file_error)
                else:
                    # Never trust flight_area or margin from disk; always recompute from the active manifest.
                    self._stored_boundary = {k: v for k, v in raw.items() if k not in ("flight_area", "margin")}
                    _, err = self._resolve()
                    if err and self._cache_key is None:
                        log.error("stored geofence %s invalid: %s", self.path, err)

    def _resolve(self):
        """Return (fence_dict_or_None, error_str_or_None), recomputing when the active manifest's basis changes."""
        if self._file_error is not None:
            return None, self._file_error
        if self._stored_boundary is None:
            return None, None
        m = self._manifest_fn()
        try:
            margins = _margins_from_manifest(m)
        except FenceError as e:
            self.raw = self._stored_boundary
            return None, str(e)
        bkey = json.dumps(margins["basis"], sort_keys=True)
        if self._cache_key == bkey:
            self.raw = self._stored_boundary if self._cached_error else None
            return self._cached_fence, self._cached_error
        try:
            norm = validate(self._stored_boundary, manifest=m)
            for meta_k in ("updated", "by"):
                if meta_k in self._stored_boundary:
                    norm[meta_k] = self._stored_boundary[meta_k]
        except FenceError as e:
            err_s = str(e)
            log.error("stored geofence %s invalid: %s", self.path, err_s)
            self._cache_key = bkey
            self._cached_fence = None
            self._cached_error = err_s
            self.raw = self._stored_boundary
            return None, err_s
        self._cache_key = bkey
        self._cached_fence = norm
        self._cached_error = None
        self.raw = None
        return norm, None

    @property
    def error(self):
        with self._lock:
            return self._resolve()[1]

    @property
    def fence(self):
        with self._lock:
            return _copy_fence(self._resolve()[0])

    def get(self):
        with self._lock:
            return _copy_fence(self._resolve()[0])

    def set(self, body, by, *, manifest=None, homes=None):
        m = self._manifest_fn() if manifest is None else manifest
        validated = validate(body, manifest=m, homes=homes)
        full = {**validated, "updated": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "by": by}
        # Store the drawn boundary plus margin (audit only); flight_area is always recomputed, never stored as truth.
        disk_obj = {k: v for k, v in full.items() if k != "flight_area"}
        with self._lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp_name = None
            try:
                with tempfile.NamedTemporaryFile(
                    "w", dir=self.path.parent, prefix=f".{self.path.name}.", suffix=".tmp", delete=False, encoding="utf-8"
                ) as fp:
                    tmp_name = fp.name
                    fp.write(json.dumps(disk_obj, indent=1))
                os.chmod(tmp_name, 0o600)   # it's someone's property: not world-readable
                os.replace(tmp_name, self.path)
            except BaseException:
                if tmp_name is not None:
                    try:
                        os.unlink(tmp_name)
                    except OSError:
                        pass
                raise
            self._stored_boundary = {k: v for k, v in disk_obj.items() if k != "margin"}
            self._file_error = None
            self.raw = None
            self._cache_key = json.dumps(validated["margin"]["basis"], sort_keys=True)
            self._cached_fence = full
            self._cached_error = None
        return _copy_fence(full)

    def clear(self):
        with self._lock:
            self._stored_boundary = None
            self._file_error = None
            self.raw = None
            self._cache_key = None
            self._cached_fence = None
            self._cached_error = None
            if self.path.exists() or self.path.is_symlink():
                self.path.unlink()

    # -- checks ---------------------------------------------------------------
    def _local(self, home):
        f = self.get()
        if not f or home is None:
            return None
        boundary_inc = [to_ne(home, a, b) for a, b in f["inclusion"]]
        if not inside((0.0, 0.0), boundary_inc):
            return None   # this drone's home isn't in the property: not its site
        fa = f["flight_area"]
        inc = [to_ne(home, a, b) for a, b in fa["inclusion"]]
        exc = [[to_ne(home, a, b) for a, b in p] for p in fa["exclusions"]]
        rallies = [to_ne(home, rp["lat"], rp["lon"]) for rp in (f.get("rally_points") or [])]
        return f, inc, exc, rallies

    def applies(self, home):
        return self._local(home) is not None

    def would_apply(self, home):
        """Whether an invalid stored fence would apply to `home`. Fails closed (True) unless `home` is known
        and the raw stored fence has a valid inclusion polygon that does not contain `home`."""
        with self._lock:
            _, err = self._resolve()
            raw = self.raw
        if not err:
            return self.applies(home)
        if home is not None and isinstance(raw, dict):
            try:
                inc_ll = _poly(raw.get("inclusion"), "inclusion")
            except FenceError:
                pass
            else:
                inc = [to_ne(home, a, b) for a, b in inc_ll]
                span = max(math.hypot(p[0] - q[0], p[1] - q[1]) for p in inc for q in inc)
                if span <= 2000:
                    return inside((0.0, 0.0), inc)
        return True

    def check(self, home, points=(), path=(), altitude=None, current_alt=None):
        """Refuse (FenceError with a reason) if the stored fence is invalid for this drone, if any point
        (north, east from home) or path segment is outside the flight area or inside an exclusion, if the altitude
        is over the flight-area ceiling, or if horizontal motion leaves the Home/Rally vertical pad cylinder below
        (or with unknown altitude for) `min_cruise_altitude_m`. No-op when the fence doesn't apply."""
        with self._lock:
            f_resolved, err = self._resolve()
        if err:
            if self.would_apply(home):
                raise FenceError(f"stored fence invalid: {err}")
            return
        if not f_resolved or home is None:
            return
        boundary_inc = [to_ne(home, a, b) for a, b in f_resolved["inclusion"]]
        if not inside((0.0, 0.0), boundary_inc):
            return
        fa = f_resolved["flight_area"]
        inc = [to_ne(home, a, b) for a, b in fa["inclusion"]]
        exc = [[to_ne(home, a, b) for a, b in p] for p in fa["exclusions"]]
        rallies = [to_ne(home, rp["lat"], rp["lon"]) for rp in (f_resolved.get("rally_points") or [])]

        h_margin = f_resolved["margin"]["horizontal_m"]
        v_margin = f_resolved["margin"]["vertical_m"]
        fa_alt = fa["max_altitude_m"]
        if altitude is not None:
            if isinstance(altitude, bool) or not math.isfinite(float(altitude)):
                raise FenceError("altitude must be a finite number")
            if altitude > fa_alt:
                raise FenceError(
                    f"{altitude:g} m is above the flight area's {fa_alt:g} m ceiling "
                    f"(property ceiling {f_resolved['max_altitude_m']:g} m - {v_margin} m stopping margin)"
                )

        outside_msg = f"is outside the flight area ({h_margin} m inside the property boundary so the drone can stop in time)"
        samples = [(p, True) for p in points]
        for a, b in path:   # every 2 m along each leg
            n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) // 2))
            samples += [((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n), False) for k in range(n + 1)]
        for p, is_target in samples:
            where = f"N{p[0]:.0f} E{p[1]:.0f}"
            if not inside(p, inc):
                raise FenceError(f"{where} {outside_msg}" + ("" if is_target else " (on the way there)"))
            if is_target and edge_distance(p, inc) < MARGIN_M:
                raise FenceError(f"{where} is within {MARGIN_M:g} m of the flight area edge")
            for x in exc:
                if inside(p, x):
                    raise FenceError(f"{where} is inside a no-fly area of the geofence" + ("" if is_target else " (on the way there)"))
                if is_target and edge_distance(p, x) < MARGIN_M:
                    raise FenceError(f"{where} is within {MARGIN_M:g} m of a no-fly area edge")

        if path:
            from shapely.geometry import LineString, Polygon
            from shapely.ops import unary_union

            fa_poly = Polygon(inc)
            exc_polys = [Polygon(x) for x in exc]
            flyable_poly = fa_poly.difference(unary_union(exc_polys)) if exc_polys else fa_poly
            for a, b in path:
                if a == b:
                    continue
                seg = LineString([a, b])
                if not fa_poly.covers(seg):
                    outside = seg.difference(fa_poly)
                    pt = outside.representative_point()
                    raise FenceError(f"N{pt.x:.0f} E{pt.y:.0f} {outside_msg} (on the way there)")
                if exc_polys and not flyable_poly.covers(seg):
                    hit = seg.difference(flyable_poly)
                    pt = hit.representative_point()
                    raise FenceError(f"N{pt.x:.0f} E{pt.y:.0f} is inside a no-fly area of the geofence (on the way there)")

        min_floor = float(f_resolved.get("min_cruise_altitude_m") or 0.0)
        if min_floor > 0 and samples:
            pads = [(0.0, 0.0), *rallies]
            in_single_pad = any(
                all(math.hypot(p[0] - pad[0], p[1] - pad[1]) <= PAD_RADIUS_M for p, _ in samples)
                for pad in pads
            )
            eff_alt = altitude if altitude is not None else current_alt
            if not in_single_pad:
                if eff_alt is None or isinstance(eff_alt, bool) or not math.isfinite(float(eff_alt)):
                    raise FenceError("altitude unknown: cannot confirm the cruise floor")
                if eff_alt < min_floor:
                    raise FenceError(
                        f"{eff_alt:g} m is below the geofence's {min_floor:g} m minimum safe cruise floor (above trees)"
                    )


def home_of(state):
    """A drone's PX4 Home (lat, lon) from its drone_core state; None while Home is unknown.

    Fence, flight-area and rally points are compared in N/E metres from this point (to_ne(home, ...)), the
    same frame as command arguments and the API's position north/east; the fleet commands add PX4's local
    Home offset only when they hand a point to drone_core."""
    from fleet import home_of_state   # here, not at import: fleet imports flights, which imports this module
    h = home_of_state(state)
    return (h["lat"], h["lon"]) if h and h["lat"] is not None else None


def command_shape(command, args, here):
    """What a command would make the drone cross: (targets, legs, altitude). here = (north, east)."""
    a = args or {}
    alt = a.get("altitude")
    alt = (float(alt) if (isinstance(alt, (int, float)) and not isinstance(alt, bool))
           or (isinstance(alt, str) and alt.strip()) else None)
    if command == "takeoff":
        return [], [], (10.0 if alt is None else alt)
    if command == "goto":
        t = (float(a["north"]), float(a["east"]))
        return [t], [(here, t)], alt
    if command == "orbit":
        c, r = (float(a["north"]), float(a["east"])), float(a.get("radius", 20.0))
        ring = [(c[0] + r * math.cos(2 * math.pi * k / 24), c[1] + r * math.sin(2 * math.pi * k / 24)) for k in range(24)]
        return ring, [(here, ring[0])] + list(zip(ring, ring[1:] + ring[:1])), alt
    if command == "patrol":
        route = [(float(n), float(e)) for n, e in a.get("route") or []]
        legs = [(here, route[0])] + list(zip(route, route[1:])) + [(route[-1], route[0]), (route[-1], (0.0, 0.0))] if route else []
        return route, legs, (15.0 if alt is None else alt)
    return [], [], None
