"""Inspect: roof/area survey (lawnmower) or point orbit with a customer report.

Survey mode: given an `outline` polygon (north/east metres from PX4 Home) or a center point (`north`,
`east`) plus `size` (or `length`/`width`), flies parallel passes aligned with the area's long axis
within the site's fence altitude band (from `min_cruise_altitude_m`, or 2 m with no fence floor,
up to `max_altitude_m - 5 m`, default `min(40, max)`), offsets each pass back by `altitude` m so
the 45-degree-down forward camera sweeps across the target area, takes a GPS-tagged photo every
`photo_every_m` metres (`photo_every` is ignored in survey mode), then returns home.

Circle mode (default when only `north` and `east` are given, or `mode="circle"`): circles the point
with PX4's orbit within the same fence altitude band and takes a photo every `photo_every` seconds.

Run: uvicorn service:app --host 127.0.0.1 --port 8092
Env: INSPECT_CONFIG (json {"api", "token"}), INSPECT_REPORTS (dir), CAMERA_URL
"""

import math

from droneos.plugin import DRONEOS_MAX_HEIGHT_M, Plugin, arg

RADIUS_MARGIN_M = 10.0      # stay this far inside PX4's GF_MAX_HOR_DIST cylinder around PX4 Home
FENCE_MARGIN_M = 3.0        # target distance margin from fence edges (matches fleet_api/geofence.py MARGIN_M)
CEILING_MARGIN_M = 5.0      # headroom below fence ceiling (matches fleet_api/geofence.py RTL_CEILING_MARGIN_M)
MIN_NO_FLOOR_ALT_M = 2.0    # minimum operating altitude when no fence cruise floor is configured
DEFAULT_ALT_CAP_M = 40.0    # preferred default operating altitude before clamping into [min, max]
DEFAULT_STEP_M = 15.0       # default along-pass photo spacing in metres for survey mode
CAM_PITCH_DEG = 45.0        # camera looks 45 deg down along the drone's nose
CAM_TAN = math.tan(math.radians(CAM_PITCH_DEG))

plugin = Plugin("inspect")


def _orient(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _segments_cross(a, b, c, d):
    o1, o2 = _orient(a, b, c), _orient(a, b, d)
    o3, o4 = _orient(c, d, a), _orient(c, d, b)
    return (o1 * o2 < -1e-9) and (o3 * o4 < -1e-9)


def polygon_area(pts):
    return 0.5 * abs(sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1]
                         for i in range(len(pts))))


def _inside_poly(pt, poly):
    """Point in polygon (ray casting); matches fleet_api/geofence.py inside()."""
    n, e = pt
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        ni, ei = poly[i]
        nj, ej = poly[j]
        if (ei > e) != (ej > e):
            at_n = ni + (nj - ni) * (e - ei) / (ej - ei)
            if n < at_n:
                inside = not inside
        j = i
    return inside


def _edge_distance(pt, poly):
    """Minimum distance from pt to any edge of poly; matches fleet_api/geofence.py edge_distance()."""
    best = float("inf")
    for i in range(len(poly)):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % len(poly)]
        dx, dy = bx - ax, by - ay
        ln2 = dx * dx + dy * dy
        t = 0.0 if ln2 == 0 else max(0.0, min(1.0, ((pt[0] - ax) * dx + (pt[1] - ay) * dy) / ln2))
        best = min(best, math.hypot(pt[0] - (ax + t * dx), pt[1] - (ay + t * dy)))
    return best


def _poly_edges_cross(a, b, poly):
    m = len(poly)
    return any(_segments_cross(a, b, poly[i], poly[(i + 1) % m]) for i in range(m))


def outline_points(v):
    """[[north, east], ...] or 'N,E N,E N,E ...' in metres from PX4 Home."""
    if v is None or v == "" or v == []:
        return None
    if isinstance(v, str):
        tokens = [t for t in v.replace(";", " ").split() if t]
        pts = []
        for t in tokens:
            parts = t.split(",")
            if len(parts) != 2:
                raise ValueError("each point must be 'north,east'")
            pts.append([float(parts[0]), float(parts[1])])
    elif isinstance(v, (list, tuple)):
        pts = []
        for p in v:
            if not isinstance(p, (list, tuple)) or len(p) != 2:
                raise ValueError("each point must be [north, east]")
            pts.append([float(p[0]), float(p[1])])
    else:
        raise ValueError("must be a list of [north, east] points")
    if any(not (math.isfinite(n) and math.isfinite(e)) for n, e in pts):
        raise ValueError("coordinates must be finite numbers")
    if len(pts) >= 4 and math.dist(pts[0], pts[-1]) < 0.1:
        pts = pts[:-1]
    if not 3 <= len(pts) <= 50:
        raise ValueError("must have 3-50 corner points")
    m = len(pts)
    for i in range(m):
        for j in range(i + 2, m):
            if i == 0 and j == m - 1:
                continue
            if _segments_cross(pts[i], pts[(i + 1) % m], pts[j], pts[(j + 1) % m]):
                raise ValueError("outline edges must not cross")
    if polygon_area(pts) < 25.0:
        raise ValueError("area must be at least 25 m^2")
    return [[round(n, 2), round(e, 2)] for n, e in pts]


def area_size(v):
    """Single side in m (50 -> [50, 50]) or [north_m, east_m] / '60x40' / '60,40'."""
    if v is None or v == "":
        return None
    if isinstance(v, (int, float)) and not isinstance(v, bool):
        dims = [float(v), float(v)]
    elif isinstance(v, str):
        s = v.strip().lower().replace("×", "x").replace(",", "x")
        parts = [p for p in s.split("x") if p.strip()]
        if len(parts) == 1:
            dims = [float(parts[0]), float(parts[0])]
        elif len(parts) == 2:
            dims = [float(parts[0]), float(parts[1])]
        else:
            raise ValueError("must be a number or 'LENGTHxWIDTH' (e.g. 50 or 60x40)")
    elif isinstance(v, (list, tuple)) and len(v) in (1, 2):
        dims = [float(v[0]), float(v[-1])]
    else:
        raise ValueError("must be a number or [north_m, east_m]")
    if any(not math.isfinite(x) or not 10.0 <= x <= 400.0 for x in dims):
        raise ValueError("each side must be 10-400 m")
    return [round(dims[0], 2), round(dims[1], 2)]


def is_survey(a):
    m = (a.get("mode") or "").strip().lower()
    if m in ("circle", "orbit"):
        return False
    if m in ("survey", "area", "lawnmower", "grid"):
        return True
    if m:
        raise ValueError("mode must be 'survey' or 'circle'")
    return any(a.get(k) is not None for k in ("outline", "size", "length", "width"))


def resolve_polygon(a):
    """Return [[north, east], ...] for a survey job, or raise ValueError."""
    has_box = any(a.get(k) is not None for k in ("size", "length", "width"))
    if a.get("outline") is not None:
        if has_box:
            raise ValueError("give either outline or center + size, not both")
        return a["outline"]
    missing = [k for k in ("north", "east") if a.get(k) is None]
    if missing:
        raise ValueError("; ".join(f"{k} is required" for k in missing))
    if not has_box:
        raise ValueError("survey needs outline or size (or length/width)")
    if a.get("size") is not None:
        ln, wd = a["size"]
        if a.get("length") is not None:
            ln = a["length"]
        if a.get("width") is not None:
            wd = a["width"]
    else:
        ln = a["length"] if a.get("length") is not None else a["width"]
        wd = a["width"] if a.get("width") is not None else a["length"]
    cn, ce = a["north"], a["east"]
    rect = [
        [round(cn - ln / 2.0, 2), round(ce - wd / 2.0, 2)],
        [round(cn + ln / 2.0, 2), round(ce - wd / 2.0, 2)],
        [round(cn + ln / 2.0, 2), round(ce + wd / 2.0, 2)],
        [round(cn - ln / 2.0, 2), round(ce + wd / 2.0, 2)],
    ]
    return rect


def max_from_home(fence):
    """How far from PX4 Home a job may plan: PX4's GF_MAX_HOR_DIST (fence_for()'s "radius": the drone's live
    value or the release pin, whichever is tighter) minus RADIUS_MARGIN_M. math.inf when neither is set
    (PX4 then has no distance cylinder; the fleet API still checks every leg against the flight area).
    ValueError when the pin leaves no room inside the margin."""
    r = (fence or {}).get("radius")
    if r is None or (not isinstance(r, bool) and isinstance(r, (int, float)) and r == 0):
        return math.inf
    if isinstance(r, bool) or not isinstance(r, (int, float)) or not math.isfinite(r) or r <= RADIUS_MARGIN_M:
        raise ValueError(f"PX4's distance limit from Home (GF_MAX_HOR_DIST = {r!r} m) leaves no room for this job "
                         f"inside the {RADIUS_MARGIN_M:g} m margin")
    return float(r) - RADIUS_MARGIN_M


def _step_m(a):
    """Along-pass photo spacing in metres; `photo_every` (seconds, circle mode) is ignored in survey mode."""
    if a.get("photo_every_m") is not None:
        return float(a["photo_every_m"])
    return DEFAULT_STEP_M


def altitude_band(fence):
    """(min_m, max_m, default_m) from fence_for(); raises ValueError if floor exceeds ceiling - margin."""
    f = fence or {}
    applies = f.get("applies", bool(f.get("inclusion") or f.get("min_cruise_altitude_m")))
    floor = float(f.get("min_cruise_altitude_m") or 0.0) if applies else 0.0
    min_m = round(floor if floor > 0 else MIN_NO_FLOOR_ALT_M, 2)
    fa = f.get("flight_area") if isinstance(f.get("flight_area"), dict) else {}
    ceil_raw = fa.get("max_altitude_m")
    if ceil_raw is None:
        ceil_raw = f.get("max_altitude_m") if f.get("max_altitude_m") is not None else f.get("max_altitude")
    ceil_m = float(ceil_raw) if ceil_raw is not None else DRONEOS_MAX_HEIGHT_M
    max_m = round(ceil_m - CEILING_MARGIN_M, 2)
    if min_m > max_m:
        raise ValueError(
            f"fence leaves no valid altitude band: floor {min_m:g} m > ceiling margin {max_m:g} m "
            f"(max_altitude_m {ceil_m:g} m - {CEILING_MARGIN_M:g} m)"
        )
    default_m = round(max(min_m, min(DEFAULT_ALT_CAP_M, max_m)), 2)
    return min_m, max_m, default_m


def _sweep_axes(poly):
    """Pick unit (along_u, cross_w) parallel to the polygon edge giving the narrowest cross-track span."""
    best = None
    m = len(poly)
    for i in range(m):
        dn = poly[(i + 1) % m][0] - poly[i][0]
        de = poly[(i + 1) % m][1] - poly[i][1]
        ln = math.hypot(dn, de)
        if ln < 1e-3:
            continue
        u = (dn / ln, de / ln)
        w = (-u[1], u[0])
        vs = [p[0] * w[0] + p[1] * w[1] for p in poly]
        span = max(vs) - min(vs)
        if best is None or span < best[0] - 1e-6:
            best = (span, u, w)
    if best is None:
        return (1.0, 0.0), (0.0, 1.0)
    _, u, w = best
    # Canonical sign so axis-aligned North-South roofs start heading North (0 deg) or East (90 deg).
    if u[0] < -1e-6 or (abs(u[0]) <= 1e-6 and u[1] < 0):
        u = (-u[0], -u[1])
        w = (-u[1], u[0])
    return u, w


def _point_allowed(n, e, fence, max_r):
    if math.hypot(n, e) > max_r:
        return False
    if fence:
        inc = fence.get("inclusion")
        if inc and (not _inside_poly((n, e), inc) or _edge_distance((n, e), inc) < FENCE_MARGIN_M):
            return False
        for ex in fence.get("exclusions") or []:
            if _inside_poly((n, e), ex) or _edge_distance((n, e), ex) < 1e-6:
                return False
    return True


def _camera_station(gn, ge, dn, de, standoff, fence, max_r):
    """Drone (north, east) looking along (dn, de) so the 45-deg-down camera hits (gn, ge), clamped inside fence.
    Returns None when both the standoff and the target are disallowed."""
    sn, se = round(gn - standoff * dn, 2), round(ge - standoff * de, 2)
    if _point_allowed(sn, se, fence, max_r):
        return [sn, se]
    if not _point_allowed(round(gn, 2), round(ge, 2), fence, max_r):
        return None
    for k in range(19, -1, -1):
        c = standoff * (k / 20.0)
        pn, pe = round(gn - c * dn, 2), round(ge - c * de, 2)
        if _point_allowed(pn, pe, fence, max_r):
            return [pn, pe]
    return None


def _check_leg_in_fence(a, b, inc, exc, what):
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) // 2))
    for k in range(n + 1):
        p = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
        if inc and not _inside_poly(p, inc):
            raise ValueError(f"{what} leaves the geofence at N{p[0]:.0f} E{p[1]:.0f}")
        for x in exc:
            if _inside_poly(p, x) or _edge_distance(p, x) < 1e-6:
                raise ValueError(f"{what} enters a no-fly exclusion area at N{p[0]:.0f} E{p[1]:.0f}")
    if inc and _poly_edges_cross(a, b, inc):
        raise ValueError(f"{what} crosses the geofence boundary")
    for x in exc:
        if _poly_edges_cross(a, b, x):
            raise ValueError(f"{what} crosses a no-fly exclusion area")


def _check_outline_in_fence(poly, fence):
    if not fence:
        return
    inc = fence.get("inclusion")
    exc = fence.get("exclusions") or []
    if not inc and not exc:
        return
    m = len(poly)
    for i in range(m):
        p = poly[i]
        if inc and not _inside_poly(p, inc):
            raise ValueError(f"survey outline corner N{p[0]:.0f} E{p[1]:.0f} is outside the geofence")
        for x in exc:
            if _inside_poly(p, x) or _edge_distance(p, x) < 1e-6:
                raise ValueError(f"survey outline corner N{p[0]:.0f} E{p[1]:.0f} is inside a no-fly exclusion area")
        _check_leg_in_fence(poly[i], poly[(i + 1) % m], inc, exc, "survey outline edge")


def plan_survey(poly, altitude=DEFAULT_ALT_CAP_M, step_m=DEFAULT_STEP_M, lane_spacing=None, fence=None):
    """Plan boustrophedon lawnmower passes for a 45-deg-down camera over `poly`.

    Returns a list of lanes: [{"heading": deg, "stations": [{"drone": [n, e], "target": [n, e]}, ...]}].
    """
    u, w = _sweep_axes(poly)
    vs = [p[0] * w[0] + p[1] * w[1] for p in poly]
    v_min, v_max = min(vs), max(vs)
    width = max(0.0, v_max - v_min)
    # 45-deg-down 99.7-deg HFOV camera sees >1.2*alt laterally; 0.45*alt gives >60% side overlap.
    spacing = float(lane_spacing) if lane_spacing else max(10.0, round(0.45 * altitude, 1))
    n_lanes = max(1, math.ceil(width / spacing)) if width > 1.0 else 1
    dv = width / n_lanes if width > 0 else 0.0
    standoff = altitude / CAM_TAN   # 45 deg down => horizontal ground offset == altitude
    max_r = max_from_home(fence)

    segments = []
    m = len(poly)
    for i in range(n_lanes):
        v = v_min + (i + 0.5) * dv
        hits = []
        for j in range(m):
            a, b = poly[j], poly[(j + 1) % m]
            va = (a[0] * w[0] + a[1] * w[1]) - v
            vb = (b[0] * w[0] + b[1] * w[1]) - v
            if (va <= 0.0 < vb) or (vb <= 0.0 < va):
                t = va / (va - vb)
                qn = a[0] + t * (b[0] - a[0])
                qe = a[1] + t * (b[1] - a[1])
                hits.append(qn * u[0] + qe * u[1])
        hits.sort()
        for k in range(0, len(hits) - 1, 2):
            s0, s1 = hits[k], hits[k + 1]
            if s1 - s0 >= 0.5:
                segments.append((v, s0, s1))

    lanes = []
    for idx, (v, s0, s1) in enumerate(segments):
        reverse = (idx % 2 == 1)
        dn, de = (-u[0], -u[1]) if reverse else u
        heading = round(math.degrees(math.atan2(de, dn)) % 360.0, 1)
        start_s = s1 if reverse else s0
        seg_len = s1 - s0
        n_steps = max(1, math.ceil(seg_len / step_m))
        ds = seg_len / n_steps
        stations = []
        for k in range(n_steps + 1):
            s = start_s + (-1.0 if reverse else 1.0) * (k * ds)
            gn = s * u[0] + v * w[0]
            ge = s * u[1] + v * w[1]
            drone_pt = _camera_station(gn, ge, dn, de, standoff, fence, max_r)
            if drone_pt is None:
                continue
            stations.append({"drone": drone_pt, "target": [round(gn, 2), round(ge, 2)]})
        if stations:
            lanes.append({"heading": heading, "stations": stations})
    return lanes


def check(a, info=None, fence=None):
    if fence is None:
        drone = (info or {}).get("drone") or "drone1"
        fence = plugin.fence_for(drone)
    min_alt, max_alt, def_alt = altitude_band(fence)
    if a.get("altitude") is None:
        a["altitude"] = def_alt
    alt = float(a["altitude"])
    if not (min_alt <= alt <= max_alt):
        raise ValueError(
            f"altitude {alt:g} m must be within {min_alt:g}-{max_alt:g} m "
            f"(fence floor {min_alt:g} m, ceiling - {CEILING_MARGIN_M:g} m = {max_alt:g} m)"
        )
    if is_survey(a):
        poly = resolve_polygon(a)
        step = _step_m(a)
        if not 3.0 <= step <= 100.0:
            raise ValueError("photo spacing must be 3-100 m")
        max_r = max_from_home(fence)
        if any(math.hypot(n, e) > max_r for n, e in poly):
            raise ValueError(f"the survey area must stay within {max_r:g} m of PX4 Home")
        _check_outline_in_fence(poly, fence)
        lanes = plan_survey(poly, altitude=alt, step_m=step, lane_spacing=a.get("lane_spacing"), fence=fence)
        if not lanes:
            raise ValueError("no valid camera stations inside the geofence for this survey area")
        inc = (fence or {}).get("inclusion")
        exc = (fence or {}).get("exclusions") or []
        if inc or exc:
            here = (fence or {}).get("here")
            pts = ([here] if here is not None else []) + [st["drone"] for ln in lanes for st in ln["stations"]]
            for p1, p2 in zip(pts, pts[1:]):
                _check_leg_in_fence(p1, p2, inc, exc, "survey transit leg")
    else:
        if a.get("outline") is not None:
            raise ValueError("outline cannot be used in circle mode")
        missing = [k for k in ("north", "east") if a.get(k) is None]
        if missing:
            raise ValueError("; ".join(f"{k} is required" for k in missing))
        rad = float(a.get("radius") if a.get("radius") is not None else 20.0)
        max_r = max_from_home(fence)
        if math.hypot(a["north"], a["east"]) + rad > max_r:
            raise ValueError(f"orbit circle must stay within {max_r:g} m of PX4 Home")
        inc = (fence or {}).get("inclusion")
        exc = (fence or {}).get("exclusions") or []
        if inc or exc:
            cn, ce = float(a["north"]), float(a["east"])
            ring = [(cn + rad * math.cos(2 * math.pi * k / 24), ce + rad * math.sin(2 * math.pi * k / 24)) for k in range(24)]
            for p in ring:
                if inc and (not _inside_poly(p, inc) or _edge_distance(p, inc) < FENCE_MARGIN_M):
                    raise ValueError(f"orbit circle leaves the geofence near N{p[0]:.0f} E{p[1]:.0f}")
                for x in exc:
                    if _inside_poly(p, x) or _edge_distance(p, x) < 1e-6:
                        raise ValueError(f"orbit circle enters a no-fly exclusion area near N{p[0]:.0f} E{p[1]:.0f}")
            here = (fence or {}).get("here")
            legs = ([(here, ring[0])] if here is not None else []) + list(zip(ring, ring[1:] + ring[:1]))
            for p1, p2 in legs:
                _check_leg_in_fence(p1, p2, inc, exc, "orbit circle")


def started(a, job=None):
    if not is_survey(a):
        return f"circle N{a['north']:g} E{a['east']:g}, r {a['radius']:g} m, {a['minutes']:g} min"
    poly = resolve_polygon(a)
    drone = getattr(getattr(job, "drone", None), "name", None) or "drone1"
    try:
        fence = plugin.fence_for(drone)
    except Exception:
        fence = None
    alt = float(a["altitude"]) if a.get("altitude") is not None else altitude_band(fence)[2]
    cn = sum(p[0] for p in poly) / len(poly)
    ce = sum(p[1] for p in poly) / len(poly)
    where = a.get("site") or a.get("title") or f"N{cn:.0f} E{ce:.0f}"
    try:
        lanes = plan_survey(poly, altitude=alt, step_m=_step_m(a), lane_spacing=a.get("lane_spacing"), fence=fence)
    except ValueError:
        return f"survey {where} at {alt:g} m"
    shots = sum(len(ln["stations"]) for ln in lanes)
    return f"survey {where}: {len(lanes)} pass{'es' if len(lanes) != 1 else ''}, ~{shots} photos at {alt:g} m"


def _angle(a, b):
    return 180.0 if a is None else abs((float(a) - b + 180.0) % 360.0 - 180.0)


def _pos(s):
    """(north, east, altitude) from/above PX4 Home; NaN while Home is unknown, so nothing counts as reached."""
    p = s.get("position") or {}
    return tuple(float("nan") if p.get(k) is None else float(p[k]) for k in ("north", "east", "altitude"))


@plugin.job(text=started, check=check)
def inspect(job,
            north: float = arg(None),
            east: float = arg(None),
            outline: outline_points = arg(None),
            size: area_size = arg(None),
            length: float = arg(None, min=10, max=400),
            width: float = arg(None, min=10, max=400),
            mode: str = "",
            radius: float = arg(20.0, min=5, max=100),
            speed: float = arg(3.0, min=1, max=8),
            altitude: float = arg(None, help="m above PX4 Home; defaults to min(40, ceiling - 5) within fence band"),
            minutes: float = arg(2.0, min=0.2, max=30),
            photo_every: float = arg(10.0, min=3, max=120, help="seconds between photos in circle mode (ignored in survey)"),
            photo_every_m: float = arg(None, min=3, max=100, help="metres between photos in survey mode (default 15)"),
            lane_spacing: float = arg(None, min=8, max=120),
            title: str = "",
            site: str = ""):
    if title:
        job.report["title"] = title
    if site:
        job.report["site"] = site
    fence = plugin.fence_for(job.drone.name)
    if altitude is None:
        _, _, altitude = altitude_band(fence)
        job.args["altitude"] = altitude
    job.save()

    if not is_survey(job.args):
        job.report["mode"] = "circle"
        job.save()
        job.climb(altitude)   # reach operating altitude before moving sideways
        job.event(job.drone.orbit(north, east, radius=radius, speed=speed, altitude=altitude))
        job.sleep(min(15.0, 60 * minutes))   # let it get onto the circle first
        for _ in range(max(1, int(60 * minutes // photo_every))):
            job.photo()
            job.sleep(photo_every)
        job.home()
        return f"{len(job.report['photos'])} photos around N{north:g} E{east:g}; returning home"

    poly = resolve_polygon(job.args)
    step = _step_m(job.args)
    lanes = plan_survey(poly, altitude=altitude, step_m=step, lane_spacing=lane_spacing, fence=fence)
    if not lanes:
        raise ValueError("no valid camera stations inside the geofence for this survey area")
    total_shots = sum(len(ln["stations"]) for ln in lanes)
    job.report.update(
        mode="survey",
        outline=poly,
        photo_every_m=step,
        lanes=[[st["drone"] for st in ln["stations"]] for ln in lanes],
    )
    job.save()
    # Farthest a station can be from Home: the distance limit, or with none the farthest planned station.
    reach = max_from_home(fence)
    if not math.isfinite(reach):
        reach = max(math.hypot(*st["drone"]) for ln in lanes for st in ln["stations"])

    job.status(f"climbing to {altitude:g} m")
    here = _pos(job.climb(altitude))[:2]

    done = 0
    for li, lane in enumerate(lanes, 1):
        hdg = lane["heading"]
        for si, st in enumerate(lane["stations"]):
            dn, de = st["drone"]
            gn, ge = st["target"]
            done += 1
            job.status(f"pass {li}/{len(lanes)} · photo {done}/{total_shots}")
            job.drone.goto(dn, de, altitude=altitude, heading=hdg, speed=speed, wait=False)
            far = math.dist((dn, de), here)
            if not math.isfinite(far):   # position from Home unknown: plan for the longest leg
                far = 2 * reach
            yaw_tol = 12.0 if si == 0 else 18.0
            arrived = job.wait_until(
                lambda s, dn=dn, de=de, hdg=hdg, yt=yaw_tol: (
                    math.dist(_pos(s)[:2], (dn, de)) < 2.5
                    and _angle((s.get("position") or {}).get("heading"), hdg) < yt
                ),
                far / max(speed, 1.0) * 2.5 + (45.0 if si == 0 else 25.0),
                every=0.5,
            )
            if not arrived:
                job.event(f"pass {li} point {si + 1}: timeout approaching N{dn:g} E{de:g}, capturing from current pose")
            else:
                job.sleep(0.4)   # let pitch settle after braking so 45-deg camera aims cleanly
            here = _pos(arrived)[:2] if arrived else (dn, de)
            job.photo(pass_num=li, target_north=gn, target_east=ge)

    job.status("returning home")
    job.home()
    cn = sum(p[0] for p in poly) / len(poly)
    ce = sum(p[1] for p in poly) / len(poly)
    label = site or title or f"N{cn:.0f} E{ce:.0f}"
    return f"{len(job.report['photos'])} photos across {len(lanes)} passes over {label}; returning home"


app = plugin.app
