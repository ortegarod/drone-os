"""Inspect: roof/area survey (lawnmower) or point orbit with a customer report.

Survey mode: given an `outline` polygon (north/east metres from home) or a center point (`north`,
`east`) plus `size` (or `length`/`width`), flies parallel passes aligned with the area's long axis
at a safe height (>= 45 m; trees reach ~40 m in the sim), offsets each pass back by `altitude` m so
the 45-degree-down forward camera sweeps right across the target area, takes a GPS-tagged photo
every `photo_every_m` metres, then returns home.

Circle mode (default when only `north` and `east` are given, or `mode="circle"`): circles the point
with PX4's orbit and takes a photo every `photo_every` seconds.

Run: uvicorn service:app --host 127.0.0.1 --port 8092
Env: INSPECT_CONFIG (json {"api", "token"}), INSPECT_REPORTS (dir), CAMERA_URL
"""

import math

from droneos.plugin import Plugin, arg

GEOFENCE_M = 290.0          # PX4 cylinder is 300 m from home; keep a margin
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


def outline_points(v):
    """[[north, east], ...] or 'N,E N,E N,E ...' in metres from home."""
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
    if any(math.hypot(n, e) > GEOFENCE_M for n, e in pts):
        raise ValueError(f"all corners must be within {GEOFENCE_M:g} m of home")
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
    if any(math.hypot(n, e) > GEOFENCE_M for n, e in rect):
        raise ValueError(f"survey area must stay within {GEOFENCE_M:g} m of home")
    return rect


def _step_m(a):
    if a.get("photo_every_m") is not None:
        return float(a["photo_every_m"])
    if a.get("photo_every") is not None and a["photo_every"] != 10.0:
        return float(a["photo_every"])
    return 15.0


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
        if inc and not _inside_poly((n, e), inc):
            return False
        for ex in fence.get("exclusions") or []:
            if _inside_poly((n, e), ex):
                return False
    return True


def _camera_station(gn, ge, dn, de, standoff, fence, max_r):
    """Drone (north, east) looking along (dn, de) so the 45-deg-down camera hits (gn, ge), clamped inside fence."""
    for k in range(20, -1, -1):
        c = standoff * (k / 20.0)
        pn, pe = gn - c * dn, ge - c * de
        if _point_allowed(pn, pe, fence, max_r):
            return [round(pn, 2), round(pe, 2)]
    return [round(gn, 2), round(ge, 2)]


def plan_survey(poly, altitude=50.0, step_m=15.0, lane_spacing=None, fence=None):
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
    fence_r = (fence or {}).get("radius")
    max_r = min(GEOFENCE_M, float(fence_r) - 5.0) if fence_r else GEOFENCE_M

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
            stations.append({"drone": drone_pt, "target": [round(gn, 2), round(ge, 2)]})
        lanes.append({"heading": heading, "stations": stations})
    return lanes


def check(a):
    if is_survey(a):
        poly = resolve_polygon(a)
        step = _step_m(a)
        if not 3.0 <= step <= 100.0:
            raise ValueError("photo spacing must be 3-100 m")
        if not plan_survey(poly, altitude=a["altitude"], step_m=step, lane_spacing=a.get("lane_spacing")):
            raise ValueError("area is too small to plan survey passes")
    else:
        if a.get("outline") is not None:
            raise ValueError("outline cannot be used in circle mode")
        missing = [k for k in ("north", "east") if a.get(k) is None]
        if missing:
            raise ValueError("; ".join(f"{k} is required" for k in missing))
        if math.hypot(a["north"], a["east"]) + a["radius"] > GEOFENCE_M:
            raise ValueError(f"orbit circle must stay within {GEOFENCE_M:g} m of home")


def started(a):
    if not is_survey(a):
        return f"circle N{a['north']:g} E{a['east']:g}, r {a['radius']:g} m, {a['minutes']:g} min"
    poly = resolve_polygon(a)
    lanes = plan_survey(poly, altitude=a["altitude"], step_m=_step_m(a), lane_spacing=a.get("lane_spacing"))
    shots = sum(len(ln["stations"]) for ln in lanes)
    cn = sum(p[0] for p in poly) / len(poly)
    ce = sum(p[1] for p in poly) / len(poly)
    where = a.get("site") or a.get("title") or f"N{cn:.0f} E{ce:.0f}"
    return f"survey {where}: {len(lanes)} pass{'es' if len(lanes) != 1 else ''}, ~{shots} photos at {a['altitude']:g} m"


def _angle(a, b):
    return 180.0 if a is None else abs((float(a) - b + 180.0) % 360.0 - 180.0)


def _pos(s):
    p = s.get("position") or {}
    return float(p.get("north") or 0.0), float(p.get("east") or 0.0), float(p.get("altitude") or 0.0)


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
            altitude: float = arg(50.0, min=45, max=120),
            minutes: float = arg(2.0, min=0.2, max=30),
            photo_every: float = arg(10.0, min=3, max=120),
            photo_every_m: float = arg(None, min=3, max=100),
            lane_spacing: float = arg(None, min=8, max=120),
            title: str = "",
            site: str = ""):
    if title:
        job.report["title"] = title
    if site:
        job.report["site"] = site
    job.save()

    if not is_survey(job.args):
        job.report["mode"] = "circle"
        job.save()
        job.climb(altitude)   # trees reach ~40 m: be up there before moving sideways
        job.event(job.drone.orbit(north, east, radius=radius, speed=speed, altitude=altitude))
        job.sleep(min(15.0, 60 * minutes))   # let it get onto the circle first
        for _ in range(max(1, int(60 * minutes // photo_every))):
            job.photo()
            job.sleep(photo_every)
        job.home()
        return f"{len(job.report['photos'])} photos around N{north:g} E{east:g}; returning home"

    poly = resolve_polygon(job.args)
    step = _step_m(job.args)
    fence = job.fence()
    lanes = plan_survey(poly, altitude=altitude, step_m=step, lane_spacing=lane_spacing, fence=fence)
    total_shots = sum(len(ln["stations"]) for ln in lanes)
    job.report.update(
        mode="survey",
        outline=poly,
        photo_every_m=step,
        lanes=[[st["drone"] for st in ln["stations"]] for ln in lanes],
    )
    job.save()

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
