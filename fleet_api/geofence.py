"""Property geofence: polygons, above-tree cruise floor, and backup landing spots (Rally Points).

One fence for the site: an inclusion polygon (stay inside), optional exclusion polygons (stay out:
the house, a neighbour's yard), a height ceiling (`max_altitude_m`), an optional above-tree cruise
floor (`min_cruise_altitude_m`), a return-home ceiling (`rtl_return_alt_m`), and optional backup
landing spots (`rally_points` -> PX4 `MAV_MISSION_TYPE_RALLY` with `RTL_TYPE = 0`).

It applies to any drone whose home is inside the inclusion polygon (PX4 likewise refuses a fence
that doesn't contain home); other drones (another site, the Baylands sim) keep the plain PX4
cylinder. Flat-earth maths: fine at property scale.

PX4 v1.15.4 references:
  - Fence polygons & ceiling: `src/modules/mavlink/mavlink_mission.cpp:940-969, 1174-1200, 1498-1501`,
    `src/modules/dataman/dataman.h:85` (`DM_KEY_FENCE_POINTS_MAX = 64`), `GF_MAX_VER_DIST`, `GF_ACTION = 3`.
  - Rally points (`MAV_MISSION_TYPE_RALLY`, `MAV_CMD_NAV_RALLY_POINT = 5100`, `frame = 3`):
    `src/modules/mavlink/mavlink_mission.cpp:972-975, 1204-1208, 1510-1521`, `dataman.h:83`
    (`DM_KEY_SAFE_POINTS_MAX = 32`), `src/modules/navigator/rtl.cpp:54-55, 452-550` (`alt_m` is ground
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
MARGIN_M = 3.0               # targets and rally spots this close to a fence/exclusion edge are refused
PAD_RADIUS_M = 10.0          # vertical pad cylinder around Home & Rally Points; must match RTL_MIN_DIST in config/bvlos_release.json
RTL_CEILING_MARGIN_M = 5.0   # headroom below max_altitude_m so PX4's strict/predicted fence never trips on RTL climb
MAX_FENCE_ITEMS = 64         # PX4 dataman DM_KEY_FENCE_POINTS_MAX
MAX_RALLY_POINTS = 32        # PX4 dataman DM_KEY_SAFE_POINTS_MAX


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


def validate(body):
    """The fence as sent by an operator -> the stored form; FenceError if it's no good."""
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

    exc_ne = [[to_ne(c, a, b) for a, b in p] for p in exc]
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
        rp_ne = to_ne(c, lat_r, lon_r)
        if not inside(rp_ne, inc_ne):
            raise FenceError(f"rally point '{name}' is outside the geofence")
        if edge_distance(rp_ne, inc_ne) < MARGIN_M:
            raise FenceError(f"rally point '{name}' is within {MARGIN_M:g} m of the geofence edge")
        for x_idx, x_ne in enumerate(exc_ne):
            if inside(rp_ne, x_ne):
                raise FenceError(f"rally point '{name}' is inside exclusion {x_idx + 1} (no-fly area)")
            if edge_distance(rp_ne, x_ne) < MARGIN_M:
                raise FenceError(f"rally point '{name}' is within {MARGIN_M:g} m of exclusion {x_idx + 1} (no-fly area)")

        rallies.append({"name": name, "lat": lat_r, "lon": lon_r, "alt_m": round(alt_m, 2)})

    alt_r = round(alt, 2)
    min_alt_r = round(min_alt, 2)
    max_rally_alt = max((0.0, *(r["alt_m"] for r in rallies)))
    rtl_limit = round(alt_r - RTL_CEILING_MARGIN_M, 2)
    if rtl_explicit is None:
        rtl_alt = round(max(min_alt_r, min(rtl_limit - max_rally_alt, 30.0)), 2)
        if rtl_alt < 2.0 and alt_r >= 2.0:
            rtl_alt = 2.0
    else:
        rtl_alt = round(rtl_explicit, 2)
    if rtl_alt < 2.0 or rtl_alt > alt_r:
        raise FenceError(f"rtl_return_alt_m: must be between 2 m and max_altitude_m ({alt_r:g} m)")
    if min_alt_r > 0 and rtl_alt < min_alt_r:
        raise FenceError(f"rtl_return_alt_m ({rtl_alt:g} m) must be >= min_cruise_altitude_m ({min_alt_r:g} m)")
    rtl_climb = round(rtl_alt + max_rally_alt, 2)
    if rtl_climb > rtl_limit + 1e-9:
        if max_rally_alt > 0:
            raise FenceError(
                f"return climb {rtl_climb:g} m (rtl_return_alt_m {rtl_alt:g} m + highest rally alt_m "
                f"{max_rally_alt:g} m) exceeds max_altitude_m {alt_r:g} m - {RTL_CEILING_MARGIN_M:g} m ({rtl_limit:g} m)"
            )
        raise FenceError(
            f"rtl_return_alt_m ({rtl_alt:g} m) exceeds max_altitude_m {alt_r:g} m - {RTL_CEILING_MARGIN_M:g} m ({rtl_limit:g} m)"
        )

    return {
        "inclusion": inc,
        "exclusions": exc,
        "max_altitude_m": alt_r,
        "min_cruise_altitude_m": min_alt_r,
        "rtl_return_alt_m": rtl_alt,
        "rally_points": rallies,
    }


def _copy_fence(f):
    if not f:
        return None
    return json.loads(json.dumps(f))


class Geofence:
    def __init__(self, path):
        self.path = Path(path).expanduser()
        self._lock = threading.Lock()
        self.fence = None
        self.raw = None
        self.error = None
        try:
            text = self.path.read_text(encoding="utf-8")
        except FileNotFoundError:
            if self.path.is_symlink():
                self.error = f"broken symlink {self.path}"
                log.error("stored geofence %s invalid: %s", self.path, self.error)
        except (OSError, UnicodeDecodeError) as e:
            self.error = str(e)
            log.error("stored geofence %s invalid: %s", self.path, self.error)
        else:
            try:
                raw = json.loads(text)
            except ValueError as e:
                self.raw = text
                self.error = str(e)
                log.error("stored geofence %s invalid: %s", self.path, self.error)
            else:
                try:
                    norm = validate(raw)
                except FenceError as e:
                    self.raw = raw
                    self.error = str(e)
                    log.error("stored geofence %s invalid: %s", self.path, self.error)
                else:
                    for meta_k in ("updated", "by"):
                        if meta_k in raw:
                            norm[meta_k] = raw[meta_k]
                    self.fence = norm

    def get(self):
        with self._lock:
            return _copy_fence(self.fence)

    def set(self, body, by):
        f = {**validate(body), "updated": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "by": by}
        with self._lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp_name = None
            try:
                with tempfile.NamedTemporaryFile(
                    "w", dir=self.path.parent, prefix=f".{self.path.name}.", suffix=".tmp", delete=False, encoding="utf-8"
                ) as fp:
                    tmp_name = fp.name
                    fp.write(json.dumps(f, indent=1))
                os.chmod(tmp_name, 0o600)   # it's someone's property: not world-readable
                os.replace(tmp_name, self.path)
            except BaseException:
                if tmp_name is not None:
                    try:
                        os.unlink(tmp_name)
                    except OSError:
                        pass
                raise
            self.fence = f
            self.raw = None
            self.error = None
        return _copy_fence(f)

    def clear(self):
        with self._lock:
            self.fence = None
            self.raw = None
            self.error = None
            if self.path.exists() or self.path.is_symlink():
                self.path.unlink()

    # -- checks ---------------------------------------------------------------
    def _local(self, home):
        f = self.get()
        if not f or home is None:
            return None
        inc = [to_ne(home, a, b) for a, b in f["inclusion"]]
        if not inside((0.0, 0.0), inc):
            return None   # this drone's home isn't in the fence: not its site
        exc = [[to_ne(home, a, b) for a, b in p] for p in f["exclusions"]]
        rallies = [to_ne(home, rp["lat"], rp["lon"]) for rp in (f.get("rally_points") or [])]
        return f, inc, exc, rallies

    def applies(self, home):
        return self._local(home) is not None

    def would_apply(self, home):
        """Whether an invalid stored fence would apply to `home`. Fails closed (True) unless `home` is known
        and the raw stored fence has a valid inclusion polygon that does not contain `home`."""
        with self._lock:
            err, raw = self.error, self.raw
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
        (north, east from home) or path segment is outside the fence or inside an exclusion, if the altitude
        is over `max_altitude_m`, or if horizontal motion leaves the Home/Rally vertical pad cylinder below
        (or with unknown altitude for) `min_cruise_altitude_m`. No-op when the fence doesn't apply."""
        with self._lock:
            err = self.error
        if err:
            if self.would_apply(home):
                raise FenceError(f"stored fence invalid: {err}")
            return
        loc = self._local(home)
        if loc is None:
            return
        f, inc, exc, rallies = loc
        if altitude is not None:
            if isinstance(altitude, bool) or not math.isfinite(float(altitude)):
                raise FenceError("altitude must be a finite number")
            if altitude > f["max_altitude_m"]:
                raise FenceError(f"{altitude:g} m is above the geofence's {f['max_altitude_m']:g} m limit")
        samples = [(p, True) for p in points]
        for a, b in path:   # every 2 m along each leg
            n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) // 2))
            samples += [((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n), False) for k in range(n + 1)]
        for p, is_target in samples:
            where = f"N{p[0]:.0f} E{p[1]:.0f}"
            if not inside(p, inc):
                raise FenceError(f"{where} is outside the geofence" + ("" if is_target else " (on the way there)"))
            if is_target and edge_distance(p, inc) < MARGIN_M:
                raise FenceError(f"{where} is within {MARGIN_M:g} m of the geofence edge")
            for x in exc:
                if inside(p, x):
                    raise FenceError(f"{where} is inside a no-fly area of the geofence" + ("" if is_target else " (on the way there)"))

        min_floor = float(f.get("min_cruise_altitude_m") or 0.0)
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


def home_of(state, home_z=None):
    """A drone's home (lat, lon) from its GPS position minus its local offset; None if unknown."""
    try:
        lat, lon = float(state["latitude"]), float(state["longitude"])
        n, e = float(state["local_x"]), float(state["local_y"])
    except (KeyError, TypeError, ValueError):
        return None
    if lat != lat or lon != lon or (lat == 0 and lon == 0):
        return None
    return (lat - n / M_PER_DEG, lon - e / (M_PER_DEG * math.cos(math.radians(lat))))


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
