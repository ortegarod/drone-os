#!/usr/bin/env python3
"""DroneOS geofence & rally-point loader: ROS 2 /<drone>/geofence -> PX4 dataman via MAVLink.

drone_core talks to PX4 over uXRCE-DDS only, and PX4 has no uORB/DDS input for fence or safe/rally points:
the navigator reads them from dataman, which only the MAVLink mission manager (MAV_MISSION_TYPE_FENCE /
MAV_MISSION_TYPE_RALLY) writes. This node talks over a dedicated local MAVLink UDP port (multiplexed by
mavlink_hub) to sync polygons, backup safe landing spots (Rally Points), and GF_*/RTL_* parameters.

In : /<drone>/geofence        (std_msgs/String, RELIABLE + VOLATILE) JSON
       {"fence": {"inclusion": [[lat, lon], ...], "exclusions": [[[lat, lon], ...], ...],
                  "max_altitude_m": 60.0, "min_cruise_altitude_m": 20.0, "rtl_return_alt_m": 30.0,
                  "rally_points": [{"name": "Spot 1", "lat": 0.0, "lon": 0.0, "alt_m": 0.0}]}
                 | null, "hash": "...",
        "px4": {"GF_ACTION": 3, "RTL_TYPE": 0, "GF_MAX_VER_DIST_cleared": 50.0}}   (optional; any subset)
     The loader writes GF_MAX_VER_DIST = max_altitude_m and RTL_RETURN_ALT = rtl_return_alt_m with the fence, and
     GF_ACTION, RTL_TYPE and (on clear) GF_MAX_VER_DIST only when the px4 block has them; PX4 keeps the rest.
Out: /<drone>/geofence_status (std_msgs/String, RELIABLE + TRANSIENT_LOCAL) JSON
       {"hash": h, "points": N, "rally_points": R, "rtl_return_alt_m": alt, "min_cruise_altitude_m": floor,
        "error": null | "..."}
     emitted on startup, after every attempt, on /<drone>/sync_geofence, and every STATUS_PERIOD (10 s).
     /<drone>/landing_pads    (drone_interfaces/msg/LandingPads, RELIABLE + TRANSIENT_LOCAL) the pads PX4 RTL can land
     at: PX4 Home + the rally points read back from PX4 (alt_m = pad ground relative to Home, N/E from PX4 Home), with
     the flight area and cruise floor, for the onboard landing-spot check. Published after every verified upload or
     read-back only, so it always describes what PX4 holds.
Srv: /<drone>/sync_geofence   (std_srvs/srv/Trigger) forces immediate MAVLink fence + rally read-back & status publish.

PX4 v1.18.0 & ROS 2 Humble references (PX4 paths under src/modules/):
  - FENCE upload/download/clear: MISSION_COUNT / MISSION_REQUEST_INT / MISSION_ITEM_INT / MISSION_ACK with
    mission_type = MAV_MISSION_TYPE_FENCE (mavlink/mavlink_mission.cpp: read :359-378, transfer setup :1015-1050,
    write :1254-1282, vertex parse :1622-1626), MISSION_CLEAR_ALL (:690); DM_KEY_FENCE_POINTS_MAX = 64
    (dataman/dataman.h:73).
  - RALLY (Safe Points) upload/download/clear: mission_type = MAV_MISSION_TYPE_RALLY (read :380-384, write
    :1284-1288, transfer done :1353-1360, clear :1424, parse :1634-1636), DM_KEY_SAFE_POINTS_MAX = 32 (dataman.h:71).
  - Rally frame & command in RTL: handle_mission_item_int sets _int_mode = true (mavlink_mission.cpp:1124-1131) and
    stores mavlink_mission_item->frame into mission_item.frame (:1656); read-back emits frame 6
    (MAV_FRAME_GLOBAL_RELATIVE_ALT_INT) in int mode for a relative item (:1898-1904). RTL::findClosestSafePoint needs
    nav_cmd == NAV_CMD_RALLY_POINT (5100), dist_to_home > MAX_DIST_FROM_HOME_FOR_LAND_APPROACHES (10.0 m) and
    (dist + MIN_DIST_THRESHOLD [2.0 m]) < min_dist (navigator/rtl.cpp:54-55, 422-475), and
    RTL::extractValidSafePointPosition accepts frames 0/5 (absolute) and 3/6 (altitude relative to Home: the pad's
    ground elevation; return climb ceiling rtl_position.alt + RTL_RETURN_ALT) and rejects others (rtl.cpp:563-590,
    601-640). DroneOS uploads frame 3 and accepts 3 or 6 on read-back.
  - MAVLink parameter types: MavlinkParametersManager requires MAV_PARAM_TYPE_INT32 (bytewise int32-in-float union)
    for PARAM_TYPE_INT32 (GF_ACTION, RTL_TYPE) and MAV_PARAM_TYPE_REAL32 for PARAM_TYPE_FLOAT (GF_MAX_VER_DIST,
    RTL_RETURN_ALT) (mavlink/mavlink_parameters.cpp:224-225).
  - ROS 2 Humble QoS: /<drone>/geofence subscribes RELIABLE + VOLATILE to match rosbridge_websocket;
    /<drone>/geofence_status publishes RELIABLE + TRANSIENT_LOCAL + 10 s heartbeat
    (Concepts/Intermediate/About-Quality-of-Service-Settings.rst:229-241).
Coordinates are kept in memory only (private); logs and status report only hash, counts, and altitudes.
"""

import argparse
import json
import math
import struct
import sys
import threading
import time

MAX_ITEMS = 64
MAX_RALLY_ITEMS = 32
# PX4 params the optional "px4" block of /<drone>/geofence may set (fleet_api fills it from the release manifest):
# name -> (is_int, min, max). The loader writes only what the payload says; PX4 keeps everything else.
PX4_BLOCK_PARAMS = {
    "GF_ACTION": (True, 0, 5),                     # geofence_params.c:62
    "RTL_TYPE": (True, 0, 3),                      # rtl_params.c:117
    "GF_MAX_VER_DIST_cleared": (False, 0.0, 10000.0),  # GF_MAX_VER_DIST to set when the fence is cleared
}
STATUS_PERIOD = 10.0
VERIFY_PERIOD = 30.0  # re-read PX4's fence + rally points; re-upload if either changed (e.g. PX4 restart)

# Standard MAVLink common.xml constants
MAV_FRAME_GLOBAL = 0
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
MAV_FRAME_GLOBAL_INT = 5
MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = 6
MAV_MISSION_TYPE_FENCE = 1
MAV_MISSION_TYPE_RALLY = 2
MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION = 5001
MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION = 5002
MAV_CMD_NAV_RALLY_POINT = 5100


M_PER_DEG = 111320.0
# PX4 RTL ignores rally points this close to Home (v1.18 rtl.cpp:54, :455 MAX_DIST_FROM_HOME_FOR_LAND_APPROACHES).
RALLY_MIN_FROM_HOME_M = 10.0


class FenceError(Exception):
    pass


HOME_MOVE_M = 1.0   # Home displacement that invalidates a rejection (re-check the same fence)


class FenceRefused(FenceError):
    """Fence not applied and PX4 still enforces the PREVIOUS fence. deferred=True: retry later (armed, no Home yet);
    deferred=False: the fence itself is invalid for PX4, do not retry the same hash."""

    def __init__(self, msg, deferred=False):
        super().__init__(msg)
        self.deferred = bool(deferred)


def pack_int32_as_float(val):
    return struct.unpack("<f", struct.pack("<i", int(val)))[0]


def unpack_float_as_int32(val):
    return struct.unpack("<i", struct.pack("<f", float(val)))[0]


def _utc_now():
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def _make_status(fence_hash=None, points=0, rally_points=0, rtl_return_alt_m=None, min_cruise_altitude_m=None,
                 error=None, rejected_hash=None, pending_hash=None, verified_at=None):
    # hash/points/rally_points/rtl_return_alt_m/min_cruise_altitude_m always describe what PX4 / site enforces NOW.
    # rejected_hash: last fence refused as invalid (not retried); pending_hash: fence waiting to be applied
    # (vehicle armed / no Home yet); verified_at: UTC timestamp of the last good upload/read-back check.
    return {
        "hash": fence_hash,
        "points": int(points),
        "rally_points": int(rally_points),
        "rtl_return_alt_m": round(float(rtl_return_alt_m), 2) if rtl_return_alt_m is not None else None,
        "min_cruise_altitude_m": round(float(min_cruise_altitude_m), 2) if min_cruise_altitude_m is not None else None,
        "error": error,
        "rejected_hash": rejected_hash,
        "pending_hash": pending_hash,
        "verified_at": verified_at,
    }


def to_items(fence):
    inc = fence.get("inclusion") or []
    exc = fence.get("exclusions") or []
    if not isinstance(inc, list) or not isinstance(exc, list):
        raise FenceError("invalid polygon list structure")
    polys = [(MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, inc)] + [
        (MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, p) for p in exc
    ]
    items = []
    for cmd, poly in polys:
        if not isinstance(poly, list):
            raise FenceError("polygon must be a list of vertices")
        if len(poly) >= 2 and list(poly[0]) == list(poly[-1]):
            poly = poly[:-1]  # closed ring -> PX4 closes it itself
        if len(poly) < 3:
            raise FenceError(f"polygon with {len(poly)} vertices (PX4 needs >= 3)")
        for pt in poly:
            if not isinstance(pt, (list, tuple)) or len(pt) < 2:
                raise FenceError("invalid vertex tuple")
            try:
                lat, lon = float(pt[0]), float(pt[1])
            except (TypeError, ValueError) as exc:
                raise FenceError("non-numeric vertex coordinate") from exc
            if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
                raise FenceError("vertex out of valid WGS84 range")
            items.append((cmd, lat, lon, len(poly)))
    if not inc:
        raise FenceError("no inclusion polygon")
    if len(items) > MAX_ITEMS:
        raise FenceError(f"{len(items)} vertices > {MAX_ITEMS} (PX4 dataman DM_KEY_FENCE_POINTS_MAX)")
    return items


def _inside(lat, lon, poly):
    """Even-odd ray cast on raw lat/lon, same as PX4 Geofence::insidePolygon (navigator/geofence.cpp)."""
    c = False
    j = len(poly) - 1
    for i in range(len(poly)):
        (ai, oi), (aj, oj) = poly[i], poly[j]
        if ((oi > lon) != (oj > lon)) and (lat < (aj - ai) * (lon - oi) / (oj - oi) + ai):
            c = not c
        j = i
    return c


def home_violations(items, home):
    """Polygons PX4 would silently drop for Home (v1.18 navigator/geofence.cpp:309-320,
    checkHomeRequirementsForGeofence :334-352):
    an inclusion that does not contain Home, or an exclusion that does. `items` from to_items, home=(lat, lon)."""
    out, k = [], 0
    while k < len(items):
        cmd, n = items[k][0], int(items[k][3])
        poly = [(it[1], it[2]) for it in items[k:k + n]]
        inside = _inside(home[0], home[1], poly)
        if cmd == MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION and not inside:
            out.append("inclusion polygon does not contain Home")
        elif cmd == MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION and inside:
            out.append("exclusion polygon contains Home")
        k += max(1, n)
    return out


def to_rally_items(raw_rallies):
    """Validate rally_points list -> [(MAV_CMD_NAV_RALLY_POINT, MAV_FRAME_GLOBAL_RELATIVE_ALT, lat, lon, alt_m)]."""
    if raw_rallies is None:
        return []
    if not isinstance(raw_rallies, list):
        raise FenceError("rally_points must be a list")
    if len(raw_rallies) > MAX_RALLY_ITEMS:
        raise FenceError(f"{len(raw_rallies)} rally points > {MAX_RALLY_ITEMS} (PX4 dataman DM_KEY_SAFE_POINTS_MAX)")
    out = []
    for rp in raw_rallies:
        if not isinstance(rp, dict):
            raise FenceError("rally point entry must be an object")
        if "lat" not in rp or "lon" not in rp:
            raise FenceError("rally point missing lat or lon")
        try:
            lat = float(rp["lat"])
            lon = float(rp["lon"])
            alt_m = float(rp.get("alt_m", 0.0) if rp.get("alt_m") is not None else 0.0)
        except (TypeError, ValueError) as exc:
            raise FenceError("non-numeric rally point field") from exc
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            raise FenceError("rally point out of valid WGS84 range")
        if not (-500.0 <= alt_m <= 10000.0):
            raise FenceError("rally point alt_m out of valid range")
        out.append((MAV_CMD_NAV_RALLY_POINT, MAV_FRAME_GLOBAL_RELATIVE_ALT, lat, lon, alt_m))
    return out


def parse_px4_block(raw):
    """Optional "px4" block -> {name: value} with only the keys present (PX4_BLOCK_PARAMS)."""
    if raw is None:
        return {}
    if not isinstance(raw, dict):
        raise FenceError("px4 field must be an object or null")
    out = {}
    for name, val in raw.items():
        spec = PX4_BLOCK_PARAMS.get(name)
        if spec is None:
            raise FenceError(f"px4.{name}: not a parameter the fence loader sets")
        if val is None:
            continue
        is_int, lo, hi = spec
        if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
            raise FenceError(f"px4.{name}: must be a number")
        if is_int and val != int(val):
            raise FenceError(f"px4.{name}: must be an integer")
        if not (lo <= val <= hi):
            raise FenceError(f"px4.{name}: must be in [{lo:g}, {hi:g}]")
        out[name] = int(val) if is_int else float(val)
    return out


def parse_fence_payload(raw_json):
    """Parse /<drone>/geofence JSON ->
    (hash, fence_items|None, max_alt_m|None, rally_items, rtl_return_alt_m|None, px4 {name: value},
     min_cruise_alt_m|None)."""
    try:
        d = json.loads(raw_json)
    except ValueError as exc:
        raise FenceError(f"invalid JSON ({exc.__class__.__name__})") from exc
    if not isinstance(d, dict):
        raise FenceError("payload must be a JSON object")
    raw_hash = d.get("hash")
    if not isinstance(raw_hash, str) or not raw_hash.strip():
        raise FenceError("missing fence hash")
    h = raw_hash.strip()[:64]
    px4 = parse_px4_block(d.get("px4"))
    f = d.get("fence")
    if f is None:
        return (h, None, None, [], None, px4, None)
    if not isinstance(f, dict):
        raise FenceError("fence field must be an object or null")
    items = to_items(f)
    try:
        max_alt = float(f.get("max_altitude_m") or 0.0)
    except (TypeError, ValueError) as exc:
        raise FenceError("invalid max_altitude_m") from exc
    if not (0.0 < max_alt <= 10000.0):
        raise FenceError("max_altitude_m must be in (0, 10000]")

    raw_rallies = f.get("rally_points") if "rally_points" in f else d.get("rally_points")
    rally_items = to_rally_items(raw_rallies)

    raw_rtl_alt = f.get("rtl_return_alt_m") if f.get("rtl_return_alt_m") is not None else d.get("rtl_return_alt_m")
    rtl_return_alt = None
    if raw_rtl_alt is not None:
        if isinstance(raw_rtl_alt, bool):
            raise FenceError("invalid rtl_return_alt_m")
        try:
            rtl_return_alt = float(raw_rtl_alt)
        except (TypeError, ValueError) as exc:
            raise FenceError("invalid rtl_return_alt_m") from exc
        if not math.isfinite(rtl_return_alt) or not (0.0 < rtl_return_alt <= 10000.0):
            raise FenceError("rtl_return_alt_m must be in (0, 10000]")

    raw_min_alt = (
        f.get("min_cruise_altitude_m")
        if f.get("min_cruise_altitude_m") is not None
        else d.get("min_cruise_altitude_m")
    )
    min_cruise_alt = None
    if raw_min_alt is not None:
        if isinstance(raw_min_alt, bool):
            raise FenceError("invalid min_cruise_altitude_m")
        try:
            min_cruise_alt = float(raw_min_alt)
        except (TypeError, ValueError) as exc:
            raise FenceError("invalid min_cruise_altitude_m") from exc
        if not math.isfinite(min_cruise_alt) or not (0.0 <= min_cruise_alt < max_alt):
            raise FenceError("min_cruise_altitude_m must be in [0, max_altitude_m)")
    return (h, items, max_alt, rally_items, rtl_return_alt, px4, min_cruise_alt)


def parse_site_extras(raw_json):
    """What the landing-spot check needs from /<drone>/geofence beyond what PX4 stores: the cruise floor and the
    rally names. {"cruise_floor_m": float (0 = none), "rally_names": [str]}; never raises (the payload was already
    validated by parse_fence_payload)."""
    try:
        d = json.loads(raw_json)
    except ValueError:
        return {"cruise_floor_m": 0.0, "rally_names": []}
    f = d.get("fence") if isinstance(d, dict) and isinstance(d.get("fence"), dict) else {}
    try:
        floor = float(f.get("min_cruise_altitude_m") or 0.0)
    except (TypeError, ValueError):
        floor = 0.0
    if not math.isfinite(floor) or floor < 0:
        floor = 0.0
    raw = f.get("rally_points") if "rally_points" in f else (d.get("rally_points") if isinstance(d, dict) else None)
    names = [str(rp.get("name") or "")[:40] if isinstance(rp, dict) else "" for rp in (raw or [])]
    return {"cruise_floor_m": floor, "rally_names": names}


def to_ne(home, lat, lon):
    """(north, east) m of (lat, lon) from home (lat, lon): the equirectangular approximation fleet_api uses."""
    return ((lat - home[0]) * M_PER_DEG, (lon - home[1]) * M_PER_DEG * math.cos(math.radians(home[0])))


def _polygons(items):
    """Fence items (to_items / read-back) -> (inclusion [(lat, lon)], [exclusion [(lat, lon)]])."""
    inc, exc, k = [], [], 0
    while k < len(items):
        cmd, n = items[k][0], max(1, int(items[k][3]))
        poly = [(float(it[1]), float(it[2])) for it in items[k:k + n]]
        if cmd == MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION and not inc:
            inc = poly
        elif cmd == MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION:
            exc.append(poly)
        k += n
    return inc, exc


def build_landing_pads(drone, fence_hash, home, home_alt_amsl, fence_items, max_alt_m, rally_items, extras):
    """The /<drone>/landing_pads content (dict) for what PX4 holds: Home first, then each rally point PX4 RTL can use
    (> RALLY_MIN_FROM_HOME_M from Home) with alt_m = its ground relative to Home (frame 3/6, rtl.cpp:577-583) and N/E
    from PX4 Home. home = (lat, lon); fence_items / rally_items as read back from PX4."""
    extras = extras or {}
    names = extras.get("rally_names") or []
    pads = [{"id": "home", "name": "Home", "is_home": True, "lat": float(home[0]), "lon": float(home[1]),
             "alt_m": 0.0, "north_m": 0.0, "east_m": 0.0}]
    for k, (_cmd, _frame, lat, lon, alt_m) in enumerate(rally_items or [], start=1):
        n, e = to_ne(home, lat, lon)
        if math.hypot(n, e) <= RALLY_MIN_FROM_HOME_M:
            continue
        name = names[k - 1] if k - 1 < len(names) and names[k - 1] else f"Spot {k}"
        pads.append({"id": f"rally-{k}", "name": name, "is_home": False, "lat": float(lat), "lon": float(lon),
                     "alt_m": round(float(alt_m), 2), "north_m": round(n, 2), "east_m": round(e, 2)})
    inc, exc = _polygons(fence_items or [])
    return {
        "drone": str(drone),
        "fence_hash": fence_hash or "",
        "home_lat": float(home[0]),
        "home_lon": float(home[1]),
        "home_alt_amsl": float(home_alt_amsl) if home_alt_amsl is not None else float("nan"),
        "cruise_floor_m": float(extras.get("cruise_floor_m") or 0.0),
        "fence_valid": bool(inc),
        "inclusion": inc,
        "exclusions": exc,
        "max_altitude_m": float(max_alt_m or 0.0) if inc else 0.0,
        "pads": pads,
    }


def same(a, b):
    return len(a) == len(b) and all(
        x[0] == y[0] and x[3] == y[3] and abs(x[1] - y[1]) < 2e-7 and abs(x[2] - y[2]) < 2e-7
        for x, y in zip(a, b)
    )


def _is_rel_frame(f):
    return int(f) in (MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)


def same_rally(a, b):
    # PX4 asymmetry: an uploaded frame=3 (MAV_FRAME_GLOBAL_RELATIVE_ALT) is stored verbatim (v1.18
    # mavlink_mission.cpp:1656; RTL accepts 0/5/3/6, rtl.cpp:571-585), while format_mavlink_mission_item
    # (:1898-1904) emits frame=6 (MAV_FRAME_GLOBAL_RELATIVE_ALT_INT) on MISSION_ITEM_INT read-back: compare
    # "relative or not", not the frame number.
    return len(a) == len(b) and all(
        x[0] == y[0]
        and _is_rel_frame(x[1]) == _is_rel_frame(y[1])
        and abs(x[2] - y[2]) < 2e-7
        and abs(x[3] - y[3]) < 2e-7
        and abs(x[4] - y[4]) < 0.05
        for x, y in zip(a, b)
    )


class Px4Link:
    def __init__(self, url, sysid, log):
        self.url, self.sysid, self.log = url, int(sysid), log
        self.m = None
        self.lock = threading.Lock()
        self.texts = []          # (mono, STATUSTEXT) from PX4 seen while talking to it (fence rejection check)
        self.home_alt_amsl = None  # m AMSL from the last HOME_POSITION

    def connect(self):
        from pymavlink import mavutil

        M = mavutil.mavlink
        if self.m is None:
            self.m = mavutil.mavlink_connection(self.url, source_system=245, source_component=190)
        try:
            self.m.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        except Exception:
            pass
        hb = self._recv(["HEARTBEAT"], 5.0)
        if hb is None:
            raise FenceError(f"no heartbeat from sysid {self.sysid} on {self.url}")
        try:
            self.m.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        except Exception:
            pass

    def _recv(self, types, timeout):
        end = time.monotonic() + max(0.05, float(timeout))
        want = list(types) + ([] if "STATUSTEXT" in types else ["STATUSTEXT"])
        while time.monotonic() < end:
            msg = self.m.recv_match(type=want, blocking=True, timeout=max(0.05, min(0.5, end - time.monotonic())))
            if msg is None or msg.get_srcSystem() != self.sysid:
                continue
            if msg.get_type() == "STATUSTEXT":
                self.texts = self.texts[-49:] + [(time.monotonic(), str(getattr(msg, "text", "")))]
                if "STATUSTEXT" not in types:
                    continue
            return msg
        return None

    def fence_rejection(self, since, wait=1.5):
        """PX4 accepts the MAVLink upload into dataman, but its navigator re-checks the fence and silently DROPS any
        polygon that does not contain Home, or the vehicle's position while flying (v1.18 navigator/geofence.cpp:
        309-320, 334-371), leaving no polygon (isEmpty -> every point accepted, :414-417, geofence.h:139). The only
        signal is the STATUSTEXT "Geofence invalid, doesn't contain ..." (:346, :365). v1.18 also clears the whole
        fence when it cannot read it back from dataman: "Geofence load failed, fence is not active" (:226-231,
        :250-256). Returns that text if seen since `since`, else None.
        The navigator re-reads dataman asynchronously (~1 s after the upload in SITL), so listen for `wait` seconds
        from NOW (not from `since`: upload + read-back alone can take longer than that)."""
        def hit():
            for t, txt in self.texts:
                if t >= since and ("geofence invalid" in txt.lower() or "geofence load failed" in txt.lower()):
                    return txt.strip()
            return None
        end = time.monotonic() + wait
        while time.monotonic() < end and hit() is None:
            self._recv(["HEARTBEAT"], min(0.3, max(0.05, end - time.monotonic())))
        return hit()

    def armed(self, timeout=3.0):
        """True/False from the autopilot HEARTBEAT (base_mode SAFETY_ARMED); None if no autopilot heartbeat seen."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            hb = self._recv(["HEARTBEAT"], end - time.monotonic())
            if hb is not None and hb.get_srcComponent() == 1 and int(hb.autopilot) != 8:   # 8 = MAV_AUTOPILOT_INVALID
                return bool(int(hb.base_mode) & 128)                                       # MAV_MODE_FLAG_SAFETY_ARMED
        return None

    def home_position(self, timeout=3.0):
        """(lat, lon) of PX4's Home via MAV_CMD_REQUEST_MESSAGE(HOME_POSITION), or None if Home is not set."""
        for _ in range(2):
            self.m.mav.command_long_send(self.sysid, 1, 512, 0, 242, 0, 0, 0, 0, 0, 0)
            hp = self._recv(["HOME_POSITION"], timeout / 2)
            if hp is not None:
                self.home_alt_amsl = hp.altitude / 1000.0
                return (hp.latitude / 1e7, hp.longitude / 1e7)
        return None

    def boot_ms(self, timeout=2.0):
        """PX4 time since boot (SYSTEM_TIME.time_boot_ms) via MAV_CMD_REQUEST_MESSAGE; None if not answered."""
        self.m.mav.command_long_send(self.sysid, 1, 512, 0, 2, 0, 0, 0, 0, 0, 0)
        st = self._recv(["SYSTEM_TIME"], timeout)
        return int(st.time_boot_ms) if st is not None else None

    def drain_texts(self, dur=0.3):
        """Swallow queued STATUSTEXT (e.g. a late rejection of a previous upload) so it is timestamped before the
        next upload and cannot be blamed on it."""
        end = time.monotonic() + dur
        while time.monotonic() < end:
            self._recv(["HEARTBEAT"], max(0.05, end - time.monotonic()))

    def _drain_mission(self):
        while True:
            msg = self.m.recv_match(
                type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK", "MISSION_COUNT", "MISSION_ITEM_INT"],
                blocking=False,
            )
            if msg is None:
                break

    def _upload_mission_type(self, mission_type, encoded_items, label_prefix):
        """Generic MISSION_COUNT / MISSION_REQUEST_INT / MISSION_ITEM_INT uploader for FENCE or RALLY."""
        from pymavlink import mavutil

        M = mavutil.mavlink
        n = len(encoded_items)
        for attempt in range(3):
            self._drain_mission()
            self.m.mav.mission_count_send(self.sysid, 1, n, mission_type)
            sent, deadline = set(), time.monotonic() + 10.0 + n
            while time.monotonic() < deadline:
                msg = self._recv(["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], 2.0)
                if msg is None:
                    break
                if msg.get_type() == "MISSION_ACK":
                    if getattr(msg, "mission_type", mission_type) != mission_type:
                        continue
                    if msg.type == M.MAV_MISSION_ACCEPTED and len(sent) == n:
                        return
                    res_name = mavutil.mavlink.enums["MAV_MISSION_RESULT"].get(msg.type)
                    label = res_name.name if res_name else str(msg.type)
                    raise FenceError(f"PX4 refused {label_prefix}: {label}")
                if getattr(msg, "mission_type", mission_type) != mission_type:
                    continue
                s = int(msg.seq)
                if s >= n:
                    raise FenceError(f"PX4 asked for {label_prefix} item {s} of {n}")
                frame, cmd, p1, lat_i, lon_i, z_f = encoded_items[s]
                self.m.mav.mission_item_int_send(
                    self.sysid,
                    1,
                    s,
                    frame,
                    cmd,
                    0,
                    1,
                    float(p1),
                    0.0,
                    0.0,
                    0.0,
                    int(lat_i),
                    int(lon_i),
                    float(z_f),
                    mission_type,
                )
                sent.add(s)
            self.log.warning(f"{label_prefix} upload attempt {attempt + 1} timed out")
        raise FenceError(f"{label_prefix} upload timed out (no MISSION_ACK)")

    def _download_mission_type(self, mission_type, label_prefix):
        from pymavlink import mavutil

        M = mavutil.mavlink
        for _ in range(3):
            self._drain_mission()
            self.m.mav.mission_request_list_send(self.sysid, 1, mission_type)
            c = self._recv(["MISSION_COUNT"], 3.0)
            if c is None or getattr(c, "mission_type", mission_type) != mission_type:
                continue
            out = []
            for s in range(int(c.count)):
                it = None
                for _ in range(3):
                    self.m.mav.mission_request_int_send(self.sysid, 1, s, mission_type)
                    it = self._recv(["MISSION_ITEM_INT"], 2.0)
                    if (
                        it is not None
                        and int(it.seq) == s
                        and getattr(it, "mission_type", mission_type) == mission_type
                    ):
                        break
                    it = None
                if it is None:
                    raise FenceError(f"{label_prefix} read-back: no item {s}")
                out.append(it)
            self.m.mav.mission_ack_send(self.sysid, 1, M.MAV_MISSION_ACCEPTED, mission_type)
            return out
        raise FenceError(f"{label_prefix} read-back timed out (no MISSION_COUNT)")

    def _clear_mission_type(self, mission_type, label_prefix):
        from pymavlink import mavutil

        M = mavutil.mavlink
        for _ in range(3):
            self._drain_mission()
            self.m.mav.mission_clear_all_send(self.sysid, 1, mission_type)
            a = self._recv(["MISSION_ACK"], 3.0)
            if a is not None and getattr(a, "mission_type", mission_type) == mission_type and a.type == M.MAV_MISSION_ACCEPTED:
                return
        raise FenceError(f"{label_prefix} clear not acknowledged")

    def upload(self, items):
        enc = [
            (MAV_FRAME_GLOBAL, cmd, float(cnt), int(round(lat * 1e7)), int(round(lon * 1e7)), 0.0)
            for cmd, lat, lon, cnt in items
        ]
        self._upload_mission_type(MAV_MISSION_TYPE_FENCE, enc, "fence")

    def download(self):
        raw = self._download_mission_type(MAV_MISSION_TYPE_FENCE, "fence")
        return [(int(it.command), it.x / 1e7, it.y / 1e7, int(round(it.param1))) for it in raw]

    def clear(self):
        self._clear_mission_type(MAV_MISSION_TYPE_FENCE, "fence")

    def upload_rally(self, rally_items):
        enc = [
            (frame, cmd, 0.0, int(round(lat * 1e7)), int(round(lon * 1e7)), float(alt_m))
            for cmd, frame, lat, lon, alt_m in rally_items
        ]
        self._upload_mission_type(MAV_MISSION_TYPE_RALLY, enc, "rally")

    def download_rally(self):
        raw = self._download_mission_type(MAV_MISSION_TYPE_RALLY, "rally")
        return [(int(it.command), int(it.frame), it.x / 1e7, it.y / 1e7, float(it.z)) for it in raw]

    def clear_rally(self):
        self._clear_mission_type(MAV_MISSION_TYPE_RALLY, "rally")

    def set_param(self, name, value, is_int=False):
        from pymavlink import mavutil

        M = mavutil.mavlink
        ptype = M.MAV_PARAM_TYPE_INT32 if is_int else M.MAV_PARAM_TYPE_REAL32
        wire_val = pack_int32_as_float(int(value)) if is_int else float(value)
        for _ in range(3):
            self.m.mav.param_set_send(self.sysid, 1, name.encode(), wire_val, ptype)
            end = time.monotonic() + 3.0
            while time.monotonic() < end:
                p = self._recv(["PARAM_VALUE"], end - time.monotonic())
                if p is None or str(p.param_id).rstrip("\x00") != name:
                    continue
                if is_int:
                    if int(p.param_type) == M.MAV_PARAM_TYPE_INT32 and unpack_float_as_int32(p.param_value) == int(value):
                        return
                else:
                    if abs(float(p.param_value) - float(value)) < 1e-3:
                        return
        raise FenceError(f"could not set {name}")


class FenceEngine:
    """Testable core state machine managing desired fence, rally points, PX4 params, and status dict."""

    def __init__(self, drone, link, on_status_changed=None, logger=None, on_pads=None):
        self.drone = str(drone)
        self.link = link
        self._on_status_changed = on_status_changed
        self._on_pads = on_pads     # callback(landing_pads dict) after every verified upload / read-back
        self.want_extras = {}       # fence hash -> parse_site_extras() of that payload
        self.loaded_extras = None
        self.loaded_max_alt = None
        self._log = logger
        self._status_lock = threading.Lock()
        self.status = _make_status(None, 0, 0, None, None)
        self.want = None  # (hash, fence_items | None, max_alt | None, rally_items, rtl_return_alt | None, px4)
        self.loaded_items = None
        self.loaded_rally = None
        self.cv = threading.Condition()
        self.dirty = False
        self.force_verify = False
        self._checked_ctx = None    # (home, boot_ms) of the last Home check
        self._rejected_ctx = None   # (home, boot_ms) when rejected_hash was set
        self._verified_at = None    # UTC timestamp of the last good upload/verify check

    def _info(self, msg):
        if self._log is not None:
            self._log.info(msg)

    def _warn(self, msg):
        if self._log is not None:
            self._log.warning(msg) if hasattr(self._log, "warning") else self._log.warn(msg)

    def _err(self, msg):
        if self._log is not None:
            self._log.error(msg)

    def _notify(self):
        if self._on_status_changed is not None:
            self._on_status_changed()

    def get_status(self):
        with self._status_lock:
            return dict(self.status)

    def set_status(self, fence_hash, points, rally_points=0, rtl_return_alt_m=None, min_cruise_altitude_m=None,
                   error=None, rejected_hash=None, pending_hash=None, verified_at=None):
        with self._status_lock:
            self.status = _make_status(
                fence_hash,
                points,
                rally_points=rally_points,
                rtl_return_alt_m=rtl_return_alt_m,
                min_cruise_altitude_m=min_cruise_altitude_m,
                error=error,
                rejected_hash=rejected_hash,
                pending_hash=pending_hash,
                verified_at=verified_at,
            )
        self._notify()

    def ingest_fence_json(self, raw_json):
        try:
            want = parse_fence_payload(raw_json)
        except FenceError as e:
            cur = self.get_status()
            err = f"bad /geofence message: {e}"
            self.set_status(
                cur["hash"],
                cur["points"],
                rally_points=cur["rally_points"],
                rtl_return_alt_m=cur.get("rtl_return_alt_m"),
                min_cruise_altitude_m=cur.get("min_cruise_altitude_m"),
                error=err,
                verified_at=cur.get("verified_at"),
            )
            self._err(f"{self.drone}: {err}")
            return False
        with self.cv:
            # A re-sent copy of a fence already refused as invalid is not re-checked (fleet_api may republish).
            if self.get_status().get("rejected_hash") == want[0] and self.want is not None and self.want[0] == want[0]:
                return True
            self.want = want
            self.want_extras = {want[0]: parse_site_extras(raw_json)}
            self.dirty = True
            self.cv.notify_all()
        return True

    def publish_pads(self, fence_hash):
        """Tell on_pads what PX4 holds now (Home read fresh: it moves with the landed vehicle). Only after a verified
        upload or read-back; without a valid Home nothing is published (consumers keep the last latched pads)."""
        if self._on_pads is None or self.loaded_rally is None:
            return
        try:
            with self.link.lock:
                home = self.link.home_position()
            if home is None or not all(math.isfinite(v) for v in home) or home == (0.0, 0.0):
                self._warn(f"{self.drone}: no valid Home from PX4: landing pads not published")
                return
            pads = build_landing_pads(self.drone, fence_hash, home, getattr(self.link, "home_alt_amsl", None),
                                      self.loaded_items, self.loaded_max_alt, self.loaded_rally, self.loaded_extras)
            self._on_pads(pads)
        except Exception as e:   # never let the pads break the fence loop
            self._warn(f"{self.drone}: landing pads not published: {type(e).__name__}: {e}")

    def apply(self, want):
        _h, fence_items, alt, rally_items, rtl_alt, px4 = want[:6]
        self.link.connect()
        # Never change the fence, rally points or their params in flight: defer until PX4 reports disarmed.
        armed = self.link.armed()
        if armed is not False:
            raise FenceRefused("vehicle armed: fence upload deferred until disarmed" if armed
                               else "arming state unknown (no autopilot heartbeat): fence upload deferred",
                               deferred=True)

        if fence_items is None:
            self.link.clear()
            back_fence = self.link.download()
            if back_fence:
                raise FenceError(f"fence still has {len(back_fence)} items after clear")
            if "GF_MAX_VER_DIST_cleared" in px4:
                self.link.set_param("GF_MAX_VER_DIST", px4["GF_MAX_VER_DIST_cleared"], is_int=False)
            else:
                self._info(f"{self.drone}: fence cleared; GF_MAX_VER_DIST left as PX4 has it (not in the payload)")
        else:
            # Primary check, deterministic: PX4 drops (not refuses) a polygon that misses Home, and its only signal,
            # STATUSTEXT, is sent only while a GCS heartbeat is present (streams/STATUSTEXT.hpp:71). Refuse before
            # uploading so the previous valid fence stays onboard.
            home = self.link.home_position()
            if home is None or not all(math.isfinite(v) for v in home) or home == (0.0, 0.0):
                raise FenceRefused("no valid Home position from PX4: fence not uploaded, previous fence kept",
                                   deferred=True)
            bad = home_violations(fence_items, home)
            self._checked_ctx = (home, self.link.boot_ms())
            if bad:
                raise FenceRefused(f"PX4 would reject the fence ({'; '.join(bad)}); not uploaded, previous fence kept")
            if hasattr(self.link, "drain_texts"):
                self.link.drain_texts()
            t_up = time.monotonic()
            self.link.upload(fence_items)
            back_fence = self.link.download()
            if not same(fence_items, back_fence):
                raise FenceError(f"fence read-back mismatch ({len(back_fence)} items vs {len(fence_items)} sent)")
            rejected = self.link.fence_rejection(t_up, wait=4.0) if hasattr(self.link, "fence_rejection") else None
            if rejected:
                if self.loaded_items:
                    self.link.upload(self.loaded_items)
                    if same(self.loaded_items, self.link.download()):
                        raise FenceRefused(f"PX4 rejected the fence ({rejected}); previous fence restored")
                raise FenceError(f"PX4 rejected the fence ({rejected}); PX4 now enforces NO polygon")
            self.link.set_param("GF_MAX_VER_DIST", alt, is_int=False)

        if not rally_items:
            self.link.clear_rally()
            back_rally = self.link.download_rally()
            if back_rally:
                raise FenceError(f"rally still has {len(back_rally)} items after clear")
        else:
            self.link.upload_rally(rally_items)
            back_rally = self.link.download_rally()
            if not same_rally(rally_items, back_rally):
                raise FenceError(f"rally read-back mismatch ({len(back_rally)} items vs {len(rally_items)} sent)")

        for name in ("GF_ACTION", "RTL_TYPE"):
            if name in px4:
                self.link.set_param(name, px4[name], is_int=True)
        if not {"GF_ACTION", "RTL_TYPE"} <= set(px4):
            self._info(f"{self.drone}: payload sets {', '.join(sorted(px4)) or 'no PX4 params'}; "
                       "GF_ACTION / RTL_TYPE not in it are left as PX4 has them")

        if rtl_alt is not None:
            self.link.set_param("RTL_RETURN_ALT", rtl_alt, is_int=False)

        self.loaded_items = back_fence
        self.loaded_rally = back_rally
        return len(back_fence), len(back_rally)

    def sync_now(self):
        """Immediate synchronous verification/apply for /<drone>/sync_geofence."""
        with self.cv:
            want = self.want
            dirty = self.dirty
            self.dirty = False
        if want is None:
            try:
                with self.link.lock:
                    self.link.connect()
                    back_f = self.link.download()
                    back_r = self.link.download_rally()
                self._verified_at = _utc_now()
                cur = self.get_status()
                self.set_status(
                    cur["hash"],
                    len(back_f),
                    rally_points=len(back_r),
                    rtl_return_alt_m=cur.get("rtl_return_alt_m"),
                    min_cruise_altitude_m=cur.get("min_cruise_altitude_m"),
                    error=None,
                    verified_at=self._verified_at,
                )
            except Exception as e:
                cur = self.get_status()
                reason = str(e) if isinstance(e, FenceError) else f"{type(e).__name__}: {e}"
                self.set_status(
                    cur["hash"],
                    cur["points"],
                    rally_points=cur["rally_points"],
                    rtl_return_alt_m=cur.get("rtl_return_alt_m"),
                    min_cruise_altitude_m=cur.get("min_cruise_altitude_m"),
                    error=f"unverified: {reason}",
                    verified_at=self._verified_at,
                )
            return self.get_status()

        return self._reconcile_once(want, dirty=dirty, force_verify=True)

    def _reconcile_once(self, want, dirty, force_verify=False):
        cur = self.get_status()
        min_cruise = want[6] if len(want) > 6 else None
        if not dirty and force_verify and cur["hash"] == want[0]:
            try:
                with self.link.lock:
                    self.link.connect()
                    back_f = self.link.download()
                    back_r = self.link.download_rally()
                if same(back_f, self.loaded_items or []) and same_rally(back_r, self.loaded_rally or []):
                    self._verified_at = _utc_now()
                    self.set_status(
                        cur["hash"],
                        len(back_f),
                        rally_points=len(back_r),
                        rtl_return_alt_m=cur.get("rtl_return_alt_m"),
                        min_cruise_altitude_m=cur.get("min_cruise_altitude_m"),
                        error=None,
                        verified_at=self._verified_at,
                    )
                    self.publish_pads(cur["hash"])
                    return self.get_status()
                self._warn(f"{self.drone}: PX4 fence/rally differs from loaded hash {want[0]} (PX4 restart?): re-applying")
            except Exception as e:
                reason = str(e) if isinstance(e, FenceError) else f"{type(e).__name__}: {e}"
                self._warn(f"{self.drone}: verify failed: {reason}")
                self.set_status(
                    cur["hash"],
                    cur["points"],
                    rally_points=cur["rally_points"],
                    rtl_return_alt_m=cur.get("rtl_return_alt_m"),
                    min_cruise_altitude_m=cur.get("min_cruise_altitude_m"),
                    error=f"unverified: {reason}",
                    rejected_hash=cur.get("rejected_hash"),
                    pending_hash=cur.get("pending_hash"),
                    verified_at=self._verified_at,
                )
                return self.get_status()

        try:
            with self.link.lock:
                nf, nr = self.apply(want)
            self.loaded_extras = self.want_extras.get(want[0])
            self.loaded_max_alt = want[2]
            self._verified_at = _utc_now()
            self.set_status(
                want[0],
                nf,
                rally_points=nr,
                rtl_return_alt_m=want[4],
                min_cruise_altitude_m=min_cruise,
                error=None,
                verified_at=self._verified_at,
            )
            self.publish_pads(want[0])
            extras = []
            if want[1] is not None:
                extras.append(f"GF_MAX_VER_DIST {want[2]:g}")
            if want[4] is not None:
                extras.append(f"RTL_RETURN_ALT {want[4]:g}")
            if min_cruise is not None:
                extras.append(f"floor {min_cruise:g}")
            suffix = (", " + ", ".join(extras)) if extras else ""
            self._info(
                f"{self.drone}: fence {want[0]} loaded and verified, {nf} points, {nr} rally_points{suffix}"
            )
        except FenceRefused as e:
            prev = self.get_status()
            self.set_status(prev["hash"], prev["points"], rally_points=prev["rally_points"],
                            rtl_return_alt_m=prev.get("rtl_return_alt_m"),
                            min_cruise_altitude_m=prev.get("min_cruise_altitude_m"),
                            error=str(e),
                            rejected_hash=None if e.deferred else want[0],
                            pending_hash=want[0] if e.deferred else None,
                            verified_at=prev.get("verified_at"))
            if not e.deferred:
                self._rejected_ctx = self._checked_ctx
            (self._warn if e.deferred else self._err)(f"{self.drone}: fence {want[0]}: {e}")
        except FenceError as e:
            self._verified_at = None
            self.set_status(None, 0, rally_points=0, rtl_return_alt_m=None, error=str(e), verified_at=None)
            self._err(f"{self.drone}: fence {want[0]}: {e}")
        except Exception as e:
            err = f"{type(e).__name__}: {e}"
            self._verified_at = None
            self.set_status(None, 0, rally_points=0, rtl_return_alt_m=None, error=err, verified_at=None)
            self._err(f"{self.drone}: fence {want[0]}: {err}")
        return self.get_status()

    def rejection_stale(self):
        """True if PX4 Home moved > HOME_MOVE_M or PX4 rebooted since the fence in rejected_hash was refused."""
        ctx = self._rejected_ctx
        if not ctx or ctx[0] is None:
            return True
        try:
            with self.link.lock:
                self.link.connect()
                home, boot = self.link.home_position(), self.link.boot_ms()
        except Exception as e:
            self._warn(f"{self.drone}: rejected-fence context check failed: {e}")
            return False
        if home is None:
            return False
        (la0, lo0), (la1, lo1) = ctx[0], home
        moved = math.hypot((la1 - la0) * 111_320.0, (lo1 - lo0) * 111_320.0 * math.cos(math.radians(la0)))
        rebooted = ctx[1] is not None and boot is not None and boot < ctx[1]
        return moved > HOME_MOVE_M or rebooted

    def worker_loop(self, is_running):
        last_verify = 0.0
        while is_running():
            with self.cv:
                if not self.dirty and not self.force_verify:
                    self.cv.wait(timeout=5.0)
                want, dirty, force = self.want, self.dirty, self.force_verify
                self.dirty = False
                self.force_verify = False
            if not is_running():
                break
            if want is None:
                continue
            cur = self.get_status()
            now = time.monotonic()
            unverified_retry = bool(cur.get("error")) and cur["hash"] == want[0] and (now - last_verify) >= 15.0
            periodic_verify = ((now - last_verify) > VERIFY_PERIOD and cur["hash"] == want[0]) or unverified_retry
            if not dirty and not force and not periodic_verify:
                if cur["hash"] == want[0]:
                    continue
                if cur.get("rejected_hash") == want[0]:
                    # Invalid for PX4: no re-upload every 5 s. Every 15 s only look whether Home moved > 1 m or PX4
                    # rebooted; then the same fence may now apply, so check it again.
                    if (now - last_verify) < 15.0:
                        continue
                    last_verify = now
                    if not self.rejection_stale():
                        continue
                    self._info(f"{self.drone}: Home moved or PX4 rebooted: re-checking rejected fence {want[0]}")
                if cur["error"] and (now - last_verify) < 15.0 and cur.get("rejected_hash") != want[0]:
                    continue
            last_verify = now
            self._reconcile_once(want, dirty=dirty, force_verify=(force or periodic_verify))


def landing_pads_msg(d, stamp):
    """build_landing_pads() dict -> drone_interfaces/msg/LandingPads."""
    from drone_interfaces.msg import GeoPolygon, LandingPad, LandingPads

    def poly(pts):
        return GeoPolygon(lat=[float(p[0]) for p in pts], lon=[float(p[1]) for p in pts])

    m = LandingPads()
    m.stamp = stamp
    m.drone = d["drone"]
    m.fence_hash = d["fence_hash"]
    m.home_valid = True
    m.home_lat, m.home_lon, m.home_alt_amsl = d["home_lat"], d["home_lon"], d["home_alt_amsl"]
    m.cruise_floor_m = d["cruise_floor_m"]
    m.fence_valid = d["fence_valid"]
    m.inclusion = poly(d["inclusion"])
    m.exclusions = [poly(x) for x in d["exclusions"]]
    m.max_altitude_m = d["max_altitude_m"]
    m.pads = [LandingPad(id=p["id"], name=p["name"], is_home=p["is_home"], lat=p["lat"], lon=p["lon"],
                         alt_m=p["alt_m"], north_m=p["north_m"], east_m=p["east_m"]) for p in d["pads"]]
    return m


def run_ros_node(args):
    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    class LoaderNode(Node):
        def __init__(self, a):
            super().__init__(f"geofence_loader_{a.drone}")
            self.drone = a.drone
            self._cbg = ReentrantCallbackGroup()
            self._pub_dirty = threading.Event()
            self._last_pub = 0.0

            in_qos = QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            out_qos = QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )

            self.pub = self.create_publisher(String, f"/{a.drone}/geofence_status", out_qos)
            try:
                from drone_interfaces.msg import LandingPads
                self.pads_pub = self.create_publisher(LandingPads, f"/{a.drone}/landing_pads", out_qos)
            except ImportError:
                self.pads_pub = None
                self.get_logger().warning(f"{a.drone}: drone_interfaces not found (install not sourced): "
                                          "no /landing_pads, the onboard landing-spot check has no pads")
            link = Px4Link(a.mavlink, a.sysid, self.get_logger())
            self.engine = FenceEngine(
                drone=a.drone,
                link=link,
                on_status_changed=self._pub_dirty.set,
                logger=self.get_logger(),
                on_pads=self._publish_pads if self.pads_pub is not None else None,
            )
            self.sub = self.create_subscription(
                String, f"/{a.drone}/geofence", self.on_fence, in_qos, callback_group=self._cbg
            )
            self.sync_srv = self.create_service(
                Trigger, f"/{a.drone}/sync_geofence", self.on_sync, callback_group=self._cbg
            )

            self._worker = threading.Thread(target=self.engine.worker_loop, args=(rclpy.ok,), daemon=True)
            self._worker.start()
            self._timer = self.create_timer(0.5, self._tick_publish, callback_group=self._cbg)
            self._pub_dirty.set()
            self._tick_publish()
            self.get_logger().info(f"{a.drone}: MAVLink {a.mavlink} sysid {a.sysid} (fence+rally ready)")

        def _publish_pads(self, d):
            self.pads_pub.publish(landing_pads_msg(d, self.get_clock().now().to_msg()))
            self.get_logger().info(f"{self.drone}: landing pads for fence {d['fence_hash'] or '-'}: "
                                   f"{len(d['pads'])} pads, cruise floor {d['cruise_floor_m']:g} m")

        def _publish_now(self):
            self._last_pub = time.monotonic()
            self.pub.publish(String(data=json.dumps(self.engine.get_status(), separators=(",", ":"))))

        def _tick_publish(self):
            now = time.monotonic()
            if self._pub_dirty.is_set() or (now - self._last_pub) >= STATUS_PERIOD:
                self._pub_dirty.clear()
                self._publish_now()

        def on_fence(self, msg):
            self.engine.ingest_fence_json(msg.data)

        def on_sync(self, _request, response):
            st = self.engine.sync_now()
            self._pub_dirty.set()
            response.success = st.get("error") is None
            response.message = json.dumps(st, separators=(",", ":"))
            return response

    rclpy.init()
    node = LoaderNode(args)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        # rclpy's SIGINT/SIGTERM handler shuts the context down from its own thread, so spin or a callback can hit
        # the invalid context ("context is not valid") instead of raising ExternalShutdownException: a clean stop
        if rclpy.ok():
            raise
    finally:
        with node.engine.cv:
            node.engine.cv.notify_all()
        node._worker.join(timeout=2.0)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()  # no-op if the signal handler already shut the context down


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="DroneOS onboard MAVLink geofence & rally-point loader")
    ap.add_argument("--drone", required=True)
    ap.add_argument("--mavlink", required=True)
    ap.add_argument("--sysid", type=int, required=True)
    raw = list(sys.argv[1:] if argv is None else argv)
    if "--ros-args" in raw:
        raw = raw[: raw.index("--ros-args")]
    return ap.parse_args(raw)


def main(argv=None):
    args = parse_args(argv)
    run_ros_node(args)


if __name__ == "__main__":
    main()
