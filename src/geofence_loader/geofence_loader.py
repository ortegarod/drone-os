#!/usr/bin/env python3
"""DroneOS geofence & rally-point loader: ROS 2 /<drone>/geofence -> PX4 dataman via MAVLink.

drone_core talks to PX4 over uXRCE-DDS only, and PX4 has no uORB/DDS input for fence or safe/rally points:
the navigator reads them from dataman, which only the MAVLink mission manager (MAV_MISSION_TYPE_FENCE /
MAV_MISSION_TYPE_RALLY) writes. This node talks over a dedicated local MAVLink UDP port (multiplexed by
mavlink_hub) to sync polygons, backup safe landing spots (Rally Points), and GF_*/RTL_* parameters.

In : /<drone>/geofence        (std_msgs/String, RELIABLE + VOLATILE) JSON
       {"fence": {"inclusion": [[lat, lon], ...], "exclusions": [[[lat, lon], ...], ...],
                  "max_altitude_m": 60.0, "rtl_return_alt_m": 30.0,
                  "rally_points": [{"name": "Spot 1", "lat": 0.0, "lon": 0.0, "alt_m": 0.0}]}
                 | null, "hash": "..."}
Out: /<drone>/geofence_status (std_msgs/String, RELIABLE + TRANSIENT_LOCAL) JSON
       {"hash": h, "points": N, "rally_points": R, "rtl_return_alt_m": alt, "error": null | "..."}
     emitted on startup, after every attempt, on /<drone>/sync_geofence, and every STATUS_PERIOD (10 s).
Srv: /<drone>/sync_geofence   (std_srvs/srv/Trigger) forces immediate MAVLink fence + rally read-back & status publish.

PX4 v1.15.4 & ROS 2 Humble references:
  - FENCE upload/download/clear: MISSION_COUNT / MISSION_REQUEST_INT / MISSION_ITEM_INT / MISSION_ACK with
    mission_type = MAV_MISSION_TYPE_FENCE (src/modules/mavlink/mavlink_mission.cpp:325-345, 742, 940-969, 1174-1200),
    MISSION_CLEAR_ALL (:1328-1345); DM_KEY_FENCE_POINTS_MAX = 64 (src/modules/dataman/dataman.h:85).
  - RALLY (Safe Points) upload/download/clear: mission_type = MAV_MISSION_TYPE_RALLY (:138-143, 174, 238-243, 346-350,
    746, 944-946, 972-975, 1140, 1204-1208, 1270-1274, 1333-1346, 1510-1512, 1793-1794), DM_KEY_SAFE_POINTS_MAX = 32
    (dataman.h:83; 8 on constrained boards :72).
  - Rally frame & command in RTL: handle_mission_item_int sets _int_mode = true (mavlink_mission.cpp:1045-1052) and
    stores mavlink_mission_item->frame into mission_item.frame (:1521). RTL::findRtlDestination requires
    nav_cmd == NAV_CMD_RALLY_POINT (5100) and dist_to_home > MAX_DIST_FROM_HOME_FOR_LAND_APPROACHES (10.0 m)
    with (dist + MIN_DIST_THRESHOLD [2.0 m]) < min_dist (src/modules/navigator/rtl.cpp:54-55, 452-468), and
    RTL::setSafepointAsDestination switches ONLY on frame 0 (MAV_FRAME_GLOBAL) or 3 (MAV_FRAME_GLOBAL_RELATIVE_ALT,
    where mission_safe_point.altitude is ground elevation relative to Home and rtl_alt = max(cur_alt,
    rtl_position.alt + RTL_RETURN_ALT), rtl.cpp:478, 496-516).
  - MAVLink parameter types: MavlinkParametersManager requires MAV_PARAM_TYPE_INT32 (bytewise int32-in-float union)
    for PARAM_TYPE_INT32 (GF_ACTION, RTL_TYPE) and MAV_PARAM_TYPE_REAL32 for PARAM_TYPE_FLOAT (GF_MAX_VER_DIST,
    RTL_RETURN_ALT) (src/modules/mavlink/mavlink_parameters.cpp:128-131).
  - ROS 2 Humble QoS: /<drone>/geofence subscribes RELIABLE + VOLATILE to match rosbridge_websocket;
    /<drone>/geofence_status publishes RELIABLE + TRANSIENT_LOCAL + 10 s heartbeat
    (Concepts/Intermediate/About-Quality-of-Service-Settings.rst:229-241).
Coordinates are kept in memory only (private); logs and status report only hash, counts, and altitudes.
"""

import argparse
import json
import math
import os
import struct
import sys
import threading
import time
from pathlib import Path

MAX_ITEMS = 64
MAX_RALLY_ITEMS = 32
VER_DEFAULT = 50.0   # GF_MAX_VER_DIST restored when the fence is cleared: the baseline in config/sim/px4_params.txt
GF_ACTION_RTL = 3
RTL_TYPE_HOME_OR_RALLY = 0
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


def _make_status(fence_hash=None, points=0, rally_points=0, rtl_return_alt_m=None, error=None,
                 rejected_hash=None, pending_hash=None, verified_at=None):
    # hash/points/rally_points/rtl_return_alt_m always describe what PX4 enforces NOW. rejected_hash: last fence
    # refused as invalid (not retried); pending_hash: fence waiting to be applied (vehicle armed / no Home yet);
    # verified_at: UTC timestamp of the last good upload/read-back check.
    return {
        "hash": fence_hash,
        "points": int(points),
        "rally_points": int(rally_points),
        "rtl_return_alt_m": round(float(rtl_return_alt_m), 2) if rtl_return_alt_m is not None else None,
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
    """Polygons PX4 v1.15.4 would silently drop for Home (geofence.cpp:281-288, checkHomeRequirementsForGeofence):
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


def parse_fence_payload(raw_json):
    """Parse /<drone>/geofence JSON -> (hash, fence_items|None, max_alt_m, rally_items, rtl_return_alt_m|None)."""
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
    f = d.get("fence")
    if f is None:
        return (h, None, VER_DEFAULT, [], None)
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
        try:
            rtl_return_alt = float(raw_rtl_alt)
        except (TypeError, ValueError) as exc:
            raise FenceError("invalid rtl_return_alt_m") from exc
        if not (0.0 < rtl_return_alt <= 10000.0):
            raise FenceError("rtl_return_alt_m must be in (0, 10000]")
    return (h, items, max_alt, rally_items, rtl_return_alt)


def same(a, b):
    return len(a) == len(b) and all(
        x[0] == y[0] and x[3] == y[3] and abs(x[1] - y[1]) < 2e-7 and abs(x[2] - y[2]) < 2e-7
        for x, y in zip(a, b)
    )


def _is_rel_frame(f):
    return int(f) in (MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)


def same_rally(a, b):
    # Note PX4 v1.15.4 asymmetry: upload MUST send frame=3 (MAV_FRAME_GLOBAL_RELATIVE_ALT) because
    # parse_mavlink_mission_item (:1521) stores it verbatim for rtl.cpp:504, while format_mavlink_mission_item
    # (:1723-1725) emits frame=6 (MAV_FRAME_GLOBAL_RELATIVE_ALT_INT) on MISSION_ITEM_INT read-back.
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
        polygon that does not contain Home, or the vehicle's position while flying (navigator/geofence.cpp:281-288,
        303-340, v1.15.4), leaving no polygon (isEmpty -> every point accepted, :383-386). The only signal is the
        STATUSTEXT "Geofence invalid, doesn't contain ...". Returns that text if seen since `since`, else None.
        The navigator re-reads dataman asynchronously (~1 s after the upload in SITL), so listen for `wait` seconds
        from NOW (not from `since`: upload + read-back alone can take longer than that)."""
        def hit():
            for t, txt in self.texts:
                if t >= since and "geofence invalid" in txt.lower():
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


def _update_local_param_snapshot(drone, updates):
    """Keep ~/.local/state/droneos/px4_params_<drone>.json in step when writable on companion/sim host."""
    try:
        state_dir = Path(os.environ.get("DRONEOS_STATE_DIR", "~/.local/state/droneos")).expanduser()
        p = state_dir / f"px4_params_{drone}.json"
        if not p.exists():
            return
        cur = json.loads(p.read_text(encoding="utf-8"))
        if not isinstance(cur, dict):
            return
        changed = False
        for k, v in updates.items():
            if v is not None and cur.get(k) != v:
                cur[k] = v
                changed = True
        if changed:
            tmp = p.with_suffix(".json.tmp")
            tmp.write_text(json.dumps(cur, separators=(",", ":"), allow_nan=False), encoding="utf-8")
            os.replace(tmp, p)
    except Exception:
        pass


class FenceEngine:
    """Testable core state machine managing desired fence, rally points, PX4 params, and status dict."""

    def __init__(self, drone, link, on_status_changed=None, logger=None):
        self.drone = str(drone)
        self.link = link
        self._on_status_changed = on_status_changed
        self._log = logger
        self._status_lock = threading.Lock()
        self.status = _make_status(None, 0, 0, None, None)
        self.want = None  # (hash, fence_items | None, max_alt, rally_items, rtl_return_alt | None)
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

    def set_status(self, fence_hash, points, rally_points=0, rtl_return_alt_m=None, error=None,
                   rejected_hash=None, pending_hash=None, verified_at=None):
        with self._status_lock:
            self.status = _make_status(
                fence_hash,
                points,
                rally_points=rally_points,
                rtl_return_alt_m=rtl_return_alt_m,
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
            self.dirty = True
            self.cv.notify_all()
        return True

    def apply(self, want):
        _h, fence_items, alt, rally_items, rtl_alt = want
        self.link.connect()
        snap_updates = {}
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
            self.link.set_param("GF_MAX_VER_DIST", VER_DEFAULT, is_int=False)
            snap_updates["GF_MAX_VER_DIST"] = VER_DEFAULT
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
            self.link.set_param("GF_ACTION", GF_ACTION_RTL, is_int=True)
            snap_updates["GF_MAX_VER_DIST"] = alt
            snap_updates["GF_ACTION"] = GF_ACTION_RTL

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

        if rally_items or rtl_alt is not None or fence_items is not None:
            self.link.set_param("RTL_TYPE", RTL_TYPE_HOME_OR_RALLY, is_int=True)
            snap_updates["RTL_TYPE"] = RTL_TYPE_HOME_OR_RALLY

        if rtl_alt is not None:
            self.link.set_param("RTL_RETURN_ALT", rtl_alt, is_int=False)
            snap_updates["RTL_RETURN_ALT"] = rtl_alt

        _update_local_param_snapshot(self.drone, snap_updates)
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
                    error=f"unverified: {reason}",
                    verified_at=self._verified_at,
                )
            return self.get_status()

        return self._reconcile_once(want, dirty=dirty, force_verify=True)

    def _reconcile_once(self, want, dirty, force_verify=False):
        cur = self.get_status()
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
                        error=None,
                        verified_at=self._verified_at,
                    )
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
                    error=f"unverified: {reason}",
                    rejected_hash=cur.get("rejected_hash"),
                    pending_hash=cur.get("pending_hash"),
                    verified_at=self._verified_at,
                )
                return self.get_status()

        try:
            with self.link.lock:
                nf, nr = self.apply(want)
            self._verified_at = _utc_now()
            self.set_status(want[0], nf, rally_points=nr, rtl_return_alt_m=want[4], error=None,
                            verified_at=self._verified_at)
            extras = []
            if want[1] is not None:
                extras.append(f"GF_MAX_VER_DIST {want[2]:g}")
            if want[4] is not None:
                extras.append(f"RTL_RETURN_ALT {want[4]:g}")
            suffix = (", " + ", ".join(extras)) if extras else ""
            self._info(
                f"{self.drone}: fence {want[0]} loaded and verified, {nf} points, {nr} rally_points{suffix}"
            )
        except FenceRefused as e:
            prev = self.get_status()
            self.set_status(prev["hash"], prev["points"], rally_points=prev["rally_points"],
                            rtl_return_alt_m=prev.get("rtl_return_alt_m"), error=str(e),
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
            link = Px4Link(a.mavlink, a.sysid, self.get_logger())
            self.engine = FenceEngine(
                drone=a.drone,
                link=link,
                on_status_changed=self._pub_dirty.set,
                logger=self.get_logger(),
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
    finally:
        with node.engine.cv:
            node.engine.cv.notify_all()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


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
