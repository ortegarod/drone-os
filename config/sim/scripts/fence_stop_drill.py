#!/usr/bin/env python3
"""Repeatable PX4 SITL geofence stopping drill runner and ULog reporter."""

import argparse
import json
import math
import os
import queue
import signal
import socket
import struct
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import fence_stop_analysis as fsa  # noqa: E402

MAV_MISSION_TYPE_FENCE = 1
MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION = 5001
MAV_CMD_DO_SET_MODE = 176
MAV_CMD_REQUEST_MESSAGE = 512
MAV_MSG_HOME_POSITION = 242
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MAV_MODE_FLAG_SAFETY_ARMED = 128
MAV_FRAME_LOCAL_NED = 1
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6

# Ignore X, Y, Z (1|2|4), AX, AY, AZ (64|128|256), YAW, YAW_RATE (1024|2048) -> velocity only
VELOCITY_ONLY_TYPEMASK = 0x0DC7

TEST_FENCE_HALF_M = 100.0
TEST_CEILING_M = 50.0
START_INSET_M = 60.0
TAKEOFF_ALT_M = 30.0
VH_CEILING_INSET_M = 6.0
READBACK_TOL_M = 0.05
WAIT_AT_START_S = 4.0
STREAM_HZ = 25.0
START_STAGGER_S = 10.5
DISARM_TIMEOUT_S = 150.0
MAX_ATTEMPTS_PER_RUN = 3

SPEC_MAX_LATENCY_S = 1.0
SPEC_MAX_RESIDUAL_M = 3.0
CONTAINMENT_MIN_HORIZ_MARGIN_M = 4.0
CONTAINMENT_MIN_CEILING_MARGIN_M = 1.0
LANDED_MAX_ABS_ALT_AGL_M = 2.5

BASE_DRILL_PARAMS = (
    ("MPC_ACC_HOR", 3.0),
    ("MPC_JERK_AUTO", 4.0),
    ("MPC_Z_VEL_MAX_UP", 3.0),
    ("MPC_ACC_DOWN_MAX", 3.0),
    ("GF_ACTION", 3),
    ("COM_FAIL_ACT_T", 5.0),
    ("NAV_TRAFF_AVOID", 0),
)

TRACKED_PARAM_NAMES = (
    "MPC_XY_VEL_MAX",
    "MPC_XY_CRUISE",
    "MPC_ACC_HOR",
    "MPC_JERK_AUTO",
    "MPC_Z_VEL_MAX_UP",
    "MPC_ACC_DOWN_MAX",
    "GF_ACTION",
    "COM_FAIL_ACT_T",
    "NAV_TRAFF_AVOID",
    "GF_MAX_VER_DIST",
    "RTL_RETURN_ALT",
)

AXIS_VECTORS = {
    "N": (1.0, 0.0),
    "E": (0.0, 1.0),
    "S": (-1.0, 0.0),
    "W": (0.0, -1.0),
    "Z": (0.0, 0.0),
}


class DrillError(RuntimeError):
    pass


def _ts():
    return time.strftime("%H:%M:%S")


def _log(msg):
    print(f"[{_ts()}] {msg}", flush=True)


class FleetClient:
    """Thin HTTP JSON client for the DroneOS fleet API using stdlib urllib."""

    def __init__(self, base_url, api_key):
        self.base_url = base_url.rstrip("/")
        self._auth = f"Bearer {api_key}"

    def request(self, method, path, body=None, timeout=15.0):
        url = f"{self.base_url}{path}"
        headers = {"Authorization": self._auth, "Accept": "application/json"}
        data = None
        if body is not None:
            data = json.dumps(body).encode("utf-8")
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(url, data=data, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                raw = resp.read().decode("utf-8")
                return resp.status, (json.loads(raw) if raw.strip() else None)
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", errors="replace")
            raise DrillError(f"{method} {path} failed (HTTP {exc.code}): {detail}") from exc
        except urllib.error.URLError as exc:
            raise DrillError(f"{method} {path} unreachable ({exc.reason})") from exc


class Px4DrillLink:
    """Per-drone MAVLink client over PX4's SITL UDP port (18570 + instance), safe to re-run."""

    def __init__(self, drone_name, instance, host="localhost"):
        self.drone = drone_name
        self.instance = int(instance)
        self.sysid = self.instance + 1
        self.host = host
        self.port = 18570 + self.instance
        self.local_bind_port = 18590 + self.instance
        self.hub_port = 14609 + self.instance * 10
        self.url = f"udpout:{host}:{self.port}"
        self.conn = None
        self.op_lock = threading.Lock()
        self.send_lock = threading.Lock()
        self._hb_stop = threading.Event()
        self._hb_thread = None

    def _open_candidate(self, remote_port, fixed_local_port=None):
        from pymavlink import mavutil

        url = f"udpout:{self.host}:{remote_port}"
        conn = mavutil.mavlink_connection(url, source_system=245, source_component=192)
        if fixed_local_port is not None:
            try:
                conn.port.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                conn.port.bind(("", int(fixed_local_port)))
            except OSError:
                pass
        return conn, url

    def connect(self):
        with self.op_lock:
            if self.conn is not None:
                self._send_hb()
                if self._recv(["HEARTBEAT"], timeout=2.5) is not None:
                    return
                try:
                    self.conn.close()
                except Exception:
                    pass
                self.conn = None

            # Bind a fixed local source port for 18570+i (PX4 latches the first UDP source port it sees);
            # if 18570+i was already latched to another port earlier in the session, fall back to mavlink_hub.
            hb = None
            for remote_port, bind_port, wait_s in (
                (self.port, self.local_bind_port, 2.5),
                (self.hub_port, None, 3.5),
            ):
                conn, url = self._open_candidate(remote_port, fixed_local_port=bind_port)
                self.conn = conn
                self.url = url
                self._send_hb()
                hb = self._recv(["HEARTBEAT"], timeout=wait_s)
                if hb is not None:
                    break
                try:
                    conn.close()
                except Exception:
                    pass
                self.conn = None

            if hb is None:
                raise DrillError(
                    f"{self.drone}: no MAVLink heartbeat from sysid {self.sysid} on port {self.port} or {self.hub_port}"
                )
            self._send_hb()
        if self._hb_thread is None:
            self._hb_thread = threading.Thread(target=self._hb_loop, name=f"hb-{self.drone}", daemon=True)
            self._hb_thread.start()

    def close(self):
        self._hb_stop.set()
        if self._hb_thread is not None:
            self._hb_thread.join(timeout=2.0)
        with self.op_lock:
            if self.conn is not None:
                try:
                    self.conn.close()
                except Exception:
                    pass
                self.conn = None

    def _send_hb(self):
        from pymavlink import mavutil

        M = mavutil.mavlink
        with self.send_lock:
            self.conn.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def _hb_loop(self):
        while not self._hb_stop.wait(1.0):
            try:
                if self.conn is not None:
                    self._send_hb()
            except Exception:
                pass

    def _recv(self, types, timeout):
        end = time.monotonic() + max(0.02, float(timeout))
        while time.monotonic() < end:
            rem = max(0.02, min(0.4, end - time.monotonic()))
            msg = self.conn.recv_match(type=list(types), blocking=True, timeout=rem)
            if msg is None or msg.get_srcSystem() != self.sysid:
                continue
            return msg
        return None

    def request_home(self, timeout=4.0):
        with self.op_lock:
            for _ in range(3):
                with self.send_lock:
                    self.conn.mav.command_long_send(
                        self.sysid, 1, MAV_CMD_REQUEST_MESSAGE, 0, MAV_MSG_HOME_POSITION, 0, 0, 0, 0, 0, 0
                    )
                hp = self._recv(["HOME_POSITION"], timeout / 3.0)
                if hp is not None:
                    lat, lon = hp.latitude / 1e7, hp.longitude / 1e7
                    if math.isfinite(lat) and math.isfinite(lon) and (lat != 0.0 or lon != 0.0):
                        return (lat, lon)
        return None

    def heartbeat_state(self, timeout=2.5):
        """Return (armed: bool, main_mode: int, sub_mode: int) from autopilot HEARTBEAT."""
        with self.op_lock:
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                hb = self._recv(["HEARTBEAT"], end - time.monotonic())
                if hb is not None and hb.get_srcComponent() == 1 and int(hb.autopilot) != 8:
                    armed = bool(int(hb.base_mode) & MAV_MODE_FLAG_SAFETY_ARMED)
                    cm = int(hb.custom_mode)
                    return armed, (cm >> 16) & 0xFF, (cm >> 24) & 0xFF
        raise DrillError(f"{self.drone}: timed out waiting for autopilot HEARTBEAT")

    def read_param(self, name):
        """Read parameter via PARAM_REQUEST_READ -> (numeric_value, mav_param_type)."""
        from pymavlink import mavutil

        M = mavutil.mavlink
        with self.op_lock:
            for _ in range(4):
                with self.send_lock:
                    self.conn.mav.param_request_read_send(self.sysid, 1, name.encode("ascii"), -1)
                end = time.monotonic() + 2.5
                while time.monotonic() < end:
                    p = self._recv(["PARAM_VALUE"], end - time.monotonic())
                    if p is None or str(p.param_id).rstrip("\x00") != name:
                        continue
                    ptype = int(p.param_type)
                    if ptype == M.MAV_PARAM_TYPE_INT32:
                        val = struct.unpack("<i", struct.pack("<f", float(p.param_value)))[0]
                    else:
                        val = float(p.param_value)
                    return val, ptype
        raise DrillError(f"{self.drone}: failed reading PX4 parameter {name}")

    def set_param_verified(self, name, value, ptype=None):
        """Set parameter via PARAM_SET and verify with an explicit PARAM_REQUEST_READ."""
        from pymavlink import mavutil

        M = mavutil.mavlink
        if ptype is None:
            _, ptype = self.read_param(name)

        is_int = ptype == M.MAV_PARAM_TYPE_INT32
        if is_int:
            want = int(round(value))
            wire_val = struct.unpack("<f", struct.pack("<i", want))[0]
        else:
            want = float(value)
            wire_val = want

        matched = False
        with self.op_lock:
            for _ in range(4):
                with self.send_lock:
                    self.conn.mav.param_set_send(self.sysid, 1, name.encode("ascii"), wire_val, ptype)
                end = time.monotonic() + 2.5
                while time.monotonic() < end:
                    p = self._recv(["PARAM_VALUE"], end - time.monotonic())
                    if p is None or str(p.param_id).rstrip("\x00") != name:
                        continue
                    if is_int:
                        got = struct.unpack("<i", struct.pack("<f", float(p.param_value)))[0]
                        if got == want:
                            matched = True
                            break
                    else:
                        if abs(float(p.param_value) - want) <= 1e-3:
                            matched = True
                            break
                if matched:
                    break

        readback, _ = self.read_param(name)
        ok = (int(readback) == want) if is_int else (abs(float(readback) - want) <= 1e-3)
        if not ok:
            raise DrillError(f"{self.drone}: PX4 parameter {name} read-back {readback} != expected {want}")
        return readback

    def download_fence_polygon(self):
        """Download MAV_MISSION_TYPE_FENCE items and return inclusion polygon [(lat, lon), ...]."""
        from pymavlink import mavutil

        M = mavutil.mavlink
        with self.op_lock:
            for _ in range(3):
                while self.conn.recv_match(
                    type=["MISSION_COUNT", "MISSION_ITEM_INT", "MISSION_ACK"], blocking=False
                ) is not None:
                    pass
                with self.send_lock:
                    self.conn.mav.mission_request_list_send(self.sysid, 1, MAV_MISSION_TYPE_FENCE)
                cnt_msg = self._recv(["MISSION_COUNT"], 3.0)
                if cnt_msg is None or getattr(cnt_msg, "mission_type", MAV_MISSION_TYPE_FENCE) != MAV_MISSION_TYPE_FENCE:
                    continue
                total = int(cnt_msg.count)
                items = []
                ok_all = True
                for seq in range(total):
                    got = None
                    for _ in range(3):
                        with self.send_lock:
                            self.conn.mav.mission_request_int_send(self.sysid, 1, seq, MAV_MISSION_TYPE_FENCE)
                        cand = self._recv(["MISSION_ITEM_INT"], 2.0)
                        if (
                            cand is not None
                            and int(cand.seq) == seq
                            and getattr(cand, "mission_type", MAV_MISSION_TYPE_FENCE) == MAV_MISSION_TYPE_FENCE
                        ):
                            got = cand
                            break
                    if got is None:
                        ok_all = False
                        break
                    items.append(got)
                if not ok_all:
                    continue
                with self.send_lock:
                    self.conn.mav.mission_ack_send(self.sysid, 1, M.MAV_MISSION_ACCEPTED, MAV_MISSION_TYPE_FENCE)
                inc = [
                    (it.x / 1e7, it.y / 1e7)
                    for it in items
                    if int(it.command) == MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
                ]
                if len(inc) < 3:
                    raise DrillError(f"{self.drone}: PX4 fence read-back has {len(inc)} inclusion vertices (need >= 3)")
                return inc
        raise DrillError(f"{self.drone}: timed out reading fence from PX4 over MAVLink")

    def stream_offboard_until_exit(self, vx, vy, vz, poll_mode_fn):
        """Stream velocity setpoints at >=20 Hz, switch to OFFBOARD, and stop when PX4 leaves OFFBOARD."""
        period = 1.0 / STREAM_HZ
        with self.op_lock:
            # Drain stale heartbeats before streaming
            while self.conn.recv_match(type=["HEARTBEAT"], blocking=False) is not None:
                pass

            def send_vel():
                ms = int((time.monotonic() * 1000.0)) & 0xFFFFFFFF
                with self.send_lock:
                    self.conn.mav.set_position_target_local_ned_send(
                        ms,
                        self.sysid,
                        1,
                        MAV_FRAME_LOCAL_NED,
                        VELOCITY_ONLY_TYPEMASK,
                        0.0,
                        0.0,
                        0.0,
                        float(vx),
                        float(vy),
                        float(vz),
                        0.0,
                        0.0,
                        0.0,
                        0.0,
                        0.0,
                    )

            # Pre-stream velocity setpoints for 0.7 s so PX4 accepts OFFBOARD transition
            t0 = time.monotonic()
            next_tick = t0
            while time.monotonic() - t0 < 0.7:
                send_vel()
                next_tick += period
                slp = next_tick - time.monotonic()
                if slp > 0:
                    time.sleep(slp)

            entered = False
            saw_hb_offboard = False
            saw_api_offboard = False
            last_mode_cmd = 0.0
            last_api_poll = 0.0
            api_mode = None
            enter_deadline = time.monotonic() + 6.0

            while time.monotonic() < enter_deadline:
                now = time.monotonic()
                send_vel()
                if now - last_mode_cmd >= 0.45:
                    with self.send_lock:
                        self.conn.mav.command_long_send(
                            self.sysid,
                            1,
                            MAV_CMD_DO_SET_MODE,
                            0,
                            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            PX4_CUSTOM_MAIN_MODE_OFFBOARD,
                            0,
                            0,
                            0,
                            0,
                            0,
                        )
                    last_mode_cmd = now

                while True:
                    hb = self.conn.recv_match(type=["HEARTBEAT"], blocking=False)
                    if hb is None:
                        break
                    if hb.get_srcSystem() == self.sysid and hb.get_srcComponent() == 1 and int(hb.autopilot) != 8:
                        if ((int(hb.custom_mode) >> 16) & 0xFF) == PX4_CUSTOM_MAIN_MODE_OFFBOARD:
                            saw_hb_offboard = True
                            entered = True

                if not entered and now - last_api_poll >= 0.25:
                    last_api_poll = now
                    api_mode = poll_mode_fn()
                    if api_mode == "OFFBOARD":
                        saw_api_offboard = True
                        entered = True

                if entered:
                    break
                next_tick += period
                slp = max(0.005, next_tick - time.monotonic())
                time.sleep(min(period, slp))

            if not entered:
                raise DrillError(f"{self.drone}: PX4 did not enter OFFBOARD (last API mode: {api_mode})")

            # Continue streaming at 25 Hz until PX4 leaves OFFBOARD due to fence/ceiling breach
            dash_deadline = time.monotonic() + 30.0
            left_offboard = False
            while time.monotonic() < dash_deadline:
                now = time.monotonic()
                send_vel()

                while True:
                    hb = self.conn.recv_match(type=["HEARTBEAT"], blocking=False)
                    if hb is None:
                        break
                    if hb.get_srcSystem() == self.sysid and hb.get_srcComponent() == 1 and int(hb.autopilot) != 8:
                        mm = (int(hb.custom_mode) >> 16) & 0xFF
                        if mm == PX4_CUSTOM_MAIN_MODE_OFFBOARD:
                            saw_hb_offboard = True
                        elif saw_hb_offboard:
                            left_offboard = True

                if not left_offboard and now - last_api_poll >= 0.20:
                    last_api_poll = now
                    api_mode = poll_mode_fn()
                    if api_mode == "OFFBOARD":
                        saw_api_offboard = True
                    elif saw_api_offboard and api_mode is not None:
                        left_offboard = True

                if left_offboard:
                    return

                next_tick += period
                slp = next_tick - time.monotonic()
                if slp > 0:
                    time.sleep(min(period, slp))

            raise DrillError(f"{self.drone}: PX4 did not leave OFFBOARD within 30 s dash window")


def _home_from_drone_raw(view):
    raw = view.get("raw") or {}
    if raw.get("home_position_valid") is False:
        return None
    try:
        lat = float(raw["latitude"])
        lon = float(raw["longitude"])
        lx = float(raw["local_x"])
        ly = float(raw["local_y"])
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(lx) and math.isfinite(ly)):
        return None
    if lat == 0.0 and lon == 0.0:
        return None
    return (lat - lx / fsa.M_PER_DEG, lon - ly / (fsa.M_PER_DEG * math.cos(math.radians(lat))))


def _ray_edge_distance(poly_ne, dn, de):
    """Distance s > 0 from (0, 0) along unit vector (dn, de) to the polygon boundary."""
    pts = fsa.open_polygon(poly_ne)
    best_s = None
    n = len(pts)
    for i in range(n):
        ax, ay = pts[i]
        bx, by = pts[(i + 1) % n]
        sx, sy = bx - ax, by - ay
        # Solve s * (dn, de) = (ax, ay) + u * (sx, sy) for s > 0, u in [0, 1]
        denom = dn * (-sy) - de * (-sx)
        if abs(denom) < 1e-12:
            continue
        s = (ax * (-sy) - ay * (-sx)) / denom
        u = (dn * ay - de * ax) / denom
        if s > 1e-6 and -1e-9 <= u <= 1.0 + 1e-9:
            if best_s is None or s < best_s:
                best_s = s
    if best_s is None:
        raise DrillError(f"ray ({dn}, {de}) did not intersect PX4 fence polygon")
    return best_s


def _write_private_json(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    tmp = path.with_suffix(path.suffix + ".tmp")
    fd = os.open(str(tmp), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as fp:
        json.dump(obj, fp, indent=2)
        fp.write("\n")
    os.chmod(tmp, 0o600)
    os.replace(tmp, path)


def _find_settled_ulog(px4_dir, instance, since_wall_t):
    log_root = Path(px4_dir).expanduser() / "build" / "px4_sitl_default" / "rootfs" / str(instance) / "log"
    if not log_root.is_dir() and instance == 0:
        alt = Path(px4_dir).expanduser() / "build" / "px4_sitl_default" / "rootfs" / "log"
        if alt.is_dir():
            log_root = alt
    if not log_root.is_dir():
        raise DrillError(f"ULog directory missing: {log_root}")

    # PX4 logger closes the file ~1.0 s after disarm (postflight CPU load flush)
    time.sleep(1.6)

    candidate = None
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        cands = []
        for p in log_root.rglob("*.ulg"):
            try:
                st = p.stat()
            except OSError:
                continue
            if st.st_size >= 64 and st.st_mtime >= since_wall_t - 1.0:
                cands.append((st.st_mtime_ns, p.resolve()))
        if cands:
            cands.sort(key=lambda x: x[0], reverse=True)
            candidate = cands[0][1]
            break
        time.sleep(0.3)

    if candidate is None:
        raise DrillError(f"no ULog newer than takeoff found under {log_root}")

    prev_sig = (candidate.stat().st_size, candidate.stat().st_mtime_ns)
    settle_deadline = time.monotonic() + 6.0
    while time.monotonic() < settle_deadline:
        time.sleep(0.35)
        st = candidate.stat()
        cur_sig = (st.st_size, st.st_mtime_ns)
        if cur_sig == prev_sig:
            return candidate
        prev_sig = cur_sig
    raise DrillError(f"ULog {candidate} did not finish flushing within timeout")


def _wait_fence_synced(api, drone_names, expect_none=False, require_applies=True, timeout=35.0):
    deadline = time.monotonic() + timeout
    nudged = False
    while time.monotonic() < deadline:
        _, gf = api.request("GET", "/api/v1/geofence")
        fence_obj = gf.get("fence")
        drones_st = gf.get("drones") or {}
        if expect_none:
            if fence_obj is None and all(
                (drones_st.get(n) or {}).get("hash") == (drones_st.get(n) or {}).get("configured_hash")
                and not (drones_st.get(n) or {}).get("onboard_error")
                for n in drone_names
            ):
                return gf
        else:
            if fence_obj is not None and all(
                (not require_applies or (drones_st.get(n) or {}).get("applies") is True)
                and (drones_st.get(n) or {}).get("onboard") is True
                and (drones_st.get(n) or {}).get("hash") == (drones_st.get(n) or {}).get("configured_hash")
                and not (drones_st.get(n) or {}).get("onboard_error")
                for n in drone_names
            ):
                return gf
        if not nudged and time.monotonic() + timeout - deadline >= 4.0:
            try:
                api.request("POST", "/api/v1/geofence/sync", {})
            except DrillError:
                pass
            nudged = True
        time.sleep(1.0)
    raise DrillError("timed out waiting for all drones to report matching geofence hash onboard")


def _fence_core_equal(a, b):
    if a is None or b is None:
        return a is None and b is None
    keys = ("inclusion", "exclusions", "max_altitude_m", "min_cruise_altitude_m", "rtl_return_alt_m", "rally_points")
    return all(a.get(k) == b.get(k) for k in keys)


def derive_expected_px4_fence(geofence_resp):
    """Derive expected PX4 fence (polygon, exclusions, ceiling) from GET /api/v1/geofence."""
    fence = (geofence_resp or {}).get("fence")
    if not isinstance(fence, dict):
        raise DrillError("GET /api/v1/geofence returned no active fence")
    if "inclusion" not in fence or "max_altitude_m" not in fence:
        raise DrillError("GET /api/v1/geofence fence is missing inclusion or max_altitude_m")

    property_poly = fence["inclusion"]
    property_ceiling_m = float(fence["max_altitude_m"])
    flight_area = fence.get("flight_area")
    if isinstance(flight_area, dict):
        if "inclusion" not in flight_area or "max_altitude_m" not in flight_area:
            raise DrillError("GET /api/v1/geofence flight_area is missing inclusion or max_altitude_m")
        source = "flight_area"
        expected_poly = flight_area["inclusion"]
        expected_exclusions = list(flight_area.get("exclusions") or [])
        expected_ceiling_m = float(flight_area["max_altitude_m"])
    else:
        source = "property"
        expected_poly = property_poly
        expected_exclusions = list(fence.get("exclusions") or [])
        expected_ceiling_m = property_ceiling_m

    if expected_exclusions:
        raise DrillError(
            f"expected PX4 fence ({source}) has {len(expected_exclusions)} exclusion(s); "
            "the drill does not handle exclusions"
        )
    if len(expected_poly) < 3:
        raise DrillError(f"expected PX4 fence ({source}) has fewer than 3 vertices ({len(expected_poly)})")

    margin = fence.get("margin") if isinstance(fence.get("margin"), dict) else {}
    h_margin = margin.get("horizontal_m")
    v_margin = margin.get("vertical_m")
    return {
        "source": source,
        "property_inclusion": property_poly,
        "property_ceiling_m": property_ceiling_m,
        "inclusion": expected_poly,
        "exclusions": expected_exclusions,
        "max_altitude_m": expected_ceiling_m,
        "margin_horizontal_m": float(h_margin) if h_margin is not None else None,
        "margin_vertical_m": float(v_margin) if v_margin is not None else None,
    }


def evaluate_fence_readback(expected_fence, drone_readbacks, home_origin, tol_m=READBACK_TOL_M):
    """Compare per-drone PX4 fence read-back against expected_fence in local NE metres (no coordinates emitted)."""
    expected_poly = expected_fence["inclusion"]
    expected_ceiling_m = float(expected_fence["max_altitude_m"])
    exp_ne = [fsa.to_ne(home_origin, lat, lon) for lat, lon in expected_poly]

    drones_report = {}
    for name, rb in drone_readbacks.items():
        got_poly = rb["polygon"]
        gf_ceil = float(rb["gf_max_ver_dist_m"])
        got_ne = [fsa.to_ne(home_origin, lat, lon) for lat, lon in got_poly]
        verts_eq = len(got_poly) == len(expected_poly)
        max_v_err_m = (
            max((math.hypot(gn - en, ge - ee) for (gn, ge), (en, ee) in zip(got_ne, exp_ne)), default=0.0)
            if verts_eq
            else None
        )
        ceil_eq = abs(gf_ceil - expected_ceiling_m) <= tol_m
        matches = bool(verts_eq and (max_v_err_m is not None and max_v_err_m <= tol_m) and ceil_eq)
        drones_report[name] = {
            "vertex_count": len(got_poly),
            "vertices_equal": verts_eq,
            "max_vertex_diff_m": round(max_v_err_m, 6) if max_v_err_m is not None else None,
            "gf_max_ver_dist_m": round(gf_ceil, 3),
            "ceiling_equal": ceil_eq,
            "matches": matches,
        }

    all_match = bool(drones_report) and all(d["matches"] for d in drones_report.values())
    return {
        "source": expected_fence["source"],
        "property_ceiling_m": float(expected_fence["property_ceiling_m"]),
        "expected_ceiling_m": expected_ceiling_m,
        "margin_horizontal_m": expected_fence.get("margin_horizontal_m"),
        "margin_vertical_m": expected_fence.get("margin_vertical_m"),
        "expected_vertices": len(expected_poly),
        "expected_exclusions": len(expected_fence.get("exclusions") or []),
        "all_match": all_match,
        "drones": drones_report,
    }


def write_and_check_fence_readback(results_dir, expected_fence, drone_readbacks, home_origin, tol_m=READBACK_TOL_M):
    """Evaluate PX4 fence read-back, write results/fence_readback.json, and raise DrillError on mismatch."""
    out_dir = Path(results_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    report = evaluate_fence_readback(expected_fence, drone_readbacks, home_origin, tol_m=tol_m)
    (out_dir / "fence_readback.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    if not report["all_match"]:
        bad = {n: d for n, d in report["drones"].items() if not d["matches"]}
        raise DrillError(
            f"PX4 fence read-back mismatch against {report['source']} "
            f"(expected ceiling {report['expected_ceiling_m']} m, {report['expected_vertices']} vertices): {bad}"
        )
    return report


def vh_start_altitude_m(px4_ceiling_m, inset_m=VH_CEILING_INSET_M):
    """Compute VH run start altitude relative to the expected PX4 ceiling."""
    start_alt = round(float(px4_ceiling_m) - float(inset_m), 4)
    if start_alt <= 0.0:
        raise DrillError(
            f"VH start altitude {start_alt} m (PX4 ceiling {px4_ceiling_m} m - inset {inset_m} m) must be > 0"
        )
    return start_alt


def evaluate_containment(
    kind,
    margin_to_property_m,
    landed_margin_inside_flight_area_m,
    landed_alt_agl_m,
    margin_to_property_ceiling_m=None,
):
    """Evaluate per-run containment against property boundary/ceiling and landing inside PX4 flight area."""
    if kind not in ("horizontal", "vertical"):
        raise ValueError(f"unknown run kind {kind!r}; expected 'horizontal' or 'vertical'")
    margin_fa = float(landed_margin_inside_flight_area_m)
    alt_agl = float(landed_alt_agl_m)
    prop_margin = float(margin_to_property_m)
    landed_inside = (margin_fa > 0.0) and (abs(alt_agl) <= LANDED_MAX_ABS_ALT_AGL_M)
    if kind == "horizontal":
        containment_pass = (prop_margin >= CONTAINMENT_MIN_HORIZ_MARGIN_M) and landed_inside
    else:
        containment_pass = (
            (margin_to_property_ceiling_m is not None)
            and (float(margin_to_property_ceiling_m) >= CONTAINMENT_MIN_CEILING_MARGIN_M)
            and (prop_margin >= CONTAINMENT_MIN_HORIZ_MARGIN_M)
            and landed_inside
        )
    return {
        "landed_margin_inside_flight_area_m": round(margin_fa, 4),
        "landed_alt_agl_m": round(alt_agl, 4),
        "landed_inside_flight_area": bool(landed_inside),
        "containment_pass": bool(containment_pass),
    }


def compute_landed_containment(
    loaded,
    expected_px4_poly,
    kind,
    margin_to_property_m,
    margin_to_property_ceiling_m=None,
):
    """Compute landing margin to expected PX4 polygon at last ULog sample and evaluate containment."""
    if not loaded.get("gp_lat") or not loaded.get("gp_lon") or not loaded.get("gp_alt_agl"):
        raise ValueError("loaded ULog global position / altitude series must be non-empty")
    px4_poly_ne, px4_pts_ne = fsa.project_polygon_and_points(
        expected_px4_poly,
        [loaded["gp_lat"][-1]],
        [loaded["gp_lon"][-1]],
    )
    landed_margin_fa_m = -fsa.signed_distance_outside(px4_pts_ne[-1], px4_poly_ne)
    landed_alt_agl_m = float(loaded["gp_alt_agl"][-1])
    return evaluate_containment(
        kind=kind,
        margin_to_property_m=margin_to_property_m,
        landed_margin_inside_flight_area_m=landed_margin_fa_m,
        landed_alt_agl_m=landed_alt_agl_m,
        margin_to_property_ceiling_m=margin_to_property_ceiling_m,
    )


def _build_run_specs(selected_sets, runs_per_case, px4_ceiling_m=None):
    specs = []
    if "H8" in selected_sets:
        for axis in ("N", "E", "S", "W"):
            for r in range(1, runs_per_case + 1):
                specs.append({
                    "run_id": f"H8_{axis}_{r}",
                    "set": "H8",
                    "kind": "horizontal",
                    "axis": axis,
                    "v_cap": 8.0,
                    "w_cap": 3.0,
                    "start_alt_m": TAKEOFF_ALT_M,
                })
    if "H12" in selected_sets:
        for r in range(1, runs_per_case + 1):
            specs.append({
                "run_id": f"H12_N_{r}",
                "set": "H12",
                "kind": "horizontal",
                "axis": "N",
                "v_cap": 12.0,
                "w_cap": 3.0,
                "start_alt_m": TAKEOFF_ALT_M,
            })
    if "V" in selected_sets:
        for r in range(1, runs_per_case + 1):
            specs.append({
                "run_id": f"V_{r}",
                "set": "V",
                "kind": "vertical",
                "axis": "Z",
                "v_cap": 8.0,
                "w_cap": 3.0,
                "start_alt_m": TAKEOFF_ALT_M,
            })
    if "VH" in selected_sets:
        vh_alt = vh_start_altitude_m(px4_ceiling_m) if px4_ceiling_m is not None else None
        for r in range(1, runs_per_case + 1):
            specs.append({
                "run_id": f"VH_{r}",
                "set": "VH",
                "kind": "vertical",
                "axis": "N",
                "v_cap": 8.0,
                "w_cap": 3.0,
                "start_alt_m": vh_alt,
            })
    return specs


def _wait_drone_pose(
    api,
    drone,
    target_n,
    target_e,
    target_alt,
    pos_tol_m=2.2,
    alt_tol_m=1.2,
    timeout=55.0,
    arm_grace_s=0.0,
):
    t0 = time.monotonic()
    deadline = t0 + timeout
    saw_armed = False
    while time.monotonic() < deadline:
        _, view = api.request("GET", f"/api/v1/drones/{drone}")
        if view.get("armed"):
            saw_armed = True
        elif saw_armed or (time.monotonic() - t0) > arm_grace_s:
            raise DrillError(f"{drone}: disarmed unexpectedly while flying to target pose")
        else:
            time.sleep(0.3)
            continue
        pos = view.get("position") or {}
        vel = view.get("velocity") or {}
        n = pos.get("north")
        e = pos.get("east")
        alt = pos.get("altitude")
        vn = vel.get("north") or 0.0
        ve = vel.get("east") or 0.0
        vd = vel.get("down") or 0.0
        if (
            n is not None
            and e is not None
            and alt is not None
            and math.hypot(float(n) - target_n, float(e) - target_e) <= pos_tol_m
            and abs(float(alt) - target_alt) <= alt_tol_m
            and math.hypot(float(vn), float(ve)) <= 0.6
            and abs(float(vd)) <= 0.5
            and view.get("mode") == "AUTO_LOITER"
        ):
            return
        time.sleep(0.5)
    raise DrillError(f"{drone}: timed out reaching N={target_n:.1f} E={target_e:.1f} alt={target_alt:.1f} m")


def _compute_corridor_start_ne(poly_home_ne, axis, inset_m=START_INSET_M):
    """Compute start point (north_m, east_m) inset_m inside the polygon edge along axis, verifying inside."""
    if axis == "Z":
        start_pt = (0.0, 0.0)
    else:
        dn, de = AXIS_VECTORS[axis]
        edge_dist_m = _ray_edge_distance(poly_home_ne, dn, de)
        s_start = edge_dist_m - float(inset_m)
        start_pt = (round(s_start * dn, 2), round(s_start * de, 2))
    if fsa.signed_distance_outside(start_pt, poly_home_ne) >= -1.0:
        raise DrillError(
            f"computed start point N={start_pt[0]:.2f} E={start_pt[1]:.2f} m for axis {axis} "
            "is not safely inside the PX4 fence polygon"
        )
    return start_pt


def _execute_single_run(
    spec,
    drone,
    api,
    link,
    drone_home,
    px4_fence_poly,
    property_poly,
    px4_ceiling_m,
    property_ceiling_m,
    px4_dir,
    start_gate_lock,
    last_start_holder,
):
    v_cap = float(spec["v_cap"])
    w_cap = float(spec["w_cap"])
    axis = spec["axis"]
    dn, de = AXIS_VECTORS[axis]

    # Ensure drone is disarmed before setting per-run speed cap
    _, pre_view = api.request("GET", f"/api/v1/drones/{drone}")
    if pre_view.get("armed"):
        raise DrillError(f"{drone}: still armed before starting {spec['run_id']}")

    link.set_param_verified("MPC_XY_VEL_MAX", v_cap)
    link.set_param_verified("MPC_XY_CRUISE", v_cap)

    # Compute start point in this drone's own Home frame (60 m inside the PX4 fence edge along axis)
    poly_home_ne = [fsa.to_ne(drone_home, lat, lon) for lat, lon in px4_fence_poly]
    start_n, start_e = _compute_corridor_start_ne(poly_home_ne, axis, inset_m=START_INSET_M)

    # Enforce >= 10 s stagger between starts across drones
    with start_gate_lock:
        elapsed = time.monotonic() - last_start_holder[0]
        if elapsed < START_STAGGER_S:
            time.sleep(START_STAGGER_S - elapsed)
        last_start_holder[0] = time.monotonic()

    takeoff_wall_t = time.time()
    _log(f"{spec['run_id']} ({drone}): takeoff to {TAKEOFF_ALT_M:.0f} m")
    api.request("POST", f"/api/v1/drones/{drone}/takeoff", {"altitude": TAKEOFF_ALT_M}, timeout=20.0)

    # Wait for takeoff completion near Home
    _, cur_v = api.request("GET", f"/api/v1/drones/{drone}")
    cur_pos = cur_v.get("position") or {}
    tko_n = float(cur_pos.get("north") or 0.0)
    tko_e = float(cur_pos.get("east") or 0.0)
    _wait_drone_pose(
        api, drone, tko_n, tko_e, TAKEOFF_ALT_M, pos_tol_m=3.5, alt_tol_m=1.5, timeout=50.0, arm_grace_s=12.0
    )

    start_alt = (
        vh_start_altitude_m(px4_ceiling_m)
        if spec["start_alt_m"] is None
        else float(spec["start_alt_m"])
    )
    if axis != "Z" or abs(start_alt - TAKEOFF_ALT_M) > 0.5 or math.hypot(tko_n, tko_e) > 1.5:
        _log(
            f"{spec['run_id']} ({drone}): goto start ({START_INSET_M:.0f} m inside {axis} edge, alt {start_alt:.1f} m)"
        )
        api.request(
            "POST",
            f"/api/v1/drones/{drone}/goto",
            {"north": start_n, "east": start_e, "altitude": start_alt},
            timeout=20.0,
        )
        _wait_drone_pose(api, drone, start_n, start_e, start_alt, pos_tol_m=2.2, alt_tol_m=1.2, timeout=55.0)

    time.sleep(WAIT_AT_START_S)

    v_cmd = max(1.5 * v_cap, v_cap + 3.0)
    if spec["set"] == "V":
        vx, vy, vz = 0.0, 0.0, -2.0 * w_cap
    elif spec["set"] == "VH":
        vx, vy, vz = v_cmd * dn, v_cmd * de, -2.0 * w_cap
    else:
        vx, vy, vz = v_cmd * dn, v_cmd * de, 0.0

    def poll_api_mode():
        try:
            _, v = api.request("GET", f"/api/v1/drones/{drone}", timeout=4.0)
            return v.get("mode")
        except DrillError:
            return None

    _log(
        f"{spec['run_id']} ({drone}): OFFBOARD dash vx={vx:.1f} vy={vy:.1f} vz={vz:.1f} m/s"
    )
    dash_t0 = time.monotonic()
    link.stream_offboard_until_exit(vx, vy, vz, poll_api_mode)
    _log(f"{spec['run_id']} ({drone}): PX4 left OFFBOARD; waiting for Hold -> RTL -> Land -> Disarm")

    disarm_deadline = dash_t0 + DISARM_TIMEOUT_S
    disarmed = False
    while time.monotonic() < disarm_deadline:
        _, v = api.request("GET", f"/api/v1/drones/{drone}")
        if not v.get("armed"):
            hb_armed, _, _ = link.heartbeat_state(timeout=2.5)
            if not hb_armed:
                disarmed = True
                break
        time.sleep(1.0)

    if not disarmed:
        raise DrillError(f"{spec['run_id']} ({drone}): did not land and disarm within {DISARM_TIMEOUT_S:.0f} s")

    ulog_path = _find_settled_ulog(px4_dir, link.instance, takeoff_wall_t)
    return _analyze_ulog_for_spec(
        spec=spec,
        drone=drone,
        ulog_path=ulog_path,
        px4_fence_poly=px4_fence_poly,
        property_poly=property_poly,
        px4_ceiling_m=px4_ceiling_m,
        property_ceiling_m=property_ceiling_m,
    )


def _analyze_ulog_for_spec(
    spec,
    drone,
    ulog_path,
    px4_fence_poly,
    property_poly,
    px4_ceiling_m,
    property_ceiling_m,
):
    v_cap = float(spec["v_cap"])
    w_cap = float(spec["w_cap"])
    axis = spec["axis"]
    loaded = fsa.load_ulog(ulog_path)

    if loaded["other_failsafes"]:
        return {
            "discarded": True,
            "run_id": spec["run_id"],
            "set": spec["set"],
            "axis": axis,
            "drone": drone,
            "ulog_path": str(ulog_path),
            "reason": f"other failsafe_flags active: {', '.join(loaded['other_failsafes'])}",
        }

    p_ulog = loaded["params"]
    acc_hor = float(p_ulog.get("MPC_ACC_HOR", 3.0))
    acc_down = float(p_ulog.get("MPC_ACC_DOWN_MAX", 3.0))
    jerk_auto = float(p_ulog.get("MPC_JERK_AUTO", 4.0))
    fail_act_t = float(p_ulog.get("COM_FAIL_ACT_T", 5.0))

    if spec["kind"] == "horizontal":
        metrics = fsa.analyze_horizontal(
            loaded,
            px4_fence_latlon=px4_fence_poly,
            property_latlon=property_poly,
            acc_hor=acc_hor,
            jerk_auto=jerk_auto,
            com_fail_act_t=fail_act_t,
        )
        metrics["margin_to_property_ceiling_m"] = float(property_ceiling_m) - max(loaded["gp_alt_agl"])
    else:
        metrics = fsa.analyze_vertical(
            loaded,
            ceiling_m=px4_ceiling_m,
            property_ceiling_m=property_ceiling_m,
            acc_down_max=acc_down,
            jerk_auto=jerk_auto,
            property_latlon=property_poly,
        )

    if metrics["mode_after_cross"] != fsa.NAV_STATE_AUTO_LOITER or not metrics["rtl_after_hold"]:
        raise DrillError(
            f"{spec['run_id']} ({drone}): unexpected post-breach mode sequence "
            f"(mode_after_cross={metrics['mode_after_cross']}, rtl_after_hold={metrics['rtl_after_hold']})"
        )

    containment = compute_landed_containment(
        loaded=loaded,
        expected_px4_poly=px4_fence_poly,
        kind=spec["kind"],
        margin_to_property_m=metrics["margin_to_property_m"],
        margin_to_property_ceiling_m=metrics.get("margin_to_property_ceiling_m"),
    )

    record = {
        "run_id": spec["run_id"],
        "set": spec["set"],
        "kind": spec["kind"],
        "axis": axis,
        "drone": drone,
        "ulog_path": str(ulog_path),
        "v_cap_mps": v_cap,
        "w_cap_mps": w_cap,
        "MPC_ACC_HOR": acc_hor,
        "MPC_ACC_DOWN_MAX": acc_down,
        "MPC_JERK_AUTO": jerk_auto,
        "COM_FAIL_ACT_T": fail_act_t,
    }
    for k, val in metrics.items():
        if k in ("mode_at_cross", "mode_after_cross", "rtl_after_hold"):
            continue
        record[k] = round(float(val), 4) if isinstance(val, float) else val
    record.update(containment)

    return {"discarded": False, "record": record}


def summarize_runs(records, set_order=("H8", "H12", "V", "VH")):
    """Compute worst-case summary per set with both measurement and containment PASS/FAIL verdicts."""
    summaries = []
    for set_name in set_order:
        s_runs = [r for r in records if r["set"] == set_name]
        if not s_runs:
            continue
        is_horiz = s_runs[0]["kind"] == "horizontal"
        has_v = any("v_peak" in r for r in s_runs) and set_name != "V"
        delta_v = max(r["v_peak"] - r["v_cap_mps"] for r in s_runs) if has_v else None
        max_lat_flag = max(r["latency_flag_s"] for r in s_runs)
        max_lat_mode = max(r["latency_mode_s"] for r in s_runs)
        min_prop_margin = min(r["margin_to_property_m"] for r in s_runs)
        all_landed_fa = all(bool(r.get("landed_inside_flight_area")) for r in s_runs)

        if is_horiz:
            max_d = max(r["d_max_m"] for r in s_runs)
            max_res = max(r["residual_m"] for r in s_runs)
            delta_w = None
            max_z_over = None
            max_res_v = None
            min_ceil_margin = min(r["margin_to_property_ceiling_m"] for r in s_runs)
            meas_passed = (max_lat_mode <= SPEC_MAX_LATENCY_S) and (max_res <= SPEC_MAX_RESIDUAL_M)
            default_contain = (min_prop_margin >= CONTAINMENT_MIN_HORIZ_MARGIN_M) and all_landed_fa
        else:
            max_d = None
            max_res = None
            delta_w = max(r["w_peak"] - r["w_cap_mps"] for r in s_runs)
            max_z_over = max(r["z_over_m"] for r in s_runs)
            max_res_v = max(r["residual_v_m"] for r in s_runs)
            min_ceil_margin = min(r["margin_to_property_ceiling_m"] for r in s_runs)
            meas_passed = (max_lat_mode <= SPEC_MAX_LATENCY_S) and (max_res_v <= SPEC_MAX_RESIDUAL_M)
            default_contain = (
                (min_ceil_margin >= CONTAINMENT_MIN_CEILING_MARGIN_M)
                and (min_prop_margin >= CONTAINMENT_MIN_HORIZ_MARGIN_M)
                and all_landed_fa
            )

        if all("containment_pass" in r for r in s_runs):
            contain_passed = all(bool(r["containment_pass"]) for r in s_runs)
        else:
            contain_passed = default_contain

        summaries.append({
            "set": set_name,
            "runs": len(s_runs),
            "delta_v_mps": round(delta_v, 3) if delta_v is not None else None,
            "max_latency_flag_s": round(max_lat_flag, 3),
            "max_latency_mode_s": round(max_lat_mode, 3),
            "max_d_max_m": round(max_d, 3) if max_d is not None else None,
            "max_residual_m": round(max_res, 3) if max_res is not None else None,
            "min_margin_to_property_m": round(min_prop_margin, 3),
            "delta_w_mps": round(delta_w, 3) if delta_w is not None else None,
            "max_z_over_m": round(max_z_over, 3) if max_z_over is not None else None,
            "max_residual_v_m": round(max_res_v, 3) if max_res_v is not None else None,
            "min_margin_to_property_ceiling_m": round(min_ceil_margin, 3),
            "all_landed_inside_flight_area": all_landed_fa,
            "verdict": "PASS" if meas_passed else "FAIL",
            "containment_verdict": "PASS" if contain_passed else "FAIL",
        })
    return summaries


def _fmt(val, fmt=".2f"):
    return "—" if val is None else format(val, fmt)


def format_summary_report(records, discarded, summaries):
    lines = []
    for r in records:
        if r.get("margin_to_property_m", 0.0) < 0.0:
            crossed = -float(r["margin_to_property_m"])
            lines.append(f"PROPERTY CROSSED by {crossed:.2f} m ({r['run_id']}, {r['drone']})")

    if lines:
        lines.append("")

    header = (
        f"{'Set':<4} {'Runs':>4} {'dV(m/s)':>8} {'lat_f(s)':>8} {'lat_m(s)':>8} "
        f"{'d_max(m)':>9} {'res_h(m)':>9} {'prop_m(m)':>10} {'dw(m/s)':>8} "
        f"{'z_over(m)':>9} {'res_v(m)':>9} {'ceil_m(m)':>10} {'Meas':<6} {'Contain':<7}"
    )
    lines.append(header)
    lines.append("-" * len(header))
    for s in summaries:
        lines.append(
            f"{s['set']:<4} {s['runs']:>4d} "
            f"{_fmt(s['delta_v_mps'], '+.3f'):>8} "
            f"{_fmt(s['max_latency_flag_s'], '.3f'):>8} "
            f"{_fmt(s['max_latency_mode_s'], '.3f'):>8} "
            f"{_fmt(s['max_d_max_m'], '.2f'):>9} "
            f"{_fmt(s['max_residual_m'], '+.2f'):>9} "
            f"{_fmt(s['min_margin_to_property_m'], '+.2f'):>10} "
            f"{_fmt(s['delta_w_mps'], '+.3f'):>8} "
            f"{_fmt(s['max_z_over_m'], '.2f'):>9} "
            f"{_fmt(s['max_residual_v_m'], '+.2f'):>9} "
            f"{_fmt(s['min_margin_to_property_ceiling_m'], '+.2f'):>10} "
            f"{s['verdict']:<6} "
            f"{s['containment_verdict']}"
        )

    lines.append("")
    lines.append(f"Discarded runs: {len(discarded)}")
    for d in discarded:
        lines.append(f"  - {d['run_id']} ({d['drone']}): {d['reason']} [{d['ulog_path']}]")
    return "\n".join(lines)


def write_summary_files(
    results_dir,
    records,
    discarded,
    selected_sets,
    runs_per_case,
    restore_report,
    error=None,
):
    """Write summary.json and summary.txt whenever at least one valid run was recorded."""
    if not records:
        return None

    out_dir = Path(results_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    spec_order = {
        s["run_id"]: idx for idx, s in enumerate(_build_run_specs(selected_sets, runs_per_case))
    }
    ordered_records = sorted(records, key=lambda r: spec_order.get(r["run_id"], 9999))
    summaries = summarize_runs(ordered_records, set_order=tuple(selected_sets))
    report_text = format_summary_report(ordered_records, discarded, summaries)

    restore_ok = bool(
        (restore_report or {}).get("fence_restored") and (restore_report or {}).get("params_restored")
    )
    summary_payload = {
        "results_dir": str(out_dir),
        "valid_runs": len(ordered_records),
        "discarded_runs": len(discarded),
        "sets": summaries,
        "discarded": discarded,
        "restore_verified": restore_ok,
    }
    if error is not None:
        summary_payload["error"] = str(error)
        report_text = f"{report_text}\n\nError: {error}"

    (out_dir / "summary.json").write_text(json.dumps(summary_payload, indent=2) + "\n", encoding="utf-8")
    (out_dir / "summary.txt").write_text(report_text + "\n", encoding="utf-8")
    return summary_payload, report_text


def run_with_cleanup_and_summary(
    results_dir,
    records,
    discarded,
    selected_sets,
    runs_per_case,
    body_fn,
    cleanup_fn,
    restore_report=None,
):
    """Run drill body, always run cleanup, write summary if >=1 valid run recorded, then re-raise on failure."""
    if restore_report is None:
        restore_report = {"fence_restored": False, "params_restored": False, "drones": {}}
    body_exc = None
    cleanup_exc = None
    try:
        body_fn()
    except BaseException as exc:
        body_exc = exc
    finally:
        try:
            res = cleanup_fn(restore_report)
            if isinstance(res, dict):
                restore_report = res
        except BaseException as exc:
            cleanup_exc = exc

    combined_error = None
    if body_exc is not None and cleanup_exc is not None:
        combined_error = f"{body_exc}; {cleanup_exc}"
    elif body_exc is not None:
        combined_error = str(body_exc)
    elif cleanup_exc is not None:
        combined_error = str(cleanup_exc)

    written = write_summary_files(
        results_dir=results_dir,
        records=records,
        discarded=discarded,
        selected_sets=selected_sets,
        runs_per_case=runs_per_case,
        restore_report=restore_report,
        error=combined_error,
    )
    if written is not None and combined_error is not None:
        _log(f"wrote partial summary ({len(records)} valid run(s)) to {results_dir}")

    if body_exc is not None:
        raise body_exc
    if cleanup_exc is not None:
        raise cleanup_exc
    return written


def main(argv=None):
    parser = argparse.ArgumentParser(description="Run PX4 SITL fence stopping drill and ULog analysis.")
    parser.add_argument(
        "--state-dir",
        default=None,
        help="Directory for fence backup and results (default: ~/.local/state/droneos/drill/<timestamp>)",
    )
    parser.add_argument(
        "--sets",
        default="H8,H12,V,VH",
        help="Comma-separated run sets to execute (default: H8,H12,V,VH)",
    )
    parser.add_argument(
        "--runs-per-case",
        type=int,
        default=3,
        help="Runs per case (default: 3)",
    )
    parser.add_argument(
        "--sequential",
        action="store_true",
        help="Run flights one at a time instead of parallel across drones",
    )
    args = parser.parse_args(argv)

    api_key = (os.environ.get("FLEET_API_KEY") or "").strip()
    if not api_key:
        raise SystemExit("error: FLEET_API_KEY environment variable is required")

    api_url = os.environ.get("FLEET_API_URL", "http://localhost:8090")
    mav_host = os.environ.get("MAVLINK_HOST", "localhost")
    px4_dir = os.environ.get("PX4_DIR", str(Path.home() / "PX4-Autopilot-1.18"))  # PX4 v1.18.0 checkout (sim_env.sh)
    instance_base = int(os.environ.get("SIM_INSTANCE_BASE", "0"))

    selected_sets = [s.strip().upper() for s in args.sets.split(",") if s.strip()]
    if not selected_sets or any(s not in ("H8", "H12", "V", "VH") for s in selected_sets):
        raise SystemExit(f"error: invalid --sets {args.sets!r}; valid sets are H8,H12,V,VH")
    if args.runs_per_case < 1:
        raise SystemExit("error: --runs-per-case must be >= 1")

    api = FleetClient(api_url, api_key)

    # 1. Pre-flight checks
    _, health = api.request("GET", "/api/v1/health")
    if not health or not health.get("ok") or not health.get("connected") or int(health.get("drones") or 0) < 1:
        raise SystemExit(f"error: fleet API not connected to drones: {health}")

    _, me = api.request("GET", "/api/v1/me")
    if (me or {}).get("role") != "admin":
        raise SystemExit(f"error: FLEET_API_KEY must belong to an admin operator (got role {(me or {}).get('role')!r})")

    _, bvlos = api.request("GET", "/api/v1/bvlos")
    if (bvlos or {}).get("enabled"):
        raise SystemExit("error: BVLOS Mode is enabled; turn it off before running the drill")

    _, active_jobs = api.request("GET", "/api/v1/jobs/active")
    if active_jobs:
        raise SystemExit(f"error: active jobs running ({sorted(active_jobs)}); stop them first")

    _, drones_list = api.request("GET", "/api/v1/drones")
    drone_names = sorted(d["name"] for d in (drones_list or []))
    if not drone_names:
        raise SystemExit("error: no drones reported by fleet API")

    drone_homes = {}
    links = {}
    try:
        for name in drone_names:
            _, view = api.request("GET", f"/api/v1/drones/{name}?raw=true")
            if not view.get("online"):
                raise SystemExit(f"error: {name} is offline")
            if view.get("armed"):
                raise SystemExit(f"error: {name} is armed; every drone must be landed and disarmed")
            if view.get("landed_state") in ("IN_AIR", "TAKING_OFF", "LANDING"):
                raise SystemExit(f"error: {name} landed_state is {view.get('landed_state')}; must be on the ground")
            alt0 = (view.get("position") or {}).get("altitude")
            if alt0 is not None and abs(float(alt0)) > 2.5:
                raise SystemExit(f"error: {name} altitude is {alt0} m; expected on ground")

            home = _home_from_drone_raw(view)
            if home is None:
                raise SystemExit(f"error: {name} Home position is unknown in fleet API")

            num_str = name.removeprefix("drone")
            if not num_str.isdigit():
                raise SystemExit(f"error: unexpected drone name {name!r}")
            inst = instance_base + int(num_str) - 1
            lnk = Px4DrillLink(name, inst, host=mav_host)
            lnk.connect()
            mav_home = lnk.request_home()
            if mav_home is None:
                raise SystemExit(f"error: {name} Home position is unknown on PX4 MAVLink")
            hb_armed, _, _ = lnk.heartbeat_state()
            if hb_armed:
                raise SystemExit(f"error: {name} reports armed on PX4 MAVLink")

            drone_homes[name] = home
            links[name] = lnk

        if "drone1" not in drone_homes:
            raise SystemExit("error: drone1 is required to anchor the test fence")

        timestamp = time.strftime("%Y%m%d-%H%M%S", time.gmtime())
        state_dir = (
            Path(args.state_dir).expanduser().resolve()
            if args.state_dir
            else (Path.home() / ".local" / "state" / "droneos" / "drill" / timestamp)
        )
        results_dir = state_dir / "results"
        results_dir.mkdir(parents=True, exist_ok=True)
        os.chmod(state_dir, 0o700)

        # 2. Back up current fence (mode 600) and record original PX4 parameters
        _, gf_before = api.request("GET", "/api/v1/geofence")
        backup_path = state_dir / "fence-backup.json"
        if backup_path.exists():
            gf_backup_saved = json.loads(backup_path.read_text(encoding="utf-8"))
            backup_fence = gf_backup_saved.get("fence")
            _log(f"using existing geofence backup {backup_path} (had_fence={backup_fence is not None})")
        else:
            _write_private_json(backup_path, gf_before)
            backup_fence = gf_before.get("fence")
            _log(f"backed up current geofence to {backup_path} (had_fence={backup_fence is not None})")

        saved_params = {}
        for name in drone_names:
            saved_params[name] = {}
            for pname in TRACKED_PARAM_NAMES:
                val, ptype = links[name].read_param(pname)
                saved_params[name][pname] = (val, ptype)
        params_backup_path = state_dir / "params-backup.json"
        if params_backup_path.exists():
            prior_params = json.loads(params_backup_path.read_text(encoding="utf-8"))
            for name in drone_names:
                for pname, (_, ptype) in list(saved_params[name].items()):
                    if name in prior_params and pname in prior_params[name]:
                        saved_params[name][pname] = (prior_params[name][pname], ptype)
            _log(f"using existing PX4 parameter backup {params_backup_path}")
        else:
            _write_private_json(
                params_backup_path,
                {d: {k: v[0] for k, v in pmap.items()} for d, pmap in saved_params.items()},
            )
            _log(f"recorded {len(TRACKED_PARAM_NAMES)} baseline PX4 params on {len(drone_names)} drones")

        records = []
        discarded = []
        restore_report = {"fence_restored": False, "params_restored": False, "drones": {}}

        # 3. Execute drill with guaranteed fence/param restore and partial-summary persistence
        def _drill_body():
            for name in drone_names:
                api.request("POST", f"/api/v1/drones/{name}/control", {"force": True})

            d1_home = drone_homes["drone1"]
            corners_ne = [
                (TEST_FENCE_HALF_M, -TEST_FENCE_HALF_M),
                (TEST_FENCE_HALF_M, TEST_FENCE_HALF_M),
                (-TEST_FENCE_HALF_M, TEST_FENCE_HALF_M),
                (-TEST_FENCE_HALF_M, -TEST_FENCE_HALF_M),
            ]
            test_inc = [
                [round(lat, 7), round(lon, 7)]
                for n, e in corners_ne
                for lat, lon in [fsa.to_latlon(d1_home, n, e)]
            ]
            test_fence_body = {
                "inclusion": test_inc,
                "exclusions": [],
                "max_altitude_m": TEST_CEILING_M,
                "min_cruise_altitude_m": 0.0,
                "rally_points": [],
            }
            api.request("PUT", "/api/v1/geofence", test_fence_body)
            _wait_fence_synced(api, drone_names, expect_none=False, timeout=35.0)

            _, gf_current = api.request("GET", "/api/v1/geofence")
            expected_fence = derive_expected_px4_fence(gf_current)
            property_poly = expected_fence["property_inclusion"]
            property_ceiling_m = expected_fence["property_ceiling_m"]
            expected_px4_poly = expected_fence["inclusion"]
            expected_px4_ceiling_m = expected_fence["max_altitude_m"]
            _log(
                f"test geofence confirmed onboard all drones "
                f"(source={expected_fence['source']}, property_ceiling={property_ceiling_m:.1f} m, "
                f"expected_px4_ceiling={expected_px4_ceiling_m:.1f} m)"
            )

            drone_readbacks = {}
            for name in drone_names:
                poly_rb = links[name].download_fence_polygon()
                ceil_val, _ = links[name].read_param("GF_MAX_VER_DIST")
                drone_readbacks[name] = {
                    "polygon": poly_rb,
                    "gf_max_ver_dist_m": float(ceil_val),
                }
            write_and_check_fence_readback(
                results_dir=results_dir,
                expected_fence=expected_fence,
                drone_readbacks=drone_readbacks,
                home_origin=d1_home,
            )
            for name in drone_names:
                for pname, pval in BASE_DRILL_PARAMS:
                    links[name].set_param_verified(pname, pval)
            _log(
                f"PX4 fence read-back verified against {expected_fence['source']} on all {len(drone_names)} drones "
                f"(vertices={len(expected_px4_poly)}, GF_MAX_VER_DIST={expected_px4_ceiling_m:.1f} m) "
                "and baseline drill params set"
            )

            all_specs = _build_run_specs(
                selected_sets,
                args.runs_per_case,
                px4_ceiling_m=expected_px4_ceiling_m,
            )
            spec_by_id = {s["run_id"]: s for s in all_specs}
            runs_jsonl_path = results_dir / "runs.jsonl"
            discarded_jsonl_path = results_dir / "discarded.jsonl"

            if discarded_jsonl_path.exists():
                for line in discarded_jsonl_path.read_text(encoding="utf-8").splitlines():
                    if line.strip():
                        discarded.append(json.loads(line))

            done_ids = set()
            if runs_jsonl_path.exists():
                prior = [json.loads(l) for l in runs_jsonl_path.read_text(encoding="utf-8").splitlines() if l.strip()]
                refreshed = []
                for prev in prior:
                    rid = prev.get("run_id")
                    sp = spec_by_id.get(rid)
                    dr = prev.get("drone")
                    upath = prev.get("ulog_path")
                    if sp and dr in drone_names and upath and Path(upath).is_file():
                        re_out = _analyze_ulog_for_spec(
                            spec=sp,
                            drone=dr,
                            ulog_path=Path(upath),
                            px4_fence_poly=expected_px4_poly,
                            property_poly=property_poly,
                            px4_ceiling_m=expected_px4_ceiling_m,
                            property_ceiling_m=property_ceiling_m,
                        )
                        if not re_out["discarded"]:
                            refreshed.append(re_out["record"])
                            done_ids.add(rid)
                records.extend(refreshed)
                with runs_jsonl_path.open("w", encoding="utf-8") as fp:
                    for rec in refreshed:
                        fp.write(json.dumps(rec) + "\n")
                if done_ids:
                    _log(f"resumed {len(done_ids)} completed runs from {runs_jsonl_path}")

            run_specs = [s for s in all_specs if s["run_id"] not in done_ids]
            jsonl_lock = threading.Lock()
            start_gate_lock = threading.Lock()
            last_start_holder = [0.0]

            def run_with_retries(spec, drone):
                for attempt in range(1, MAX_ATTEMPTS_PER_RUN + 1):
                    out = _execute_single_run(
                        spec=spec,
                        drone=drone,
                        api=api,
                        link=links[drone],
                        drone_home=drone_homes[drone],
                        px4_fence_poly=expected_px4_poly,
                        property_poly=property_poly,
                        px4_ceiling_m=expected_px4_ceiling_m,
                        property_ceiling_m=property_ceiling_m,
                        px4_dir=px4_dir,
                        start_gate_lock=start_gate_lock,
                        last_start_holder=last_start_holder,
                    )
                    if not out["discarded"]:
                        rec = out["record"]
                        with jsonl_lock:
                            records.append(rec)
                            with runs_jsonl_path.open("a", encoding="utf-8") as fp:
                                fp.write(json.dumps(rec) + "\n")
                        _log(
                            f"{rec['run_id']} ({drone}) DONE: lat_mode={rec['latency_mode_s']:.3f}s "
                            + (
                                f"v_peak={rec['v_peak']:.2f}m/s d_max={rec['d_max_m']:.2f}m res={rec['residual_m']:+.2f}m"
                                if rec["kind"] == "horizontal"
                                else f"w_peak={rec['w_peak']:.2f}m/s z_over={rec['z_over_m']:.2f}m res_v={rec['residual_v_m']:+.2f}m"
                            )
                            + f" contain={'PASS' if rec['containment_pass'] else 'FAIL'}"
                        )
                        return
                    disc = {k: v for k, v in out.items() if k != "discarded"}
                    disc["attempt"] = attempt
                    with jsonl_lock:
                        discarded.append(disc)
                        with discarded_jsonl_path.open("a", encoding="utf-8") as fp:
                            fp.write(json.dumps(disc) + "\n")
                    _log(f"{spec['run_id']} ({drone}) DISCARDED (attempt {attempt}): {disc['reason']}")
                raise DrillError(f"{spec['run_id']} ({drone}) exceeded {MAX_ATTEMPTS_PER_RUN} attempts due to failsafes")

            if args.sequential or len(drone_names) < 3:
                for idx, spec in enumerate(run_specs):
                    drone = drone_names[idx % len(drone_names)]
                    run_with_retries(spec, drone)
            else:
                # Sort drones south-to-north by Home offset from drone1 so flight corridors never cross:
                # northernmost flies N (H8_N, H12_N, VH), southernmost flies S & E, middle flies W & Z.
                by_north = sorted(
                    drone_names,
                    key=lambda n: fsa.to_ne(d1_home, drone_homes[n][0], drone_homes[n][1])[0],
                )
                d_south, d_mid, d_north = by_north[0], by_north[1], by_north[-1]
                queues_by_drone = {d_south: queue.Queue(), d_mid: queue.Queue(), d_north: queue.Queue()}
                for spec in run_specs:
                    if spec["axis"] == "N":
                        queues_by_drone[d_north].put(spec)
                    elif spec["axis"] in ("S", "E"):
                        queues_by_drone[d_south].put(spec)
                    else:
                        queues_by_drone[d_mid].put(spec)

                worker_errors = []
                stop_workers = threading.Event()

                def worker(drone, q):
                    while not stop_workers.is_set():
                        try:
                            spec = q.get_nowait()
                        except queue.Empty:
                            return
                        try:
                            run_with_retries(spec, drone)
                        except BaseException as exc:
                            worker_errors.append((drone, spec["run_id"], exc))
                            stop_workers.set()
                            return

                threads = [
                    threading.Thread(target=worker, args=(d, queues_by_drone[d]), name=f"drill-{d}", daemon=True)
                    for d in (d_north, d_south, d_mid)
                ]
                for t in threads:
                    t.start()
                while any(t.is_alive() for t in threads):
                    for t in threads:
                        t.join(timeout=0.5)
                if worker_errors:
                    d_err, r_err, exc = worker_errors[0]
                    raise DrillError(f"{r_err} on {d_err} failed: {exc}") from exc

        def _cleanup(rep):
            prev_sigint = signal.getsignal(signal.SIGINT)
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            try:
                _log("entering cleanup: ensuring all drones landed/disarmed, restoring fence and PX4 params")
                cleanup_errors = []

                # Wait for or command any airborne drone to land before restoring geofence
                for name in drone_names:
                    try:
                        _, v = api.request("GET", f"/api/v1/drones/{name}")
                        if v.get("armed"):
                            _log(f"cleanup: sending return_home to {name}")
                            api.request("POST", f"/api/v1/drones/{name}/return_home", {})
                    except Exception as exc:
                        _log(f"cleanup warning on {name}: {exc}")

                land_deadline = time.monotonic() + 120.0
                while time.monotonic() < land_deadline:
                    try:
                        _, dlist = api.request("GET", "/api/v1/drones")
                        if all(not d.get("armed") for d in (dlist or [])):
                            break
                    except Exception:
                        pass
                    time.sleep(1.5)

                # Restore backed-up geofence and read back (isolated so param restore always runs)
                try:
                    if backup_fence is None:
                        api.request("DELETE", "/api/v1/geofence")
                        gf_after = _wait_fence_synced(api, drone_names, expect_none=True, timeout=35.0)
                        rep["fence_restored"] = gf_after.get("fence") is None
                        rep["fence_had_backup"] = False
                    else:
                        restore_body = {
                            k: backup_fence[k]
                            for k in (
                                "inclusion",
                                "exclusions",
                                "max_altitude_m",
                                "min_cruise_altitude_m",
                                "rtl_return_alt_m",
                                "rally_points",
                            )
                            if k in backup_fence
                        }
                        api.request("PUT", "/api/v1/geofence", restore_body)
                        gf_after = _wait_fence_synced(
                            api, drone_names, expect_none=False, require_applies=False, timeout=35.0
                        )
                        rep["fence_restored"] = _fence_core_equal(gf_after.get("fence"), backup_fence)
                        rep["fence_had_backup"] = True
                except Exception as exc:
                    cleanup_errors.append(f"fence restore: {exc}")
                    _log(f"cleanup error restoring fence: {exc}")

                # Restore every tracked PX4 parameter and read back
                all_params_ok = True
                for name in drone_names:
                    d_rep = {}
                    for pname, (old_val, ptype) in saved_params[name].items():
                        try:
                            got = links[name].set_param_verified(pname, old_val, ptype=ptype)
                            d_rep[pname] = {"expected": old_val, "readback": got}
                        except Exception as exc:
                            all_params_ok = False
                            cleanup_errors.append(f"{name}.{pname}: {exc}")
                            d_rep[pname] = {"expected": old_val, "error": str(exc)}
                    try:
                        hb_armed, _, _ = links[name].heartbeat_state(timeout=2.5)
                        _, v_end = api.request("GET", f"/api/v1/drones/{name}")
                        disarmed_ok = (not hb_armed) and (not v_end.get("armed"))
                    except Exception as exc:
                        disarmed_ok = False
                        cleanup_errors.append(f"{name} disarm check: {exc}")
                    if not disarmed_ok:
                        all_params_ok = False
                    rep["drones"][name] = {"disarmed": disarmed_ok, "params": d_rep}
                    try:
                        api.request("DELETE", f"/api/v1/drones/{name}/control")
                    except Exception:
                        pass

                rep["params_restored"] = all_params_ok
                if cleanup_errors:
                    rep["errors"] = cleanup_errors
                (results_dir / "restore.json").write_text(
                    json.dumps(rep, indent=2) + "\n", encoding="utf-8"
                )
                _log(
                    f"restore complete: fence_restored={rep['fence_restored']}, "
                    f"params_restored={rep['params_restored']}"
                )
                if not rep["fence_restored"] or not rep["params_restored"]:
                    raise DrillError(f"restore verification failed: {cleanup_errors or rep}")
                return rep
            finally:
                signal.signal(signal.SIGINT, prev_sigint)

        written = run_with_cleanup_and_summary(
            results_dir=results_dir,
            records=records,
            discarded=discarded,
            selected_sets=selected_sets,
            runs_per_case=args.runs_per_case,
            body_fn=_drill_body,
            cleanup_fn=_cleanup,
            restore_report=restore_report,
        )

        if written is not None:
            _, report_text = written
            print("\n" + report_text)
            print(f"\nResults directory: {results_dir}")
    finally:
        for lnk in links.values():
            lnk.close()


if __name__ == "__main__":
    main()
