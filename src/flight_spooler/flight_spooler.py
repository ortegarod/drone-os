#!/usr/bin/env python3
"""Onboard companion flight telemetry spooler and PX4 ULog SHA-256 resolver.

Records continuous arm-to-disarm telemetry locally over ROS 2 DDS so zero flight
data is lost when the cloud rosbridge/WAN link drops mid-flight through landing.

Interfaces:
  Sub : /<drone>/drone_state          (drone_interfaces/msg/DroneState, BEST_EFFORT)
  Sub : /<drone>/traffic_conflict     (std_msgs/msg/String JSON from traffic_bridge, RELIABLE)
  Sub : /<drone>/traffic_avoidance    (std_msgs/msg/String JSON from drone_core, RELIABLE)
  Sub : /<drone>/mode_completed       (drone_interfaces/msg/ModeCompleted, RELIABLE)
        -> kept as "events" in the flight's .meta.json (fleet API command-log shape), so a flight
           flown without the ground link still reports its DAA and mode events after backfill.
  Pub : /<drone>/onboard_flights      (std_msgs/msg/String JSON, RELIABLE + TRANSIENT_LOCAL)
  Srv : /<drone>/get_onboard_flight   (drone_interfaces/srv/GetOnboardFlight, chunked JSONL)

PX4 v1.15.4 & ROS 2 Humble references:
  - ULog file header (16 B): 7 B magic "ULog\\x01\\x12\\x35" + 1 B version (0x01) + uint64_t start_us
    (docs/en/dev_log/ulog_file_format.md:45-56).
  - PX4 logger lifecycle: in arming-based modes (while_armed / boot_until_disarm), disarm triggers
    initialize_load_output(PrintLoadReason::Postflight) with a 1 s delay (_next_load_print = now + 1_s)
    before stop_log_file(LogType::Full) flushes postflight perf counters and closes the .ulg file
    (src/modules/logger/logger.cpp:654-656, 731-735, 1128-1156, 1453-1466, 1611-1628).
    Timestamped logs live under <LOG_ROOT>/<YYYY-MM-DD>/<HH_MM_SS>.ulg (:1271, 1323).
  - MAVLink log download/hash fallback on companion hardware: LOG_REQUEST_LIST (start=0 forces fresh
    directory scan of kLogRoot, src/modules/mavlink/mavlink_log_handler.cpp:136-176, 462-516) ->
    LOG_ENTRY (id, num_logs, last_log_num, time_utc, size; :263-294) -> LOG_REQUEST_DATA / LOG_DATA
    (90 B payload chunks; :179-236, 297-321) -> LOG_REQUEST_END (:253-260).
  - ROS 2 QoS compatibility: /<drone>/drone_state is published BEST_EFFORT (drone_state.cpp:175-177),
    requiring a BEST_EFFORT subscription; /<drone>/onboard_flights uses RELIABLE + TRANSIENT_LOCAL
    durability plus periodic 5 s republication for late-joining and rosbridge subscribers
    (Concepts/Intermediate/About-Quality-of-Service-Settings.rst:97-100, 199-241).
"""

import argparse
import hashlib
import itertools
import json
import math
import os
import re
import struct
import threading
import time
from pathlib import Path

ULOG_MAGIC_V1 = b"ULog\x01\x12\x35\x01"
DEFAULT_MAX_FLIGHTS = 50
DEFAULT_MAX_DISK_BYTES = 512 * 1024 * 1024  # 512 MiB per drone for .jsonl + .meta.json
DEFAULT_RATE_HZ = 4.0
DEFAULT_CHUNK_LIMIT = 200
MAX_CHUNK_LIMIT = 500
DEFAULT_MAX_ULOG_BYTES = 2 * 1024 * 1024 * 1024  # 2 GiB safety cap for local .ulg hashing
INDEX_REPUBLISH_PERIOD_S = 5.0
MAX_ONBOARD_EVENTS = 500        # per flight; a DAA episode is a handful of events
EVENT_AFTER_DISARM_S = 5.0      # PX4 reports AUTO_LAND complete around touchdown, sometimes after disarm

_SAFE_FLIGHT_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")


def is_safe_flight_id(flight_id):
    return (
        isinstance(flight_id, str)
        and bool(_SAFE_FLIGHT_ID.fullmatch(flight_id))
        and ".." not in flight_id
    )


def _clean_float(val, default=None, ndigits=None):
    try:
        x = float(val)
        if math.isnan(x) or math.isinf(x):
            return default
        return round(x, ndigits) if ndigits is not None else x
    except (TypeError, ValueError):
        return default


def parse_ulog_header(data):
    """Validate 16-byte ULog v1 header and return logging start timestamp (us) or None."""
    if not isinstance(data, (bytes, bytearray)) or len(data) < 16:
        return None
    if bytes(data[:8]) != ULOG_MAGIC_V1:
        return None
    return struct.unpack("<Q", data[8:16])[0]


def sha256_ulog_file(path, max_bytes=DEFAULT_MAX_ULOG_BYTES):
    """Validate ULog v1 magic and stream SHA-256 in 1 MiB chunks. Returns (hex_sha256, size_bytes)."""
    p = Path(path)
    st = p.stat()
    if st.st_size < 16:
        raise ValueError(f"ULog too small ({st.st_size} B): {p}")
    if max_bytes and st.st_size > max_bytes:
        raise ValueError(f"ULog exceeds max_bytes ({st.st_size} > {max_bytes}): {p}")
    h = hashlib.sha256()
    total = 0
    with p.open("rb") as fp:
        first = fp.read(1024 * 1024)
        if parse_ulog_header(first) is None:
            raise ValueError(f"Invalid ULog v1 header magic in {p}")
        h.update(first)
        total += len(first)
        while True:
            buf = fp.read(1024 * 1024)
            if not buf:
                break
            h.update(buf)
            total += len(buf)
    return h.hexdigest(), total


def snapshot_ulog_dir(ulog_dir):
    """Return {Path: (st_mtime_ns, st_size)} for all existing .ulg files under ulog_dir."""
    snap = {}
    if not ulog_dir:
        return snap
    root = Path(ulog_dir)
    if not root.is_dir():
        return snap
    try:
        for p in root.rglob("*.ulg"):
            try:
                st = p.stat()
                snap[p.resolve()] = (st.st_mtime_ns, st.st_size)
            except OSError:
                continue
    except OSError:
        pass
    return snap


def resolve_sitl_ulog(
    ulog_dir,
    pre_arm_snapshot,
    arm_wall_t,
    disarm_wall_t,
    postflight_wait_s=1.4,
    settle_poll_s=0.35,
    max_wait_s=5.0,
    max_bytes=DEFAULT_MAX_ULOG_BYTES,
):
    """Locate, wait for postflight flush/close, and hash the completed flight's PX4 .ulg file.

    PX4 logger delays stop_log_file(LogType::Full) by 1 s after disarm to record Postflight CPU load
    (logger.cpp:1150-1153, 1624, 731-735). Waiting postflight_wait_s and verifying (size, mtime_ns)
    stability ensures SHA-256 is computed over the finalized .ulg file.
    """
    if not ulog_dir:
        return None, None, None
    root = Path(ulog_dir)
    if postflight_wait_s > 0:
        time.sleep(postflight_wait_s)
    if not root.is_dir():
        return None, None, None

    pre = pre_arm_snapshot or {}
    deadline = time.monotonic() + max(0.5, float(max_wait_s))
    candidate = None

    while time.monotonic() <= deadline:
        new_files = []
        grown_files = []
        for p in root.rglob("*.ulg"):
            try:
                rp = p.resolve()
                st = rp.stat()
            except OSError:
                continue
            if st.st_size < 16:
                continue
            prev = pre.get(rp)
            if prev is None:
                if st.st_mtime >= arm_wall_t - 10.0:
                    new_files.append((st.st_mtime_ns, rp))
            else:
                prev_mtime_ns, prev_size = prev
                if (st.st_size > prev_size or st.st_mtime_ns > prev_mtime_ns) and st.st_mtime >= arm_wall_t - 2.0:
                    grown_files.append((st.st_mtime_ns, rp))

        if new_files:
            new_files.sort(key=lambda x: x[0], reverse=True)
            candidate = new_files[0][1]
            break
        if grown_files:
            grown_files.sort(key=lambda x: x[0], reverse=True)
            candidate = grown_files[0][1]
            break
        time.sleep(min(0.25, max(0.05, settle_poll_s)))

    if candidate is None:
        return None, None, None

    # Wait until file size & mtime_ns stop changing so _writer.stop_log_file() is complete.
    try:
        prev_sig = (candidate.stat().st_size, candidate.stat().st_mtime_ns)
    except OSError:
        return None, None, None

    while time.monotonic() <= deadline:
        if settle_poll_s > 0:
            time.sleep(settle_poll_s)
        try:
            st = candidate.stat()
            cur_sig = (st.st_size, st.st_mtime_ns)
        except OSError:
            return None, None, None
        if cur_sig == prev_sig and cur_sig[0] >= 16:
            break
        prev_sig = cur_sig

    try:
        rel_name = candidate.relative_to(root.resolve()).as_posix()
    except ValueError:
        rel_name = candidate.name

    digest, size = sha256_ulog_file(candidate, max_bytes=max_bytes)
    return rel_name, digest, size


def resolve_mavlink_ulog(
    mavlink_url,
    sysid=1,
    arm_wall_t=0.0,
    disarm_wall_t=0.0,
    postflight_wait_s=1.4,
    timeout_s=45.0,
    max_bytes=256 * 1024 * 1024,
    conn_factory=None,
):
    """Fetch and stream-hash the latest PX4 .ulg over MAVLink LOG_REQUEST_LIST / LOG_REQUEST_DATA."""
    if not mavlink_url:
        return None, None, None
    if postflight_wait_s > 0:
        time.sleep(postflight_wait_s)

    if conn_factory is None:
        from pymavlink import mavutil

        conn = mavutil.mavlink_connection(mavlink_url, source_system=246, source_component=191)
    else:
        conn = conn_factory(mavlink_url)

    deadline = time.monotonic() + max(2.0, float(timeout_s))
    try:
        # start=0 forces PX4 MavlinkLogHandler::_log_request_list to rescan kLogRoot (mavlink_log_handler.cpp:143-159).
        conn.mav.log_request_list_send(sysid, 1, 0, 0xFFFF)
        entries = {}
        expected_last = None
        list_deadline = min(deadline, time.monotonic() + 6.0)
        while time.monotonic() < list_deadline:
            msg = conn.recv_match(
                type=["LOG_ENTRY"],
                blocking=True,
                timeout=max(0.05, min(1.0, list_deadline - time.monotonic())),
            )
            if msg is None:
                if entries:
                    break
                conn.mav.log_request_list_send(sysid, 1, 0, 0xFFFF)
                continue
            if hasattr(msg, "get_srcSystem") and msg.get_srcSystem() != sysid:
                continue
            if int(msg.num_logs) == 0:
                return None, None, None
            entries[int(msg.id)] = (int(msg.id), int(msg.time_utc), int(msg.size))
            expected_last = int(msg.last_log_num)
            if expected_last is not None and expected_last in entries and len(entries) >= expected_last + 1:
                break

        if not entries:
            return None, None, None

        # Prefer entries with valid UTC mtime >= arm_wall_t - 60, else highest log id.
        valid_Save = [
            e for e in entries.values() if e[2] >= 16 and (e[1] <= 86400 or e[1] >= max(0.0, arm_wall_t - 60.0))
        ]
        pool = valid_Save or [e for e in entries.values() if e[2] >= 16]
        if not pool:
            return None, None, None
        pool.sort(key=lambda e: (e[1] if e[1] > 86400 else 0, e[0]), reverse=True)
        log_id, time_utc, total_size = pool[0]

        if max_bytes and total_size > max_bytes:
            raise ValueError(f"MAVLink log {log_id} size {total_size} exceeds cap {max_bytes}")

        hasher = hashlib.sha256()
        offset = 0
        header_buf = bytearray()
        window = 64 * 1024

        while offset < total_size and time.monotonic() < deadline:
            req_cnt = min(window, total_size - offset)
            conn.mav.log_request_data_send(sysid, 1, log_id, offset, req_cnt)
            win_end = offset + req_cnt
            stall_retries = 0
            while offset < win_end and time.monotonic() < deadline:
                pkt = conn.recv_match(
                    type=["LOG_DATA"],
                    blocking=True,
                    timeout=max(0.05, min(1.0, deadline - time.monotonic())),
                )
                if pkt is None:
                    stall_retries += 1
                    if stall_retries > 4:
                        raise TimeoutError(f"Timeout receiving LOG_DATA for id={log_id} at ofs={offset}")
                    conn.mav.log_request_data_send(sysid, 1, log_id, offset, win_end - offset)
                    continue
                if hasattr(pkt, "get_srcSystem") and pkt.get_srcSystem() != sysid:
                    continue
                if int(pkt.id) != log_id:
                    continue
                pkt_ofs = int(pkt.ofs)
                pkt_cnt = int(pkt.count)
                if pkt_cnt <= 0:
                    break
                raw = bytes(pkt.data[:pkt_cnt])
                if pkt_ofs == offset:
                    if len(header_buf) < 16:
                        need = 16 - len(header_buf)
                        header_buf.extend(raw[:need])
                        if len(header_buf) >= 16 and parse_ulog_header(header_buf) is None:
                            raise ValueError(f"Invalid ULog v1 magic in MAVLink log id={log_id}")
                    hasher.update(raw)
                    offset += pkt_cnt
                    stall_retries = 0
                elif pkt_ofs > offset:
                    # Dropped frame: re-request from exact missing offset.
                    conn.mav.log_request_data_send(sysid, 1, log_id, offset, win_end - offset)

        if offset != total_size:
            raise TimeoutError(f"Incomplete MAVLink log {log_id}: got {offset}/{total_size} B")

        if time_utc > 86400:
            ts_label = time.strftime("%Y-%m-%d/%H_%M_%S", time.gmtime(time_utc))
            fname = f"{ts_label}.ulg"
        else:
            fname = f"log_{log_id:03d}.ulg"
        return fname, hasher.hexdigest(), total_size
    finally:
        try:
            conn.mav.log_request_end_send(sysid, 1)
        except Exception:
            pass
        try:
            conn.close()
        except Exception:
            pass


def drone_state_to_sample(msg, home_z=0.0, fallback_now=None):
    """Convert a drone_interfaces/msg/DroneState ROS message (or dict) into a JSON-safe sample dict."""
    if isinstance(msg, dict):
        hdr = msg.get("header") or {}
        st = hdr.get("stamp") or {}
        sec = int(st.get("sec") or 0)
        nsec = int(st.get("nanosec") or 0)
        stamp_t = (sec + nsec * 1e-9) if sec > 0 else float(msg.get("t") or fallback_now or time.time())
        lz = _clean_float(msg.get("local_z"), 0.0)
        hdg = _clean_float(msg.get("compass_heading"))
        out = dict(msg)
        out["t"] = round(float(stamp_t), 3)
        out["agl"] = round(float(home_z - lz), 2)
        if "heading_deg" not in out:
            out["heading_deg"] = round(hdg, 2) if hdg is not None else None
        # Sanitize any NaN/Inf floats
        for k, v in list(out.items()):
            if isinstance(v, float) and (math.isnan(v) or math.isinf(v)):
                out[k] = None
        return out

    sec = int(msg.header.stamp.sec)
    nsec = int(msg.header.stamp.nanosec)
    stamp_t = (sec + nsec * 1e-9) if sec > 0 else float(fallback_now if fallback_now is not None else time.time())
    local_z = _clean_float(msg.local_z, 0.0)
    compass_hdg = _clean_float(msg.compass_heading)

    return {
        "t": round(float(stamp_t), 3),
        "agl": round(float(home_z - local_z), 2),
        "header": {
            "stamp": {"sec": sec, "nanosec": nsec},
            "frame_id": str(msg.header.frame_id),
        },
        "drone_name": str(msg.drone_name),
        "local_x": _clean_float(msg.local_x, 0.0),
        "local_y": _clean_float(msg.local_y, 0.0),
        "local_z": local_z,
        "local_yaw": _clean_float(msg.local_yaw, 0.0),
        "compass_heading": compass_hdg,
        "heading_deg": round(compass_hdg, 2) if compass_hdg is not None else None,
        "position_valid": bool(msg.position_valid),
        "velocity_x": _clean_float(msg.velocity_x, 0.0),
        "velocity_y": _clean_float(msg.velocity_y, 0.0),
        "velocity_z": _clean_float(msg.velocity_z, 0.0),
        "velocity_valid": bool(msg.velocity_valid),
        "nav_state": str(msg.nav_state),
        "arming_state": str(msg.arming_state),
        "landing_state": str(msg.landing_state),
        "latitude": _clean_float(msg.latitude, 0.0),
        "longitude": _clean_float(msg.longitude, 0.0),
        "altitude": _clean_float(msg.altitude, 0.0),
        "global_position_valid": bool(msg.global_position_valid),
        "battery_voltage": _clean_float(msg.battery_voltage, 0.0),
        "battery_current": _clean_float(msg.battery_current, 0.0),
        "battery_remaining": _clean_float(msg.battery_remaining, 0.0),
        "battery_time_remaining": _clean_float(msg.battery_time_remaining, 0.0),
        "battery_temperature": _clean_float(msg.battery_temperature, 0.0),
        "battery_warning": str(msg.battery_warning),
        "battery_valid": bool(msg.battery_valid),
        "gps_fix_type": str(msg.gps_fix_type),
        "gps_satellites_used": int(msg.gps_satellites_used),
        "gps_hdop": _clean_float(msg.gps_hdop, 0.0),
        "gps_vdop": _clean_float(msg.gps_vdop, 0.0),
        "gps_accuracy_horizontal": _clean_float(msg.gps_accuracy_horizontal, 0.0),
        "gps_accuracy_vertical": _clean_float(msg.gps_accuracy_vertical, 0.0),
        "gps_jamming_detected": bool(msg.gps_jamming_detected),
        "gps_spoofing_detected": bool(msg.gps_spoofing_detected),
        "system_health_score": _clean_float(msg.system_health_score, 0.0),
        "active_warnings": [str(x) for x in msg.active_warnings],
        "critical_failures": [str(x) for x in msg.critical_failures],
        "can_arm": bool(msg.can_arm),
        "manual_control_lost": bool(msg.manual_control_lost),
        "gcs_connection_lost": bool(msg.gcs_connection_lost),
        "geofence_breached": bool(msg.geofence_breached),
        "rc_signal_strength": _clean_float(msg.rc_signal_strength, 0.0),
        "rc_signal_valid": bool(msg.rc_signal_valid),
        "telemetry_link_quality": _clean_float(msg.telemetry_link_quality, 0.0),
        "packet_loss_rate": _clean_float(msg.packet_loss_rate, 0.0),
        "wind_speed": _clean_float(msg.wind_speed, 0.0),
        "wind_direction": _clean_float(msg.wind_direction, 0.0),
        "altitude_rate": _clean_float(msg.altitude_rate, 0.0),
        "geofence_status": str(msg.geofence_status),
        "flight_time_elapsed": int(msg.flight_time_elapsed),
        "flight_time_limit": int(msg.flight_time_limit),
        "failsafe": bool(msg.failsafe),
        "failsafe_reasons": [str(x) for x in msg.failsafe_reasons],
        "nav_state_user_intention": str(msg.nav_state_user_intention),
        "battery_low_remaining_time": bool(msg.battery_low_remaining_time),
        "home_position_valid": bool(msg.home_position_valid),
        "target_valid": bool(msg.target_valid),
        "target_lat": _clean_float(msg.target_lat, 0.0),
        "target_lon": _clean_float(msg.target_lon, 0.0),
        "target_alt": _clean_float(msg.target_alt, 0.0),
        "target_type": str(msg.target_type),
        "target_loiter_radius": _clean_float(msg.target_loiter_radius, 0.0),
        "next_valid": bool(msg.next_valid),
        "next_lat": _clean_float(msg.next_lat, 0.0),
        "next_lon": _clean_float(msg.next_lon, 0.0),
        "roll_deg": _clean_float(msg.roll_deg),
        "pitch_deg": _clean_float(msg.pitch_deg),
        "position_trusted": bool(msg.position_trusted),
        "estimator_warnings": [str(x) for x in msg.estimator_warnings],
    }


class FlightSpoolerEngine:
    """State machine & persistent disk ring-buffer for a single drone's onboard flights."""

    def __init__(
        self,
        drone,
        directory=None,
        rate_hz=DEFAULT_RATE_HZ,
        max_flights=DEFAULT_MAX_FLIGHTS,
        max_disk_bytes=DEFAULT_MAX_DISK_BYTES,
        ulog_dir=None,
        mavlink_url=None,
        sysid=1,
        ulog_resolver=None,
        on_index_changed=None,
        logger=None,
    ):
        self.drone = str(drone)
        default_dir = os.environ.get("DRONEOS_ONBOARD_FLIGHTS_DIR", "~/.local/state/droneos/onboard_flights")
        self.dir = Path(directory or default_dir).expanduser().resolve()
        self.dir.mkdir(parents=True, exist_ok=True)

        self.rate_hz = max(0.5, float(rate_hz))
        self.sample_period_s = 1.0 / self.rate_hz
        self.max_flights = max(1, int(max_flights))
        self.max_disk_bytes = max(1024 * 1024, int(max_disk_bytes)) if max_disk_bytes else 0
        self.ulog_dir = Path(ulog_dir).expanduser() if ulog_dir else None
        self.mavlink_url = mavlink_url or None
        self.sysid = int(sysid)
        self._ulog_resolver = ulog_resolver
        self._on_index_changed = on_index_changed
        self._log = logger

        self._lock = threading.Lock()
        self._disarmed_z = None
        self._active = None  # dict while ARMED
        self._flights = {}   # flight_id -> metadata dict (for self.drone only)
        self._ulog_threads = []

        self._load_existing()
        self._prune_locked()

    def _info(self, text):
        if self._log is not None:
            self._log.info(text)

    def _warn(self, text):
        if self._log is not None:
            self._log.warning(text) if hasattr(self._log, "warning") else self._log.warn(text)

    def _belongs_to_drone(self, flight_id, meta=None):
        if isinstance(meta, dict) and meta.get("drone"):
            return meta.get("drone") == self.drone
        return flight_id.endswith(f"_{self.drone}") or re.search(rf"_{re.escape(self.drone)}-\d+$", flight_id) is not None

    def _meta_path(self, flight_id):
        return self.dir / f"{flight_id}.meta.json"

    def _jsonl_path(self, flight_id):
        return self.dir / f"{flight_id}.jsonl"

    def _write_meta_atomic(self, flight_id, meta):
        mp = self._meta_path(flight_id)
        tmp = self.dir / f".{flight_id}.meta.json.tmp"
        data = json.dumps(meta, separators=(",", ":"), allow_nan=False)
        with tmp.open("w", encoding="utf-8") as fp:
            fp.write(data)
            fp.flush()
            os.fsync(fp.fileno())
        os.replace(tmp, mp)

    def _load_existing(self):
        for jp in sorted(self.dir.glob("*.jsonl")):
            fid = jp.name[:-6]
            if not is_safe_flight_id(fid):
                continue
            mp = self._meta_path(fid)
            meta = None
            if mp.exists():
                try:
                    meta = json.loads(mp.read_text(encoding="utf-8"))
                except Exception:
                    meta = None
            if not self._belongs_to_drone(fid, meta):
                continue

            # Reconstruct or verify from .jsonl if meta is missing or flight crashed mid-air
            if not isinstance(meta, dict) or not meta.get("complete"):
                start_t = None
                end_t = None
                home_z = meta.get("home_z", 0.0) if isinstance(meta, dict) else 0.0
                count = 0
                last_armed = False
                try:
                    with jp.open("r", encoding="utf-8") as fp:
                        for line in fp:
                            s = line.strip()
                            if not s:
                                continue
                            row = json.loads(s)
                            t = _clean_float(row.get("t"))
                            if t is None:
                                st = ((row.get("header") or {}).get("stamp")) or {}
                                if st.get("sec"):
                                    t = round(float(st["sec"]) + float(st.get("nanosec") or 0) * 1e-9, 3)
                            if start_t is None and t is not None:
                                start_t = t
                            if t is not None:
                                end_t = t
                            last_armed = row.get("arming_state") == "ARMED"
                            count += 1
                except Exception:
                    continue
                if count == 0 or start_t is None:
                    continue
                meta = {
                    "id": fid,
                    "drone": self.drone,
                    "start_time": start_t,
                    "end_time": end_t,
                    "home_z": home_z,
                    "samples_count": count,
                    "complete": not last_armed or bool((meta or {}).get("complete")),
                    "interrupted": bool(last_armed),
                    "px4_ulog_file": (meta or {}).get("px4_ulog_file"),
                    "px4_ulog_sha256": (meta or {}).get("px4_ulog_sha256"),
                    "px4_ulog_size": (meta or {}).get("px4_ulog_size"),
                }
                try:
                    self._write_meta_atomic(fid, meta)
                except OSError:
                    pass
            self._flights[fid] = meta

    def _allocate_flight_id(self, start_t):
        ts_str = time.strftime("%Y%m%d-%H%M%S", time.gmtime(start_t))
        base = f"{ts_str}_{self.drone}"
        if base not in self._flights and not self._jsonl_path(base).exists():
            return base
        idx = 2
        while True:
            cand = f"{ts_str}-{idx}_{self.drone}"
            if cand not in self._flights and not self._jsonl_path(cand).exists():
                return cand
            idx += 1

    def _prune_locked(self):
        active_id = self._active["id"] if self._active else None
        ordered = sorted(
            self._flights.values(),
            key=lambda m: (float(m.get("start_time") or 0.0), m.get("id") or ""),
            reverse=True,
        )

        keep_ids = set()
        total_bytes = 0
        for m in ordered:
            fid = m["id"]
            if fid == active_id:
                keep_ids.add(fid)
                continue
            jp = self._jsonl_path(fid)
            mp = self._meta_path(fid)
            fbytes = 0
            for p in (jp, mp):
                try:
                    if p.exists():
                        fbytes += p.stat().st_size
                except OSError:
                    pass
            within_count = len(keep_ids) < self.max_flights
            within_bytes = (not self.max_disk_bytes) or (total_bytes + fbytes <= self.max_disk_bytes) or (len(keep_ids) == 0)
            if within_count and within_bytes:
                keep_ids.add(fid)
                total_bytes += fbytes

        for fid in list(self._flights.keys()):
            if fid not in keep_ids:
                self._flights.pop(fid, None)
                for p in (self._jsonl_path(fid), self._meta_path(fid)):
                    try:
                        p.unlink(missing_ok=True)
                    except OSError:
                        pass
                self._info(f"{self.drone}: pruned old onboard flight {fid}")

    def _notify_index_changed(self):
        cb = self._on_index_changed
        if cb is not None:
            try:
                cb()
            except Exception:
                pass

    def index_payload(self):
        with self._lock:
            ordered = sorted(
                self._flights.values(),
                key=lambda m: (float(m.get("start_time") or 0.0), m.get("id") or ""),
                reverse=True,
            )[: self.max_flights]
            flights_out = []
            for m in ordered:
                flights_out.append({
                    "id": m["id"],
                    "start_time": m.get("start_time"),
                    "end_time": m.get("end_time"),
                    "home_z": m.get("home_z"),
                    "samples_count": int(m.get("samples_count") or 0),
                    "complete": bool(m.get("complete")),
                    "px4_ulog_file": m.get("px4_ulog_file"),
                    "px4_ulog_sha256": m.get("px4_ulog_sha256"),
                    "px4_ulog_size": m.get("px4_ulog_size"),
                    "events_count": len(m.get("events") or ()),
                })
        return {"drone": self.drone, "flights": flights_out}

    def process_drone_state(self, msg, now_mono=None, now_wall=None):
        """Ingest one DroneState message/dict; spool at rate_hz + transitions from ARMED through DISARMED."""
        mono = float(now_mono if now_mono is not None else time.monotonic())
        wall = float(now_wall if now_wall is not None else time.time())

        arming_state = msg.get("arming_state") if isinstance(msg, dict) else str(msg.arming_state)
        raw_z = _clean_float(msg.get("local_z") if isinstance(msg, dict) else msg.local_z)
        armed = arming_state == "ARMED"

        notify = False
        finalize_args = None

        with self._lock:
            if not armed and self._active is None:
                if raw_z is not None:
                    self._disarmed_z = raw_z
                return False

            if armed and self._active is None:
                home_z = self._disarmed_z if self._disarmed_z is not None else (raw_z if raw_z is not None else 0.0)
                sample = drone_state_to_sample(msg, home_z=home_z, fallback_now=wall)
                start_t = sample["t"]
                fid = self._allocate_flight_id(start_t)
                pre_snap = snapshot_ulog_dir(self.ulog_dir) if self.ulog_dir else {}
                jp = self._jsonl_path(fid)
                fp = jp.open("a", encoding="utf-8", buffering=1)
                fp.write(json.dumps(sample, separators=(",", ":"), allow_nan=False) + "\n")
                fp.flush()

                meta = {
                    "id": fid,
                    "drone": self.drone,
                    "start_time": start_t,
                    "end_time": None,
                    "home_z": round(float(home_z), 4),
                    "samples_count": 1,
                    "complete": False,
                    "px4_ulog_file": None,
                    "px4_ulog_sha256": None,
                    "px4_ulog_size": None,
                }
                self._active = {
                    "id": fid,
                    "fp": fp,
                    "meta": meta,
                    "home_z": float(home_z),
                    "arm_wall_t": wall,
                    "pre_ulog_snap": pre_snap,
                    "next_mono": mono + self.sample_period_s,
                    "last_t": start_t,
                    "last_nav": sample.get("nav_state"),
                    "last_fs": bool(sample.get("failsafe")),
                    "last_fs_reasons": tuple(sample.get("failsafe_reasons") or ()),
                }
                self._flights[fid] = dict(meta)
                self._write_meta_atomic(fid, meta)
                self._prune_locked()
                self._info(f"{self.drone}: started onboard flight {fid} (home_z={home_z:.3f})")
                notify = True

            elif armed and self._active is not None:
                act = self._active
                nav = msg.get("nav_state") if isinstance(msg, dict) else str(msg.nav_state)
                fs = bool(msg.get("failsafe") if isinstance(msg, dict) else msg.failsafe)
                fs_reasons = tuple(
                    str(x) for x in ((msg.get("failsafe_reasons") if isinstance(msg, dict) else msg.failsafe_reasons) or ())
                )
                state_changed = (
                    nav != act["last_nav"]
                    or fs != act["last_fs"]
                    or fs_reasons != act["last_fs_reasons"]
                )
                due = mono >= (act["next_mono"] - 0.005)
                if not state_changed and not due:
                    return False

                sample = drone_state_to_sample(msg, home_z=act["home_z"], fallback_now=wall)
                if sample["t"] < act["last_t"]:
                    sample["t"] = act["last_t"]
                act["fp"].write(json.dumps(sample, separators=(",", ":"), allow_nan=False) + "\n")
                act["fp"].flush()
                if due:
                    act["next_mono"] += self.sample_period_s
                    if act["next_mono"] <= mono - self.sample_period_s:
                        act["next_mono"] = mono + self.sample_period_s
                act["last_t"] = sample["t"]
                act["last_nav"] = nav
                act["last_fs"] = fs
                act["last_fs_reasons"] = fs_reasons
                act["meta"]["samples_count"] += 1
                self._flights[act["id"]]["samples_count"] = act["meta"]["samples_count"]

            elif not armed and self._active is not None:
                act = self._active
                self._active = None
                if raw_z is not None:
                    self._disarmed_z = raw_z
                sample = drone_state_to_sample(msg, home_z=act["home_z"], fallback_now=wall)
                if sample["t"] < act["last_t"]:
                    sample["t"] = act["last_t"]
                try:
                    act["fp"].write(json.dumps(sample, separators=(",", ":"), allow_nan=False) + "\n")
                    act["fp"].flush()
                    os.fsync(act["fp"].fileno())
                finally:
                    act["fp"].close()

                meta = act["meta"]
                meta["samples_count"] += 1
                meta["end_time"] = sample["t"]
                meta["complete"] = True
                fid = act["id"]
                self._flights[fid] = dict(meta)
                self._write_meta_atomic(fid, meta)
                self._prune_locked()
                self._info(
                    f"{self.drone}: completed onboard flight {fid} "
                    f"({meta['samples_count']} samples, {meta['end_time'] - meta['start_time']:.2f}s)"
                )
                notify = True
                finalize_args = (fid, act["pre_ulog_snap"], act["arm_wall_t"], wall)

        if notify:
            self._notify_index_changed()

        if finalize_args is not None:
            th = threading.Thread(target=self._finalize_ulog_worker, args=finalize_args, daemon=True)
            with self._lock:
                self._ulog_threads = [t for t in self._ulog_threads if t.is_alive()]
                self._ulog_threads.append(th)
            th.start()

        return True

    def process_event(self, command, args=None, message="", ok=True, now_wall=None):
        """Keep one onboard safety/mode event with the flight it happened in (fleet API command-log shape).

        Returns True if stored. Events outside a flight (beyond EVENT_AFTER_DISARM_S after disarm) are dropped.
        """
        wall = float(now_wall if now_wall is not None else time.time())
        ev = {
            "time": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(wall)),
            "t": round(wall, 3),
            "operator": "onboard",
            "drone": self.drone,
            "command": str(command),
            "args": dict(args or {}),
            "ok": bool(ok),
            "message": str(message or ""),
            "source": "onboard",
        }
        with self._lock:
            if self._active is not None:
                fid, meta = self._active["id"], self._active["meta"]
            else:
                done = [m for m in self._flights.values() if m.get("complete") and m.get("end_time") is not None]
                last = max(done, key=lambda m: float(m["end_time"]), default=None)
                if last is None or not (0.0 <= wall - float(last["end_time"]) <= EVENT_AFTER_DISARM_S):
                    return False
                fid, meta = last["id"], last
            evs = list(meta.get("events") or [])
            if len(evs) >= MAX_ONBOARD_EVENTS:
                return False
            evs.append(ev)
            meta["events"] = evs
            self._flights[fid]["events"] = list(evs)
            try:
                self._write_meta_atomic(fid, meta)
            except OSError as exc:
                self._warn(f"{self.drone}: failed writing event to {fid}: {exc}")
        self._notify_index_changed()
        return True

    def process_traffic_conflict(self, data, now_wall=None):
        """traffic_bridge /traffic_conflict JSON -> the fleet API's warning-tier traffic_alert event."""
        a = {k: data.get(k) for k in ("icao", "callsign", "range_m", "rel_alt_m", "ttc_s")}
        a["tier"] = "warning"
        who = a.get("callsign") or a.get("icao")
        rng = _clean_float(a.get("range_m"))
        return self.process_event("traffic_alert", a, ok=False, now_wall=now_wall,
                                  message=f"warning (onboard): aircraft {who}" + (f" {rng:.0f} m away" if rng is not None else ""))

    def process_traffic_avoidance(self, data, now_wall=None):
        """drone_core /traffic_avoidance JSON -> traffic_avoidance_triggered event."""
        a = {k: data.get(k) for k in ("icao", "callsign", "range_m", "rel_alt_m", "prev_mode", "action")}
        return self.process_event("traffic_avoidance_triggered", a, ok=True, now_wall=now_wall,
                                  message=f"drone left {a.get('prev_mode') or 'its mode'} for {a.get('action') or 'RTL'}: "
                                          f"aircraft {a.get('callsign') or a.get('icao')}")

    def process_mode_completed(self, mode, result, now_wall=None):
        ok = result == "SUCCESS"
        return self.process_event("mode_completed", {"mode": mode}, ok=ok, now_wall=now_wall,
                                  message=f"PX4: {mode} " + ("finished" if ok else f"failed ({result})"))

    def _finalize_ulog_worker(self, flight_id, pre_ulog_snap, arm_wall_t, disarm_wall_t):
        ulog_file, ulog_sha, ulog_size = None, None, None
        try:
            if self._ulog_resolver is not None:
                ulog_file, ulog_sha, ulog_size = self._ulog_resolver(
                    flight_id, pre_ulog_snap, arm_wall_t, disarm_wall_t
                )
            elif self.ulog_dir is not None:
                ulog_file, ulog_sha, ulog_size = resolve_sitl_ulog(
                    self.ulog_dir, pre_ulog_snap, arm_wall_t, disarm_wall_t
                )
            elif self.mavlink_url:
                ulog_file, ulog_sha, ulog_size = resolve_mavlink_ulog(
                    self.mavlink_url, sysid=self.sysid, arm_wall_t=arm_wall_t, disarm_wall_t=disarm_wall_t
                )
        except Exception as exc:
            self._warn(f"{self.drone}: ULog SHA-256 resolution failed for {flight_id}: {exc}")
            return

        if not ulog_sha:
            self._warn(f"{self.drone}: no PX4 .ulg resolved for {flight_id}")
            return

        updated = False
        with self._lock:
            meta = self._flights.get(flight_id)
            if meta is not None:
                meta["px4_ulog_file"] = ulog_file
                meta["px4_ulog_sha256"] = ulog_sha
                meta["px4_ulog_size"] = ulog_size
                try:
                    self._write_meta_atomic(flight_id, meta)
                except OSError as exc:
                    self._warn(f"{self.drone}: failed writing meta for {flight_id}: {exc}")
                updated = True

        if updated:
            self._info(f"{self.drone}: attached ULog {ulog_file} sha256={ulog_sha[:12]}... to {flight_id}")
            self._notify_index_changed()

    def wait_pending_ulog(self, timeout=10.0):
        """Wait for any in-flight ULog SHA-256 worker threads (useful in tests & clean shutdown)."""
        deadline = time.monotonic() + float(timeout)
        with self._lock:
            threads = list(self._ulog_threads)
        for th in threads:
            rem = max(0.0, deadline - time.monotonic())
            th.join(timeout=rem)

    def get_flight_chunk(self, flight_id, offset=0, limit=DEFAULT_CHUNK_LIMIT):
        """Return (success, message, metadata_json, samples_jsonl, has_more) for GetOnboardFlight."""
        if flight_id == "":
            return True, "ok", json.dumps(self.index_payload(), separators=(",", ":")), [], False

        if not is_safe_flight_id(flight_id):
            return False, f"invalid flight_id: {flight_id!r}", "{}", [], False

        with self._lock:
            meta = dict(self._flights[flight_id]) if flight_id in self._flights else None

        if meta is None:
            return False, f"flight not found: {flight_id}", "{}", [], False

        jp = self._jsonl_path(flight_id)
        if not jp.exists():
            return False, f"flight raw log missing: {flight_id}", "{}", [], False

        ofs = max(0, int(offset))
        eff_limit = DEFAULT_CHUNK_LIMIT if int(limit) <= 0 else min(int(limit), MAX_CHUNK_LIMIT)

        try:
            with jp.open("r", encoding="utf-8") as fp:
                sliced = [
                    ln.rstrip("\r\n")
                    for ln in itertools.islice(fp, ofs, ofs + eff_limit + 1)
                    if ln.strip()
                ]
        except OSError as exc:
            return False, f"read error: {exc}", "{}", [], False

        has_more = len(sliced) > eff_limit
        chunk = sliced[:eff_limit]
        meta_json = json.dumps(meta, separators=(",", ":"), allow_nan=False)
        return True, "ok", meta_json, chunk, has_more

    def close(self):
        with self._lock:
            if self._active is not None:
                act = self._active
                self._active = None
                try:
                    act["fp"].flush()
                    os.fsync(act["fp"].fileno())
                except OSError:
                    pass
                finally:
                    act["fp"].close()
                try:
                    self._write_meta_atomic(act["id"], act["meta"])
                except OSError:
                    pass


def run_ros_node(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from drone_interfaces.msg import DroneState, ModeCompleted
    from drone_interfaces.srv import GetOnboardFlight

    class FlightSpoolerNode(Node):
        def __init__(self, cli_args):
            super().__init__(f"flight_spooler_{cli_args.drone}")
            self.drone = cli_args.drone
            self._dirty = threading.Event()
            self._last_pub_mono = 0.0

            state_qos = QoSProfile(
                depth=10,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            index_qos = QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )

            self.index_pub = self.create_publisher(String, f"/{self.drone}/onboard_flights", index_qos)
            self.companion_probe = None
            self.companion_file = cli_args.companion_file or None
            if cli_args.companion_mavlink:
                from px4_companion_probe import Px4CompanionProbe

                # PX4 firmware version, live safety params, Remote ID + logger health -> drone_core capabilities.
                self.companion_pub = self.create_publisher(String, f"/{self.drone}/px4_companion_status", index_qos)
                self.companion_probe = Px4CompanionProbe(
                    cli_args.companion_mavlink,
                    cli_args.sysid,
                    os.path.expanduser(cli_args.dir),
                    self._on_companion_payload,
                    logger=self.get_logger(),
                )
            self.engine = FlightSpoolerEngine(
                drone=self.drone,
                directory=cli_args.dir,
                rate_hz=cli_args.rate,
                max_flights=cli_args.max_flights,
                ulog_dir=cli_args.ulog_dir,
                mavlink_url=cli_args.mavlink,
                sysid=cli_args.sysid,
                on_index_changed=self._dirty.set,
                logger=self.get_logger(),
            )

            self.state_sub = self.create_subscription(
                DroneState,
                f"/{self.drone}/drone_state",
                self._on_drone_state,
                state_qos,
            )
            event_qos = QoSProfile(
                depth=10,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.create_subscription(String, f"/{self.drone}/traffic_conflict",
                                     lambda m: self._on_json_event(m, self.engine.process_traffic_conflict), event_qos)
            self.create_subscription(String, f"/{self.drone}/traffic_avoidance",
                                     lambda m: self._on_json_event(m, self.engine.process_traffic_avoidance), event_qos)
            self._last_completed = (None, 0.0)
            self.create_subscription(ModeCompleted, f"/{self.drone}/mode_completed", self._on_mode_completed, event_qos)
            self.fetch_srv = self.create_service(
                GetOnboardFlight,
                f"/{self.drone}/get_onboard_flight",
                self._on_get_onboard_flight,
            )
            self._pub_timer = self.create_timer(0.25, self._tick_publish)
            self._dirty.set()
            self._tick_publish()
            if self.companion_probe is not None:
                self.companion_probe.start()
            self.get_logger().info(
                f"{self.drone}: spooling /{self.drone}/drone_state at {cli_args.rate:.1f} Hz -> {self.engine.dir} "
                f"(ulog_dir={cli_args.ulog_dir or '-'}, mavlink={cli_args.mavlink or '-'})"
            )

        def _on_companion_payload(self, payload):
            data = json.dumps(payload, separators=(",", ":"), allow_nan=False)
            self.companion_pub.publish(String(data=data))
            if self.companion_file:
                from px4_companion_probe import write_json_atomic

                try:
                    write_json_atomic(self.companion_file, payload)
                except OSError as exc:
                    self.get_logger().warning(f"companion file {self.companion_file}: {exc}")

        def _on_drone_state(self, msg):
            self.engine.process_drone_state(msg)

        def _on_json_event(self, msg, fn):
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            if isinstance(data, dict):
                fn(data)

        def _on_mode_completed(self, msg):
            # drone_core forwards one AUTO_LAND completion per landing, but keep repeats out like the fleet API does.
            key, now = (msg.mode, msg.result), time.monotonic()
            last, self._last_completed = self._last_completed, (key, now)
            if last[0] == key and now - last[1] < 5.0:
                return
            self.engine.process_mode_completed(msg.mode, msg.result)

        def _tick_publish(self):
            now = time.monotonic()
            if self._dirty.is_set() or (now - self._last_pub_mono) >= INDEX_REPUBLISH_PERIOD_S:
                self._dirty.clear()
                self._last_pub_mono = now
                payload = json.dumps(self.engine.index_payload(), separators=(",", ":"), allow_nan=False)
                self.index_pub.publish(String(data=payload))

        def _on_get_onboard_flight(self, request, response):
            ok, message, meta_json, chunk, has_more = self.engine.get_flight_chunk(
                request.flight_id, request.offset, request.limit
            )
            response.success = bool(ok)
            response.message = str(message)
            response.metadata_json = str(meta_json)
            response.samples_jsonl = list(chunk)
            response.has_more = bool(has_more)
            return response

    rclpy.init()
    node = FlightSpoolerNode(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.companion_probe is not None:
            node.companion_probe.stop()
        node.engine.close()
        node.engine.wait_pending_ulog(timeout=3.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="DroneOS onboard flight telemetry spooler")
    p.add_argument("--drone", default=os.environ.get("DRONE_NAME", "drone1"), help="Logical drone name (e.g. drone1)")
    p.add_argument(
        "--dir",
        default=os.environ.get("DRONEOS_ONBOARD_FLIGHTS_DIR", "~/.local/state/droneos/onboard_flights"),
        help="Persistent directory for onboard .jsonl and .meta.json files",
    )
    p.add_argument("--rate", type=float, default=DEFAULT_RATE_HZ, help="Target spool rate in Hz while armed (default 4.0)")
    p.add_argument("--max-flights", type=int, default=DEFAULT_MAX_FLIGHTS, help="Ring-buffer flight count cap (default 50)")
    p.add_argument("--ulog-dir", default=os.environ.get("DRONEOS_ULOG_DIR", ""), help="Local PX4 log root (SITL rootfs/<i>/log)")
    p.add_argument("--mavlink", default=os.environ.get("SPOOLER_MAVLINK_URL", ""), help="MAVLink endpoint for companion .ulg hash")
    p.add_argument("--sysid", type=int, default=int(os.environ.get("MAV_SYS_ID", "1")), help="PX4 MAV_SYS_ID (default 1)")
    p.add_argument(
        "--companion-mavlink",
        default=os.environ.get("SPOOLER_COMPANION_MAVLINK_URL", ""),
        help="mavlink_hub listen endpoint for the PX4 companion probe (e.g. udpout:127.0.0.1:14550); empty = off",
    )
    p.add_argument(
        "--companion-file",
        default=os.environ.get("DRONEOS_PX4_COMPANION_FILE", ""),
        help="Optional px4_companion_<drone>.json path also read by drone_core (DRONEOS_PX4_PARAMS_DIR)",
    )
    # Strip ROS 2 CLI remap args (--ros-args ...) when invoked via ros2 run
    if argv is None:
        import sys

        raw = sys.argv[1:]
    else:
        raw = list(argv)
    if "--ros-args" in raw:
        raw = raw[: raw.index("--ros-args")]
    return p.parse_args(raw)


def main(argv=None):
    args = parse_args(argv)
    run_ros_node(args)


if __name__ == "__main__":
    main()
