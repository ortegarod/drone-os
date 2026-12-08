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
import calendar
import hashlib
import itertools
import json
import logging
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
RESUME_MAX_GAP_S = 120.0        # max wall-clock gap to resume an incomplete flight on restart
MAVLINK_ULOG_PRE_ARM_S = 5.0    # earliest acceptable LOG_ENTRY mtime relative to arm_wall_t
MAVLINK_ULOG_POST_DISARM_S = 120.0  # latest acceptable LOG_ENTRY mtime relative to disarm_wall_t
ERROR_LOG_THROTTLE_S = 5.0      # monotonic throttle interval for callback/disk error logs

_PY_LOG = logging.getLogger("flight_spooler")
_SAFE_FLIGHT_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")


def _warn_log(logger, text):
    if logger is not None:
        if hasattr(logger, "warning"):
            logger.warning(text)
        elif hasattr(logger, "warn"):
            logger.warn(text)
    else:
        _PY_LOG.warning("%s", text)


def _reject_nonfinite_json(token):
    raise ValueError(f"non-finite JSON constant: {token}")


def _parse_jsonl_line(raw_line):
    """Parse one raw bytes line from a flight .jsonl file.

    Returns ('blank', None, None), ('corrupt', None, None), or ('ok', clean_utf8_str, row_dict).
    """
    stripped = raw_line.rstrip(b"\r\n")
    if not stripped or not stripped.strip():
        return "blank", None, None
    if b"\x00" in stripped:
        return "corrupt", None, None
    try:
        text = stripped.decode("utf-8")
        row = json.loads(text, parse_constant=_reject_nonfinite_json)
    except (UnicodeDecodeError, ValueError):
        return "corrupt", None, None
    if not isinstance(row, dict):
        return "corrupt", None, None
    return "ok", text, row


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
    settle_timeout_s=None,
    logger=None,
    status_out=None,
):
    """Locate, wait for postflight flush/close, and hash the completed flight's PX4 .ulg file.

    PX4 logger delays stop_log_file(LogType::Full) by 1 s after disarm to record Postflight CPU load
    (logger.cpp:1150-1153, 1624, 731-735). Discovery and stability check each get their own monotonic
    deadline; if the file is still changing when the settle deadline expires, returns (None, None, None)
    with px4_ulog_status='not_stable' rather than hashing a partial log.
    """
    if not ulog_dir:
        if isinstance(status_out, dict):
            status_out["px4_ulog_status"] = "not_found"
        return None, None, None
    root = Path(ulog_dir)
    if postflight_wait_s > 0:
        time.sleep(postflight_wait_s)
    if not root.is_dir():
        if isinstance(status_out, dict):
            status_out["px4_ulog_status"] = "not_found"
        _warn_log(logger, f"SITL ULog directory missing: {root}")
        return None, None, None

    pre = pre_arm_snapshot or {}
    discovery_wait = max(0.05, float(max_wait_s))
    discovery_deadline = time.monotonic() + discovery_wait
    candidate = None

    while True:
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
        if time.monotonic() >= discovery_deadline:
            break
        time.sleep(min(0.25, max(0.02, settle_poll_s)))

    if candidate is None:
        if isinstance(status_out, dict):
            status_out["px4_ulog_status"] = "not_found"
        _warn_log(logger, f"no candidate PX4 .ulg found under {root} for flight armed at {arm_wall_t:.3f}")
        return None, None, None

    # Dedicated settle deadline started once the candidate is found so discovery latency never starves it.
    try:
        prev_sig = (candidate.stat().st_size, candidate.stat().st_mtime_ns)
    except OSError as exc:
        if isinstance(status_out, dict):
            status_out["px4_ulog_status"] = "not_found"
        _warn_log(logger, f"candidate PX4 .ulg stat failed ({candidate}): {exc}")
        return None, None, None

    settle_budget = max(0.05, float(max_wait_s if settle_timeout_s is None else settle_timeout_s))
    eff_poll_s = max(0.01, float(settle_poll_s))
    settle_deadline = time.monotonic() + settle_budget
    settled = False

    while True:
        time.sleep(eff_poll_s)
        try:
            st = candidate.stat()
            cur_sig = (st.st_size, st.st_mtime_ns)
        except OSError as exc:
            if isinstance(status_out, dict):
                status_out["px4_ulog_status"] = "not_found"
            _warn_log(logger, f"candidate PX4 .ulg disappeared while settling ({candidate}): {exc}")
            return None, None, None
        if cur_sig == prev_sig and cur_sig[0] >= 16:
            settled = True
            break
        prev_sig = cur_sig
        if time.monotonic() >= settle_deadline:
            break

    if not settled:
        if isinstance(status_out, dict):
            status_out["px4_ulog_status"] = "not_stable"
        _warn_log(
            logger,
            f"PX4 .ulg {candidate} still changing after {settle_budget:.2f}s settle deadline; refusing to hash partial log",
        )
        return None, None, None

    try:
        rel_name = candidate.relative_to(root.resolve()).as_posix()
    except ValueError:
        rel_name = candidate.name

    digest, size = sha256_ulog_file(candidate, max_bytes=max_bytes)
    if isinstance(status_out, dict):
        status_out["px4_ulog_status"] = "ok"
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
    logger=None,
    status_out=None,
):
    """Fetch and stream-hash this flight's PX4 .ulg over MAVLink LOG_REQUEST_LIST / LOG_REQUEST_DATA.

    Fails closed: selects a LOG_ENTRY only when its mtime (LOG_ENTRY.time_utc) falls within
    [arm_wall_t - 5 s, disarm_wall_t + 120 s]. Never invents a file name (returns None for file path
    and records px4_log_id and px4_log_mtime_utc in status_out).
    """
    if not mavlink_url:
        if isinstance(status_out, dict):
            status_out["px4_ulog_status"] = "not_found"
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
                if expected_last is not None and len(entries) >= expected_last + 1:
                    break
                missing_start = (
                    next((i for i in range(expected_last + 1) if i not in entries), 0)
                    if expected_last is not None and entries
                    else 0
                )
                req_end = expected_last if expected_last is not None and entries else 0xFFFF
                conn.mav.log_request_list_send(sysid, 1, missing_start, req_end)
                continue
            if hasattr(msg, "get_srcSystem") and msg.get_srcSystem() != sysid:
                continue
            if int(msg.num_logs) == 0:
                if isinstance(status_out, dict):
                    status_out["px4_ulog_status"] = "not_found"
                _warn_log(logger, f"MAVLink LOG_ENTRY reported 0 logs on sysid={sysid}")
                return None, None, None
            entries[int(msg.id)] = (int(msg.id), int(msg.time_utc), int(msg.size))
            expected_last = int(msg.last_log_num)
            if expected_last is not None and expected_last in entries and len(entries) >= expected_last + 1:
                break

        if not entries or (expected_last is not None and len(entries) < expected_last + 1):
            if isinstance(status_out, dict):
                status_out["px4_ulog_status"] = "not_found"
            _warn_log(
                logger,
                f"incomplete or empty MAVLink LOG_ENTRY list from sysid={sysid} "
                f"(got {len(entries)}/{(expected_last + 1) if expected_last is not None else '?'}); failing closed",
            )
            return None, None, None

        if arm_wall_t <= 0.0 or disarm_wall_t <= 0.0 or disarm_wall_t < arm_wall_t:
            if isinstance(status_out, dict):
                status_out["px4_ulog_status"] = "not_found"
            _warn_log(logger, f"invalid flight window [{arm_wall_t}, {disarm_wall_t}] for MAVLink ULog match")
            return None, None, None

        min_mtime = arm_wall_t - MAVLINK_ULOG_PRE_ARM_S
        max_mtime = disarm_wall_t + MAVLINK_ULOG_POST_DISARM_S
        matching_entries = [
            e for e in entries.values()
            if e[2] >= 16 and e[1] > 86400 and min_mtime <= e[1] <= max_mtime
        ]
        if not matching_entries:
            if isinstance(status_out, dict):
                status_out["px4_ulog_status"] = "not_found"
            _warn_log(
                logger,
                f"no MAVLink LOG_ENTRY mtime within [{min_mtime:.1f}, {max_mtime:.1f}] "
                f"(saw {len(entries)} log(s)); refusing fallback",
            )
            return None, None, None

        disarm_floor = math.floor(disarm_wall_t)
        matching_entries.sort(
            key=lambda e: (
                0 if e[1] >= disarm_floor else 1,
                (e[1] - disarm_wall_t) if e[1] >= disarm_floor else (disarm_wall_t - e[1]),
                -e[2],
                -e[0],
            )
        )
        ambiguous = len(matching_entries) > 1
        log_id, time_utc, total_size = matching_entries[0]
        if ambiguous:
            _warn_log(
                logger,
                f"ambiguous MAVLink LOG_ENTRY match ({len(matching_entries)} candidates in window); "
                f"chose id={log_id} mtime={time_utc} closest after disarm",
            )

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

        mtime_iso = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(time_utc))
        if isinstance(status_out, dict):
            status_out["px4_log_id"] = int(log_id)
            status_out["px4_log_mtime_utc"] = mtime_iso
            status_out["px4_ulog_ambiguous"] = bool(ambiguous)
            status_out["px4_ulog_status"] = "ambiguous" if ambiguous else "ok"
        return None, hasher.hexdigest(), total_size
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
        raw_lz = _clean_float(msg.get("local_z"))
        hdg_valid = msg.get("compass_heading_valid") is not False
        hdg = _clean_float(msg.get("compass_heading")) if hdg_valid else None
        out = dict(msg)
        out["t"] = round(float(stamp_t), 3)
        out["agl"] = None if (home_z is None or raw_lz is None) else round(float(home_z - raw_lz), 2)
        out["compass_heading_valid"] = bool(hdg_valid and hdg is not None)
        if not hdg_valid:
            out["compass_heading"] = None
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
    raw_local_z = _clean_float(msg.local_z)
    local_z = raw_local_z if raw_local_z is not None else 0.0
    hdg_valid = bool(getattr(msg, "compass_heading_valid", True))
    compass_hdg = _clean_float(msg.compass_heading) if hdg_valid else None

    return {
        "t": round(float(stamp_t), 3),
        "agl": None if (home_z is None or raw_local_z is None) else round(float(home_z - raw_local_z), 2),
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
        "compass_heading_valid": bool(hdg_valid and compass_hdg is not None),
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
        self._startup_pending = True
        self._active = None  # dict while ARMED
        self._flights = {}   # flight_id -> metadata dict (for self.drone only)
        self._ulog_threads = []
        self._err_throttle = {}

        self._load_existing()
        self._prune_locked()

    def _info(self, text):
        if self._log is not None:
            self._log.info(text)

    def _warn(self, text):
        _warn_log(self._log, text)

    def _error_throttled(self, key, text):
        now = time.monotonic()
        state = self._err_throttle.get(key)
        if state is not None and (now - state[0]) < ERROR_LOG_THROTTLE_S:
            state[1] += 1
            return
        suppressed = state[1] if state is not None else 0
        self._err_throttle[key] = [now, 0]
        msg = f"{text} ({suppressed} similar errors suppressed)" if suppressed else text
        if self._log is not None and hasattr(self._log, "error"):
            self._log.error(msg)
        elif self._log is not None:
            self._warn(msg)
        else:
            _PY_LOG.error("%s", msg)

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
        try:
            with tmp.open("w", encoding="utf-8") as fp:
                fp.write(data)
                fp.flush()
                os.fsync(fp.fileno())
            os.replace(tmp, mp)
        except BaseException:
            try:
                tmp.unlink(missing_ok=True)
            except OSError:
                pass
            raise

    @staticmethod
    def _fallback_start_time(flight_id, prev_meta, jp):
        if isinstance(prev_meta, dict):
            t0 = _clean_float(prev_meta.get("start_time"))
            if t0 is not None:
                return t0
        if len(flight_id) >= 15:
            try:
                return float(calendar.timegm(time.strptime(flight_id[:15], "%Y%m%d-%H%M%S")))
            except ValueError:
                pass
        try:
            return round(float(jp.stat().st_mtime), 3)
        except OSError:
            return 0.0

    def _load_existing(self):
        # Clean up any leftover atomic-write temp files for this drone from a hard crash.
        for tp in self.dir.glob(".*.meta.json.tmp"):
            tfid = tp.name[1:-14]
            if is_safe_flight_id(tfid) and self._belongs_to_drone(tfid):
                try:
                    tp.unlink(missing_ok=True)
                except OSError:
                    pass

        for jp in sorted(self.dir.glob("*.jsonl")):
            fid = jp.name[:-6]
            if not is_safe_flight_id(fid):
                continue
            mp = self._meta_path(fid)
            meta = None
            if mp.exists():
                try:
                    loaded = json.loads(mp.read_text(encoding="utf-8"))
                    if isinstance(loaded, dict):
                        meta = loaded
                except Exception:
                    meta = None
            if not self._belongs_to_drone(fid, meta):
                continue

            # Reconstruct or verify from .jsonl if meta is missing or flight did not complete cleanly
            if not isinstance(meta, dict) or not meta.get("complete"):
                prev_meta = dict(meta) if isinstance(meta, dict) else {}
                start_t = None
                end_t = None
                count = 0
                truncated_lines = 0
                unknown_arming = 0
                last_disarmed = False
                inferred_home_z = None
                inferred_home_unknown = None

                try:
                    with jp.open("rb") as fp:
                        for raw_line in fp:
                            kind, _text, row = _parse_jsonl_line(raw_line)
                            if kind == "blank":
                                continue
                            if kind == "corrupt":
                                truncated_lines += 1
                                continue
                            t = _clean_float(row.get("t"))
                            if t is None:
                                st = ((row.get("header") or {}).get("stamp")) or {}
                                if st.get("sec"):
                                    t = round(float(st["sec"]) + float(st.get("nanosec") or 0) * 1e-9, 3)
                            if start_t is None and t is not None:
                                start_t = t
                            if t is not None:
                                end_t = t
                            if inferred_home_unknown is None:
                                row_agl = _clean_float(row.get("agl"))
                                row_lz = _clean_float(row.get("local_z"))
                                if row.get("agl") is None and "agl" in row:
                                    inferred_home_unknown = True
                                    inferred_home_z = None
                                elif row_agl is not None and row_lz is not None:
                                    inferred_home_unknown = False
                                    inferred_home_z = round(row_agl + row_lz, 4)
                            arm_st = row.get("arming_state")
                            if arm_st == "DISARMED":
                                last_disarmed = True
                            elif arm_st == "ARMED":
                                last_disarmed = False
                            else:
                                unknown_arming += 1
                            count += 1
                except OSError as exc:
                    self._warn(f"{self.drone}: failed reading {jp}: {exc}")
                    truncated_lines += 1

                if start_t is None:
                    start_t = self._fallback_start_time(fid, prev_meta, jp)

                if "home_z" in prev_meta or "home_unknown" in prev_meta:
                    home_unknown = bool(prev_meta.get("home_unknown")) or prev_meta.get("home_z") is None
                    home_z = None if home_unknown else _clean_float(prev_meta.get("home_z"), 0.0)
                elif inferred_home_unknown is True:
                    home_unknown = True
                    home_z = None
                elif inferred_home_z is not None:
                    home_unknown = False
                    home_z = inferred_home_z
                else:
                    home_unknown = True
                    home_z = None

                complete = bool(count > 0 and (last_disarmed or prev_meta.get("complete")))
                interrupted = bool(not complete or truncated_lines > 0 or prev_meta.get("interrupted"))

                rebuilt = dict(prev_meta)
                rebuilt.update({
                    "id": fid,
                    "drone": prev_meta.get("drone") or self.drone,
                    "start_time": start_t,
                    "end_time": end_t,
                    "home_z": home_z,
                    "home_unknown": home_unknown,
                    "samples_count": count,
                    "samples_missing": False,
                    "complete": complete,
                    "interrupted": interrupted,
                    "truncated_lines": truncated_lines,
                    "unknown_arming_samples": max(int(prev_meta.get("unknown_arming_samples") or 0), unknown_arming),
                    "px4_ulog_file": prev_meta.get("px4_ulog_file"),
                    "px4_ulog_sha256": prev_meta.get("px4_ulog_sha256"),
                    "px4_ulog_size": prev_meta.get("px4_ulog_size"),
                })
                meta = rebuilt
                try:
                    self._write_meta_atomic(fid, meta)
                except OSError:
                    pass
            else:
                meta.setdefault("samples_missing", False)
            self._flights[fid] = meta

        # Preserve orphaned .meta.json files (no backing .jsonl): they may hold DAA/failsafe events.
        # Index them with samples_missing=True so flight reports include them; never delete evidence.
        for mp in sorted(self.dir.glob("*.meta.json")):
            mfid = mp.name[:-10]
            if not is_safe_flight_id(mfid) or mfid in self._flights or self._jsonl_path(mfid).exists():
                continue
            mdata = None
            try:
                loaded = json.loads(mp.read_text(encoding="utf-8"))
                if isinstance(loaded, dict):
                    mdata = loaded
            except Exception:
                pass
            if not self._belongs_to_drone(mfid, mdata):
                continue
            src = dict(mdata) if isinstance(mdata, dict) else {}
            start_t = _clean_float(src.get("start_time"))
            if start_t is None:
                start_t = self._fallback_start_time(mfid, src, mp)
            end_t = _clean_float(src.get("end_time"))
            if end_t is None or end_t < start_t:
                end_t = start_t
            home_unknown = True if src.get("home_z") is None else bool(src.get("home_unknown"))
            home_z = None if home_unknown else _clean_float(src.get("home_z"), 0.0)
            orphan_meta = dict(src)
            orphan_meta.update({
                "id": mfid,
                "drone": src.get("drone") or self.drone,
                "start_time": start_t,
                "end_time": end_t,
                "home_z": home_z,
                "home_unknown": home_unknown,
                "samples_count": 0,
                "samples_missing": True,
                "complete": True,
                "interrupted": True,
                "truncated_lines": int(src.get("truncated_lines") or 0),
                "unknown_arming_samples": int(src.get("unknown_arming_samples") or 0),
                "px4_ulog_file": src.get("px4_ulog_file"),
                "px4_ulog_sha256": src.get("px4_ulog_sha256"),
                "px4_ulog_size": src.get("px4_ulog_size"),
            })
            self._flights[mfid] = orphan_meta
            if mdata is not None:
                try:
                    self._write_meta_atomic(mfid, orphan_meta)
                except OSError:
                    pass
            self._warn(f"{self.drone}: preserved orphan metadata file {mp.name} (samples_missing=True)")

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
                entry = {
                    "id": m["id"],
                    "start_time": m.get("start_time"),
                    "end_time": m.get("end_time"),
                    "home_z": m.get("home_z"),
                    "home_unknown": bool(m.get("home_unknown")),
                    "samples_count": int(m.get("samples_count") or 0),
                    "samples_missing": bool(m.get("samples_missing")),
                    "complete": bool(m.get("complete")),
                    "interrupted": bool(m.get("interrupted")),
                    "truncated_lines": int(m.get("truncated_lines") or 0),
                    "unknown_arming_samples": int(m.get("unknown_arming_samples") or 0),
                    "resumed_after_gap": m.get("resumed_after_gap"),
                    "px4_ulog_file": m.get("px4_ulog_file"),
                    "px4_ulog_sha256": m.get("px4_ulog_sha256"),
                    "px4_ulog_size": m.get("px4_ulog_size"),
                    "px4_ulog_status": m.get("px4_ulog_status"),
                    "px4_log_id": m.get("px4_log_id"),
                    "px4_log_mtime_utc": m.get("px4_log_mtime_utc"),
                    "px4_ulog_ambiguous": bool(m.get("px4_ulog_ambiguous")),
                    "events_count": len(m.get("events") or ()),
                }
                flights_out.append(entry)
        return {"drone": self.drone, "flights": flights_out}

    @staticmethod
    def _ensure_newline_before_append(jp):
        if not jp.exists():
            return
        st = jp.stat()
        if st.st_size <= 0:
            return
        with jp.open("rb+") as bfp:
            bfp.seek(-1, os.SEEK_END)
            if bfp.read(1) != b"\n":
                bfp.seek(0, os.SEEK_END)
                bfp.write(b"\n")
                bfp.flush()

    def _find_resumable_flight_locked(self, wall):
        if not self._flights:
            return None, None
        newest = max(
            self._flights.values(),
            key=lambda m: (float(m.get("start_time") or 0.0), m.get("id") or ""),
        )
        if newest.get("complete") or int(newest.get("samples_count") or 0) <= 0:
            return None, None
        last_t = _clean_float(newest.get("end_time"))
        if last_t is None:
            return None, None
        gap = wall - last_t
        if -5.0 <= gap <= RESUME_MAX_GAP_S:
            return newest, round(max(0.0, gap), 3)
        return None, None

    def process_drone_state(self, msg, now_mono=None, now_wall=None):
        """Ingest one DroneState message/dict; spool at rate_hz + transitions from ARMED through DISARMED."""
        mono = float(now_mono if now_mono is not None else time.monotonic())
        wall = float(now_wall if now_wall is not None else time.time())

        raw_arm = msg.get("arming_state") if isinstance(msg, dict) else msg.arming_state
        arming_state = str(raw_arm) if raw_arm is not None else ""
        raw_z = _clean_float(msg.get("local_z") if isinstance(msg, dict) else msg.local_z)
        is_armed = arming_state == "ARMED"
        is_disarmed = arming_state == "DISARMED"

        notify = False
        finalize_args = None
        deferred_err = None

        with self._lock:
            if self._active is None:
                if is_disarmed:
                    self._startup_pending = False
                    if raw_z is not None:
                        self._disarmed_z = raw_z
                    return False
                if not is_armed:
                    # UNKNOWN / empty / unexpected arming_state carries no information:
                    # never open a flight and never overwrite _disarmed_z.
                    return False

                was_startup = self._startup_pending
                self._startup_pending = False
                resumed_meta, gap_s = self._find_resumable_flight_locked(wall) if was_startup else (None, None)

                if resumed_meta is not None:
                    fid = resumed_meta["id"]
                    home_unknown = bool(resumed_meta.get("home_unknown")) or resumed_meta.get("home_z") is None
                    home_z = None if home_unknown else float(resumed_meta["home_z"])
                    sample = drone_state_to_sample(msg, home_z=home_z, fallback_now=wall)
                    prev_last_t = _clean_float(resumed_meta.get("end_time"), sample["t"])
                    if sample["t"] < prev_last_t:
                        sample["t"] = prev_last_t
                    jp = self._jsonl_path(fid)
                    self._ensure_newline_before_append(jp)
                    fp = jp.open("a", encoding="utf-8", buffering=1)
                    try:
                        fp.write(json.dumps(sample, separators=(",", ":"), allow_nan=False) + "\n")
                        fp.flush()
                    except BaseException:
                        fp.close()
                        raise

                    meta = dict(resumed_meta)
                    meta.update({
                        "end_time": None,
                        "home_z": round(float(home_z), 4) if home_z is not None else None,
                        "home_unknown": home_unknown,
                        "samples_count": int(resumed_meta.get("samples_count") or 0) + 1,
                        "complete": False,
                        "resumed_after_gap": gap_s,
                    })
                    self._active = {
                        "id": fid,
                        "fp": fp,
                        "meta": meta,
                        "home_z": home_z,
                        "arm_wall_t": float(meta.get("start_time") or wall),
                        "pre_ulog_snap": {},
                        "next_mono": mono + self.sample_period_s,
                        "last_t": sample["t"],
                        "last_nav": sample.get("nav_state"),
                        "last_fs": bool(sample.get("failsafe")),
                        "last_fs_reasons": tuple(sample.get("failsafe_reasons") or ()),
                    }
                    self._flights[fid] = meta
                    self._write_meta_atomic(fid, meta)
                    self._info(f"{self.drone}: resumed onboard flight {fid} after {gap_s:.2f}s gap")
                    notify = True
                else:
                    if self._disarmed_z is not None:
                        home_z = float(self._disarmed_z)
                        home_unknown = False
                    else:
                        home_z = None
                        home_unknown = True
                    sample = drone_state_to_sample(msg, home_z=home_z, fallback_now=wall)
                    start_t = sample["t"]
                    fid = self._allocate_flight_id(start_t)
                    pre_snap = snapshot_ulog_dir(self.ulog_dir) if self.ulog_dir else {}
                    jp = self._jsonl_path(fid)
                    fp = jp.open("a", encoding="utf-8", buffering=1)
                    try:
                        fp.write(json.dumps(sample, separators=(",", ":"), allow_nan=False) + "\n")
                        fp.flush()
                    except BaseException:
                        fp.close()
                        raise

                    meta = {
                        "id": fid,
                        "drone": self.drone,
                        "start_time": start_t,
                        "end_time": None,
                        "home_z": round(float(home_z), 4) if home_z is not None else None,
                        "home_unknown": home_unknown,
                        "samples_count": 1,
                        "complete": False,
                        "interrupted": False,
                        "truncated_lines": 0,
                        "unknown_arming_samples": 0,
                        "px4_ulog_file": None,
                        "px4_ulog_sha256": None,
                        "px4_ulog_size": None,
                        "px4_ulog_status": None,
                        "px4_log_id": None,
                        "px4_log_mtime_utc": None,
                    }
                    self._active = {
                        "id": fid,
                        "fp": fp,
                        "meta": meta,
                        "home_z": home_z,
                        "arm_wall_t": wall,
                        "pre_ulog_snap": pre_snap,
                        "next_mono": mono + self.sample_period_s,
                        "last_t": start_t,
                        "last_nav": sample.get("nav_state"),
                        "last_fs": bool(sample.get("failsafe")),
                        "last_fs_reasons": tuple(sample.get("failsafe_reasons") or ()),
                    }
                    self._flights[fid] = meta
                    self._write_meta_atomic(fid, meta)
                    self._prune_locked()
                    hz_str = f"{home_z:.3f}" if home_z is not None else "unknown"
                    self._info(f"{self.drone}: started onboard flight {fid} (home_z={hz_str})")
                    notify = True

            elif is_armed:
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

            elif is_disarmed:
                act = self._active
                self._active = None
                if raw_z is not None:
                    self._disarmed_z = raw_z
                sample = drone_state_to_sample(msg, home_z=act["home_z"], fallback_now=wall)
                if sample["t"] < act["last_t"]:
                    sample["t"] = act["last_t"]
                wrote_final = False
                try:
                    act["fp"].write(json.dumps(sample, separators=(",", ":"), allow_nan=False) + "\n")
                    act["fp"].flush()
                    os.fsync(act["fp"].fileno())
                    wrote_final = True
                except OSError as exc:
                    deferred_err = exc
                finally:
                    try:
                        act["fp"].close()
                    except OSError as exc:
                        if deferred_err is None:
                            deferred_err = exc

                meta = act["meta"]
                if wrote_final:
                    meta["samples_count"] += 1
                meta["end_time"] = sample["t"]
                meta["complete"] = True
                fid = act["id"]
                self._flights[fid] = meta
                try:
                    self._write_meta_atomic(fid, meta)
                except OSError as exc:
                    if deferred_err is None:
                        deferred_err = exc
                self._prune_locked()
                self._info(
                    f"{self.drone}: completed onboard flight {fid} "
                    f"({meta['samples_count']} samples, {meta['end_time'] - meta['start_time']:.2f}s)"
                )
                notify = True
                finalize_args = (fid, act["pre_ulog_snap"], act["arm_wall_t"], wall)

            else:
                # Active flight received UNKNOWN / empty / unexpected arming_state:
                # keep the flight open, leave home_z untouched, and count the sample.
                act = self._active
                cnt = int(act["meta"].get("unknown_arming_samples") or 0) + 1
                act["meta"]["unknown_arming_samples"] = cnt
                last_unk_sync = act.get("last_unk_meta_mono")
                if cnt == 1 or last_unk_sync is None or (mono - last_unk_sync) >= 1.0:
                    act["last_unk_meta_mono"] = mono
                    self._write_meta_atomic(act["id"], act["meta"])
                notify = True

        if notify:
            self._notify_index_changed()

        if finalize_args is not None:
            th = threading.Thread(target=self._finalize_ulog_worker, args=finalize_args, daemon=True)
            with self._lock:
                self._ulog_threads = [t for t in self._ulog_threads if t.is_alive()]
                self._ulog_threads.append(th)
            th.start()

        if deferred_err is not None:
            raise deferred_err

        return is_armed or is_disarmed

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
                self._error_throttled("event_meta", f"{self.drone}: failed writing event to {fid}: {exc}")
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
        res = str(data.get("result") or "").strip().lower()
        act = str(data.get("action") or "").strip()
        failed = res == "failed" or (bool(res) and res != "accepted") or act.upper() == "NONE"
        reason = str(data.get("reason") or "").strip()
        a = {k: data.get(k) for k in ("icao", "callsign", "range_m", "rel_alt_m", "prev_mode", "action")}
        if data.get("result") is not None:
            a["result"] = data.get("result")
        if reason:
            a["reason"] = reason
        who = a.get("callsign") or a.get("icao")
        if failed:
            detail = f": {reason}" if reason else ""
            return self.process_event(
                "traffic_avoidance_triggered",
                a,
                ok=False,
                now_wall=now_wall,
                message=f"traffic avoidance failed from {a.get('prev_mode') or 'its mode'} for aircraft {who}{detail}",
            )
        return self.process_event(
            "traffic_avoidance_triggered",
            a,
            ok=True,
            now_wall=now_wall,
            message=f"drone left {a.get('prev_mode') or 'its mode'} for {act or 'RTL'}: aircraft {who}",
        )

    def process_mode_completed(self, mode, result, now_wall=None):
        ok = result == "SUCCESS"
        return self.process_event("mode_completed", {"mode": mode}, ok=ok, now_wall=now_wall,
                                  message=f"PX4: {mode} " + ("finished" if ok else f"failed ({result})"))

    def _finalize_ulog_worker(self, flight_id, pre_ulog_snap, arm_wall_t, disarm_wall_t):
        has_source = bool(self._ulog_resolver is not None or self.ulog_dir is not None or self.mavlink_url)
        if not has_source:
            return

        ulog_file, ulog_sha, ulog_size = None, None, None
        status_out = {}
        try:
            if self._ulog_resolver is not None:
                ulog_file, ulog_sha, ulog_size = self._ulog_resolver(
                    flight_id, pre_ulog_snap, arm_wall_t, disarm_wall_t
                )
            elif self.ulog_dir is not None:
                ulog_file, ulog_sha, ulog_size = resolve_sitl_ulog(
                    self.ulog_dir,
                    pre_ulog_snap,
                    arm_wall_t,
                    disarm_wall_t,
                    logger=self._log,
                    status_out=status_out,
                )
            elif self.mavlink_url:
                ulog_file, ulog_sha, ulog_size = resolve_mavlink_ulog(
                    self.mavlink_url,
                    sysid=self.sysid,
                    arm_wall_t=arm_wall_t,
                    disarm_wall_t=disarm_wall_t,
                    logger=self._log,
                    status_out=status_out,
                )
        except Exception as exc:
            self._warn(f"{self.drone}: ULog SHA-256 resolution failed for {flight_id}: {exc}")
            status_out["px4_ulog_status"] = status_out.get("px4_ulog_status") or "error"
            status_out["px4_ulog_error"] = str(exc)

        ulog_status = status_out.get("px4_ulog_status")
        if not ulog_status:
            ulog_status = "ok" if ulog_sha else "not_found"

        if not ulog_sha:
            self._warn(f"{self.drone}: no PX4 .ulg hashed for {flight_id} (status={ulog_status})")

        updated = False
        with self._lock:
            meta = self._flights.get(flight_id)
            if meta is not None:
                meta["px4_ulog_file"] = ulog_file if ulog_sha else None
                meta["px4_ulog_sha256"] = ulog_sha
                meta["px4_ulog_size"] = ulog_size if ulog_sha else None
                meta["px4_ulog_status"] = ulog_status
                meta["px4_log_id"] = status_out.get("px4_log_id")
                meta["px4_log_mtime_utc"] = status_out.get("px4_log_mtime_utc")
                if "px4_ulog_ambiguous" in status_out:
                    meta["px4_ulog_ambiguous"] = bool(status_out["px4_ulog_ambiguous"])
                if "px4_ulog_error" in status_out:
                    meta["px4_ulog_error"] = status_out["px4_ulog_error"]
                try:
                    self._write_meta_atomic(flight_id, meta)
                except OSError as exc:
                    self._error_throttled("ulog_meta", f"{self.drone}: failed writing meta for {flight_id}: {exc}")
                updated = True

        if updated:
            if ulog_sha:
                label = ulog_file or (f"log_id={status_out.get('px4_log_id')}" if status_out.get("px4_log_id") is not None else "-")
                self._info(f"{self.drone}: attached ULog {label} sha256={ulog_sha[:12]}... to {flight_id}")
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
            if flight_id in self._flights:
                meta = dict(self._flights[flight_id])
                if "events" in meta and isinstance(meta["events"], list):
                    meta["events"] = list(meta["events"])
            else:
                meta = None

        if meta is None:
            return False, f"flight not found: {flight_id}", "{}", [], False

        jp = self._jsonl_path(flight_id)
        if not jp.exists():
            meta["samples_missing"] = True
            meta["samples_count"] = 0
            meta_json = json.dumps(meta, separators=(",", ":"), allow_nan=False)
            return True, "ok", meta_json, [], False

        ofs = max(0, int(offset))
        eff_limit = DEFAULT_CHUNK_LIMIT if int(limit) <= 0 else min(int(limit), MAX_CHUNK_LIMIT)

        sliced = []
        valid_idx = 0
        try:
            with jp.open("rb") as fp:
                for raw_line in fp:
                    kind, text, _row = _parse_jsonl_line(raw_line)
                    if kind != "ok":
                        continue
                    if valid_idx >= ofs:
                        sliced.append(text)
                        if len(sliced) > eff_limit:
                            break
                    valid_idx += 1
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
            self._cb_err_throttle = {}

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

        def _log_callback_error(self, where, exc):
            now = time.monotonic()
            state = self._cb_err_throttle.get(where)
            if state is not None and (now - state[0]) < ERROR_LOG_THROTTLE_S:
                state[1] += 1
                return
            suppressed = state[1] if state is not None else 0
            self._cb_err_throttle[where] = [now, 0]
            suffix = f" ({suppressed} similar errors suppressed)" if suppressed else ""
            self.get_logger().error(f"{self.drone}: {where} failed ({type(exc).__name__}): {exc}{suffix}")

        def _on_drone_state(self, msg):
            try:
                self.engine.process_drone_state(msg)
            except Exception as exc:
                self._log_callback_error("drone_state callback", exc)

        def _on_json_event(self, msg, fn):
            try:
                raw = getattr(msg, "data", "")
                try:
                    data = json.loads(raw)
                except ValueError:
                    return
                if isinstance(data, dict):
                    fn(data)
            except Exception as exc:
                self._log_callback_error("event callback", exc)

        def _on_mode_completed(self, msg):
            try:
                # drone_core forwards one AUTO_LAND completion per landing, but keep repeats out like the fleet API does.
                key, now = (msg.mode, msg.result), time.monotonic()
                last, self._last_completed = self._last_completed, (key, now)
                if last[0] == key and now - last[1] < 5.0:
                    return
                self.engine.process_mode_completed(msg.mode, msg.result)
            except Exception as exc:
                self._log_callback_error("mode_completed callback", exc)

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
