#!/usr/bin/env python3
"""Onboard companion flight telemetry spooler and PX4 ULog SHA-256 resolver.

Records continuous arm-to-disarm telemetry locally over ROS 2 DDS so zero flight
data is lost when the cloud rosbridge/WAN link drops mid-flight through landing.

Interfaces:
  Sub : /<drone>/drone_state          (drone_interfaces/msg/DroneState, BEST_EFFORT)
  Sub : /<drone>/traffic/status       (drone_interfaces/msg/TrafficStatus from traffic_bridge, RELIABLE)
  Sub : /<drone>/traffic/avoidance    (drone_interfaces/msg/TrafficAvoidance from drone_core, RELIABLE)
  Sub : /<drone>/mode_completed       (drone_interfaces/msg/ModeCompleted, RELIABLE)
        -> kept as "events" in the flight's .meta.json (fleet API command-log shape), so a flight
           flown without the ground link still reports its DAA and mode events after backfill.
  Pub : /<drone>/onboard_flights      (std_msgs/msg/String JSON, RELIABLE + TRANSIENT_LOCAL)
  Srv : /<drone>/get_onboard_flight   (drone_interfaces/srv/GetOnboardFlight, chunked JSONL)

PX4 v1.18.0 & ROS 2 Humble references (PX4 paths relative to the v1.18.0 tree):
  - ULog file header (16 B): 7 B magic "ULog\\x01\\x12\\x35" + 1 B version (0x01) + uint64_t start_us
    (docs/en/dev_log/ulog_file_format.md:56-66).
  - PX4 logger lifecycle: in arming-based modes (while_armed / boot_until_disarm), disarm triggers
    initialize_load_output(PrintLoadReason::Postflight) with a 1 s delay (_next_load_print = now + 1_s)
    before stop_log_file(LogType::Full) flushes postflight perf counters and closes the .ulg file
    (src/modules/logger/logger.cpp:664-667, 738-746, 1172-1182, 1430-1467, 1519-1545, 1673-1694).
    Timestamped logs live under <LOG_ROOT>/<YYYY-MM-DD>/<HH_MM_SS>.ulg (:1261, 1347).
  - MAVLink log download/hash fallback on companion hardware (src/modules/mavlink/mavlink_log_handler.cpp):
    every LOG_REQUEST_LIST rebuilds the log list from a directory scan, whatever its start (:269-288,
    create_log_list_file :385-456); ids follow directory-read order and time_utc is the file mtime (:458-499).
    LOG_ENTRY carries num_logs = the number of logs and last_log_num = num_logs when end = 0xFFFF (else the
    requested end) (:283, :501-510) — not count-1. LOG_REQUEST_DATA reopens the file only when its id differs
    from the open one (:312-331); 90 B LOG_DATA chunks (:213-267); LOG_REQUEST_END only idles (:352-362); the
    open file is closed once it has been sent to its end (:124-129).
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
HOME_SETTLE_S = 10.0            # PX4 sets Home itself right after arming and at takeoff detection
EVENT_AFTER_DISARM_S = 5.0      # PX4 reports AUTO_LAND complete around touchdown, sometimes after disarm
RESUME_MAX_GAP_S = 120.0        # max wall-clock gap to resume an incomplete flight on restart
MAVLINK_ULOG_PRE_ARM_S = 5.0    # earliest acceptable LOG_ENTRY mtime relative to arm_wall_t
MAVLINK_ULOG_POST_DISARM_S = 120.0  # latest acceptable LOG_ENTRY mtime relative to disarm_wall_t
MAVLINK_HEARTBEAT_WAIT_S = 5.0  # wait for PX4 HEARTBEAT before first send so udpin registers peer (mavutil.py:1094)
GAP_REREQUEST_COOLDOWN_S = 1.0  # one LOG_REQUEST_DATA per missing offset until gap fills or cooldown elapses
DEFAULT_ULOG_STALL_S = 10.0     # abort as pending when no new LOG_DATA bytes arrive for this long
DEFAULT_ULOG_MIN_RATE_BPS = 20000.0  # floor payload rate (B/s) for progress-based download ceiling
DEFAULT_ULOG_MAX_S = 1800.0     # upper bound (s) on a single ULog download attempt
DEFAULT_ULOG_MAX_BYTES = 256 * 1024 * 1024  # largest .ulg downloaded over MAVLink; a 25 min X500 flight at the default
#   SDLOG_PROFILE is ~75 MiB (~50 KiB/s). SITL logs ~200 KiB/s armed (EKF topics at full rate, compiled into SITL
#   builds whatever the profile), so the sim raises it (config/sim/scripts/run.sh).
DISARMED_ULOG_RETRY_PERIOD_S = 30.0  # retry pending ULog downloads while disarmed after a stall
ERROR_LOG_THROTTLE_S = 5.0      # monotonic throttle interval for callback/disk error logs


class UlogStallError(TimeoutError):
    """Temporary link/transfer stall during MAVLink ULog resolution; flight stays 'pending' for retry."""

    def __init__(self, message, bytes_downloaded=0, log_id=None, time_utc=None):
        super().__init__(message)
        self.bytes_downloaded = int(bytes_downloaded or 0)
        self.log_id = log_id
        self.time_utc = time_utc


class UlogAbortedError(RuntimeError):
    """MAVLink ULog download interrupted (e.g. vehicle re-armed or spooler closing); flight stays 'pending'."""

    def __init__(self, message, bytes_downloaded=0, log_id=None, time_utc=None):
        super().__init__(message)
        self.bytes_downloaded = int(bytes_downloaded or 0)
        self.log_id = log_id
        self.time_utc = time_utc


class UlogPartial:
    """One flight's partial MAVLink .ulg download, kept on disk so the next attempt continues where the last one
    stopped, also after a spooler restart: <path> holds the bytes received in order from offset 0, <path>.json the
    PX4 log they belong to ((time_utc, size); PX4 renumbers log ids per listing) and the offset last fsync'd.
    A sha256 state can't be saved, so open() hashes the kept bytes again (local disk, ~1 s per 200 MB)."""

    def __init__(self, path):
        self.path = Path(path)
        self.state_path = self.path.with_name(self.path.name + ".json")
        self.offset = 0
        self._fp = None

    def open(self, key):
        """Return (hasher, offset, header_buf) for the PX4 log `key`; anything kept for another log is dropped."""
        key = [int(key[0]), int(key[1])]
        offset = 0
        try:
            state = json.loads(self.state_path.read_text(encoding="utf-8"))
            if state.get("key") == key and 0 <= int(state.get("offset", 0)) <= self.path.stat().st_size:
                offset = int(state["offset"])
        except (OSError, ValueError, TypeError, AttributeError):
            offset = 0
        self.close()
        self._fp = open(self.path, "r+b" if offset else "w+b")
        self._fp.truncate(offset)  # bytes written after the last checkpoint may not have reached the disk
        hasher = hashlib.sha256()
        self._fp.seek(0)
        remaining = offset
        while remaining:
            buf = self._fp.read(min(remaining, 1 << 20))
            if not buf:
                raise OSError(f"{self.path} shorter than its checkpoint {offset}")
            hasher.update(buf)
            remaining -= len(buf)
        self._fp.seek(0)
        header_buf = bytearray(self._fp.read(min(offset, 16)))
        self._fp.seek(offset)
        self.offset = offset
        self._write_state(key)
        self._key = key
        return hasher, offset, header_buf

    def append(self, raw):
        self._fp.write(raw)
        self.offset += len(raw)

    def checkpoint(self):
        if self._fp is None:
            return
        self._fp.flush()
        os.fsync(self._fp.fileno())
        self._write_state(self._key)

    def _write_state(self, key):
        tmp = self.state_path.with_name(self.state_path.name + ".tmp")
        tmp.write_text(json.dumps({"key": key, "offset": self.offset}), encoding="utf-8")
        os.replace(tmp, self.state_path)

    def close(self):
        if self._fp is not None:
            try:
                self._fp.close()
            finally:
                self._fp = None

    def discard(self):
        self.close()
        for p in (self.path, self.state_path):
            try:
                p.unlink(missing_ok=True)
            except OSError:
                pass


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
    min_mtime_utc=None,
    max_mtime_utc=None,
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
    (v1.18 logger.cpp:1177-1179, 1690-1693, 738-746). Discovery and stability check each get their own monotonic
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
            if min_mtime_utc is not None and st.st_mtime < float(min_mtime_utc):
                continue
            if max_mtime_utc is not None and st.st_mtime > float(max_mtime_utc):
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


def _is_target_px4_heartbeat(msg, sysid):
    if msg is None:
        return False
    if hasattr(msg, "get_srcSystem") and msg.get_srcSystem() != sysid:
        return False
    if hasattr(msg, "get_srcComponent") and msg.get_srcComponent() != 1:
        return False
    # MAV_AUTOPILOT_INVALID == 8 (GCS / non-autopilot components)
    if getattr(msg, "autopilot", 12) == 8:
        return False
    return True


def matching_log_entries(entries, min_mtime, max_mtime, exclude_ids=None, exclude_mtimes=None):
    """LOG_ENTRY (id, time_utc, size) tuples that can be this flight's log: mtime in [min_mtime, max_mtime], not
    empty, and not a log another flight already claimed. Claims are matched by mtime: PX4 numbers its logs in
    directory-scan order on every LOG_REQUEST_LIST (v1.18 mavlink_log_handler.cpp:269-288, 385-499), so a new log can
    take an id a past flight's log had, and excluding by id dropped the new flight's own log ("not_found")."""
    ids, mtimes = set(exclude_ids or ()), {int(t) for t in (exclude_mtimes or ())}
    return [
        e for e in entries
        if e[0] not in ids and int(e[1]) not in mtimes and e[2] >= 16 and e[1] > 86400 and min_mtime <= e[1] <= max_mtime
    ]


def resolve_mavlink_ulog(
    mavlink_url,
    sysid=1,
    arm_wall_t=0.0,
    disarm_wall_t=0.0,
    min_mtime_utc=None,
    max_mtime_utc=None,
    exclude_log_ids=None,
    exclude_log_mtimes=None,
    postflight_wait_s=1.4,
    timeout_s=None,
    stall_s=DEFAULT_ULOG_STALL_S,
    min_rate_bps=DEFAULT_ULOG_MIN_RATE_BPS,
    max_s=DEFAULT_ULOG_MAX_S,
    heartbeat_wait_s=MAVLINK_HEARTBEAT_WAIT_S,
    max_bytes=DEFAULT_ULOG_MAX_BYTES,
    abort_event=None,
    progress_cb=None,
    resume=None,
    conn_factory=None,
    clock=None,
    sleep=None,
    logger=None,
    status_out=None,
):
    """Fetch and stream-hash this flight's PX4 .ulg over MAVLink LOG_REQUEST_LIST / LOG_REQUEST_DATA.

    Fails closed: waits for a PX4 HEARTBEAT from sysid/compid 1 before sending (pymavlink udpin drops
    outbound packets until the peer address is learned from an inbound packet), selects a LOG_ENTRY only
    when its mtime (LOG_ENTRY.time_utc) falls within [arm_wall_t - 5 s, disarm_wall_t + 120 s], uses a
    progress-based ceiling max(60 s, size / min_rate_bps + 30 s) capped at max_s with stall_s no-progress
    detection, and sends at most one LOG_REQUEST_DATA per gap until the gap fills or 1 s passes. Never
    invents a file name (returns None for file path and records px4_log_id and px4_log_mtime_utc).
    """
    _clock = clock or time.monotonic
    _sleep = sleep or time.sleep

    def _check_abort(cur_bytes=0, cur_id=None, cur_mtime=None):
        if abort_event is not None and abort_event.is_set():
            if isinstance(status_out, dict):
                status_out["px4_ulog_bytes"] = int(cur_bytes)
            raise UlogAbortedError(
                "MAVLink ULog download aborted",
                bytes_downloaded=cur_bytes,
                log_id=cur_id,
                time_utc=cur_mtime,
            )

    if not mavlink_url:
        if isinstance(status_out, dict):
            status_out["px4_ulog_status"] = "not_found"
        return None, None, None

    if postflight_wait_s > 0:
        wait_rem = float(postflight_wait_s)
        while wait_rem > 0:
            _check_abort()
            step = min(0.1, wait_rem) if abort_event is not None else wait_rem
            _sleep(step)
            wait_rem -= step
    _check_abort()

    if conn_factory is None:
        from pymavlink import mavutil

        conn = mavutil.mavlink_connection(mavlink_url, source_system=246, source_component=191)
    else:
        conn = conn_factory(mavlink_url)

    explicit_deadline = (_clock() + max(2.0, float(timeout_s))) if timeout_s is not None else None
    sent_request = False
    try:
        hb_wait = max(0.05, float(heartbeat_wait_s))
        hb_deadline = _clock() + hb_wait
        if explicit_deadline is not None:
            hb_deadline = min(explicit_deadline, hb_deadline)
        got_hb = False
        while _clock() < hb_deadline:
            _check_abort()
            t_before = _clock()
            rem_hb = max(0.05, min(0.5, hb_deadline - t_before))
            hb = conn.recv_match(type=["HEARTBEAT"], blocking=True, timeout=rem_hb)
            if _is_target_px4_heartbeat(hb, sysid):
                got_hb = True
                break
            if hb is None and (_clock() - t_before) < 1e-3 and _clock() < hb_deadline:
                _sleep(min(0.05, max(0.001, hb_deadline - _clock())))
        if not got_hb:
            raise UlogStallError(f"Timed out waiting {hb_wait:.1f}s for PX4 HEARTBEAT from sysid={sysid} compid=1")

        # PX4 rescans its log directory and renumbers the logs on every LOG_REQUEST_LIST, whatever its start
        # (v1.18 mavlink_log_handler.cpp:269-288), so entries of two lists must never be mixed: on a gap, discard
        # what we have and ask for the whole list again. The list is complete when ids 0..num_logs-1 have all
        # arrived; last_log_num is not used (v1.18 sends num_logs there for end=0xFFFF, :283, :508; v1.15 sent
        # num_logs-1).
        sent_request = True
        conn.mav.log_request_list_send(sysid, 1, 0, 0xFFFF)
        entries = {}
        num_logs = None
        list_deadline = _clock() + 6.0
        if explicit_deadline is not None:
            list_deadline = min(explicit_deadline, list_deadline)
        while _clock() < list_deadline:
            _check_abort()
            t_before = _clock()
            msg = conn.recv_match(
                type=["LOG_ENTRY"],
                blocking=True,
                timeout=max(0.05, min(0.5, list_deadline - t_before)),
            )
            if msg is None:
                if num_logs is not None and len(entries) >= num_logs:
                    break
                if (_clock() - t_before) < 1e-3 and _clock() < list_deadline:
                    _sleep(min(0.2, max(0.001, list_deadline - _clock())))
                    if _clock() >= list_deadline:
                        break
                entries = {}
                num_logs = None
                conn.mav.log_request_list_send(sysid, 1, 0, 0xFFFF)
                continue
            if hasattr(msg, "get_srcSystem") and msg.get_srcSystem() != sysid:
                continue
            n = int(msg.num_logs)
            if n == 0:
                if isinstance(status_out, dict):
                    status_out["px4_ulog_status"] = "not_found"
                _warn_log(logger, f"MAVLink LOG_ENTRY reported 0 logs on sysid={sysid}")
                return None, None, None
            if num_logs is not None and n != num_logs:
                entries = {}  # a newer scan: its ids need not match the old ones
            num_logs = n
            lid = int(msg.id)
            if 0 <= lid < n:
                entries[lid] = (lid, int(msg.time_utc), int(msg.size))
            if len(entries) >= num_logs:
                break

        if not entries or num_logs is None or len(entries) < num_logs:
            if isinstance(status_out, dict):
                status_out["px4_ulog_status"] = "not_found"
            _warn_log(
                logger,
                f"incomplete or empty MAVLink LOG_ENTRY list from sysid={sysid} "
                f"(got {len(entries)}/{num_logs if num_logs is not None else '?'}); failing closed",
            )
            return None, None, None

        if arm_wall_t <= 0.0 or disarm_wall_t <= 0.0 or disarm_wall_t < arm_wall_t:
            if isinstance(status_out, dict):
                status_out["px4_ulog_status"] = "not_found"
            _warn_log(logger, f"invalid flight window [{arm_wall_t}, {disarm_wall_t}] for MAVLink ULog match")
            return None, None, None

        min_mtime = arm_wall_t - MAVLINK_ULOG_PRE_ARM_S
        if min_mtime_utc is not None:
            min_mtime = max(min_mtime, float(min_mtime_utc))
        max_mtime = disarm_wall_t + MAVLINK_ULOG_POST_DISARM_S
        if max_mtime_utc is not None:
            max_mtime = min(max_mtime, float(max_mtime_utc))
        matching_entries = matching_log_entries(entries.values(), min_mtime, max_mtime, exclude_log_ids, exclude_log_mtimes)
        if not matching_entries:
            unknown_clock = any(e[2] >= 16 and e[1] <= 86400 for e in entries.values())
            if isinstance(status_out, dict):
                status_out["px4_ulog_status"] = "not_found"
                if unknown_clock:
                    status_out["px4_ulog_error"] = "PX4 log time unknown"
            _warn_log(
                logger,
                f"no MAVLink LOG_ENTRY mtime within [{min_mtime:.1f}, {max_mtime:.1f}] "
                f"(saw {len(entries)} log(s){', PX4 log time unknown' if unknown_clock else ''}); refusing fallback",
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
        mtime_iso = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(time_utc))
        if ambiguous:
            _warn_log(
                logger,
                f"ambiguous MAVLink LOG_ENTRY match ({len(matching_entries)} candidates in window); "
                f"chose id={log_id} mtime={time_utc} closest after disarm",
            )

        if max_bytes and total_size > max_bytes:
            raise ValueError(f"MAVLink log {log_id} size {total_size} exceeds cap {max_bytes}")

        if isinstance(status_out, dict):
            status_out["px4_log_id"] = int(log_id)
            status_out["px4_log_mtime_utc"] = mtime_iso
            status_out["px4_ulog_bytes"] = 0
        if progress_cb is not None:
            progress_cb(0, int(total_size), int(log_id), mtime_iso)

        # Resume a previous attempt of the same PX4 file (ids are renumbered per list; match on mtime + size).
        hasher = hashlib.sha256()
        offset = 0
        header_buf = bytearray()
        if resume is not None:
            hasher, offset, header_buf = resume.open((time_utc, total_size))
            if offset:
                _warn_log(logger, f"resuming MAVLink log id={log_id} at {offset}/{total_size} B")

        def _save_resume():
            if resume is not None:
                resume.checkpoint()

        # PX4 keeps the file of the last LOG_REQUEST_DATA open and reuses it while the requested id is the same
        # (v1.18 mavlink_log_handler.cpp:312-331); it closes it only once sent to its end (:124-129). The list we
        # just took renumbered the logs, so after an interrupted download the open file can be another log under
        # this id. Asking for one byte of another log first makes PX4 reopen this id from the new list. With a
        # single log on the card there is no other id to ask for; a stale file is then a log deleted since an
        # interrupted download: if it is shorter, PX4 stops at its size (:238-241) and the download stalls (fails
        # closed); a longer one is not detected.
        if num_logs >= 2:
            conn.mav.log_request_data_send(sysid, 1, 1 if log_id == 0 else 0, 0, 1)

        start_offset = offset
        dl_start = _clock()
        if explicit_deadline is not None:
            deadline = explicit_deadline
            budget_s = max(0.1, deadline - dl_start)
        else:
            eff_min_rate = max(1.0, float(min_rate_bps))
            eff_max_s = max(5.0, float(max_s))
            budget_s = min(eff_max_s, max(60.0, float(total_size - offset) / eff_min_rate + 30.0))
            deadline = dl_start + budget_s

        eff_stall_s = max(0.2, float(stall_s))
        if timeout_s is not None:
            eff_stall_s = min(eff_stall_s, max(0.2, float(timeout_s)))

        window = 64 * 1024
        last_progress_mono = dl_start
        last_cb_mono = dl_start
        last_cb_ofs = offset

        try:
            while offset < total_size and _clock() < deadline:
                _check_abort(offset, int(log_id), mtime_iso)
                req_cnt = min(window, total_size - offset)
                conn.mav.log_request_data_send(sysid, 1, log_id, offset, req_cnt)
                win_end = offset + req_cnt
                gap_req_offset = None
                gap_req_mono = None
                while offset < win_end and _clock() < deadline:
                    _check_abort(offset, int(log_id), mtime_iso)
                    t_before = _clock()
                    stall_deadline = last_progress_mono + eff_stall_s
                    wait_t = max(0.05, min(0.5, deadline - t_before, stall_deadline - t_before))
                    pkt = conn.recv_match(
                        type=["LOG_DATA"],
                        blocking=True,
                        timeout=wait_t,
                    )
                    if pkt is None:
                        if (_clock() - t_before) < 1e-3 and _clock() < min(deadline, stall_deadline):
                            _sleep(min(0.2, max(0.001, min(deadline, stall_deadline) - _clock())))
                        now_m = _clock()
                        _check_abort(offset, int(log_id), mtime_iso)
                        if (now_m - last_progress_mono) >= eff_stall_s:
                            if isinstance(status_out, dict):
                                status_out["px4_ulog_bytes"] = int(offset)
                            raise UlogStallError(
                                f"MAVLink LOG_DATA stalled for {now_m - last_progress_mono:.1f}s at {offset}/{total_size} B (id={log_id})",
                                bytes_downloaded=offset,
                                log_id=int(log_id),
                                time_utc=mtime_iso,
                            )
                        if now_m < deadline:
                            conn.mav.log_request_data_send(sysid, 1, log_id, offset, win_end - offset)
                            gap_req_offset = offset
                            gap_req_mono = now_m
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
                        if resume is not None:
                            resume.append(raw)
                        offset += pkt_cnt
                        now_p = _clock()
                        last_progress_mono = now_p
                        if gap_req_offset is not None and offset > gap_req_offset:
                            gap_req_offset = None
                            gap_req_mono = None
                        if offset == total_size or (now_p - last_cb_mono) >= 1.0 or (offset - last_cb_ofs) >= window:
                            last_cb_mono = now_p
                            last_cb_ofs = offset
                            _save_resume()
                            if progress_cb is not None:
                                progress_cb(int(offset), int(total_size), int(log_id), mtime_iso)
                    elif pkt_ofs > offset:
                        # Dropped frame: re-request once per gap and ignore further out-of-order packets
                        # until the gap fills or GAP_REREQUEST_COOLDOWN_S passes.
                        now_m = _clock()
                        if (now_m - last_progress_mono) >= eff_stall_s:
                            if isinstance(status_out, dict):
                                status_out["px4_ulog_bytes"] = int(offset)
                            raise UlogStallError(
                                f"MAVLink LOG_DATA stalled for {now_m - last_progress_mono:.1f}s at {offset}/{total_size} B (id={log_id})",
                                bytes_downloaded=offset,
                                log_id=int(log_id),
                                time_utc=mtime_iso,
                            )
                        if gap_req_offset != offset or gap_req_mono is None or (now_m - gap_req_mono) >= GAP_REREQUEST_COOLDOWN_S:
                            conn.mav.log_request_data_send(sysid, 1, log_id, offset, win_end - offset)
                            gap_req_offset = offset
                            gap_req_mono = now_m

            _check_abort(offset, int(log_id), mtime_iso)
        except (UlogStallError, UlogAbortedError):
            _save_resume()
            raise
        if offset != total_size:
            if isinstance(status_out, dict):
                status_out["px4_ulog_bytes"] = int(offset)
            now_end = _clock()
            if (now_end - last_progress_mono) >= eff_stall_s:
                _save_resume()
                raise UlogStallError(
                    f"MAVLink LOG_DATA stalled for {now_end - last_progress_mono:.1f}s at {offset}/{total_size} B (id={log_id})",
                    bytes_downloaded=offset,
                    log_id=int(log_id),
                    time_utc=mtime_iso,
                )
            _save_resume()
            raise UlogStallError(
                f"Incomplete MAVLink log {log_id}: got {offset}/{total_size} B before {budget_s:.1f}s ceiling "
                f"(resumes at {offset})",
                bytes_downloaded=offset,
                log_id=int(log_id),
                time_utc=mtime_iso,
            )

        if resume is not None:
            resume.discard()
        dl_elapsed = max(0.0, _clock() - dl_start)
        dl_s = round(dl_elapsed, 2)
        rate_bps = round(float(total_size - start_offset) / max(1e-3, dl_elapsed), 1)
        if isinstance(status_out, dict):
            status_out["px4_log_id"] = int(log_id)
            status_out["px4_log_mtime_utc"] = mtime_iso
            status_out["px4_ulog_ambiguous"] = bool(ambiguous)
            status_out["px4_ulog_status"] = "ambiguous" if ambiguous else "ok"
            status_out["px4_ulog_bytes"] = int(total_size)
            status_out["px4_ulog_download_s"] = dl_s
            status_out["px4_ulog_rate_Bps"] = rate_bps
        return None, hasher.hexdigest(), total_size
    finally:
        if resume is not None:
            resume.close()
        if sent_request:
            try:
                conn.mav.log_request_end_send(sysid, 1)
            except Exception:
                pass
        try:
            conn.close()
        except Exception:
            pass


def _state_field(msg, key, default=None):
    return msg.get(key, default) if isinstance(msg, dict) else getattr(msg, key, default)


def home_of_state(msg):
    """drone_core's PX4 Home from a DroneState message (or dict) as recorded in flight metadata, or None while
    drone_core reports it invalid."""
    if not bool(_state_field(msg, "home_valid", False)):
        return None
    out = {k: _clean_float(_state_field(msg, f"home_{k}")) for k in ("lat", "lon", "alt_amsl", "x", "y", "z")}
    try:
        out["update_count"] = int(_state_field(msg, "home_update_count", 0) or 0)
    except (TypeError, ValueError):
        out["update_count"] = 0
    return out


def drone_state_to_sample(msg, fallback_now=None):
    """Convert a drone_interfaces/msg/DroneState ROS message (or dict) into a JSON-safe sample dict.

    height_above_home is drone_core's height above PX4 Home (null while unknown). Samples recorded before it
    existed carry "agl" instead (height above the local z last seen disarmed)."""
    hah = _clean_float(_state_field(msg, "height_above_home"), ndigits=2)
    if isinstance(msg, dict):
        hdr = msg.get("header") or {}
        st = hdr.get("stamp") or {}
        sec = int(st.get("sec") or 0)
        nsec = int(st.get("nanosec") or 0)
        stamp_t = (sec + nsec * 1e-9) if sec > 0 else float(msg.get("t") or fallback_now or time.time())
        hdg_valid = msg.get("compass_heading_valid") is not False
        hdg = _clean_float(msg.get("compass_heading")) if hdg_valid else None
        out = dict(msg)
        out["t"] = round(float(stamp_t), 3)
        out["height_above_home"] = hah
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
        "height_above_home": hah,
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
        "home_valid": bool(getattr(msg, "home_valid", False)),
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
        # PX4 disarmed while airborne (latched by drone_core until the next arm) and why: the flight report
        # headlines it and stops reading the fall as flight data.
        "disarmed_in_air": bool(getattr(msg, "disarmed_in_air", False)),
        "last_disarm_reason": str(getattr(msg, "last_disarm_reason", "") or "") or None,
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
        ulog_crosscheck_dir=None,
        mavlink_url=None,
        sysid=1,
        ulog_stall_s=DEFAULT_ULOG_STALL_S,
        ulog_min_rate_bps=DEFAULT_ULOG_MIN_RATE_BPS,
        ulog_max_s=DEFAULT_ULOG_MAX_S,
        ulog_max_bytes=DEFAULT_ULOG_MAX_BYTES,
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
        self.ulog_crosscheck_dir = Path(ulog_crosscheck_dir).expanduser() if ulog_crosscheck_dir else None
        self.mavlink_url = mavlink_url or None
        self.sysid = int(sysid)
        self.ulog_stall_s = max(0.2, float(ulog_stall_s))
        self.ulog_min_rate_bps = max(1.0, float(ulog_min_rate_bps))
        self.ulog_max_s = max(5.0, float(ulog_max_s))
        self.ulog_max_bytes = max(1024 * 1024, int(ulog_max_bytes))
        self._ulog_resolver = ulog_resolver
        self._on_index_changed = on_index_changed
        self._log = logger

        self._lock = threading.Lock()
        self._startup_pending = True
        self._active = None  # dict while ARMED
        self._active_warnings = set()  # active warning ICAOs in the current flight
        self._flights = {}   # flight_id -> metadata dict (for self.drone only)
        self._pre_ulog_snaps = {}  # flight_id -> pre-arm snapshot dict
        self._ulog_threads = []
        self._ulog_worker_thread = None
        self._ulog_abort = threading.Event()
        self._ulog_wake = threading.Event()
        self._ulog_closed = False
        self._last_ulog_pass_mono = None
        self._err_throttle = {}

        self._load_existing()
        self._prune_locked()
        with self._lock:
            if (
                self._has_ulog_source()
                and not any(not m.get("complete") for m in self._flights.values())
                and self._retryable_flight_ids_locked()
            ):
                self._ensure_ulog_worker_locked()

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

    def _ulog_partial(self, flight_id):
        # Partial MAVLink .ulg download (bytes + resume offset), kept across attempts and spooler restarts.
        return UlogPartial(self.dir / f".{flight_id}.ulg.part")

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
                any_height_above_home = None   # None: no row carries height_above_home (older format)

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
                            if "height_above_home" in row:
                                if _clean_float(row.get("height_above_home")) is not None:
                                    any_height_above_home = True
                                elif any_height_above_home is None:
                                    any_height_above_home = False
                            elif inferred_home_unknown is None:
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

                if "home" in prev_meta:
                    home_fields = self._home_fields(prev_meta)
                elif "home_z" in prev_meta or "home_unknown" in prev_meta:
                    home_unknown = bool(prev_meta.get("home_unknown")) or prev_meta.get("home_z") is None
                    home_fields = {
                        "home_z": None if home_unknown else _clean_float(prev_meta.get("home_z"), 0.0),
                        "home_unknown": home_unknown,
                    }
                elif any_height_above_home is not None:
                    home_fields = {"home": None, "home_unknown": not any_height_above_home}
                elif inferred_home_unknown is True:
                    home_fields = {"home_z": None, "home_unknown": True}
                elif inferred_home_z is not None:
                    home_fields = {"home_z": inferred_home_z, "home_unknown": False}
                else:
                    home_fields = {"home": None, "home_unknown": True}

                complete = bool(count > 0 and (last_disarmed or prev_meta.get("complete")))
                interrupted = bool(not complete or truncated_lines > 0 or prev_meta.get("interrupted"))

                rebuilt = dict(prev_meta)
                rebuilt.update({
                    "id": fid,
                    "drone": prev_meta.get("drone") or self.drone,
                    "start_time": start_t,
                    "end_time": end_t,
                    **home_fields,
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
            if "home" in src:
                home_fields = self._home_fields(src)
            else:
                home_unknown = True if src.get("home_z") is None else bool(src.get("home_unknown"))
                home_fields = {
                    "home_z": None if home_unknown else _clean_float(src.get("home_z"), 0.0),
                    "home_unknown": home_unknown,
                }
            orphan_meta = dict(src)
            orphan_meta.update({
                "id": mfid,
                "drone": src.get("drone") or self.drone,
                "start_time": start_t,
                "end_time": end_t,
                **home_fields,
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

    @staticmethod
    def _home_fields(meta):
        """Home metadata as recorded by this version: home = PX4 Home (None if never valid in the flight)."""
        home = meta.get("home")
        return {"home": home if isinstance(home, dict) else None, "home_unknown": bool(meta.get("home_unknown"))}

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
                self._ulog_partial(fid).discard()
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
                    "home": m.get("home"),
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
                    "px4_ulog_bytes": m.get("px4_ulog_bytes"),
                    "px4_ulog_status": m.get("px4_ulog_status"),
                    "px4_ulog_download_s": m.get("px4_ulog_download_s"),
                    "px4_ulog_rate_Bps": m.get("px4_ulog_rate_Bps"),
                    "px4_ulog_crosscheck": m.get("px4_ulog_crosscheck"),
                    "px4_ulog_error": m.get("px4_ulog_error"),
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
        is_armed = arming_state == "ARMED"
        is_disarmed = arming_state == "DISARMED"

        notify = False
        deferred_err = None

        with self._lock:
            if self._active is None:
                if is_disarmed:
                    self._startup_pending = False
                    if (
                        self._has_ulog_source()
                        and self._retryable_flight_ids_locked()
                        and (
                            self._last_ulog_pass_mono is None
                            or (mono - self._last_ulog_pass_mono) >= DISARMED_ULOG_RETRY_PERIOD_S
                        )
                    ):
                        self._ensure_ulog_worker_locked()
                    return False
                if not is_armed:
                    # UNKNOWN / empty / unexpected arming_state carries no information: never open a flight.
                    return False

                # Vehicle armed: abort any in-progress MAVLink ULog download (sends LOG_REQUEST_END, resumes after disarm).
                self._ulog_abort.set()
                was_startup = self._startup_pending
                self._startup_pending = False
                resumed_meta, gap_s = self._find_resumable_flight_locked(wall) if was_startup else (None, None)

                if resumed_meta is not None:
                    fid = resumed_meta["id"]
                    sample = drone_state_to_sample(msg, fallback_now=wall)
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
                    meta.setdefault("home", None)
                    meta.update({
                        "end_time": None,
                        "samples_count": int(resumed_meta.get("samples_count") or 0) + 1,
                        "complete": False,
                        "resumed_after_gap": gap_s,
                    })
                    self._active = {
                        "id": fid,
                        "fp": fp,
                        "meta": meta,
                        "home_count": meta["home"].get("update_count") if isinstance(meta["home"], dict) else None,
                        "arm_wall_t": float(meta.get("start_time") or wall),
                        "pre_ulog_snap": {},
                        "next_mono": mono + self.sample_period_s,
                        "last_t": sample["t"],
                        "last_nav": sample.get("nav_state"),
                        "last_fs": bool(sample.get("failsafe")),
                        "last_fs_reasons": tuple(sample.get("failsafe_reasons") or ()),
                    }
                    self._flights[fid] = meta
                    if not self._note_home_locked(msg, wall):
                        self._write_meta_atomic(fid, meta)
                    self._info(f"{self.drone}: resumed onboard flight {fid} after {gap_s:.2f}s gap")
                    notify = True
                else:
                    home = home_of_state(msg)
                    sample = drone_state_to_sample(msg, fallback_now=wall)
                    start_t = sample["t"]
                    fid = self._allocate_flight_id(start_t)
                    pre_snap = snapshot_ulog_dir(self.ulog_crosscheck_dir) if self.ulog_crosscheck_dir else {}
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
                        "home": home,
                        "home_unknown": home is None,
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
                    self._active_warnings.clear()
                    self._active = {
                        "id": fid,
                        "fp": fp,
                        "meta": meta,
                        "home_count": home["update_count"] if home is not None else None,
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
                    home_str = (f"{home['lat']}, {home['lon']}, {home['alt_amsl']} m AMSL" if home is not None
                                else "unknown")
                    self._info(f"{self.drone}: started onboard flight {fid} (PX4 Home {home_str})")
                    notify = True

            elif is_armed:
                act = self._active
                if self._note_home_locked(msg, wall):
                    notify = True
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

                sample = drone_state_to_sample(msg, fallback_now=wall)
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
                self._active_warnings.clear()
                sample = drone_state_to_sample(msg, fallback_now=wall)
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
                meta["arm_wall_t"] = round(act["arm_wall_t"], 3)
                meta["disarm_wall_t"] = round(wall, 3)
                meta["complete"] = True
                fid = act["id"]
                self._pre_ulog_snaps[fid] = act["pre_ulog_snap"]
                if self._has_ulog_source():
                    meta["px4_ulog_status"] = "pending"
                    meta["px4_ulog_bytes"] = 0
                self._flights[fid] = meta
                try:
                    self._write_meta_atomic(fid, meta)
                except OSError as exc:
                    if deferred_err is None:
                        deferred_err = exc
                self._prune_locked()
                for k in list(self._pre_ulog_snaps.keys()):
                    if k not in self._flights:
                        self._pre_ulog_snaps.pop(k, None)
                self._info(
                    f"{self.drone}: completed onboard flight {fid} "
                    f"({meta['samples_count']} samples, {meta['end_time'] - meta['start_time']:.2f}s)"
                )
                notify = True
                if self._has_ulog_source():
                    self._ensure_ulog_worker_locked(force_wake=True)

            else:
                # Active flight received UNKNOWN / empty / unexpected arming_state:
                # keep the flight open and count the sample.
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

        if deferred_err is not None:
            raise deferred_err

        return is_armed or is_disarmed

    def _note_home_locked(self, msg, wall):
        """Track PX4 Home in the active flight: fill meta.home the first time Home is valid, and record every
        later home_update_count change (PX4 moved or re-set Home) as a flight event. True if meta changed."""
        home = home_of_state(msg)
        if home is None:
            return False
        act = self._active
        meta = act["meta"]
        if act.get("air_wall") is None and _state_field(msg, "landing_state") == "AIRBORNE":
            act["air_wall"] = wall
        prev_count, prev_home = act.get("home_count"), act.get("home_last") or meta.get("home")
        act["home_count"], act["home_last"] = home["update_count"], home
        if not isinstance(meta.get("home"), dict):
            meta["home"] = home
            meta["home_unknown"] = False
            self._info(f"{self.drone}: PX4 Home became valid during onboard flight {act['id']}")
        elif prev_count is None or home["update_count"] == prev_count:
            return False
        else:
            moved = None
            if all(isinstance(prev_home, dict) and _clean_float(d.get(k)) is not None
                   for d in (home, prev_home) for k in ("x", "y", "z")):
                moved = round(math.dist(*[(d["x"], d["y"], d["z"]) for d in (home, prev_home)]), 2)
            # PX4 sets Home again at arming and at takeoff detection: say so rather than "changed in flight"
            at = ("arming" if wall - act["arm_wall_t"] < HOME_SETTLE_S
                  else "takeoff" if act.get("air_wall") is not None and wall - act["air_wall"] < HOME_SETTLE_S
                  else "flight")
            detail = f"update {prev_count} -> {home['update_count']}" + (f", moved {moved:.1f} m" if moved is not None else "")
            text = (f"PX4 set Home at {at} ({detail})" if at != "flight" else
                    f"PX4 Home changed in flight ({detail}); heights are now relative to the new Home")
            args = dict(home, prev_update_count=prev_count, moved_m=moved, at=at)
            ev = self._event("home_changed", args, text, True, wall)
            if not self._append_event_locked(act["id"], meta, ev):
                return False
        try:
            self._write_meta_atomic(act["id"], meta)
        except OSError as exc:
            self._error_throttled("home_meta", f"{self.drone}: failed writing Home to {act['id']}: {exc}")
        return True

    def _event(self, command, args, message, ok, wall):
        return {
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

    def _append_event_locked(self, fid, meta, ev):
        evs = list(meta.get("events") or [])
        if len(evs) >= MAX_ONBOARD_EVENTS:
            return False
        evs.append(ev)
        meta["events"] = evs
        self._flights[fid]["events"] = list(evs)
        return True

    def process_event(self, command, args=None, message="", ok=True, now_wall=None):
        """Keep one onboard safety/mode event with the flight it happened in (fleet API command-log shape).

        Returns True if stored. Events outside a flight (beyond EVENT_AFTER_DISARM_S after disarm) are dropped.
        """
        wall = float(now_wall if now_wall is not None else time.time())
        ev = self._event(command, args, message, ok, wall)
        with self._lock:
            if self._active is not None:
                fid, meta = self._active["id"], self._active["meta"]
            else:
                done = [m for m in self._flights.values() if m.get("complete") and m.get("end_time") is not None]
                last = max(done, key=lambda m: float(m["end_time"]), default=None)
                if last is None or not (0.0 <= wall - float(last["end_time"]) <= EVENT_AFTER_DISARM_S):
                    return False
                fid, meta = last["id"], last
            if not self._append_event_locked(fid, meta, ev):
                return False
            try:
                self._write_meta_atomic(fid, meta)
            except OSError as exc:
                self._error_throttled("event_meta", f"{self.drone}: failed writing event to {fid}: {exc}")
        self._notify_index_changed()
        return True

    _DATUM_NAMES = {0: "unknown", 1: "pressure", 2: "hae"}
    _AVOID_PHASES = {0: "START", 1: "ESCALATED", 2: "CLEARED", 3: "ALERT_ONLY"}
    _AVOID_ACTIONS = {0: "NONE", 1: "HOLD", 2: "DESCEND_HOLD", 3: "LAND", 4: "RTL"}
    _AVOID_RESULTS = {0: "accepted", 1: "rejected", 2: "no_ack", 3: "not_sent"}

    @staticmethod
    def _field(obj, key, default=None):
        return obj.get(key, default) if isinstance(obj, dict) else getattr(obj, key, default)

    @staticmethod
    def _format_icao(addr, fallback=None):
        if isinstance(addr, int) and not isinstance(addr, bool):
            val = addr & 0xFFFFFF
            if val != 0:
                return f"{val:06x}"
        if fallback:
            s = str(fallback).strip().lower()
            if s:
                return s
        return None

    @classmethod
    def _norm_enum(cls, raw, table, default):
        if isinstance(raw, int) and not isinstance(raw, bool):
            return table.get(raw, default)
        if isinstance(raw, str) and raw.strip():
            s = raw.strip()
            for v in table.values():
                if v.lower() == s.lower():
                    return v
            if s.lower() == "failed":
                return "rejected"
            return s
        return default

    def process_traffic_status(self, msg, now_wall=None):
        """Record warning start and end transitions from typed /<drone>/traffic/status (4 Hz)."""
        g = self._field
        raw_conflicts = g(msg, "conflicts", None) or ()
        cur_warnings = {}
        for c in raw_conflicts:
            tier_raw = g(c, "tier", 0)
            is_warn = (tier_raw == 3) or (isinstance(tier_raw, str) and tier_raw.strip().lower() == "warning")
            if not is_warn:
                continue
            icao = self._format_icao(g(c, "icao_address", None), g(c, "icao", None))
            if not icao:
                continue
            datum = self._norm_enum(g(c, "alt_datum", 0), self._DATUM_NAMES, "unknown").lower()
            rel_alt = _clean_float(g(c, "rel_alt_m", None)) if datum != "unknown" else None
            t_lowc = _clean_float(g(c, "time_to_loss_of_wc_s", None))
            if t_lowc is None:
                t_lowc = _clean_float(g(c, "ttc_s", None))
            cur_warnings[icao] = {
                "icao": icao,
                "callsign": (str(g(c, "callsign", "") or "").strip() or None),
                "tier": "warning",
                "alt_datum": datum,
                "range_m": _clean_float(g(c, "range_m", None)),
                "rel_alt_m": rel_alt,
                "time_to_loss_of_wc_s": t_lowc,
                "ttc_s": t_lowc,
                "t_cpa_s": _clean_float(g(c, "t_cpa_s", None)),
                "hmd_m": _clean_float(g(c, "hmd_m", None)),
                "kinematics_assumed": bool(g(c, "kinematics_assumed", False)),
            }

        with self._lock:
            has_flight = self._active is not None
            if not has_flight:
                self._active_warnings.clear()
            prev_warnings = set(self._active_warnings)

        wrote = False
        for icao, a in cur_warnings.items():
            if icao in prev_warnings:
                continue
            who = a.get("callsign") or icao
            rng = a.get("range_m")
            msg_txt = f"warning (onboard): aircraft {who}" + (f" {rng:.0f} m away" if rng is not None else "")
            if self.process_event("traffic_alert", a, ok=False, now_wall=now_wall, message=msg_txt):
                wrote = True
                with self._lock:
                    if self._active is not None:
                        self._active_warnings.add(icao)

        for icao in sorted(prev_warnings - set(cur_warnings)):
            if self.process_event(
                "traffic_warning_cleared",
                {"icao": icao},
                ok=True,
                now_wall=now_wall,
                message=f"traffic warning cleared: aircraft {icao}",
            ):
                wrote = True
            with self._lock:
                self._active_warnings.discard(icao)
        return wrote

    def process_traffic_avoidance(self, msg, now_wall=None):
        """Record typed /<drone>/traffic/avoidance events from drone_core."""
        g = self._field
        icao = self._format_icao(g(msg, "icao_address", None), g(msg, "icao", None))
        callsign = str(g(msg, "callsign", "") or "").strip() or None
        phase = self._norm_enum(g(msg, "phase", 0), self._AVOID_PHASES, "START").upper()
        act = self._norm_enum(g(msg, "action", 0), self._AVOID_ACTIONS, "NONE").upper()
        res = self._norm_enum(g(msg, "result", 0), self._AVOID_RESULTS, "accepted").lower()
        datum = self._norm_enum(g(msg, "alt_datum", 0), self._DATUM_NAMES, "unknown").lower()
        prev_mode = str(g(msg, "prev_nav_state", None) or g(msg, "prev_mode", None) or "").strip() or None
        reason = str(g(msg, "reason", "") or "").strip()
        range_m = _clean_float(g(msg, "range_m", None))
        rel_alt = _clean_float(g(msg, "rel_alt_m", None)) if datum != "unknown" else None
        target_alt = _clean_float(g(msg, "target_alt_amsl_m", None))
        who = callsign or icao or "surveillance"

        a = {
            "icao": icao,
            "callsign": callsign,
            "phase": phase,
            "action": act,
            "result": res,
            "alt_datum": datum,
            "prev_mode": prev_mode,
            "range_m": range_m,
            "rel_alt_m": rel_alt,
            "target_alt_amsl_m": target_alt,
            "by": "drone_core",
        }
        if reason:
            a["reason"] = reason

        if phase == "CLEARED":
            ok = res == "accepted"
            detail = f" ({reason})" if reason else ""
            return self.process_event(
                "traffic_avoidance_cleared",
                a,
                ok=ok,
                now_wall=now_wall,
                message=f"traffic clear: recovery {act} ({res}){detail}",
            )

        if phase == "ALERT_ONLY":
            is_surv_loss = icao is None or any(w in reason.lower() for w in ("stale", "old", "missing", "unavailable", "feed"))
            return self.process_event(
                "traffic_avoidance_alert",
                a,
                ok=not is_surv_loss,
                now_wall=now_wall,
                message=f"traffic alert only ({reason or 'no manoeuvre commanded'})"
                + (f": aircraft {who}" if icao or callsign else ""),
            )

        if res == "accepted" and act != "NONE":
            floor_txt = f" to {target_alt:.1f} m AMSL" if act == "DESCEND_HOLD" and target_alt is not None else ""
            subject = f"aircraft {who}" if (icao or callsign) else (reason or "surveillance lost")
            return self.process_event(
                "traffic_avoidance_triggered",
                a,
                ok=True,
                now_wall=now_wall,
                message=f"drone left {prev_mode or 'its mode'} for {act}{floor_txt}: {subject}",
            )

        if act in ("DESCEND_HOLD", "HOLD") and res in ("rejected", "no_ack"):
            detail = f" ({reason})" if reason else ""
            return self.process_event(
                "traffic_avoidance_escalating",
                a,
                ok=False,
                now_wall=now_wall,
                message=f"onboard traffic avoidance {act} {res} from {prev_mode or 'its mode'}{detail}; escalating",
            )

        detail = f": {reason}" if reason else ""
        return self.process_event(
            "traffic_avoidance_triggered",
            a,
            ok=False,
            now_wall=now_wall,
            message=f"traffic avoidance failed from {prev_mode or 'its mode'} for aircraft {who}{detail}",
        )

    def process_mode_completed(self, mode, result, now_wall=None):
        ok = result == "SUCCESS"
        return self.process_event("mode_completed", {"mode": mode}, ok=ok, now_wall=now_wall,
                                  message=f"PX4: {mode} " + ("finished" if ok else f"failed ({result})"))

    def _has_ulog_source(self):
        return bool(self._ulog_resolver is not None or self.mavlink_url)

    @staticmethod
    def _is_flight_ulog_retryable(m):
        if not isinstance(m, dict) or not m.get("complete") or m.get("px4_ulog_sha256"):
            return False
        st = m.get("px4_ulog_status")
        if st == "pending":
            return True
        # Before resumable downloads, a stall and the per-attempt time ceiling ("... before 1800.0s ceiling") were
        # recorded as non-retryable errors; both are retried (pending) since.
        err = str(m.get("px4_ulog_error") or "").lower()
        if st == "error" and (bool(m.get("px4_ulog_retryable")) or "stall" in err or "ceiling" in err):
            return True
        return False

    def _retryable_flight_ids_locked(self):
        cands = [m for m in self._flights.values() if self._is_flight_ulog_retryable(m)]
        cands.sort(key=lambda m: (float(m.get("start_time") or 0.0), m.get("id") or ""))
        return [m["id"] for m in cands]

    def _mtime_bounds_for_flight_locked(self, flight_id, arm_wall_t, disarm_wall_t):
        earlier_disarms = []
        later_disarms = []
        claimed_mtimes = set()
        for m in self._flights.values():
            if m.get("id") == flight_id:
                continue
            if m.get("px4_ulog_status") == "ok" and m.get("px4_log_mtime_utc"):
                try:
                    claimed_mtimes.add(calendar.timegm(time.strptime(m["px4_log_mtime_utc"], "%Y-%m-%dT%H:%M:%SZ")))
                except (TypeError, ValueError):
                    pass
            o_arm = _clean_float(m.get("arm_wall_t"), _clean_float(m.get("start_time")))
            o_disarm = _clean_float(m.get("disarm_wall_t"), _clean_float(m.get("end_time")))
            if o_disarm is not None and o_disarm <= arm_wall_t + 0.5:
                earlier_disarms.append(o_disarm)
            if o_arm is not None and o_disarm is not None and o_arm >= disarm_wall_t - 0.5 and o_disarm > disarm_wall_t + 2.5:
                later_disarms.append(o_disarm)
        min_mt = min(disarm_wall_t - 0.5, max(arm_wall_t, max(earlier_disarms) + 2.0)) if earlier_disarms else None
        max_mt = (min(later_disarms) - 1.0) if later_disarms else None
        return min_mt, max_mt, claimed_mtimes

    def _ensure_ulog_worker_locked(self, force_wake=False):
        if not self._has_ulog_source() or self._active is not None or self._ulog_closed:
            return
        self._ulog_abort.clear()
        if self._ulog_worker_thread is not None and self._ulog_worker_thread.is_alive():
            if force_wake:
                self._ulog_wake.set()
            return
        self._ulog_wake.clear()
        th = threading.Thread(target=self._ulog_worker_loop, name=f"ulog_worker_{self.drone}", daemon=True)
        self._ulog_worker_thread = th
        self._ulog_threads = [t for t in self._ulog_threads if t.is_alive()]
        self._ulog_threads.append(th)
        th.start()

    def _ulog_worker_loop(self):
        attempted = set()
        while True:
            with self._lock:
                self._last_ulog_pass_mono = time.monotonic()
                if self._ulog_closed or self._active is not None or self._ulog_abort.is_set():
                    return
                if self._ulog_wake.is_set():
                    self._ulog_wake.clear()
                    attempted.clear()
                next_fid = next((fid for fid in self._retryable_flight_ids_locked() if fid not in attempted), None)
                if next_fid is None:
                    if self._ulog_wake.is_set():
                        continue
                    return
                meta = self._flights.get(next_fid) or {}
                arm_t = _clean_float(meta.get("arm_wall_t"), _clean_float(meta.get("start_time"), 0.0)) or 0.0
                disarm_t = _clean_float(meta.get("disarm_wall_t"), _clean_float(meta.get("end_time"), 0.0)) or 0.0
                min_mtime_utc, max_mtime_utc, claimed_mtimes = self._mtime_bounds_for_flight_locked(
                    next_fid, arm_t, disarm_t
                )
                pre_snap = self._pre_ulog_snaps.get(next_fid) or {}
            attempted.add(next_fid)
            self._finalize_ulog_worker(
                next_fid,
                pre_snap,
                arm_t,
                disarm_t,
                min_mtime_utc=min_mtime_utc,
                max_mtime_utc=max_mtime_utc,
                exclude_log_mtimes=claimed_mtimes,
            )

    def _update_ulog_progress(self, flight_id, bytes_dl, total_size, log_id, mtime_iso):
        changed = False
        with self._lock:
            meta = self._flights.get(flight_id)
            if meta is not None and not meta.get("px4_ulog_sha256"):
                meta["px4_ulog_status"] = "pending"
                meta["px4_ulog_bytes"] = int(bytes_dl)
                if log_id is not None:
                    meta["px4_log_id"] = int(log_id)
                if mtime_iso:
                    meta["px4_log_mtime_utc"] = mtime_iso
                try:
                    self._write_meta_atomic(flight_id, meta)
                    changed = True
                except OSError as exc:
                    self._error_throttled("ulog_meta", f"{self.drone}: failed writing progress for {flight_id}: {exc}")
        if changed:
            self._notify_index_changed()

    def _finalize_ulog_worker(
        self,
        flight_id,
        pre_ulog_snap,
        arm_wall_t,
        disarm_wall_t,
        min_mtime_utc=None,
        max_mtime_utc=None,
        exclude_log_mtimes=None,
    ):
        if not self._has_ulog_source():
            return

        ulog_file, ulog_sha, ulog_size = None, None, None
        status_out = {}
        try:
            if self._ulog_resolver is not None:
                ulog_file, ulog_sha, ulog_size = self._ulog_resolver(
                    flight_id, pre_ulog_snap, arm_wall_t, disarm_wall_t
                )
            elif self.mavlink_url:
                ulog_file, ulog_sha, ulog_size = resolve_mavlink_ulog(
                    self.mavlink_url,
                    sysid=self.sysid,
                    arm_wall_t=arm_wall_t,
                    disarm_wall_t=disarm_wall_t,
                    min_mtime_utc=min_mtime_utc,
                    max_mtime_utc=max_mtime_utc,
                    exclude_log_mtimes=exclude_log_mtimes,
                    stall_s=self.ulog_stall_s,
                    min_rate_bps=self.ulog_min_rate_bps,
                    max_s=self.ulog_max_s,
                    max_bytes=self.ulog_max_bytes,
                    abort_event=self._ulog_abort,
                    progress_cb=lambda b, sz, lid, mt: self._update_ulog_progress(flight_id, b, sz, lid, mt),
                    resume=self._ulog_partial(flight_id),
                    logger=self._log,
                    status_out=status_out,
                )
                if (
                    self.ulog_crosscheck_dir is not None
                    and ulog_sha
                    and status_out.get("px4_ulog_status") == "ok"
                ):
                    cc_status = {}
                    cc_max_mtime = (
                        disarm_wall_t + MAVLINK_ULOG_POST_DISARM_S
                        if disarm_wall_t and disarm_wall_t > 0
                        else None
                    )
                    if max_mtime_utc is not None:
                        cc_max_mtime = float(max_mtime_utc) if cc_max_mtime is None else min(cc_max_mtime, float(max_mtime_utc))
                    try:
                        cc_file, cc_sha, _cc_sz = resolve_sitl_ulog(
                            self.ulog_crosscheck_dir,
                            pre_ulog_snap,
                            arm_wall_t,
                            disarm_wall_t,
                            min_mtime_utc=min_mtime_utc,
                            max_mtime_utc=cc_max_mtime,
                            postflight_wait_s=0.0,
                            logger=self._log,
                            status_out=cc_status,
                        )
                    except Exception as cc_exc:
                        self._warn(f"{self.drone}: ULog crosscheck failed for {flight_id}: {cc_exc}")
                        cc_file, cc_sha = None, None
                        cc_status["px4_ulog_status"] = "not_found"
                    cc_st = cc_status.get("px4_ulog_status")
                    if cc_st == "ok" and cc_sha == ulog_sha:
                        status_out["px4_ulog_crosscheck"] = "match"
                    elif cc_st == "ok" and cc_sha != ulog_sha:
                        status_out["px4_ulog_crosscheck"] = "mismatch"
                        status_out["px4_ulog_status"] = "error"
                        status_out["px4_ulog_retryable"] = False
                        status_out["px4_ulog_error"] = (
                            f"crosscheck SHA-256 mismatch ({cc_file}: disk {cc_sha} != mavlink {ulog_sha})"
                        )
                        ulog_sha = None
                        ulog_size = None
                        self._warn(f"{self.drone}: ULog crosscheck mismatch for {flight_id}: {status_out['px4_ulog_error']}")
                    elif cc_st == "not_stable":
                        status_out["px4_ulog_crosscheck"] = "not_stable"
                    else:
                        status_out["px4_ulog_crosscheck"] = "not_found"
        except (UlogStallError, UlogAbortedError) as exc:
            self._warn(f"{self.drone}: ULog download deferred (pending) for {flight_id}: {exc}")
            status_out["px4_ulog_status"] = "pending"
            status_out["px4_ulog_retryable"] = True
            status_out["px4_ulog_bytes"] = int(getattr(exc, "bytes_downloaded", status_out.get("px4_ulog_bytes") or 0))
            if getattr(exc, "log_id", None) is not None:
                status_out["px4_log_id"] = int(exc.log_id)
            if getattr(exc, "time_utc", None):
                status_out["px4_log_mtime_utc"] = exc.time_utc
            status_out["px4_ulog_error"] = str(exc)
        except Exception as exc:
            self._warn(f"{self.drone}: ULog SHA-256 resolution failed for {flight_id}: {exc}")
            status_out["px4_ulog_status"] = status_out.get("px4_ulog_status") or "error"
            status_out["px4_ulog_retryable"] = False
            status_out["px4_ulog_error"] = str(exc)

        ulog_status = status_out.get("px4_ulog_status")
        if not ulog_status:
            ulog_status = "ok" if ulog_sha else "not_found"
        if ulog_status != "pending":
            self._ulog_partial(flight_id).discard()

        if not ulog_sha and ulog_status != "pending":
            self._warn(f"{self.drone}: no PX4 .ulg hashed for {flight_id} (status={ulog_status})")

        updated = False
        with self._lock:
            meta = self._flights.get(flight_id)
            if meta is not None:
                meta["px4_ulog_file"] = ulog_file if ulog_sha else None
                meta["px4_ulog_sha256"] = ulog_sha
                meta["px4_ulog_size"] = ulog_size if ulog_sha else None
                meta["px4_ulog_status"] = ulog_status
                if "px4_ulog_bytes" in status_out:
                    meta["px4_ulog_bytes"] = status_out["px4_ulog_bytes"]
                elif ulog_sha and ulog_size is not None:
                    meta["px4_ulog_bytes"] = int(ulog_size)
                if "px4_ulog_download_s" in status_out:
                    meta["px4_ulog_download_s"] = status_out["px4_ulog_download_s"]
                if "px4_ulog_rate_Bps" in status_out:
                    meta["px4_ulog_rate_Bps"] = status_out["px4_ulog_rate_Bps"]
                if "px4_ulog_crosscheck" in status_out:
                    meta["px4_ulog_crosscheck"] = status_out["px4_ulog_crosscheck"]
                if status_out.get("px4_log_id") is not None or ulog_status != "pending":
                    meta["px4_log_id"] = status_out.get("px4_log_id")
                if status_out.get("px4_log_mtime_utc") or ulog_status != "pending":
                    meta["px4_log_mtime_utc"] = status_out.get("px4_log_mtime_utc")
                if "px4_ulog_ambiguous" in status_out:
                    meta["px4_ulog_ambiguous"] = bool(status_out["px4_ulog_ambiguous"])
                if "px4_ulog_error" in status_out:
                    meta["px4_ulog_error"] = status_out["px4_ulog_error"]
                elif ulog_sha:
                    meta.pop("px4_ulog_error", None)
                if "px4_ulog_retryable" in status_out:
                    meta["px4_ulog_retryable"] = bool(status_out["px4_ulog_retryable"])
                elif ulog_sha:
                    meta.pop("px4_ulog_retryable", None)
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
            self._ulog_closed = True
            self._ulog_abort.set()
            if self._active is not None:
                act = self._active
                self._active = None
                self._active_warnings.clear()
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
    from drone_interfaces.msg import DroneState, ModeCompleted, TrafficAvoidance, TrafficStatus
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
                ulog_crosscheck_dir=cli_args.ulog_crosscheck_dir,
                mavlink_url=cli_args.mavlink,
                sysid=cli_args.sysid,
                ulog_stall_s=cli_args.ulog_stall_s,
                ulog_min_rate_bps=cli_args.ulog_min_rate_Bps,
                ulog_max_s=cli_args.ulog_max_s,
                ulog_max_bytes=cli_args.ulog_max_bytes,
                on_index_changed=self._dirty.set,
                logger=self.get_logger(),
            )

            self.state_sub = self.create_subscription(
                DroneState,
                f"/{self.drone}/drone_state",
                self._on_drone_state,
                state_qos,
            )
            status_qos = QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            event_qos = QoSProfile(
                depth=10,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.create_subscription(
                TrafficStatus,
                f"/{self.drone}/traffic/status",
                self._on_traffic_status,
                status_qos,
            )
            self.create_subscription(
                TrafficAvoidance,
                f"/{self.drone}/traffic/avoidance",
                self._on_traffic_avoidance,
                event_qos,
            )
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
                f"(mavlink={cli_args.mavlink or '-'}, crosscheck_dir={cli_args.ulog_crosscheck_dir or '-'})"
            )

        def _on_companion_payload(self, payload):
            data = json.dumps(payload, separators=(",", ":"), allow_nan=False)
            if rclpy.ok():  # probe thread: SIGTERM/SIGINT shuts the context down before main() stops the probe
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

        def _on_traffic_status(self, msg):
            try:
                self.engine.process_traffic_status(msg)
            except Exception as exc:
                self._log_callback_error("traffic/status callback", exc)

        def _on_traffic_avoidance(self, msg):
            try:
                self.engine.process_traffic_avoidance(msg)
            except Exception as exc:
                self._log_callback_error("traffic/avoidance callback", exc)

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
    except Exception:
        # rclpy's SIGINT/SIGTERM handler shuts the context down from its own thread, so spin or a callback can hit
        # the invalid context ("context is not valid") instead of raising ExternalShutdownException: a clean stop
        if rclpy.ok():
            raise
    finally:
        if node.companion_probe is not None:
            node.companion_probe.stop()
        node.engine.close()
        node.engine.wait_pending_ulog(timeout=3.0)
        node.destroy_node()
        rclpy.try_shutdown()  # no-op if the signal handler already shut the context down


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
    p.add_argument(
        "--ulog-crosscheck-dir",
        default=os.environ.get("DRONEOS_ULOG_CROSSCHECK_DIR", ""),
        help="Simulation-only local PX4 log root used purely to cross-check the MAVLink .ulg SHA-256",
    )
    p.add_argument("--mavlink", default=os.environ.get("SPOOLER_MAVLINK_URL", ""), help="MAVLink endpoint for companion .ulg hash")
    p.add_argument(
        "--ulog-stall-s",
        type=float,
        default=float(os.environ.get("DRONEOS_ULOG_STALL_S", str(DEFAULT_ULOG_STALL_S))),
        help="No-progress stall timeout in seconds before marking a MAVLink ULog download pending (default 10)",
    )
    p.add_argument(
        "--ulog-min-rate-Bps",
        type=float,
        default=float(os.environ.get("DRONEOS_ULOG_MIN_RATE_BPS", str(DEFAULT_ULOG_MIN_RATE_BPS))),
        help="Minimum expected MAVLink ULog payload rate in B/s for progress-based deadline (default 20000)",
    )
    p.add_argument(
        "--ulog-max-s",
        type=float,
        default=float(os.environ.get("DRONEOS_ULOG_MAX_S", str(DEFAULT_ULOG_MAX_S))),
        help="Maximum total seconds allowed for a single MAVLink ULog download attempt (default 1800)",
    )
    p.add_argument(
        "--ulog-max-bytes",
        type=int,
        default=int(os.environ.get("DRONEOS_ULOG_MAX_BYTES", str(DEFAULT_ULOG_MAX_BYTES))),
        help="Largest PX4 .ulg downloaded over MAVLink, bytes (default 256 MiB); a larger one fails closed",
    )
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
