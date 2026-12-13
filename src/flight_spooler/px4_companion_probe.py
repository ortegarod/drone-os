#!/usr/bin/env python3
"""PX4 companion probe: firmware version, live safety params, Remote ID and logger health over local MAVLink.

Feeds drone_core's /<drone>/capabilities through /<drone>/px4_companion_status (std_msgs/String JSON,
RELIABLE + TRANSIENT_LOCAL) and, optionally, <state_dir>/px4_companion_<drone>.json.

PX4 v1.18.0 references (paths under src/ of the v1.18.0 tree):
  - AUTOPILOT_VERSION (#148) on MAV_CMD_REQUEST_MESSAGE: modules/mavlink/mavlink_main.cpp:1304-1347.
    flight_sw_version = px4_firmware_version() -> major/minor/patch in bytes 3/2/1, type in byte 0 (:1338).
    flight_custom_version = little-endian px4_firmware_version_binary() (git hash); the low 3 bytes
    carry the vendor version (:1342-1347). Reversed bytes = git hash prefix.
  - PARAM_VALUE int32 params are copied bytewise into the float field (MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE,
    modules/mavlink/mavlink_parameters.cpp:609-616).
  - Logger: v1.18 has no SDLOG_MODE=-1 any more (modules/logger/module.yaml:16-31); the logger is started unless
    SDLOG_BACKEND = 0 (module.yaml:32-44; ROMFS/px4fmu_common/init.d/rc.logging:37-58), and a stored SDLOG_MODE=-1
    is migrated to SDLOG_BACKEND=0 (lib/parameters/param_translation.cpp:154-165). SD-card logging is
    SDLOG_BACKEND bit 0, which the ULog download needs.
  - OPEN_DRONE_ID_ARM_STATUS (#12915) is streamed at 1 Hz in Onboard mode (mavlink_main.cpp:1790) but PX4 only
    relays one that a DroneCAN Remote ID module publishes (drivers/uavcan/remoteid.cpp:370-376); used when present.

Connects to the local mavlink_hub as an ad-hoc udpout client (the hub --listen port registers it as a dynamic
peer). Never sends HEARTBEAT, so it cannot mask GCS datalink loss (NAV_DLL_ACT) or offboard loss.
"""

import json
import math
import os
import struct
import threading
import time

# Wire contract: 44 safety-critical params (covers every key pinned in config/bvlos_release.json, plus the
# values drone_core, fleet_api and the Command Center use instead of their own constants). PX4 v1.18 removed
# GF_PREDICT, COM_POSCTL_NAVL, COM_POS_FS_DELAY and COM_FLTT_LOW_ACT (a removed param is never answered).
CONTRACT_PARAMS = (
    "NAV_DLL_ACT", "COM_DL_LOSS_T", "COM_FAIL_ACT_T", "COM_OBL_RC_ACT", "COM_LOW_BAT_ACT",
    "GF_ACTION", "GF_MAX_HOR_DIST", "GF_MAX_VER_DIST", "RTL_TYPE", "RTL_RETURN_ALT",
    "RTL_MIN_DIST", "RTL_CONE_ANG", "RTL_DESCEND_ALT", "RTL_LAND_DELAY",
    "EKF2_HGT_REF", "EKF2_BARO_CTRL", "EKF2_BARO_NOISE", "EKF2_NOAID_TOUT",
    "COM_ARM_WO_GPS", "COM_POS_FS_EPH", "MPC_LAND_SPEED",
    "MPC_XY_VEL_MAX", "MPC_ACC_HOR", "MPC_JERK_AUTO", "MPC_Z_VEL_MAX_UP", "MPC_ACC_DOWN_MAX",
    "NAV_TRAFF_AVOID", "NAV_TRAFF_A_HOR", "NAV_TRAFF_A_VER", "NAV_TRAFF_COLL_T", "SENS_BARO_QNH", "COM_ARM_ODID",
    # data link loss exceptions (v1.18 commander_params.yaml:454): modes in which NAV_DLL_ACT is not applied
    "COM_DLL_EXCEPT",
    # RC loss (commander_params.yaml:62, :416, :437) and the auto-disarm delay after landing (:92)
    "COM_RC_IN_MODE", "NAV_RCL_ACT", "COM_RCL_EXCEPT", "COM_DISARM_LAND",
    # battery_status.warning thresholds (lib/battery/module.yaml:146, :160, :175)
    "BAT_LOW_THR", "BAT_CRIT_THR", "BAT_EMERGEN_THR",
    # flight time limit (commander_params.yaml:642) and auto-mode cruise speed (multicopter_autonomous_params.yaml:49).
    # The remaining-flight-time Return is COM_LOW_BAT_ACT=3 on v1.18 (commander_params.yaml:156-171).
    "COM_FLT_TIME_MAX", "MPC_XY_CRUISE",
    # companion DDS participant scope (uxrce_dds_client) and the USB-attached arming check (circuit breaker)
    "UXRCE_DDS_PTCFG", "CBRK_USB_CHK",
)
# Read for health only (not published in px4_params). SDLOG_MODE is still reported (px4_sdlog_mode) for drone_core.
HEALTH_PARAMS = ("SDLOG_MODE", "SDLOG_BACKEND")
WATCHED_TYPES = ["HEARTBEAT", "AUTOPILOT_VERSION", "PARAM_VALUE", "OPEN_DRONE_ID_ARM_STATUS"]

MAVLINK_MSG_ID_AUTOPILOT_VERSION = 148
MAV_CMD_REQUEST_MESSAGE = 512
# MAV_PARAM_TYPE 1..6 = (u)int8/16/32, bytewise in the float; 9 = REAL32. PX4 uses INT32 (6) and REAL32 (9).
_INT_PARAM_TYPES = {1: "<B", 2: "<b", 3: "<H", 4: "<h", 5: "<I", 6: "<i"}

MIN_DISK_FREE_MB = 64.0
ODID_FRESH_S = 5.0
MAVLINK_FRESH_S = 5.0
# No AUTOPILOT_VERSION/PARAM_VALUE from PX4 for this long -> firmware fields go null (fail closed for the pre-flight gate).
LINK_STALE_S = 30.0


def decode_flight_sw_version(v):
    """px4_firmware_version() uint32 -> 'major.minor.patch' (None if 0/invalid)."""
    try:
        v = int(v) & 0xFFFFFFFF
    except (TypeError, ValueError):
        return None
    if v == 0:
        return None
    return f"{(v >> 24) & 0xFF}.{(v >> 16) & 0xFF}.{(v >> 8) & 0xFF}"


def decode_git_sha(custom_version):
    """flight_custom_version uint8[8] -> 10-hex lowercase git hash (top 5 bytes), or None.

    PX4 populates the top 5 bytes with the git hash and overwrites the low 3 bytes with
    fw_vendor_version (src/modules/mavlink/mavlink_main.cpp:1083-1087).
    """
    if custom_version is None:
        return None
    if isinstance(custom_version, (bytes, bytearray)):
        raw = bytes(custom_version)
    else:
        try:
            raw = bytes(int(b) & 0xFF for b in custom_version)
        except (TypeError, ValueError):
            return None
    raw = raw[:8]
    if len(raw) < 8:
        return None
    top5 = raw[3:8][::-1]
    if not any(top5):
        return None
    return top5.hex()


def decode_param_value(value, param_type):
    """PARAM_VALUE.param_value + param_type -> int or float (None if not finite)."""
    fmt = _INT_PARAM_TYPES.get(int(param_type))
    if fmt is not None:
        raw = struct.pack("<f", float(value))
        return struct.unpack(fmt, raw[: struct.calcsize(fmt)])[0]
    f = float(value)
    if not math.isfinite(f):
        return None
    return round(f, 6)


def _cstr(s):
    if isinstance(s, (bytes, bytearray)):
        s = s.decode("ascii", errors="ignore")
    return str(s or "").split("\x00", 1)[0].strip()


def disk_free_mb(path):
    try:
        st = os.statvfs(path)
    except (OSError, TypeError):
        return None
    return round(st.f_bavail * st.f_frsize / (1024.0 * 1024.0), 1)


def dir_writable(path):
    return bool(path) and os.path.isdir(path) and os.access(path, os.W_OK | os.X_OK)


class CompanionState:
    """Pure state + payload builder, fed decoded MAVLink messages."""

    def __init__(self, spool_dir, clock=time.monotonic):
        self.spool_dir = spool_dir
        self.clock = clock
        self.fw_version = None
        self.git_sha = None
        self.params = {}
        self.health_params = {}
        self.odid_rx_mono = None
        self.odid_status_ok = False
        self.odid_error = ""
        self.last_rx_mono = None
        self.mavlink_rx_mono = None

    def reset_px4_cache(self):
        """Drop cached PX4 version and params so reconnects re-read live values from the current boot."""
        self.fw_version = None
        self.git_sha = None
        self.params.clear()
        self.health_params.clear()
        self.last_rx_mono = None
        self.mavlink_rx_mono = None
        self.odid_rx_mono = None
        self.odid_status_ok = False
        self.odid_error = ""

    def clear_stale_px4_cache(self):
        """If the PX4 link has gone stale, purge cached params/version so a subsequent reconnect starts clean."""
        if self.link_stale():
            self.fw_version = None
            self.git_sha = None
            self.params.clear()
            self.health_params.clear()

    def handle(self, msg):
        t = msg.get_type()
        now = self.clock()
        if t == "HEARTBEAT":
            # MAV_AUTOPILOT_INVALID == 8 (ignore non-autopilot heartbeats on the same sysid)
            if getattr(msg, "autopilot", 12) == 8:
                return False
            self.mavlink_rx_mono = now
            return True
        if t in ("AUTOPILOT_VERSION", "PARAM_VALUE"):
            if self.last_rx_mono is not None and (now - self.last_rx_mono) > LINK_STALE_S:
                self.fw_version = None
                self.git_sha = None
                self.params.clear()
                self.health_params.clear()
        if t == "AUTOPILOT_VERSION":
            fw = decode_flight_sw_version(getattr(msg, "flight_sw_version", 0))
            if fw:
                self.fw_version = fw
            sha = decode_git_sha(getattr(msg, "flight_custom_version", None))
            if sha:
                self.git_sha = sha
            self.last_rx_mono = now
            self.mavlink_rx_mono = now
            return True
        if t == "PARAM_VALUE":
            self.mavlink_rx_mono = now
            name = _cstr(msg.param_id)
            if name not in CONTRACT_PARAMS and name not in HEALTH_PARAMS:
                return False
            val = decode_param_value(msg.param_value, msg.param_type)
            if val is None:
                return False
            (self.params if name in CONTRACT_PARAMS else self.health_params)[name] = val
            self.last_rx_mono = now
            return True
        if t == "OPEN_DRONE_ID_ARM_STATUS":
            # MAV_ODID_ARM_STATUS_GOOD_TO_ARM = 0
            self.odid_status_ok = int(getattr(msg, "status", 1)) == 0
            self.odid_error = _cstr(getattr(msg, "error", ""))
            self.odid_rx_mono = now
            self.mavlink_rx_mono = now
            return True
        return False

    def link_stale(self):
        return self.last_rx_mono is None or (self.clock() - self.last_rx_mono) > LINK_STALE_S

    def missing_params(self):
        if self.link_stale():
            return list(CONTRACT_PARAMS + HEALTH_PARAMS)
        return [p for p in CONTRACT_PARAMS + HEALTH_PARAMS
                if p not in self.params and p not in self.health_params]

    def payload(self, wall_now=None):
        now = self.clock()
        disk = disk_free_mb(self.spool_dir)
        writable = dir_writable(self.spool_dir)
        stale = self.link_stale()
        sdlog = None if stale else self.health_params.get("SDLOG_MODE")
        backend = None if stale else self.health_params.get("SDLOG_BACKEND")

        if not writable:
            logger_ok = False
            logger_reason = "spool directory missing or not writable"
        elif disk is None or disk < MIN_DISK_FREE_MB:
            logger_ok = False
            logger_reason = f"insufficient disk space ({disk} MB < {MIN_DISK_FREE_MB:g} MB)"
        elif stale:
            logger_ok = False
            logger_reason = "no PX4 data received" if self.last_rx_mono is None else "PX4 link stale"
        elif backend is None:
            logger_ok = False
            logger_reason = "PX4 SDLOG_BACKEND unknown"
        elif not int(backend) & 1:
            logger_ok = False
            logger_reason = f"PX4 SD card logging disabled (SDLOG_BACKEND={int(backend)})"
        else:
            logger_ok = True
            logger_reason = ""

        odid_fresh = self.odid_rx_mono is not None and (now - self.odid_rx_mono) <= ODID_FRESH_S
        out = {
            "px4_firmware_version": None if stale else self.fw_version,
            "px4_git_sha": None if stale else self.git_sha,
            "px4_link_ok": not stale,
            "onboard_logger_ok": logger_ok,
            "onboard_logger_reason": logger_reason,
            "onboard_disk_free_mb": disk,
            "px4_sdlog_mode": sdlog,
            "px4_sdlog_backend": backend,
            "com_arm_odid": None if stale or "COM_ARM_ODID" not in self.params else int(self.params["COM_ARM_ODID"]),
            "px4_params": (
                None
                if stale or not self.params
                else {k: self.params[k] for k in CONTRACT_PARAMS if k in self.params}
            ),
            "odid_mav_fresh": bool(odid_fresh),
            "odid_mav_status_ok": bool(odid_fresh and self.odid_status_ok),
            "odid_mav_error": self.odid_error if odid_fresh else "",
            "px4_link_age_s": None if self.last_rx_mono is None else round(now - self.last_rx_mono, 1),
            "mavlink_rx_age_s": None if self.mavlink_rx_mono is None else round(max(0.0, now - self.mavlink_rx_mono), 1),
            "stamp": round(time.time() if wall_now is None else wall_now, 3),
        }
        return out

    def fingerprint(self):
        p = self.payload(wall_now=0)
        mav_age = p.pop("mavlink_rx_age_s", None)
        p["_mavlink_fresh"] = mav_age is not None and mav_age <= MAVLINK_FRESH_S
        p.pop("px4_link_age_s", None)
        p.pop("onboard_disk_free_mb", None)
        return json.dumps(p, sort_keys=True)


class Px4CompanionProbe:
    """Background thread: requests AUTOPILOT_VERSION + params; on_payload(dict) on change or every publish period."""

    def __init__(self, mavlink_url, sysid, spool_dir, on_payload, param_period_s=10.0, publish_period_s=2.0,
                 logger=None, conn_factory=None):
        self.url = mavlink_url
        self.sysid = int(sysid)
        self.on_payload = on_payload
        self.param_period_s = float(param_period_s)
        self.publish_period_s = float(publish_period_s)
        self.log = logger
        self.conn_factory = conn_factory
        self.state = CompanionState(spool_dir)
        self._stop = threading.Event()
        self._thread = None
        self._conn = None
        self._last_fp = None

    def start(self):
        self._thread = threading.Thread(target=self._run, name="px4_companion_probe", daemon=True)
        self._thread.start()
        return self._thread

    def stop(self, timeout=2.0):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=timeout)

    def _open(self):
        if self.conn_factory is not None:
            return self.conn_factory(self.url)
        from pymavlink import mavutil

        # 246/192: probe ids (the flight_spooler ulog resolver uses 246/191).
        return mavutil.mavlink_connection(self.url, source_system=246, source_component=192, dialect="common")

    def request_version(self):
        self._conn.mav.command_long_send(
            self.sysid, 1, MAV_CMD_REQUEST_MESSAGE, 0, float(MAVLINK_MSG_ID_AUTOPILOT_VERSION), 0, 0, 0, 0, 0, 0
        )

    def request_params(self):
        for name in CONTRACT_PARAMS + HEALTH_PARAMS:
            self._conn.mav.param_request_read_send(self.sysid, 1, name.encode("ascii"), -1)

    def _emit(self, fp=None):
        self._last_fp = self.state.fingerprint() if fp is None else fp
        try:
            self.on_payload(self.state.payload())
        except Exception as exc:  # a sink error never kills the probe
            if self.log:
                self.log.warning(f"px4_companion_probe: sink error {type(exc).__name__}: {exc}")

    def poll_once(self, now, next_req, next_pub, timeout=0.2):
        """One loop step; returns (next_req, next_pub)."""
        was_stale = self.state.link_stale()
        if was_stale and (
            self.state.params or self.state.health_params or self.state.fw_version or self.state.git_sha
        ):
            self.state.clear_stale_px4_cache()
        if now >= next_req:
            if self.state.fw_version is None or self.state.git_sha is None or was_stale:
                self.request_version()
            self.request_params()
            incomplete = bool(self.state.missing_params()) or self.state.fw_version is None
            next_req = now + (min(2.0, self.param_period_s) if incomplete else self.param_period_s)
        msg = self._conn.recv_match(type=WATCHED_TYPES, blocking=True, timeout=timeout)
        while msg is not None:
            src = msg.get_srcSystem() if hasattr(msg, "get_srcSystem") else self.sysid
            if src == self.sysid:
                self.state.handle(msg)
            msg = self._conn.recv_match(type=WATCHED_TYPES, blocking=False)
        if was_stale and not self.state.link_stale() and self.state.missing_params():
            next_req = min(next_req, now + min(2.0, self.param_period_s))
        cur_fp = self.state.fingerprint()
        if cur_fp != self._last_fp or now >= next_pub:
            self._emit(fp=cur_fp)
            next_pub = now + self.publish_period_s
        return next_req, next_pub

    def _run(self):
        backoff = 1.0
        while not self._stop.is_set():
            try:
                self.state.reset_px4_cache()
                self._last_fp = None
                self._conn = self._open()
                if self.log:
                    self.log.info(f"px4_companion_probe: {self.url} sysid {self.sysid}")
                next_req = next_pub = 0.0
                while not self._stop.is_set():
                    next_req, next_pub = self.poll_once(time.monotonic(), next_req, next_pub)
                    backoff = 1.0
            except Exception as exc:
                if self.log:
                    self.log.warning(f"px4_companion_probe: {type(exc).__name__}: {exc}; retry in {backoff:.0f} s")
                self._emit()
                self._stop.wait(backoff)
                backoff = min(backoff * 2.0, 30.0)
            finally:
                if self._conn is not None:
                    try:
                        self._conn.close()
                    except Exception:
                        pass
                    self._conn = None


def write_json_atomic(path, payload):
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    tmp = f"{path}.tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(payload, f, separators=(",", ":"), allow_nan=False)
    os.replace(tmp, path)
