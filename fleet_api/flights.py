"""Flight log recorder & FAA/PX4 post-flight analyzer.

Every arm-to-disarm cycle produces:
- <id>.jsonl        — raw timestamped telemetry stream + in-window command/mode events
- <id>.report.json  — structured PX4/FAA post-flight analysis report (tracking, EKF2, sensors,
                      vibration/attitude, battery sag, failsafes, timeline, root-cause findings)
"""

import bisect
import calendar
import csv
import hashlib
import io
import itertools
import json
import logging
import math
import os
import re
import subprocess
import time
from pathlib import Path

import geofence as geomod

log = logging.getLogger("droneos.flights")

_REPO_ROOT = Path(__file__).resolve().parent.parent
_SAFE_FLIGHT_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")

SAFETY_CRITICAL_PX4_PARAMS = (
    "NAV_DLL_ACT",
    "COM_DL_LOSS_T",
    "COM_FAIL_ACT_T",
    "COM_OBL_RC_ACT",
    "COM_LOW_BAT_ACT",
    "GF_ACTION",
    "GF_MAX_HOR_DIST",
    "GF_MAX_VER_DIST",
    "RTL_TYPE",
    "RTL_RETURN_ALT",
    "EKF2_HGT_REF",
    "EKF2_BARO_CTRL",
    "EKF2_BARO_NOISE",
    "NAV_TRAFF_AVOID",
)

CSV_COLUMNS = [
    "time_utc",
    "elapsed_s",
    "arming_state",
    "nav_state",
    "landing_state",
    "latitude",
    "longitude",
    "altitude_amsl_m",
    "height_above_home_m",
    "local_x_m",
    "local_y_m",
    "local_z_m",
    "vx_mps",
    "vy_mps",
    "vz_mps",
    "roll_deg",
    "pitch_deg",
    "heading_deg",
    "gps_fix_type",
    "gps_satellites",
    "gps_hdop",
    "gps_vdop",
    "gps_eph_m",
    "gps_epv_m",
    "battery_v",
    "battery_remaining",
    "position_valid",
    "position_trusted",
    "failsafe_reasons",
    "estimator_warnings",
]


def _is_safe_id(flight_id):
    return isinstance(flight_id, str) and bool(_SAFE_FLIGHT_ID.fullmatch(flight_id)) and ".." not in flight_id


def resolve_git_sha():
    env_sha = (os.environ.get("DRONEOS_GIT_SHA") or "").strip()
    if env_sha and env_sha != "unknown":
        return env_sha
    try:
        out = subprocess.check_output(
            ["git", "-C", str(_REPO_ROOT), "rev-parse", "--short=12", "HEAD"],
            stderr=subprocess.DEVNULL,
            timeout=2,
        )
        return out.decode().strip() or "unknown"
    except Exception:
        return "unknown"


def resolve_image_digest(env_var="DRONEOS_FLEET_API_IMAGE_DIGEST"):
    val = (os.environ.get(env_var) or "").strip()
    return val if val and val != "unknown" else None


def _default_px4_params_path():
    env_path = (os.environ.get("DRONEOS_PX4_PARAMS_FILE") or "").strip()
    if env_path:
        return Path(env_path)
    bundled = Path(__file__).resolve().parent / "config" / "sim" / "px4_params.txt"
    if bundled.exists():
        return bundled
    return _REPO_ROOT / "config" / "sim" / "px4_params.txt"


def load_px4_params(params_path=None):
    p = Path(params_path) if params_path else _default_px4_params_path()
    params = {}
    raw = ""
    if p.exists():
        raw = p.read_text()
        for line in raw.splitlines():
            s = line.split("#", 1)[0].strip()
            if not s:
                continue
            parts = s.split()
            if len(parts) >= 2:
                val_str = parts[1]
                try:
                    val = int(val_str) if "." not in val_str else float(val_str)
                except ValueError:
                    val = val_str
                params[parts[0]] = val
    digest = hashlib.sha256(raw.encode()).hexdigest()[:12] if raw else None
    return params, digest


def _is_sitl(caps=None, sitl=None):
    if sitl is not None:
        return bool(sitl)
    if isinstance(caps, dict) and caps.get("sitl") is not None:
        return bool(caps.get("sitl"))
    return (os.environ.get("FLEET_API_SITL") or "").strip().lower() in ("1", "true", "yes", "on")


def _clean_manifest_body(m):
    if not isinstance(m, dict) or not m or m.get("_error"):
        return None
    src = m.get("snapshot") if isinstance(m.get("snapshot"), dict) and m["snapshot"] else m
    body = {k: v for k, v in src.items() if not str(k).startswith("_") and k != "hash"}
    return body if body else None


def _manifest_hash(m):
    if not isinstance(m, dict) or not m or m.get("_error"):
        return None
    body = _clean_manifest_body(m)
    if not body or (set(body.keys()) <= {"release"} and m.get("hash")):
        return m.get("hash")
    return hashlib.sha256(json.dumps(body, sort_keys=True, separators=(",", ":")).encode()).hexdigest()[:12]


def _snapshot_manifest(m):
    if not isinstance(m, dict) or not m or m.get("_error"):
        return None
    body = _clean_manifest_body(m) or {}
    h = _manifest_hash(m)
    if not body and not h:
        return None
    out = dict(body)
    if h:
        out["hash"] = h
    return out


def _norm_rally_points(rally_points):
    if not isinstance(rally_points, list):
        return None
    out = []
    for idx, rp in enumerate(rally_points):
        if not isinstance(rp, dict):
            continue
        item = {"name": str(rp.get("name") or f"R{idx + 1}")}
        for k in ("lat", "lon", "alt_m", "north_m", "east_m"):
            val = _f(rp.get(k))
            if val is not None:
                item[k] = val
        out.append(item)
    return out


def _not_recorded_version_stamp():
    return {
        "stamp_status": "not_recorded",
        "sitl": False,
        "git_sha": None,
        "fleet_api_image_digest": None,
        "drone_core_git_sha": None,
        "drone_core_image_digest": None,
        "drone_core_build": None,
        "container_digests": {
            "fleet_api": None,
            "drone_core": None,
        },
        "onboard_modes": [],
        "px4_params": None,
        "px4_params_sha256": None,
        "px4_params_source": "not_recorded",
        "geofence_onboard_hash": None,
        "geofence_configured_hash": None,
        "rally_points": None,
        "manifest": None,
        "onboard_backfilled": False,
        "backfilled_samples": 0,
        "px4_ulog_file": None,
        "px4_ulog_sha256": None,
        "px4_ulog_status": None,
        "px4_log_id": None,
        "px4_log_mtime_utc": None,
    }


_SYNC_SKIP_KEYS = frozenset({
    "stamp_status",
    "sync_time_keys",
    "px4_params",
    "px4_params_sha256",
    "px4_params_source",
    "container_digests",
    "onboard_modes",
    "onboard_backfilled",
    "backfilled_samples",
    "px4_ulog_file",
    "px4_ulog_sha256",
    "px4_ulog_status",
    "px4_log_id",
    "px4_log_mtime_utc",
})


def _has_recorded_stamp(ver):
    if not isinstance(ver, dict) or not ver:
        return False
    if ver.get("stamp_status") == "not_recorded":
        return False
    return any(
        ver.get(k) is not None
        for k in ("git_sha", "drone_core_git_sha", "px4_params", "geofence_onboard_hash", "manifest", "rally_points")
    )


def _merge_sync_version(existing_ver, sync_ver):
    """Keep stored flight-time version keys; fill only missing keys from sync_ver and label them as sync-time."""
    if _has_recorded_stamp(existing_ver):
        base = json.loads(json.dumps(existing_ver))
        base.setdefault("stamp_status", "flight_time")
        sync_keys = set(base.get("sync_time_keys") or [])
        if isinstance(sync_ver, dict) and _has_recorded_stamp(sync_ver):
            if base.get("px4_params") is None and sync_ver.get("px4_params") is not None:
                base["px4_params"] = dict(sync_ver["px4_params"])
                base["px4_params_sha256"] = sync_ver.get("px4_params_sha256")
                src = str(sync_ver.get("px4_params_source") or "live_px4")
                base["px4_params_source"] = src if src.startswith("sync_time") else f"sync_time:{src}"
                sync_keys.add("px4_params")
            if isinstance(sync_ver.get("container_digests"), dict):
                cd = dict(base.get("container_digests") or {})
                for ck, cv in sync_ver["container_digests"].items():
                    if cd.get(ck) is None and cv is not None:
                        cd[ck] = cv
                        sync_keys.add(f"container_digests.{ck}")
                base["container_digests"] = cd
            if not base.get("onboard_modes") and sync_ver.get("onboard_modes"):
                base["onboard_modes"] = list(sync_ver["onboard_modes"])
                sync_keys.add("onboard_modes")
            for k, v in sync_ver.items():
                if k in _SYNC_SKIP_KEYS:
                    continue
                if (k not in base or base[k] is None) and v is not None:
                    base[k] = json.loads(json.dumps(v))
                    sync_keys.add(k)
        if sync_keys:
            base["sync_time_keys"] = sorted(sync_keys)
        return base

    if isinstance(sync_ver, dict) and _has_recorded_stamp(sync_ver):
        base = json.loads(json.dumps(sync_ver))
        base["stamp_status"] = "sync_time"
        filled = {
            k for k, v in base.items()
            if k not in ("stamp_status", "sync_time_keys", "onboard_backfilled", "backfilled_samples")
            and v is not None and v != [] and v != {"fleet_api": None, "drone_core": None}
        }
        if base.get("px4_params") is not None:
            src = str(base.get("px4_params_source") or "live_px4")
            base["px4_params_source"] = src if src.startswith("sync_time") else f"sync_time:{src}"
            filled.add("px4_params")
        base["sync_time_keys"] = sorted(filled)
        return base

    return _not_recorded_version_stamp()


def build_version_stamp(
    caps=None,
    fence_st=None,
    git_sha=None,
    params_path=None,
    fleet_api_image_digest=None,
    fence_configured_hash=None,
    rally_points=None,
    manifest=None,
    sitl=None,
    onboard_backfilled=False,
    backfilled_samples=0,
    px4_ulog_file=None,
    px4_ulog_sha256=None,
    px4_ulog_status=None,
    px4_log_id=None,
    px4_log_mtime_utc=None,
):
    caps = caps or {}
    sitl_flag = _is_sitl(caps, sitl)
    live_params = caps.get("px4_params")
    if isinstance(live_params, dict) and live_params:
        # Only what PX4 actually reported: never fill gaps with the sim params file under a "live" label.
        params = {k: v for k, v in live_params.items()
                  if isinstance(k, str) and isinstance(v, (int, float, str, bool))}
        params_sha = hashlib.sha256(
            json.dumps(params, sort_keys=True, separators=(",", ":")).encode()
        ).hexdigest()[:12]
        params_source = "live_px4"
    elif sitl_flag:
        loaded_params, loaded_sha = load_px4_params(params_path)
        if loaded_params:
            params, params_sha, params_source = loaded_params, loaded_sha, "sitl_baseline"
        else:
            params, params_sha, params_source = None, None, "unavailable"
    else:
        params = None
        params_sha = None
        params_source = "unavailable"
    api_digest = fleet_api_image_digest if fleet_api_image_digest is not None else resolve_image_digest()
    dc_digest = caps.get("drone_core_image_digest") or None
    return {
        "stamp_status": "flight_time",
        "sitl": sitl_flag,
        "git_sha": git_sha or resolve_git_sha(),
        "fleet_api_image_digest": api_digest,
        "drone_core_git_sha": caps.get("drone_core_git_sha"),
        "drone_core_image_digest": dc_digest,
        "drone_core_build": caps.get("drone_core_build"),
        "container_digests": {
            "fleet_api": api_digest,
            "drone_core": dc_digest,
        },
        "onboard_modes": [m.get("name") for m in (caps.get("modes") or []) if isinstance(m, dict) and m.get("name")],
        "px4_params": params,
        "px4_params_sha256": params_sha,
        "px4_params_source": params_source,
        "geofence_onboard_hash": (fence_st or {}).get("hash") if isinstance(fence_st, dict) else None,
        "geofence_configured_hash": fence_configured_hash,
        "rally_points": _norm_rally_points(rally_points),
        "manifest": _snapshot_manifest(manifest),
        "onboard_backfilled": bool(onboard_backfilled),
        "backfilled_samples": int(backfilled_samples or 0),
        "px4_ulog_file": px4_ulog_file,
        "px4_ulog_sha256": px4_ulog_sha256,
        "px4_ulog_status": px4_ulog_status,
        "px4_log_id": px4_log_id,
        "px4_log_mtime_utc": px4_log_mtime_utc,
    }



def _hah(s):
    """A sample's height above PX4 Home in m, or None. Rows recorded before PX4 Home was used (fleet API and
    onboard recorder alike) carry it as "agl" (above the disarmed ground height)."""
    v = s.get("height_above_home")
    return v if v is not None else s.get("agl")


def _f(v, d=None):
    try:
        x = float(v)
        return d if math.isnan(x) or math.isinf(x) else x
    except (TypeError, ValueError):
        return d


def _sample_ros_stamp(sample):
    hdr = sample.get("header") if isinstance(sample, dict) else None
    st = hdr.get("stamp") if isinstance(hdr, dict) else None
    if isinstance(st, dict):
        sec = st.get("sec")
        nsec = st.get("nanosec", 0)
        if isinstance(sec, (int, float)) and sec > 0:
            return (int(sec), int(nsec or 0)), round(float(sec) + float(nsec or 0) * 1e-9, 3)
    return None, _f(sample.get("t")) if isinstance(sample, dict) else None


def _norm_sample(sample, override_t=None):
    out = dict(sample)
    t_val = override_t if override_t is not None else _f(out.get("t"), 0.0)
    out["t"] = round(float(t_val), 3)
    if out.get("heading_deg") is None and _f(out.get("compass_heading")) is not None:
        out["heading_deg"] = round(_f(out.get("compass_heading"), 0.0), 2)
    return out


def _nearest_dt(val, sorted_ts):
    if not sorted_ts or val is None:
        return float("inf")
    idx = bisect.bisect_left(sorted_ts, val)
    best = float("inf")
    if idx < len(sorted_ts):
        best = min(best, abs(sorted_ts[idx] - val))
    if idx > 0:
        best = min(best, abs(val - sorted_ts[idx - 1]))
    return best


def merge_flight_samples(cloud_samples, onboard_samples, onboard_complete=False, dedup_window_s=0.16):
    """Deduplicate and monotonically merge cloud + onboard `.jsonl` samples by timestamp `t`.

    Returns `(merged_samples, backfilled_samples_count)`.
    - Uses exact ROS `header.stamp` `(sec, nanosec)` identity when available so WebSocket arrival
      latency on cloud rows never duplicates samples recorded locally by `flight_spooler`.
    - Drops any stale post-reconnect cloud `DISARMED` sample recorded after an offline landing's
      true onboard `DISARMED` timestamp.
    """
    onboard_rows = sorted(
        [s for s in (onboard_samples or []) if isinstance(s, dict) and _f(s.get("t")) is not None],
        key=lambda s: _f(s.get("t"), 0.0),
    )
    cloud_rows = sorted(
        [s for s in (cloud_samples or []) if isinstance(s, dict) and _f(s.get("t")) is not None],
        key=lambda s: _f(s.get("t"), 0.0),
    )
    if not onboard_rows:
        return [_norm_sample(c) for c in cloud_rows], 0

    has_onboard_stamps = any(_sample_ros_stamp(s)[0] is not None for s in onboard_rows)

    if onboard_complete and onboard_rows[-1].get("arming_state") != "ARMED":
        true_disarm_t = _f(onboard_rows[-1].get("t"), 0.0)
        filtered_cloud = []
        for c in cloud_rows:
            ck, ct = _sample_ros_stamp(c)
            eff_t = ct if (has_onboard_stamps and ck is not None) else _f(c.get("t"), 0.0)
            if c.get("arming_state") != "ARMED" and eff_t > true_disarm_t + 0.5:
                continue
            filtered_cloud.append(c)
        cloud_rows = filtered_cloud

    cloud_stamps = set()
    cloud_eff_ts = []
    for c in cloud_rows:
        ck, ct = _sample_ros_stamp(c)
        if ck is not None:
            cloud_stamps.add(ck)
        eff_t = ct if (has_onboard_stamps and ck is not None) else _f(c.get("t"), 0.0)
        cloud_eff_ts.append(eff_t)
    cloud_eff_ts.sort()

    backfilled_count = 0
    onboard_stamps = set()
    onboard_ts = []
    norm_onboard = []
    for o in onboard_rows:
        ok, _ = _sample_ros_stamp(o)
        ot = _f(o.get("t"), 0.0)
        if ok is not None:
            onboard_stamps.add(ok)
        onboard_ts.append(ot)
        covered = (ok is not None and ok in cloud_stamps) or (_nearest_dt(ot, cloud_eff_ts) <= dedup_window_s)
        if not covered:
            backfilled_count += 1
        norm_onboard.append(_norm_sample(o))

    kept_cloud = []
    for c in cloud_rows:
        ck, ct = _sample_ros_stamp(c)
        eff_t = ct if (has_onboard_stamps and ck is not None) else _f(c.get("t"), 0.0)
        if (ck is not None and ck in onboard_stamps) or (_nearest_dt(eff_t, onboard_ts) <= dedup_window_s):
            continue
        kept_cloud.append(_norm_sample(c, override_t=eff_t))

    merged = sorted(kept_cloud + norm_onboard, key=lambda s: _f(s.get("t"), 0.0))
    return merged, backfilled_count


RALLY_MIN_DIST_M = 10.0   # PX4 rtl.cpp:54: safe points closer than this to Home are not used (MAX_DIST_FROM_HOME_FOR_LAND_APPROACHES)
# AMSL drift tolerance (ground AMSL at disarm minus ground AMSL at arm, same pad). DroneOS flies EKF2_HGT_REF=1
# (GNSS height reference, config/sim/px4_params.txt, config/bvlos_release.json), so EKF2's AMSL height converges to
# GNSS height; the barometer is only an aiding source whose offset EKF2 tracks with its baro bias estimator
# (PX4 v1.18 src/modules/ekf2/EKF/aid_sources/barometer/baro_height_control.cpp:107-113), so EKF2_BARO_NOISE (3.5 m)
# does not bound the AMSL reference. EKF2 fuses GNSS height with std dev max(receiver vacc, 1.5 * EKF2_GPS_P_NOISE)
# (ekf2/EKF/aid_sources/gnss/gnss_height_control.cpp:62; EKF2_GPS_P_NOISE default 0.5 m, ekf2/params_gnss.yaml:30-36).
# The arm and the disarm ground heights are two such estimates, so their difference has std dev
# sqrt(s_arm^2 + s_disarm^2): with PX4 gz SITL's vacc of 1.78 m (simulation/gz_bridge/GZBridge.cpp:714, epv) that is
# 2.52 m. Report a drift only beyond 2 std devs (5.0 m in SITL; WARNING) and call it CRITICAL beyond 3 (7.6 m in
# SITL). Inside that band the drift is GNSS height noise PX4 itself accepts (EKF2_REQ_EPV 5 m,
# ekf2/params_gnss.yaml:108-113), not an estimator fault.
AMSL_DRIFT_WARN_SIGMAS = 2.0
AMSL_DRIFT_CRIT_SIGMAS = 3.0
GNSS_VACC_PER_P_NOISE = 1.5        # gnss_height_control.cpp:62, "1.5 as a typical ratio of vacc/hacc"
EKF2_GPS_P_NOISE_DEFAULT_M = 0.5   # ekf2/params_gnss.yaml:30-36 (PX4 v1.18 default)
# Link loss to start of return/land when the flight stamp has no COM_DL_LOSS_T / COM_FAIL_ACT_T (NFR-002: <= 15 s).
# With them, the window is PX4's own timeline (link_loss_window).
LINK_LOSS_RETURN_MAX_S = 15.0
LINK_LOSS_REACTION_S = 2.0     # sampling (about 4 Hz) and PX4's mode switch on top of the COM_FAIL_ACT_T hold
DAA_ABORT_MAX_S = 3.0          # NFR-003: predicted traffic conflict to abort <= 3 s
DAA_RESPONSE_WINDOW_S = 15.0   # max window after a traffic warning to attribute a mode switch without an explicit avoidance event
# drone_core landing_state: UNKNOWN | ON_GROUND (armed, not yet taken off) | AIRBORNE | LANDED (disarmed, or touched
# down and waiting for PX4's auto-disarm). UNKNOWN is neither airborne nor landed.
_AIRBORNE = ("AIRBORNE",)
_SYSTEM_OPERATORS = frozenset({"traffic", "fleet-api", "onboard", "px4", "unknown", "detector", ""})
_SEVERITY_RANK = {"CRITICAL": 0, "WARNING": 1, "INFO": 2, "OK": 3}
_GPS_FIX_RANK = {
    "NONE": 0,
    "NO_FIX": 0,
    "UNKNOWN": 1,
    "DEAD_RECKONING": 2,
    "EXTRAPOLATED": 2,
    "2D": 3,
    "3D": 4,
    "DGPS": 5,
    "SBAS": 5,
    "RTK_FLOAT": 6,
    "RTK_FIXED": 7,
}


def _landed(s):
    return s.get("landing_state") in ("LANDED", "ON_GROUND") or s.get("arming_state") == "DISARMED"


def link_loss_window(params):
    """(limit_s, basis): how long after the first sample flagged gcs_connection_lost a link-loss Return/Land may
    start. PX4 sets that flag COM_DL_LOSS_T after the last GCS heartbeat (Commander.cpp:3031-3037), then holds
    COM_FAIL_ACT_T when that is > 0.1 s (failsafe/framework.cpp:350-366) before the action, so from the flag the
    window is COM_FAIL_ACT_T + LINK_LOSS_REACTION_S. Without both stamped params: LINK_LOSS_RETURN_MAX_S."""
    p = params if isinstance(params, dict) else {}
    loss_t, fail_t = _f(p.get("COM_DL_LOSS_T")), _f(p.get("COM_FAIL_ACT_T"))
    if isinstance(p.get("COM_DL_LOSS_T"), bool) or isinstance(p.get("COM_FAIL_ACT_T"), bool):
        loss_t = fail_t = None
    if loss_t is None or fail_t is None or loss_t < 0 or fail_t < 0:
        return LINK_LOSS_RETURN_MAX_S, (f"{LINK_LOSS_RETURN_MAX_S:g} s: COM_DL_LOSS_T/COM_FAIL_ACT_T "
                                        "not in the flight stamp")
    hold = fail_t if fail_t > 0.1 else 0.0
    return hold + LINK_LOSS_REACTION_S, (f"{hold + LINK_LOSS_REACTION_S:g} s: PX4 declares the link lost "
                                         f"{loss_t:g} s after the last heartbeat (COM_DL_LOSS_T), then holds "
                                         f"{hold:g} s (COM_FAIL_ACT_T), plus {LINK_LOSS_REACTION_S:g} s")


def _event_time_s(e):
    if not isinstance(e, dict):
        return None
    t = _f(e.get("t"))
    if t is not None:
        return t
    raw = e.get("time")
    if isinstance(raw, (int, float)):
        return _f(raw)
    if isinstance(raw, str):
        s = raw.strip()
        if s.endswith("Z"):
            body = s[:-1]
            frac = 0.0
            if "." in body:
                body, frac_str = body.split(".", 1)
                if frac_str.isdigit():
                    frac = float("0." + frac_str)
                else:
                    return None
            try:
                return float(calendar.timegm(time.strptime(body, "%Y-%m-%dT%H:%M:%S"))) + frac
            except ValueError:
                return None
    return None


def _has_valid_local_xy(s):
    return (
        isinstance(s, dict)
        and s.get("position_valid") is not False
        and _f(s.get("local_x")) is not None
        and _f(s.get("local_y")) is not None
    )


def _has_valid_latlon(s):
    if not isinstance(s, dict) or s.get("global_position_valid") is False:
        return False
    lat, lon = _f(s.get("latitude")), _f(s.get("longitude"))
    return lat is not None and lon is not None and not (lat == 0.0 and lon == 0.0)


def _horizontal_offset_m(start_s, end_s):
    if _has_valid_local_xy(start_s) and _has_valid_local_xy(end_s):
        return (_f(end_s["local_x"]) - _f(start_s["local_x"]), _f(end_s["local_y"]) - _f(start_s["local_y"]))
    if _has_valid_latlon(start_s) and _has_valid_latlon(end_s):
        return geomod.to_ne(
            (_f(start_s["latitude"]), _f(start_s["longitude"])),
            _f(end_s["latitude"]),
            _f(end_s["longitude"]),
        )
    return None


def _distance_to_rally_m(end_s, rp, home=None):
    if not isinstance(rp, dict):
        return None
    rplat, rplon = _f(rp.get("lat")), _f(rp.get("lon"))
    if _has_valid_latlon(end_s) and rplat is not None and rplon is not None:
        dn, de = geomod.to_ne((rplat, rplon), _f(end_s["latitude"]), _f(end_s["longitude"]))
        return math.hypot(dn, de)
    if _has_valid_local_xy(end_s):
        xe, ye = _f(end_s["local_x"]), _f(end_s["local_y"])
        rpn = _f(rp.get("north_m") if rp.get("north_m") is not None else rp.get("north"))
        rpe = _f(rp.get("east_m") if rp.get("east_m") is not None else rp.get("east"))
        if rpn is not None and rpe is not None:
            return math.hypot(xe - rpn, ye - rpe)
        if home is not None and rplat is not None and rplon is not None:
            rpn, rpe = geomod.to_ne(home, rplat, rplon)
            return math.hypot(xe - rpn, ye - rpe)
    return None


def _is_link_loss_sample(s):
    if not isinstance(s, dict):
        return False
    if s.get("gcs_connection_lost") is True:
        return True
    for r in s.get("failsafe_reasons") or ():
        rl = str(r).lower()
        if "gcs_connection_lost" in rl or "data_link" in rl or "dl_loss" in rl:
            return True
    return False


def classify_bvlos_events(samples, ver=None, events=None):
    """BVLOS waiver events, each a finding with a stable "code":
    link_loss_failsafe         GCS/data link lost in flight: Hold -> Return/Land latency and touchdown check
    geofence_breach_rtl        PX4 flagged a fence breach (failsafe geofence_*) and flew Return/Land/Descend
    rally_point_landing        AUTO_RTL ended landed > 10 m from Home: checked against recorded Rally Points
    gps_loss_controlled_descent GPS fix lost in the air and PX4 came down in AUTO_DESCEND
    Severity INFO when PX4 handled it within limits, WARNING/CRITICAL when delayed, unverified or unanswered."""
    out = []
    if not samples:
        return out
    params = (ver or {}).get("px4_params") or {}
    ll_limit_s, ll_basis = link_loss_window(params)
    rtl_alt = _f(params.get("RTL_RETURN_ALT"))
    raw_gf_act = params.get("GF_ACTION")
    try:
        gf_action = int(raw_gf_act) if raw_gf_act is not None and not isinstance(raw_gf_act, bool) else None
    except (TypeError, ValueError):
        gf_action = None
    last = samples[-1]
    ended_landed = _landed(last)
    t_first = _f(samples[0].get("t"), 0.0)
    land_cmd_ts = [
        _event_time_s(e)
        for e in (events or [])
        if isinstance(e, dict) and e.get("command") == "land" and e.get("ok") is not False and _event_time_s(e) is not None
    ]

    def idx(pred, start=0):
        return next((i for i in range(start, len(samples)) if pred(samples[i])), None)

    # 1. GCS / data-link loss -> Hold -> Return / Land -> Touchdown
    il = idx(_is_link_loss_sample)
    if il is not None:
        t_loss = _f(samples[il].get("t"), t_first)
        iloit = idx(lambda s: s.get("nav_state") == "AUTO_LOITER" and not _landed(s), il)
        dt_loiter = round(max(0.0, _f(samples[iloit].get("t"), t_loss) - t_loss), 2) if iloit is not None else None

        iret = None
        loss_cleared_and_flew_mission = False
        for j in range(il, len(samples)):
            sj = samples[j]
            cur_loss = _is_link_loss_sample(sj)
            prev_loss = _is_link_loss_sample(samples[j - 1]) if j > il else True
            nav = sj.get("nav_state")
            if not cur_loss and nav not in ("AUTO_LOITER", "AUTO_RTL", "AUTO_LAND", "AUTO_DESCEND"):
                loss_cleared_and_flew_mission = True
            if _landed(sj) or loss_cleared_and_flew_mission:
                continue
            if nav == "AUTO_RTL":
                iret = j
                break
            if nav == "AUTO_LAND":
                tj = _f(sj.get("t"), t_loss)
                manual_land = any(abs(lt - tj) <= 3.0 for lt in land_cmd_ts)
                if not manual_land and (cur_loss or (prev_loss and j > il and samples[j - 1].get("nav_state") == "AUTO_LOITER")):
                    iret = j
                    break

        loiter_note = f"; AUTO_LOITER after {dt_loiter:.1f} s" if dt_loiter is not None else ""
        if iret is None:
            out.append({
                "code": "link_loss_failsafe",
                "severity": "CRITICAL",
                "subsystem": "Lost-link failsafe (PX4 onboard, NAV_DLL_ACT)",
                "title": "Link loss without failsafe return or landing",
                "detail": f"GCS/data link lost at +{t_loss - t_first:.1f} s{loiter_note}; no failsafe AUTO_RTL or AUTO_LAND followed.",
                "recommendation": "Check NAV_DLL_ACT, COM_DL_LOSS_T, and COM_FAIL_ACT_T, and confirm no mission overrides PX4 failsafe.",
            })
        else:
            ret_mode = samples[iret].get("nav_state")
            dt_ret = round(max(0.0, _f(samples[iret].get("t"), t_loss) - t_loss), 2)
            touched_down = any(_landed(s) for s in samples[iret:])
            td_note = "touched down" if touched_down else "did not touch down before end of log"
            if dt_ret > ll_limit_s:
                out.append({
                    "code": "link_loss_failsafe",
                    "severity": "WARNING",
                    "subsystem": "Lost-link failsafe (PX4 onboard, NAV_DLL_ACT)",
                    "title": f"Link-loss {ret_mode} started {dt_ret:.1f} s after loss (> {ll_limit_s:g} s limit)",
                    "detail": f"GCS/data link lost at +{t_loss - t_first:.1f} s{loiter_note}; {ret_mode} after {dt_ret:.1f} s; "
                              f"{td_note}. Limit {ll_basis}.",
                    "recommendation": "Check COM_DL_LOSS_T and COM_FAIL_ACT_T and whether a mode change delayed PX4's failsafe.",
                })
            elif not touched_down:
                out.append({
                    "code": "link_loss_failsafe",
                    "severity": "WARNING",
                    "subsystem": "Lost-link failsafe (PX4 onboard, NAV_DLL_ACT)",
                    "title": f"Link-loss {ret_mode} started {dt_ret:.1f} s after loss (not landed at end of log)",
                    "detail": f"GCS/data link lost at +{t_loss - t_first:.1f} s{loiter_note}; {ret_mode} after {dt_ret:.1f} s; {td_note}.",
                    "recommendation": "Inspect the onboard log to confirm touchdown and disarm completed.",
                })
            else:
                out.append({
                    "code": "link_loss_failsafe",
                    "severity": "INFO",
                    "subsystem": "Lost-link failsafe (PX4 onboard, NAV_DLL_ACT)",
                    "title": f"Link loss handled: {ret_mode} {dt_ret:.1f} s after loss and touched down",
                    "detail": f"GCS/data link lost at +{t_loss - t_first:.1f} s{loiter_note}; {ret_mode} after {dt_ret:.1f} s; {td_note}.",
                    "recommendation": "Keep NAV_DLL_ACT, COM_DL_LOSS_T, and COM_FAIL_ACT_T pinned in the release config.",
                })

    # 2. Geofence breach -> Return / Land / Descend
    ib = idx(lambda s: any("geofence" in str(r) for r in (s.get("failsafe_reasons") or [])))
    if ib is not None:
        ir = idx(lambda s: s.get("nav_state") in ("AUTO_RTL", "AUTO_LAND", "AUTO_DESCEND"), ib)
        if ir is not None:
            mode = samples[ir].get("nav_state")
            t_react = round(max(0.0, _f(samples[ir].get("t"), 0.0) - _f(samples[ib].get("t"), 0.0)), 2)
            agls_after = [_f(_hah(s)) for s in samples[ir:] if _f(_hah(s)) is not None]
            peak = max(agls_after) if agls_after else None
            differs = (
                (gf_action == 3 and mode != "AUTO_RTL")
                or (gf_action == 5 and mode not in ("AUTO_LAND", "AUTO_DESCEND"))
                or (gf_action is not None and gf_action not in (3, 5))
            )
            sev = "INFO" if (ended_landed and not differs) else "WARNING"
            mismatch_note = f" (differs from recorded GF_ACTION={gf_action})" if differs else ""
            peak_note = (
                f"; peak {peak:.1f} m above Home" + (f" (RTL_RETURN_ALT {rtl_alt:g} m)" if (rtl_alt is not None and mode == "AUTO_RTL") else "")
                if peak is not None else ""
            )
            out.append({
                "code": "geofence_breach_rtl",
                "severity": sev,
                "subsystem": "Geofence (PX4 onboard, GF_ACTION)",
                "title": f"Geofence breach handled: PX4 switched to {mode} {t_react:.1f} s after the breach"
                         + mismatch_note
                         + (" and landed" if ended_landed else " (not landed at end of log)"),
                "detail": f"Breach flagged at +{_f(samples[ib].get('t'), 0.0) - t_first:.1f} s{peak_note}.",
                "recommendation": (
                    f"Verify why PX4 entered {mode} instead of the configured GF_ACTION={gf_action} (3 = Return, 5 = Land)."
                    if differs else
                    "Keep GF_ACTION set to 3 (Return) or 5 (Land) and confirm the onboard fence remains synced."
                ),
            })
        else:
            out.append({
                "code": "geofence_breach_rtl",
                "severity": "CRITICAL",
                "subsystem": "Geofence (PX4 onboard, GF_ACTION)",
                "title": "Geofence breach without return or landing",
                "detail": "PX4 flagged a fence breach but the log never shows AUTO_RTL, AUTO_LAND, or AUTO_DESCEND.",
                "recommendation": "Check GF_ACTION (3 = Return or 5 = Land) and verify the onboard fence upload.",
            })

    # 3. RTL that landed away from Home -> check against recorded Rally Points
    ir = idx(lambda s: s.get("nav_state") == "AUTO_RTL")
    if ir is not None and ended_landed:
        start_cands = [
            s for s in samples[: ir + 1]
            if (_landed(s) or _f(_hah(s), 99.0) <= 2.0) and (_has_valid_local_xy(s) or _has_valid_latlon(s))
        ]
        start_pos = start_cands[0] if start_cands else (samples[0] if (_has_valid_local_xy(samples[0]) or _has_valid_latlon(samples[0])) else None)
        valid_end = [
            s for s in samples[ir:]
            if (_landed(s) or _f(_hah(s), 99.0) <= 2.0) and (_has_valid_local_xy(s) or _has_valid_latlon(s))
        ]
        off = _horizontal_offset_m(start_pos, valid_end[-1]) if (start_pos is not None and valid_end) else None
        if off is not None:
            end_pos = valid_end[-1]
            d_home = math.hypot(off[0], off[1])
            if d_home > RALLY_MIN_DIST_M:
                agls_rtl = [_f(_hah(s)) for s in samples[ir:] if _f(_hah(s)) is not None]
                peak = max(agls_rtl) if agls_rtl else None
                peak_txt = (
                    f"AUTO_RTL climbed to {peak:.1f} m above Home"
                    + (f" (RTL_RETURN_ALT {rtl_alt:g} m)" if rtl_alt is not None else "")
                    if peak is not None else "AUTO_RTL completed"
                )
                rallies = (ver or {}).get("rally_points")
                home_ll = next((geomod.home_of(s) for s in samples if geomod.home_of(s) is not None), None)
                if rallies is None:
                    out.append({
                        "code": "rally_point_landing",
                        "severity": "WARNING",
                        "subsystem": "Return / Rally Points (RTL_TYPE 0)",
                        "title": f"RTL landed {d_home:.1f} m from Home: landing spot not verified",
                        "detail": f"{peak_txt}; touchdown {d_home:.1f} m from Home, and no rally points were recorded in the flight stamp (landing spot not verified).",
                        "recommendation": "Ensure the flight stamp records active rally points at takeoff and verify the landing spot.",
                    })
                else:
                    dists = [(rp.get("name") or f"R{i + 1}", _distance_to_rally_m(end_pos, rp, home=home_ll))
                             for i, rp in enumerate(rallies)]
                    known = [(n, d) for n, d in dists if d is not None]
                    if rallies and not known:
                        out.append({
                            "code": "rally_point_landing",
                            "severity": "WARNING",
                            "subsystem": "Return / Rally Points (RTL_TYPE 0)",
                            "title": f"RTL landed {d_home:.1f} m from Home: landing spot not verified",
                            "detail": f"{peak_txt}; touchdown {d_home:.1f} m from Home, but coordinates could not be matched to recorded rally points (landing spot not verified).",
                            "recommendation": "Verify GPS/home coordinates and rally-point positions.",
                        })
                    elif known and min(known, key=lambda x: x[1])[1] <= RALLY_MIN_DIST_M:
                        best_name, best_d = min(known, key=lambda x: x[1])
                        out.append({
                            "code": "rally_point_landing",
                            "severity": "INFO",
                            "subsystem": "Return / Rally Points (RTL_TYPE 0)",
                            "title": f"RTL landed at rally point {best_name} ({d_home:.1f} m from Home, {best_d:.1f} m from {best_name})",
                            "detail": f"{peak_txt} and touched down within {best_d:.1f} m of recorded rally point {best_name} ({d_home:.1f} m from Home).",
                            "recommendation": "Confirm the backup landing pad is clear before the next flight.",
                        })
                    else:
                        dist_txt = ", ".join(f"{n} {d:.1f} m" for n, d in known) if known else "0 rally points configured"
                        out.append({
                            "code": "rally_point_landing",
                            "severity": "CRITICAL",
                            "subsystem": "Return / Rally Points (RTL_TYPE 0)",
                            "title": f"RTL landed away from Home and every rally point ({d_home:.1f} m from Home)",
                            "detail": f"{peak_txt}, but landed away from Home and every rally point ({d_home:.1f} m from Home; rally distances: {dist_txt}).",
                            "recommendation": "Investigate why the aircraft touched down outside Home and all configured rally pads.",
                        })
        else:
            has_gps_loss = any(
                s.get("gps_fix_type") == "NONE" or (s.get("gps_satellites_used") is not None and int(s.get("gps_satellites_used") or 0) == 0)
                for s in samples
            )
            if not has_gps_loss:
                out.append({
                    "code": "rally_point_landing",
                    "severity": "WARNING",
                    "subsystem": "Return / Rally Points (RTL_TYPE 0)",
                    "title": "RTL touchdown position unknown: landing spot not verified",
                    "detail": "AUTO_RTL ended landed, but valid takeoff or touchdown horizontal coordinates were unavailable (landing spot not verified).",
                    "recommendation": "Verify local/global position telemetry on ground at arm and disarm.",
                })

    # 4. GPS lost in the air -> AUTO_DESCEND
    def gps_lost(s):
        return s.get("gps_fix_type") == "NONE" or (s.get("gps_satellites_used") is not None and int(s.get("gps_satellites_used") or 0) == 0)

    ig = idx(lambda s: gps_lost(s) and (_f(_hah(s), 0.0) > 2.0 or s.get("landing_state") in _AIRBORNE))
    if ig is not None:
        loss_agl = _f(_hah(samples[ig]), 0.0)
        idsc = idx(lambda s: s.get("nav_state") == "AUTO_DESCEND", ig)
        if idsc is not None:
            itd = idx(lambda s: _landed(s) or _f(_hah(s), 99.0) < 0.6, idsc)
            peak_after = max(_f(_hah(s), 0.0) for s in samples[ig:])
            runaway = peak_after - loss_agl
            t0 = _f(samples[ig].get("t"), 0.0)
            if itd is not None:
                a0, a1 = _f(_hah(samples[idsc]), 0.0), _f(_hah(samples[itd]), 0.0)
                dt = max(0.1, _f(samples[itd].get("t"), 0.0) - _f(samples[idsc].get("t"), 0.0))
                rate = (a0 - a1) / dt
                ok = ended_landed and runaway <= 2.0 and 0.3 <= rate <= 1.5
                out.append({"code": "gps_loss_controlled_descent", "severity": "INFO" if ok else "WARNING",
                            "subsystem": "Navigation / GPS loss (EKF2 baro height, AUTO_DESCEND)",
                            "title": f"GPS lost at {loss_agl:.1f} m above Home: AUTO_DESCEND at {rate:.2f} m/s to touchdown",
                            "detail": f"AUTO_DESCEND {(_f(samples[idsc].get('t'), 0.0) - t0):.1f} s after GPS loss; "
                                      f"climb after loss {max(0.0, runaway):.2f} m; touchdown {(_f(samples[itd].get('t'), 0.0) - t0):.1f} s after loss"
                                      + ("; disarmed." if last.get("arming_state") == "DISARMED" else "."),
                            "recommendation": "Controlled barometric descent completed within descent-rate and altitude bounds." if ok else
                                              "Check EKF2_HGT_REF=1, EKF2_BARO_CTRL=1, MPC_LAND_SPEED and the descent profile."})
            else:
                out.append({"code": "gps_loss_controlled_descent", "severity": "CRITICAL",
                            "subsystem": "Navigation / GPS loss (EKF2 baro height, AUTO_DESCEND)",
                            "title": f"GPS lost at {loss_agl:.1f} m above Home: AUTO_DESCEND did not reach the ground in the log",
                            "detail": "PX4 entered AUTO_DESCEND but the log ends before touchdown.",
                            "recommendation": "Check the onboard log (.ulg) for the rest of the descent."})
        elif not ended_landed or max(_f(_hah(s), 0.0) for s in samples[ig:]) > 2.0:
            out.append({"code": "gps_loss_controlled_descent", "severity": "CRITICAL",
                        "subsystem": "Navigation / GPS loss (EKF2 baro height, AUTO_DESCEND)",
                        "title": f"GPS lost at {loss_agl:.1f} m above Home without AUTO_DESCEND",
                        "detail": "GPS fix went to NONE in the air and PX4 never entered AUTO_DESCEND.",
                        "recommendation": "Check COM_POS_FS_* and EKF2_NOAID_TOUT."})
    return out


DAA_EVENTS = (
    "traffic_alert",
    "traffic_warning_cleared",
    "traffic_avoidance_triggered",
    "traffic_avoidance_escalating",
    "traffic_avoidance_cleared",
    "traffic_avoidance_alert",
    "landing_zone_occupied",
)
DAA_ACTIONS = ("HOLD", "DESCEND_HOLD", "LAND", "RTL", "ALERT_ONLY")


def _norm_icao(v):
    return re.sub(r"[^0-9a-f]", "", str(v or "").lower())


def daa_summary(events, samples=None):
    """Detect-and-avoid audit for one flight from its command-log events: counts, closest aircraft,
    per-warning action/datum/warning_time/response_time check + measured delay, and a compact timeline."""
    all_evs = [e for e in (events or []) if isinstance(e, dict)]
    evs = [e for e in all_evs if e.get("command") in DAA_EVENTS]
    alerts = [e for e in evs if e.get("command") == "traffic_alert"]
    caution = [e for e in alerts if (e.get("args") or {}).get("tier") == "caution"]
    warning = [e for e in alerts if (e.get("args") or {}).get("tier") == "warning"]
    avoid_all = [e for e in evs if e.get("command") == "traffic_avoidance_triggered"]
    avoid_ok = [e for e in avoid_all if e.get("ok") is not False]
    alert_only_ok = [e for e in evs if e.get("command") == "traffic_avoidance_alert" and e.get("ok") is not False]
    lz = [e for e in evs if e.get("command") == "landing_zone_occupied"]
    ranges = [_f((e.get("args") or {}).get("range_m")) for e in alerts + avoid_all if _f((e.get("args") or {}).get("range_m")) is not None]
    icaos = sorted({str((e.get("args") or {}).get("icao")) for e in alerts + avoid_all if (e.get("args") or {}).get("icao")})
    timeline = []
    for e in evs:
        a = e.get("args") or {}
        kind = {"traffic_alert": "traffic_conflict_warning" if a.get("tier") == "warning" else "traffic_advisory"}.get(e["command"], e["command"])
        item = {
            "time": e.get("time"),
            "event": kind,
            "icao": a.get("icao"),
            "callsign": a.get("callsign"),
            "tier": a.get("tier"),
            "alt_datum": a.get("alt_datum"),
            "range_m": a.get("range_m"),
            "action": a.get("action"),
            "message": e.get("message"),
        }
        timeline.append(item)

    sample_rows = sorted(
        [s for s in (samples or []) if isinstance(s, dict) and _f(s.get("t")) is not None],
        key=lambda s: _f(s.get("t"), 0.0),
    )
    sample_ts = [_f(s["t"], 0.0) for s in sample_rows]
    land_cmd_ts = [
        _event_time_s(e)
        for e in all_evs
        if e.get("command") == "land" and e.get("ok") is not False and _event_time_s(e) is not None
    ]

    warning_indexed = [(idx_e, e) for idx_e, e in enumerate(all_evs) if e.get("command") == "traffic_alert" and (e.get("args") or {}).get("tier") == "warning"]
    avoid_ok_indexed = [(idx_e, e) for idx_e, e in enumerate(all_evs) if e.get("command") == "traffic_avoidance_triggered" and e.get("ok") is not False]
    alert_only_indexed = [(idx_e, e) for idx_e, e in enumerate(all_evs) if e.get("command") == "traffic_avoidance_alert" and e.get("ok") is not False]
    # Onboard avoidance episodes: from an accepted manoeuvre to drone_core's CLEARED event for the same aircraft (or
    # the end of the flight). drone_core keeps manoeuvring and locks out commands meanwhile, so a warning raised
    # inside an episode for that aircraft is already answered.
    cleared = [(_norm_icao((e.get("args") or {}).get("icao")), _event_time_s(e))
               for e in all_evs if e.get("command") == "traffic_avoidance_cleared"]
    episodes = []
    for _, a in avoid_ok_indexed:
        a_icao, a_t = _norm_icao((a.get("args") or {}).get("icao")), _event_time_s(a)
        if a_t is None:
            continue
        ends = [c_t for c_icao, c_t in cleared if c_t is not None and c_t >= a_t and (not c_icao or not a_icao or c_icao == a_icao)]
        episodes.append((a_icao, a_t, min(ends) if ends else math.inf, a))
    responses = []
    for w_pos, w in warning_indexed:
        w_args = w.get("args") or {}
        w_icao = _norm_icao(w_args.get("icao"))
        w_t = _event_time_s(w)
        avoid_delay = None
        avoid_matched = False
        matched_action = None
        matched_datum = w_args.get("alt_datum")

        for ep_icao, ep_start, ep_end, ep in episodes:
            if w_t is None or (w_icao and ep_icao and w_icao != ep_icao) or not (ep_start <= w_t <= ep_end):
                continue
            ep_args = ep.get("args") or {}
            avoid_matched, avoid_delay = True, 0.0
            matched_action = ep_args.get("action") or matched_action
            matched_datum = ep_args.get("alt_datum") or matched_datum
            break

        for a_pos, a in avoid_ok_indexed:
            if avoid_delay == 0.0:
                break
            a_args = a.get("args") or {}
            a_icao = _norm_icao(a_args.get("icao"))
            if w_icao and a_icao and w_icao != a_icao:
                continue
            a_t = _event_time_s(a)
            if w_t is not None and a_t is not None:
                if a_t >= w_t - 1.0:
                    d = round(max(0.0, a_t - w_t), 2)
                    if avoid_delay is None or d < avoid_delay:
                        avoid_delay = d
                        matched_action = a_args.get("action") or matched_action
                        matched_datum = a_args.get("alt_datum") or matched_datum
                    avoid_matched = True
            elif a_pos > w_pos:
                avoid_matched = True
                matched_action = a_args.get("action") or matched_action
                matched_datum = a_args.get("alt_datum") or matched_datum

        if not avoid_matched:
            for ao_pos, ao in alert_only_indexed:
                ao_args = ao.get("args") or {}
                ao_icao = _norm_icao(ao_args.get("icao"))
                if not ao_icao or (w_icao and ao_icao != w_icao):
                    continue
                ao_t = _event_time_s(ao)
                if w_t is not None and ao_t is not None:
                    if ao_t >= w_t - 1.0:
                        d = round(max(0.0, ao_t - w_t), 2)
                        if avoid_delay is None or d < avoid_delay:
                            avoid_delay = d
                            matched_action = "ALERT_ONLY"
                            matched_datum = ao_args.get("alt_datum") or matched_datum
                        avoid_matched = True
                elif ao_pos > w_pos:
                    avoid_matched = True
                    matched_action = "ALERT_ONLY"
                    matched_datum = ao_args.get("alt_datum") or matched_datum

        nav_delay = None
        nav_matched = False
        nav_action = None
        if w_t is not None and sample_rows and (sample_ts[0] - 300.0) <= w_t <= (sample_ts[-1] + 300.0):
            for k, st in enumerate(sample_ts):
                if st < w_t:
                    continue
                dt = round(max(0.0, st - w_t), 2)
                if dt > DAA_RESPONSE_WINDOW_S:
                    break
                cur_s = sample_rows[k]
                cur_nav = cur_s.get("nav_state")
                prev_nav = sample_rows[k - 1].get("nav_state") if k > 0 else None
                if cur_nav not in ("AUTO_RTL", "AUTO_LAND", "AUTO_LOITER") or cur_nav == prev_nav:
                    continue
                if _landed(cur_s):
                    continue
                if cur_nav == "AUTO_LAND" and any(abs(lt - st) <= 3.0 for lt in land_cmd_ts):
                    continue
                nav_matched = True
                nav_delay = dt
                nav_action = {"AUTO_RTL": "RTL", "AUTO_LAND": "LAND", "AUTO_LOITER": "HOLD"}.get(cur_nav, cur_nav)
                break

        answered = avoid_matched or nav_matched
        if nav_delay is not None and avoid_delay is not None:
            delay_s = min(nav_delay, avoid_delay)
        else:
            delay_s = nav_delay if nav_delay is not None else avoid_delay
        final_action = matched_action or (nav_action if nav_matched else None)
        responses.append({
            "time": w.get("time"),
            "warning_time": w.get("time"),
            "icao": w_args.get("icao"),
            "alt_datum": matched_datum or "unknown",
            "action": final_action,
            "answered": answered,
            "delay_s": delay_s,
            "response_time_s": delay_s,
        })

    unanswered_n = sum(1 for r in responses if not r["answered"])
    delays = [r["delay_s"] for r in responses if r["answered"] and r["delay_s"] is not None]
    max_delay_s = round(max(delays), 2) if delays else None
    if warning:
        recovered = unanswered_n == 0
    elif avoid_ok or alert_only_ok:
        recovered = True
    else:
        recovered = None

    return {
        "caution_alerts": len(caution),
        "warning_alerts": len(warning),
        "avoidance_triggered": len(avoid_ok),
        "landing_zone_occupied": len(lz),
        "aircraft": icaos,
        "closest_range_m": round(min(ranges), 1) if ranges else None,
        "recovered": recovered,
        "unanswered_warnings": unanswered_n,
        "max_response_delay_s": max_delay_s,
        "warning_responses": responses,
        "timeline": timeline,
    }


def daa_findings(d):
    out = []
    if d["avoidance_triggered"]:
        t = next((x for x in d["timeline"] if x["event"] == "traffic_avoidance_triggered"), {})
        act_label = t.get("action") or "DESCEND_HOLD"
        datum_note = f", datum {t['alt_datum']}" if t.get("alt_datum") else ""
        out.append({"code": "traffic_avoidance_triggered", "severity": "INFO", "subsystem": "Detect-and-avoid (onboard drone_core)",
                    "title": f"Traffic avoidance: drone executed {act_label} ({t.get('callsign') or t.get('icao') or 'surveillance'} at {t.get('range_m')} m{datum_note})",
                    "detail": f"{d['avoidance_triggered']} avoidance event(s); closest aircraft {d['closest_range_m']} m.",
                    "recommendation": "Review the conflicting aircraft track before the next flight."})
    if d["warning_alerts"]:
        unans = int(d.get("unanswered_warnings") or 0)
        max_delay = _f(d.get("max_response_delay_s"))
        if not d.get("recovered") or unans > 0:
            out.append({
                "code": "traffic_conflict_warning",
                "severity": "CRITICAL",
                "subsystem": "Detect-and-avoid (ADS-B)",
                "title": f"Unanswered traffic conflict warning: {unans or d['warning_alerts']}/{d['warning_alerts']} warning(s) without response (closest {d['closest_range_m']} m)",
                "detail": f"{d['warning_alerts']} warning and {d['caution_alerts']} caution alert(s). No avoidance or post-warning manoeuvre followed.",
                "recommendation": "Check onboard traffic_bridge, drone_core, and PX4 traffic parameters.",
            })
        elif max_delay is not None and max_delay > DAA_ABORT_MAX_S:
            out.append({
                "code": "traffic_conflict_warning",
                "severity": "WARNING",
                "subsystem": "Detect-and-avoid (ADS-B)",
                "title": f"Traffic conflict warning answered in {max_delay:.1f} s (> {DAA_ABORT_MAX_S:g} s target, closest {d['closest_range_m']} m)",
                "detail": f"{d['warning_alerts']} warning and {d['caution_alerts']} caution alert(s); response delay {max_delay:.1f} s exceeded {DAA_ABORT_MAX_S:g} s.",
                "recommendation": "Inspect onboard traffic detection and command execution latency.",
            })
        else:
            delay_note = f" in {max_delay:.1f} s" if max_delay is not None else ""
            out.append({
                "code": "traffic_conflict_warning",
                "severity": "INFO",
                "subsystem": "Detect-and-avoid (ADS-B)",
                "title": f"Traffic conflict warning: {len(d['aircraft'])} aircraft inside well-clear limits (closest {d['closest_range_m']} m)",
                "detail": f"{d['warning_alerts']} warning and {d['caution_alerts']} caution alert(s); answered{delay_note}.",
                "recommendation": "Review the aircraft track before the next flight.",
            })
    elif d["caution_alerts"]:
        out.append({"code": "traffic_advisory", "severity": "INFO", "subsystem": "Detect-and-avoid (ADS-B)",
                    "title": f"Traffic advisory: {d['caution_alerts']} caution alert(s), closest {d['closest_range_m']} m",
                    "detail": "Aircraft came inside twice PX4's traffic limits; no action needed.", "recommendation": "None."})
    if d["landing_zone_occupied"]:
        t = next(x for x in d["timeline"] if x["event"] == "landing_zone_occupied")
        out.append({"code": "landing_zone_occupied", "severity": "WARNING", "subsystem": "Landing-zone guard (camera)",
                    "title": f"Landing zone occupied {d['landing_zone_occupied']} time(s): {t.get('message')}",
                    "detail": "The drone held above the cruise floor instead of landing on a person or vehicle.",
                    "recommendation": "Keep the pads clear; confirm the backup spot was clear."})
    return out


BACKFILL_GAP_S = 1.5   # a cloud recording gap longer than this means the onboard log must fill it


def merge_onboard_events(ground_events, onboard_events, window_s=3.0):
    """Ground command-log events plus the drone's own (spooled while the link was down), oldest first.

    An onboard event the ground also logged (same command, same aircraft / mode, within window_s) is dropped."""
    def key(e):
        a = e.get("args") or {}
        icao = _norm_icao(a.get("icao"))   # "~f00001" (fleet API sim) == "f00001" (bridge)
        return e.get("command"), icao or a.get("mode")

    out = [e for e in (ground_events or []) if isinstance(e, dict)]
    seen = [(key(e), _event_time_s(e)) for e in out]
    for e in onboard_events or []:
        if not isinstance(e, dict) or not e.get("command"):
            continue
        k, t = key(e), _event_time_s(e)
        if any(k == k2 and t is not None and t2 is not None and abs(t - t2) <= window_s for k2, t2 in seen):
            continue
        out.append(e)
        seen.append((k, t))
    return sorted(out, key=lambda e: (_event_time_s(e) is None, _event_time_s(e) or 0.0))


def _resolve_operator(events):
    evs = [e for e in (events or []) if isinstance(e, dict)]
    # 1. Preflight receipt
    for ev in reversed(evs):
        if ev.get("command") == "preflight_receipt":
            cand = str((ev.get("args") or {}).get("operator") or ev.get("operator") or "").strip()
            if cand and cand.lower() not in _SYSTEM_OPERATORS:
                return cand
    # 2. Job start (human initiator over plugin takeoff)
    for ev in evs:
        cmd = str(ev.get("command") or "")
        if (cmd == "job_start" or cmd.startswith("job_start:")) and ev.get("ok") is not False:
            cand = str(ev.get("operator") or "").strip()
            if cand and cand.lower() not in _SYSTEM_OPERATORS:
                return cand
    # 3. Arm / takeoff / patrol command
    for ev in evs:
        cmd = str(ev.get("command") or "")
        if cmd in ("arm", "takeoff", "patrol") and ev.get("ok") is not False:
            cand = str(ev.get("operator") or "").strip()
            if cand and cand.lower() not in _SYSTEM_OPERATORS:
                return cand
    return "unknown"


def _sort_findings(findings):
    # A disarm in the air is the event of the flight: it heads the CRITICAL findings.
    return sorted(findings, key=lambda f: (_SEVERITY_RANK.get(f.get("severity"), 99), f.get("code") != "disarmed_in_air"))


def _gnss_height_sigma(sample, gps_p_noise):
    """EKF2's GNSS height observation std dev for a sample: max(vacc, 1.5 * EKF2_GPS_P_NOISE) (gnss_height_control.cpp:53)."""
    floor = GNSS_VACC_PER_P_NOISE * gps_p_noise
    vacc = _f(sample.get("gps_accuracy_vertical")) if isinstance(sample, dict) else None
    return max(vacc, floor) if vacc is not None and 0.0 < vacc < 99.0 else floor


def find_disarm_in_air(samples):
    """Index of the sample where PX4 disarmed in the air (drone_core latches disarmed_in_air from that disarm until
    the next arm), or None. The latch can lag the DISARMED edge by a sample, so walk back to the first disarmed row."""
    idx = next((i for i, s in enumerate(samples) if s.get("disarmed_in_air") is True
                and s.get("arming_state") != "ARMED"), None)
    if idx is None:
        return None
    while idx > 0 and samples[idx - 1].get("arming_state") not in ("ARMED", None):
        idx -= 1
    return idx


def _ulog_pending_finding(px4_ulog_bytes, px4_ulog_error):
    bytes_note = f" ({px4_ulog_bytes} B downloaded)" if px4_ulog_bytes else ""
    err_note = f": {px4_ulog_error}" if px4_ulog_error else ""
    return {
        "code": "px4_ulog_status_warning",
        "severity": "WARNING",
        "subsystem": "Flight Recording (PX4 ULog)",
        "title": f"Log hash pending{bytes_note}",
        "detail": (
            f"Onboard PX4 .ulg download over MAVLink is still pending{bytes_note}{err_note}; "
            f"SHA-256 will be stamped once the transfer completes."
        ),
        "recommendation": "Wait for the companion MAVLink ULog download to finish before exporting final waiver evidence.",
    }


# Fields a running PX4 log download moves about once a second. A change to only these updates the report
# in place (FlightStore.sync_onboard_flight) instead of re-reading the samples and rebuilding it.
ULOG_PROGRESS_KEYS = ("px4_ulog_bytes", "px4_ulog_download_s", "px4_ulog_rate_Bps")


def build_report(flight_id, drone, start_t, end_t, samples, events, version=None, recording=None):
    ver = dict(version) if _has_recorded_stamp(version) else _not_recorded_version_stamp()
    if ver.get("manifest") is not None:
        ver["manifest"] = _snapshot_manifest(ver["manifest"])
    if "rally_points" in ver and isinstance(ver.get("rally_points"), list):
        ver["rally_points"] = _norm_rally_points(ver["rally_points"])

    # Also absorb flight-time manifest / rally snapshot attached to a preflight_receipt log entry when missing on ver
    pr_event = next((e for e in reversed(events or []) if isinstance(e, dict) and e.get("command") == "preflight_receipt"), None)
    if pr_event:
        if ver.get("manifest") is None and isinstance(pr_event.get("manifest_snapshot"), dict):
            ver["manifest"] = _snapshot_manifest(pr_event["manifest_snapshot"])
        if ver.get("rally_points") is None and isinstance(pr_event.get("rally_points"), list):
            ver["rally_points"] = _norm_rally_points(pr_event["rally_points"])
        if ver.get("geofence_configured_hash") is None and pr_event.get("geofence_configured_hash"):
            ver["geofence_configured_hash"] = pr_event["geofence_configured_hash"]

    rec_in = dict(recording) if isinstance(recording, dict) else {}
    onboard_backfilled = bool(rec_in.get("onboard_backfilled", ver.get("onboard_backfilled", False)))
    backfilled_samples = int(rec_in.get("backfilled_samples", ver.get("backfilled_samples", 0)) or 0)
    px4_ulog_file = rec_in.get("px4_ulog_file") or ver.get("px4_ulog_file")
    px4_ulog_sha256 = rec_in.get("px4_ulog_sha256") or ver.get("px4_ulog_sha256")
    px4_ulog_status = rec_in.get("px4_ulog_status") or ver.get("px4_ulog_status")
    if px4_ulog_status == "pending":
        px4_ulog_sha256 = None
    px4_log_id = rec_in.get("px4_log_id") if rec_in.get("px4_log_id") is not None else ver.get("px4_log_id")
    px4_log_mtime_utc = rec_in.get("px4_log_mtime_utc") or ver.get("px4_log_mtime_utc")
    raw_ulog_bytes = rec_in.get("px4_ulog_bytes")
    px4_ulog_bytes = int(raw_ulog_bytes) if raw_ulog_bytes is not None and not isinstance(raw_ulog_bytes, bool) else None
    raw_dl_s = rec_in.get("px4_ulog_download_s")
    px4_ulog_download_s = _f(raw_dl_s) if raw_dl_s is not None and not isinstance(raw_dl_s, bool) else None
    raw_rate = rec_in.get("px4_ulog_rate_Bps")
    px4_ulog_rate_bps = _f(raw_rate) if raw_rate is not None and not isinstance(raw_rate, bool) else None
    px4_ulog_crosscheck = rec_in.get("px4_ulog_crosscheck")
    px4_ulog_error = rec_in.get("px4_ulog_error")
    home_unknown = bool(rec_in.get("home_unknown", ver.get("home_unknown", False)))
    interrupted = bool(rec_in.get("interrupted", ver.get("interrupted", False)))
    samples_missing = bool(rec_in.get("samples_missing", ver.get("samples_missing", False))) or len(samples) == 0
    truncated_lines = int(rec_in.get("truncated_lines", ver.get("truncated_lines", 0)) or 0)
    unknown_arming_samples = int(rec_in.get("unknown_arming_samples", ver.get("unknown_arming_samples", 0)) or 0)
    raw_gap = rec_in.get("resumed_after_gap") if rec_in.get("resumed_after_gap") is not None else ver.get("resumed_after_gap")
    resumed_after_gap = _f(raw_gap) if raw_gap is not None and not isinstance(raw_gap, bool) else None

    ver["onboard_backfilled"] = onboard_backfilled
    ver["backfilled_samples"] = backfilled_samples
    ver["px4_ulog_file"] = px4_ulog_file
    ver["px4_ulog_sha256"] = px4_ulog_sha256
    ver["px4_ulog_status"] = px4_ulog_status
    ver["px4_log_id"] = px4_log_id
    ver["px4_log_mtime_utc"] = px4_log_mtime_utc
    rec_meta = {
        "source": "onboard_backfill" if onboard_backfilled else "cloud_live",
        "onboard_backfilled": onboard_backfilled,
        "backfilled_samples": backfilled_samples,
        "samples_missing": samples_missing,
        "home_unknown": home_unknown,
        "interrupted": interrupted,
        "truncated_lines": truncated_lines,
        "unknown_arming_samples": unknown_arming_samples,
        "resumed_after_gap": resumed_after_gap,
        "px4_ulog_file": px4_ulog_file,
        "px4_ulog_sha256": px4_ulog_sha256,
        "px4_ulog_size": rec_in.get("px4_ulog_size"),
        "px4_ulog_bytes": px4_ulog_bytes,
        "px4_ulog_status": px4_ulog_status,
        "px4_ulog_download_s": px4_ulog_download_s,
        "px4_ulog_rate_Bps": px4_ulog_rate_bps,
        "px4_ulog_crosscheck": px4_ulog_crosscheck,
        "px4_ulog_error": px4_ulog_error,
        "px4_log_id": px4_log_id,
        "px4_log_mtime_utc": px4_log_mtime_utc,
        "onboard_flight_id": rec_in.get("onboard_flight_id"),
        "onboard_events": int(rec_in.get("onboard_events") or 0),
        "backfill_pending": bool(rec_in.get("backfill_pending")),
    }
    dur = max(0.0, round(end_t - start_t, 2))
    airborne_s = 0.0
    for i in range(1, len(samples)):
        prev, cur = samples[i - 1], samples[i]
        dt = max(0.0, _f(cur.get("t"), 0.0) - _f(prev.get("t"), 0.0))
        if prev.get("landing_state") in _AIRBORNE or _f(_hah(prev), 0.0) > 0.5:
            airborne_s += dt
    airborne_s = round(airborne_s, 2)

    agls = [_f(_hah(s)) for s in samples if _f(_hah(s)) is not None]
    amsls = [
        _f(s.get("altitude"))
        for s in samples
        if s.get("global_position_valid") is not False
        and _f(s.get("altitude")) is not None
        and _f(s.get("altitude")) != 0.0
    ]
    bats_v = [_f(s.get("battery_voltage")) for s in samples if _f(s.get("battery_voltage"), 0.0) > 1.0]
    bats_p = [_f(s.get("battery_remaining")) for s in samples if _f(s.get("battery_remaining")) is not None]
    sats = [int(s.get("gps_satellites_used") or 0) for s in samples if s.get("gps_satellites_used") is not None]
    fixed_samples = [s for s in samples if s.get("gps_fix_type") and s.get("gps_fix_type") not in ("NONE", "UNKNOWN")]
    hdops = [_f(s.get("gps_hdop")) for s in fixed_samples if 0.0 < _f(s.get("gps_hdop"), 0.0) < 99.0]
    vdops = [_f(s.get("gps_vdop")) for s in fixed_samples if 0.0 < _f(s.get("gps_vdop"), 0.0) < 99.0]
    h_acc = [_f(s.get("gps_accuracy_horizontal")) for s in fixed_samples if 0.0 < _f(s.get("gps_accuracy_horizontal"), 0.0) < 99.0]
    v_acc = [_f(s.get("gps_accuracy_vertical")) for s in fixed_samples if 0.0 < _f(s.get("gps_accuracy_vertical"), 0.0) < 99.0]
    gps_loss_samples = sum(
        1
        for s in samples
        if s.get("gps_fix_type") == "NONE"
        or (s.get("gps_satellites_used") is not None and int(s.get("gps_satellites_used") or 0) == 0)
    )

    all_fixes = [str(s.get("gps_fix_type")).strip() for s in samples if s.get("gps_fix_type")]
    airborne_samples = [s for s in samples if s.get("landing_state") in _AIRBORNE or _f(_hah(s), 0.0) > 0.5]
    airborne_fixes = [str(s.get("gps_fix_type")).strip() for s in airborne_samples if s.get("gps_fix_type")]
    gps_fix_first = all_fixes[0] if all_fixes else "UNKNOWN"
    if airborne_fixes:
        gps_fix_worst_airborne = min(airborne_fixes, key=lambda fx: _GPS_FIX_RANK.get(fx, 1))
        gps_fix = gps_fix_worst_airborne
    elif airborne_samples or not all_fixes:
        gps_fix_worst_airborne = "UNKNOWN"
        gps_fix = "UNKNOWN"
    else:
        gps_fix_worst_airborne = None
        gps_fix = min(all_fixes, key=lambda fx: _GPS_FIX_RANK.get(fx, 1))

    rolls = [abs(_f(s.get("roll_deg"), 0.0)) for s in samples if _f(s.get("roll_deg")) is not None]
    pitches = [abs(_f(s.get("pitch_deg"), 0.0)) for s in samples if _f(s.get("pitch_deg")) is not None]
    vzs = [_f(s.get("velocity_z")) for s in samples if _f(s.get("velocity_z")) is not None]
    vxs = [_f(s.get("velocity_x"), 0.0) for s in samples]
    vys = [_f(s.get("velocity_y"), 0.0) for s in samples]
    vh_max = round(max([math.hypot(x, y) for x, y in zip(vxs, vys)] or [0.0]), 2)
    vz_max_up = round(max([-z for z in vzs] or [0.0]), 2)
    vz_max_dn = round(max([z for z in vzs] or [0.0]), 2)

    start_amsl = amsls[0] if amsls else None
    end_amsl = (
        amsls[-1]
        if (amsls and samples and samples[-1].get("global_position_valid") is not False)
        else None
    )
    peak_amsl = max(amsls) if amsls else None

    dia_idx = find_disarm_in_air(samples)
    amsl_drift = None
    amsl_drift_note = None
    amsl_drift_sigma = None
    if dia_idx is not None:
        # No controlled touchdown: what follows the disarm is a fall, not a ground AMSL reference.
        amsl_drift_note = "not computed: PX4 disarmed in the air (no controlled touchdown)"
    elif start_amsl is not None and end_amsl is not None and samples:
        td_offset = _horizontal_offset_m(samples[0], samples[-1])
        if td_offset is None:
            amsl_drift_note = "not computed: takeoff or touchdown horizontal position unknown"
        else:
            td_dist = math.hypot(td_offset[0], td_offset[1])
            if td_dist <= RALLY_MIN_DIST_M:
                amsl_drift = round(end_amsl - start_amsl, 2)
                p_noise = _f((ver.get("px4_params") or {}).get("EKF2_GPS_P_NOISE"))
                p_noise = p_noise if p_noise is not None and p_noise > 0.0 else EKF2_GPS_P_NOISE_DEFAULT_M
                amsl_drift_sigma = round(math.hypot(_gnss_height_sigma(samples[0], p_noise),
                                                    _gnss_height_sigma(samples[-1], p_noise)), 2)
            else:
                amsl_drift_note = (
                    f"not computed: touchdown {td_dist:.1f} m from takeoff (> {RALLY_MIN_DIST_M:g} m; ground elevation may differ)"
                )
    # Drift beyond GNSS height noise (AMSL_DRIFT_WARN_SIGMAS); inside it the drift is not evidence of a climb.
    amsl_drift_flagged = (amsl_drift is not None and amsl_drift_sigma is not None
                          and abs(amsl_drift) > AMSL_DRIFT_WARN_SIGMAS * amsl_drift_sigma)

    max_agl = None if (home_unknown or not samples or not agls) else round(max(agls), 2)

    # Commanded takeoff / goto / orbit / patrol altitude from events
    cmd_alt = None
    for ev in events or []:
        if isinstance(ev, dict) and ev.get("command") in ("takeoff", "goto", "orbit", "patrol") and isinstance(ev.get("args"), dict):
            a = _f(ev["args"].get("altitude"))
            if a is not None:
                cmd_alt = max(cmd_alt or 0.0, a)
    operator = _resolve_operator(events)

    has_rtl = any(s.get("nav_state") == "AUTO_RTL" for s in samples)
    rtl_return_alt = _f((ver.get("px4_params") or {}).get("RTL_RETURN_ALT")) if has_rtl else None
    pre_rtl_samples = list(itertools.takewhile(lambda s: s.get("nav_state") != "AUTO_RTL", samples))
    pre_rtl_agls = [_f(_hah(s)) for s in pre_rtl_samples if _f(_hah(s)) is not None]

    # Effective true peak height accounting for downward AMSL reference drift when holding AMSL target at same pad
    effective_peak_agl = max_agl
    if effective_peak_agl is not None and cmd_alt is not None and amsl_drift_flagged and amsl_drift < 0.0:
        effective_peak_agl = round(max(max_agl, cmd_alt + abs(amsl_drift)), 2)

    overshoot_ref_alt = cmd_alt
    if cmd_alt is not None and effective_peak_agl is not None:
        if rtl_return_alt is not None and rtl_return_alt > cmd_alt:
            pre_peak = max(pre_rtl_agls) if pre_rtl_agls else cmd_alt
            if amsl_drift_flagged and amsl_drift < 0.0:
                pre_peak = max(pre_peak, cmd_alt + abs(amsl_drift))
            pre_overshoot = pre_peak - cmd_alt
            rtl_overshoot = effective_peak_agl - rtl_return_alt
            if rtl_overshoot >= pre_overshoot:
                alt_overshoot = round(rtl_overshoot, 2)
                overshoot_ref_alt = rtl_return_alt
            else:
                alt_overshoot = round(pre_overshoot, 2)
        else:
            alt_overshoot = round(effective_peak_agl - cmd_alt, 2)
    else:
        alt_overshoot = None

    warnings_seen = sorted({w for s in samples for w in (s.get("estimator_warnings") or [])})
    failsafes_seen = sorted({f for s in samples for f in (s.get("failsafe_reasons") or [])})
    untrusted_samples = sum(1 for s in samples if s.get("position_trusted") is False)
    pos_invalid_samples = sum(1 for s in samples if s.get("position_valid") is False or s.get("global_position_valid") is False)

    # Build PX4/FAA structured findings
    findings = []
    force_anomaly = False

    if dia_idx is not None:
        dia = samples[dia_idx]
        dia_t = _f(dia.get("t"), start_t) - start_t
        # Height when PX4 cut the motors: the disarm sample (fall to the ground comes after it).
        dia_h = next((_f(_hah(s)) for s in (dia, samples[dia_idx - 1] if dia_idx > 0 else dia) if _f(_hah(s)) is not None), None)
        dia_reason = next((str(s.get("last_disarm_reason")) for s in samples[dia_idx:] if s.get("last_disarm_reason")), None)
        dia_utc = time.strftime("%H:%M:%S", time.gmtime(_f(dia.get("t"), start_t)))
        h_txt = f"{dia_h:.1f} m above Home" if (dia_h is not None and not home_unknown) else "unknown height above Home"
        force_anomaly = True
        findings.append({
            "code": "disarmed_in_air",
            "severity": "CRITICAL",
            "subsystem": "PX4 Commander (arming)",
            "title": f"Disarmed in air at {h_txt}, T+{dia_t:.1f} s ({dia_reason or 'reason unknown'})",
            "detail": (f"PX4 disarmed at {dia_utc} UTC (T+{dia_t:.1f} s after arm) while its land detector said the "
                       f"vehicle was in the air, at {h_txt}; disarm reason {dia_reason or 'not reported'}. "
                       f"The motors stopped: the vehicle fell. Samples after the disarm are the fall, not flight data."),
            "recommendation": ("Inspect the vehicle for crash damage before the next flight. Confirm from the PX4 ULog who "
                               "commanded the disarm (COMMAND_EXTERNAL: a ground station or SDK kill; COMMAND_INTERNAL: "
                               "an onboard command; KILL_SWITCH: the RC kill switch) and whether it was intended."),
            "t_rel_s": round(dia_t, 2),
            "height_above_home_m": round(dia_h, 2) if (dia_h is not None and not home_unknown) else None,
            "disarm_reason": dia_reason,
        })

    if amsl_drift_flagged:
        force_anomaly = True
        findings.append({
            "severity": "CRITICAL" if abs(amsl_drift) > AMSL_DRIFT_CRIT_SIGMAS * amsl_drift_sigma else "WARNING",
            "subsystem": "EKF2 / Altitude Estimator (Baro-GPS AMSL)",
            "title": f"AMSL altitude reference drifted {amsl_drift:+.2f} m during flight ({start_amsl:.2f} m -> {end_amsl:.2f} m AMSL)",
            "detail": (
                f"Takeoff locked target AMSL at {start_amsl + cmd_alt:.2f} m ({start_amsl:.2f} m + {cmd_alt:.1f} m). "
                f"Because the EKF/barometer AMSL estimate drifted {amsl_drift:+.2f} m before touchdown ({end_amsl:.2f} m AMSL on ground), "
                f"holding the fixed AMSL setpoint caused the vehicle to climb to ~{effective_peak_agl:.1f} m above Home "
                f"(+{alt_overshoot:.1f} m overshoot above the {cmd_alt:.1f} m command)."
            ) if (cmd_alt and effective_peak_agl is not None and not (rtl_return_alt is not None and rtl_return_alt > cmd_alt)) else f"Ground AMSL shifted by {amsl_drift:+.2f} m between arm and disarm.",
            "recommendation": "Allow EKF2 barometer/GPS height innovation to settle on ground before arming, shield barometer foam from prop wash/sun heating, and check EKF2_HGT_REF (Baro vs GPS)."
        })

    if alt_overshoot is not None and alt_overshoot > 1.5 and not any(f["subsystem"].startswith("EKF2") for f in findings):
        force_anomaly = True
        findings.append({
            "severity": "WARNING",
            "subsystem": "Vertical Position Controller",
            "title": f"Altitude overshoot of +{alt_overshoot:.2f} m above commanded {overshoot_ref_alt:.1f} m",
            "detail": f"Commanded {overshoot_ref_alt:.1f} m above Home, reached {effective_peak_agl:.2f} m above Home.",
            "recommendation": "Inspect MPC_Z_P / MPC_Z_VEL_P_ACC gains and takeoff ramp (MPC_TKO_SPEED)."
        })

    if failsafes_seen:
        first_fs_idx = next(
            (i for i, s in enumerate(samples) if s.get("failsafe_reasons") or s.get("failsafe") or s.get("gcs_connection_lost")),
            0,
        )
        post_fs = samples[first_fs_idx:]
        recovery_modes = [
            m
            for m in ("AUTO_LOITER", "AUTO_RTL", "AUTO_LAND", "AUTO_DESCEND")
            if any(
                s.get("nav_state") == m
                and not (m == "AUTO_LAND" and not s.get("failsafe_reasons") and not s.get("failsafe") and not s.get("gcs_connection_lost"))
                for s in post_fs
            )
        ]
        rec_note = f" Recovery modes observed after failsafe: {', '.join(recovery_modes)}." if recovery_modes else ""
        findings.append({
            "severity": "WARNING",
            "subsystem": "Failsafe / Link & Safety Monitor",
            "title": f"PX4 failsafe triggered in flight: {', '.join(failsafes_seen)}",
            "detail": f"PX4 active failsafe flag(s) ({', '.join(failsafes_seen)}) asserted during the armed window.{rec_note}",
            "recommendation": "Verify GCS/cloud link stability, failsafe parameters (NAV_DLL_ACT, COM_DL_LOSS_T, GF_ACTION), and confirm safe hold/RTL/land recovery in the timeline."
        })

    if pos_invalid_samples > 0 or untrusted_samples > 0 or warnings_seen:
        findings.append({
            "severity": "WARNING",
            "subsystem": "Navigation / EKF2 Position Aiding",
            "title": f"Position validity/trust dropouts ({pos_invalid_samples}/{len(samples)} samples invalid, warnings: {', '.join(warnings_seen) or 'none'})",
            "detail": "PX4 reported position_valid=false or estimator warnings during/after the flight window.",
            "recommendation": "Verify GPS sky view, HDOP/VDOP, and magnetometer interference before autonomous goto/orbit."
        })

    if bats_v and (max(bats_v) - min(bats_v)) > 1.8:
        v_drop = max(bats_v) - min(bats_v)
        findings.append({
            "code": "battery_voltage_drop",
            "severity": "WARNING",
            "subsystem": "Power / Battery",
            "title": f"Total battery voltage drop of {v_drop:.2f} V over the flight ({max(bats_v):.2f} V -> {min(bats_v):.2f} V)",
            "detail": f"Battery voltage ranged from {max(bats_v):.2f} V max to {min(bats_v):.2f} V min ({bats_v[0]:.2f} V start -> {bats_v[-1]:.2f} V end); load current is not recorded.",
            "recommendation": "Check battery state of charge, cell balance, and internal resistance before the next flight."
        })

    # Version stamp, parameter snapshot, and manifest integrity findings
    if ver.get("stamp_status") == "not_recorded":
        findings.append({
            "code": "version_stamp_not_recorded",
            "severity": "WARNING",
            "subsystem": "Software Version Stamp",
            "title": "Software version stamp not recorded at flight time",
            "detail": "No flight-time version stamp was recorded for this flight; refusing to synthesize one from current HEAD.",
            "recommendation": "Ensure live version stamping is active when recording flights.",
        })
    else:
        if ver.get("stamp_status") == "sync_time":
            findings.append({
                "code": "version_stamp_sync_time",
                "severity": "WARNING",
                "subsystem": "Software Version Stamp",
                "title": "Version stamp captured at onboard sync time, not takeoff",
                "detail": f"No ground takeoff stamp existed; version fields ({', '.join(ver.get('sync_time_keys') or [])}) were captured when syncing the onboard log.",
                "recommendation": "Verify that no software or parameter change occurred between flight and sync.",
            })
        if ver.get("px4_params") is None or ver.get("px4_params_source") == "unavailable":
            findings.append({
                "code": "px4_params_unavailable",
                "severity": "WARNING",
                "subsystem": "Software Version Stamp (PX4 Parameters)",
                "title": "Live PX4 parameter snapshot unavailable",
                "detail": "No live PX4 parameters were captured for this flight (px4_params=null, source=unavailable).",
                "recommendation": "Confirm drone_core/companion parameter probe is healthy before BVLOS operations.",
            })

    pr_args = pr_event.get("args") if isinstance(pr_event, dict) and isinstance(pr_event.get("args"), dict) else None
    receipt_hash = ((pr_args or {}).get("manifest") or {}).get("hash") if isinstance((pr_args or {}).get("manifest"), dict) else None
    ft_man_hash = _manifest_hash(ver.get("manifest"))
    if receipt_hash and ft_man_hash and receipt_hash != ft_man_hash:
        findings.append({
            "code": "manifest_changed_since_flight",
            "severity": "CRITICAL",
            "subsystem": "Release Freeze / Waiver Manifest",
            "title": f"Waiver manifest changed since flight receipt (receipt {receipt_hash} != {ft_man_hash})",
            "detail": f"Pre-flight receipt signed manifest hash {receipt_hash}, but flight version recorded manifest hash {ft_man_hash}.",
            "recommendation": "Do not use this flight as frozen-release evidence; re-freeze and fly on a single release.",
        })

    # Onboard spooler record flags
    if samples_missing:
        findings.append({
            "code": "onboard_samples_missing",
            "severity": "WARNING",
            "subsystem": "Flight Recording (Onboard Spooler)",
            "title": "Flight telemetry samples missing (metadata-only flight record)",
            "detail": "No telemetry samples (.jsonl) were recorded or recovered for this flight; report reflects metadata and discrete events only.",
            "recommendation": "Inspect onboard storage and flight_spooler logs; do not treat telemetry metrics as verified for this flight.",
        })
    if home_unknown:
        findings.append({
            "code": "onboard_home_unknown",
            "severity": "WARNING",
            "subsystem": "Flight Recording (Onboard Spooler)",
            "title": "Onboard Home reference unknown: height above Home unavailable",
            "detail": "The onboard recorder had no Home for this flight (home_unknown=true): PX4 Home was never valid "
                      "while it recorded (recordings from older versions: no disarmed ground height before arming); "
                      "height above Home is unknown.",
            "recommendation": "Arm only once PX4 reports a valid Home (GPS fix and local position), and check the "
                              "drone's GPS and estimator health for this flight.",
        })
    if truncated_lines > 0:
        findings.append({
            "code": "onboard_truncated_lines",
            "severity": "WARNING",
            "subsystem": "Flight Recording (Onboard Spooler)",
            "title": f"Onboard flight log had {truncated_lines} truncated line(s)",
            "detail": f"Skipped {truncated_lines} torn or corrupted trailing JSONL record(s) from an interrupted onboard write.",
            "recommendation": "Check companion power stability and storage health.",
        })
    if resumed_after_gap is not None:
        findings.append({
            "code": "onboard_resumed_after_gap",
            "severity": "WARNING",
            "subsystem": "Flight Recording (Onboard Spooler)",
            "title": f"Onboard flight log resumed after {resumed_after_gap:.2f} s spooler gap",
            "detail": f"The onboard spooler restarted mid-flight and resumed recording after a {resumed_after_gap:.2f} s gap.",
            "recommendation": "Inspect companion service logs for restarts during flight.",
        })
    if unknown_arming_samples > 0:
        findings.append({
            "code": "onboard_unknown_arming_samples",
            "severity": "INFO",
            "subsystem": "Flight Recording (Onboard Spooler)",
            "title": f"Onboard flight log saw {unknown_arming_samples} transient unknown arming sample(s)",
            "detail": f"Recorded {unknown_arming_samples} sample(s) with non-ARMED/DISARMED arming_state without splitting the flight.",
            "recommendation": "None unless accompanied by PX4 link dropouts.",
        })
    if px4_ulog_crosscheck == "mismatch":
        force_anomaly = True
        findings.append({
            "code": "px4_ulog_crosscheck_mismatch",
            "severity": "CRITICAL",
            "subsystem": "Flight Recording (PX4 ULog)",
            "title": "PX4 ULog MAVLink SHA-256 mismatches local simulation .ulg file",
            "detail": (
                f"Simulation cross-check failed (px4_ulog_crosscheck='mismatch')"
                + (f": {px4_ulog_error}" if px4_ulog_error else ".")
            ),
            "recommendation": "Do not rely on this flight's ULog hash; inspect the MAVLink log download and local .ulg file.",
        })
    if px4_ulog_status == "pending":
        findings.append(_ulog_pending_finding(px4_ulog_bytes, px4_ulog_error))
    elif px4_ulog_status == "ok" and not px4_ulog_sha256:
        findings.append({
            "code": "px4_ulog_status_warning",
            "severity": "WARNING",
            "subsystem": "Flight Recording (PX4 ULog)",
            "title": "PX4 ULog verification status is 'ok' without SHA-256",
            "detail": "px4_ulog_status was reported as 'ok', but px4_ulog_sha256 is missing; refusing to treat digest as verified.",
            "recommendation": "Wait for a valid SHA-256 digest or inspect the onboard PX4 log.",
        })
    elif px4_ulog_status is not None and px4_ulog_status != "ok":
        err_suffix = f" ({px4_ulog_error})" if px4_ulog_error else ""
        findings.append({
            "code": "px4_ulog_status_warning",
            "severity": "WARNING",
            "subsystem": "Flight Recording (PX4 ULog)",
            "title": f"PX4 ULog verification status is '{px4_ulog_status}'",
            "detail": f"Onboard PX4 .ulg resolver reported px4_ulog_status={px4_ulog_status!r} instead of 'ok'{err_suffix}.",
            "recommendation": "Inspect the PX4 SD card / log directory and verify the .ulg file before relying on this flight.",
        })
    elif rec_meta.get("onboard_flight_id") and not px4_ulog_sha256 and px4_ulog_status is None:
        findings.append({
            "code": "px4_ulog_status_warning",
            "severity": "WARNING",
            "subsystem": "Flight Recording (PX4 ULog)",
            "title": "PX4 ULog verification status is 'unknown' (digest not settled)",
            "detail": "Onboard flight synced before PX4 .ulg SHA-256 and px4_ulog_status were settled.",
            "recommendation": "Wait for the settled .ulg digest sync or inspect the onboard PX4 log.",
        })

    daa = daa_summary(events, samples)
    bvlos = classify_bvlos_events(samples, ver, events) + daa_findings(daa)
    findings = bvlos + findings
    if rec_meta["backfill_pending"]:
        gap = FlightStore.max_sample_gap(samples)
        findings.insert(0, {
            "severity": "WARNING",
            "subsystem": "Flight Recording",
            "title": "Report incomplete: waiting for the drone's onboard log",
            "detail": f"The ground recording has a {gap:.1f} s gap (ground link lost). The drone kept its own log; "
                      f"this report is rebuilt from it once the drone uploads it.",
            "recommendation": "Wait for the backfill before exporting the evidence bundle.",
        })

    if not findings:
        findings.append({
            "severity": "OK",
            "subsystem": "All Subsystems",
            "title": "All flight parameters within PX4 nominal tolerances",
            "detail": "Altitude tracking, EKF2 position trust, GPS lock, and battery voltage remained nominal from arm to disarm.",
            "recommendation": "Cleared for next flight operation."
        })

    findings = _sort_findings(findings)
    if force_anomaly or any(f.get("severity") == "CRITICAL" for f in findings):
        verdict = "ANOMALY"
    elif any(f.get("severity") == "WARNING" for f in findings):
        verdict = "WARNING"
    else:
        verdict = "NOMINAL"

    # Compact time-series profile (up to 60 points) for UI charts
    step = max(1, len(samples) // 60) if samples else 1
    series = []
    for s in samples[::step]:
        s_agl = _f(_hah(s))
        series.append({
            "t": round(_f(s.get("t"), start_t) - start_t, 2),
            "agl": round(s_agl, 2) if (s_agl is not None and not home_unknown) else None,
            "amsl": round(_f(s.get("altitude"), 0.0), 2) if _f(s.get("altitude")) else None,
            "mode": s.get("nav_state") or "UNKNOWN",
            "vz": round(-_f(s.get("velocity_z"), 0.0), 2),
            "roll": round(_f(s.get("roll_deg"), 0.0), 1),
            "pitch": round(_f(s.get("pitch_deg"), 0.0), 1),
            "bat_v": round(_f(s.get("battery_voltage"), 0.0), 2),
        })

    return {
        "id": flight_id,
        "drone": drone,
        "operator": operator,
        "version": ver,
        "recording": rec_meta,
        "start_time": start_t,
        "end_time": end_t,
        "start_iso": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(start_t)),
        "end_iso": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(end_t)),
        "duration_s": dur,
        "airborne_s": airborne_s,
        "samples_count": len(samples),
        "verdict": verdict,
        "headline": findings[0]["title"],
        "altitude": {
            "commanded_agl_m": cmd_alt,
            "reported_max_agl_m": max_agl,
            "effective_peak_agl_m": effective_peak_agl,
            "overshoot_m": alt_overshoot,
            "start_amsl_m": round(start_amsl, 2) if start_amsl is not None else None,
            "peak_amsl_m": round(peak_amsl, 2) if peak_amsl is not None else None,
            "end_amsl_m": round(end_amsl, 2) if end_amsl is not None else None,
            "amsl_drift_m": amsl_drift,
            "amsl_drift_note": amsl_drift_note,
            "amsl_drift_sigma_m": amsl_drift_sigma,
        },
        "dynamics": {
            "max_horizontal_speed_mps": vh_max,
            "max_climb_rate_mps": vz_max_up,
            "max_descent_rate_mps": vz_max_dn,
            "max_roll_deg": round(max(rolls) if rolls else 0.0, 1),
            "max_pitch_deg": round(max(pitches) if pitches else 0.0, 1),
        },
        "navigation": {
            "gps_fix": gps_fix,
            "gps_fix_first": gps_fix_first,
            "gps_fix_worst_airborne": gps_fix_worst_airborne,
            "satellites_min": min(sats) if sats else None,
            "satellites_max": max(sats) if sats else None,
            "hdop_max": round(max(hdops), 2) if hdops else None,
            "vdop_max": round(max(vdops), 2) if vdops else None,
            "h_acc_max_m": round(max(h_acc), 2) if h_acc else None,
            "v_acc_max_m": round(max(v_acc), 2) if v_acc else None,
            "gps_loss_samples": gps_loss_samples,
            "untrusted_samples": untrusted_samples,
            "position_invalid_samples": pos_invalid_samples,
            "estimator_warnings": warnings_seen,
        },
        "power": {
            "start_v": round(bats_v[0], 2) if bats_v else None,
            "min_v": round(min(bats_v), 2) if bats_v else None,
            "end_v": round(bats_v[-1], 2) if bats_v else None,
            "voltage_sag_v": round(max(bats_v) - min(bats_v), 2) if bats_v else None,
            "voltage_drop_v": round(max(bats_v) - min(bats_v), 2) if bats_v else None,
            "start_percent": round(bats_p[0] * (100.0 if max(bats_p) <= 1.0 else 1.0), 1) if bats_p else None,
            "end_percent": round(bats_p[-1] * (100.0 if max(bats_p) <= 1.0 else 1.0), 1) if bats_p else None,
        },
        "failsafes": {
            "triggered": bool(failsafes_seen),
            "reasons": failsafes_seen,
        },
        "findings": findings,
        "events": events,
        "daa": daa,
        "preflight_receipt": pr_args,
        "series": series,
    }


def _fmt_utc_ms(ts):
    t = _f(ts)
    if t is None or t <= 0:
        return ""
    sec = int(t)
    ms = int(round((t - sec) * 1000))
    if ms >= 1000:
        sec += 1
        ms -= 1000
    return f"{time.strftime('%Y-%m-%dT%H:%M:%S', time.gmtime(sec))}.{ms:03d}Z"


def _csv_meta_val(v):
    if v is None:
        return "null"
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (dict, list)):
        return json.dumps(v, sort_keys=True, separators=(",", ":"))
    return str(v).replace("\r", " ").replace("\n", " ")


def parse_csv_metadata(csv_text):
    """Parse `# key: value` metadata header lines from an exported CSV string."""
    meta = {}
    for line in (csv_text or "").splitlines():
        if not line.startswith("#"):
            break
        body = line[1:].strip()
        if ":" not in body:
            continue
        k, v = body.split(":", 1)
        k, v = k.strip(), v.strip()
        if v == "null":
            meta[k] = None
        elif v in ("true", "false"):
            meta[k] = v == "true"
        elif k in ("backfilled_samples", "px4_log_id", "px4_ulog_bytes", "truncated_lines", "unknown_arming_samples"):
            try:
                meta[k] = int(v)
            except ValueError:
                meta[k] = v
        elif k in ("resumed_after_gap", "px4_ulog_download_s", "px4_ulog_rate_Bps"):
            try:
                meta[k] = float(v)
            except ValueError:
                meta[k] = v
        elif v.startswith("{") or v.startswith("["):
            try:
                meta[k] = json.loads(v)
            except ValueError:
                meta[k] = v
        else:
            meta[k] = v
    return meta


def build_csv(samples, start_t=None, report=None, version=None):
    """Export raw telemetry samples as an FAA-ready UTF-8 CSV string with frozen-version metadata header."""
    rep = report if isinstance(report, dict) else {}
    rec = rep.get("recording") if isinstance(rep.get("recording"), dict) else {}
    raw_ver = version if isinstance(version, dict) else rep.get("version")
    ver = raw_ver if _has_recorded_stamp(raw_ver) else _not_recorded_version_stamp()
    t0 = _f(start_t if start_t is not None else rep.get("start_time"))
    if t0 is None and samples:
        t0 = _f(samples[0].get("t"), 0.0)
    buf = io.StringIO()
    digests = ver.get("container_digests") if isinstance(ver.get("container_digests"), dict) else {}
    meta_rows = [
        ("flight_id", rep.get("id")),
        ("drone", rep.get("drone")),
        ("operator", rep.get("operator")),
        ("verdict", rep.get("verdict")),
        ("stamp_status", ver.get("stamp_status") or "flight_time"),
        ("git_sha", ver.get("git_sha")),
        ("fleet_api_image_digest", ver.get("fleet_api_image_digest") or digests.get("fleet_api")),
        ("drone_core_git_sha", ver.get("drone_core_git_sha")),
        ("drone_core_image_digest", ver.get("drone_core_image_digest") or digests.get("drone_core")),
        ("px4_params_source", ver.get("px4_params_source")),
        ("px4_params_sha256", ver.get("px4_params_sha256")),
        ("px4_params", ver.get("px4_params")),
        ("geofence_onboard_hash", ver.get("geofence_onboard_hash")),
        ("geofence_configured_hash", ver.get("geofence_configured_hash")),
        ("onboard_backfilled", bool(rec.get("onboard_backfilled", ver.get("onboard_backfilled", False)))),
        ("backfilled_samples", int(rec.get("backfilled_samples", ver.get("backfilled_samples", 0)) or 0)),
        ("home_unknown", bool(rec.get("home_unknown", ver.get("home_unknown", False)))),
        ("truncated_lines", int(rec.get("truncated_lines", ver.get("truncated_lines", 0)) or 0)),
        ("unknown_arming_samples", int(rec.get("unknown_arming_samples", ver.get("unknown_arming_samples", 0)) or 0)),
        ("resumed_after_gap", rec.get("resumed_after_gap") if rec.get("resumed_after_gap") is not None else ver.get("resumed_after_gap")),
        ("px4_ulog_file", rec.get("px4_ulog_file") or ver.get("px4_ulog_file")),
        ("px4_ulog_sha256", rec.get("px4_ulog_sha256") or ver.get("px4_ulog_sha256")),
        ("px4_ulog_bytes", rec.get("px4_ulog_bytes")),
        ("px4_ulog_status", rec.get("px4_ulog_status") or ver.get("px4_ulog_status")),
        ("px4_ulog_download_s", rec.get("px4_ulog_download_s")),
        ("px4_ulog_rate_Bps", rec.get("px4_ulog_rate_Bps")),
        ("px4_ulog_crosscheck", rec.get("px4_ulog_crosscheck")),
        ("px4_log_id", rec.get("px4_log_id") if rec.get("px4_log_id") is not None else ver.get("px4_log_id")),
        ("px4_log_mtime_utc", rec.get("px4_log_mtime_utc") or ver.get("px4_log_mtime_utc")),
        ("daa_caution_alerts", (rep.get("daa") or {}).get("caution_alerts", 0)),
        ("daa_warning_alerts", (rep.get("daa") or {}).get("warning_alerts", 0)),
        ("daa_avoidance_triggered", (rep.get("daa") or {}).get("avoidance_triggered", 0)),
        ("daa_landing_zone_occupied", (rep.get("daa") or {}).get("landing_zone_occupied", 0)),
        ("daa_closest_range_m", (rep.get("daa") or {}).get("closest_range_m")),
        ("daa_events", [[x.get("time"), x.get("event"), x.get("icao") or "", x.get("tier") or x.get("action") or ""]
                        for x in (rep.get("daa") or {}).get("timeline", [])]),
    ]
    for k, v in meta_rows:
        if k in ("flight_id", "drone", "operator", "verdict") and v is None:
            continue
        buf.write(f"# {k}: {_csv_meta_val(v)}\n")
    writer = csv.writer(buf, lineterminator="\n")
    writer.writerow(CSV_COLUMNS)
    for s in samples:
        t = _f(s.get("t"))
        elapsed = round(t - t0, 3) if (t is not None and t0 is not None) else ""
        writer.writerow([
            _fmt_utc_ms(t),
            elapsed,
            s.get("arming_state", ""),
            s.get("nav_state", ""),
            s.get("landing_state", ""),
            s.get("latitude", ""),
            s.get("longitude", ""),
            s.get("altitude", ""),
            _hah(s) if _hah(s) is not None else "",
            s.get("local_x", ""),
            s.get("local_y", ""),
            s.get("local_z", ""),
            s.get("velocity_x", ""),
            s.get("velocity_y", ""),
            s.get("velocity_z", ""),
            s.get("roll_deg", ""),
            s.get("pitch_deg", ""),
            (
                s.get("heading_deg")
                if s.get("heading_deg") is not None
                else (s.get("compass_heading", "") if s.get("compass_heading_valid") is not False else "")
            ),
            s.get("gps_fix_type", ""),
            s.get("gps_satellites_used", ""),
            s.get("gps_hdop", ""),
            s.get("gps_vdop", ""),
            s.get("gps_accuracy_horizontal", ""),
            s.get("gps_accuracy_vertical", ""),
            s.get("battery_voltage", ""),
            s.get("battery_remaining", ""),
            s.get("position_valid", ""),
            s.get("position_trusted", ""),
            ";".join(str(x) for x in (s.get("failsafe_reasons") or [])),
            ";".join(str(x) for x in (s.get("estimator_warnings") or [])),
        ])
    return buf.getvalue()


class FlightStore:
    def __init__(self, directory=None):
        self.dir = Path(directory or os.environ.get("FLEET_API_FLIGHTS", "~/.local/state/droneos/flights")).expanduser()
        try:
            self.dir.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            log.warning("cannot create flights directory %s: %s", self.dir, exc)
        self._sync_memo = {}   # needs_onboard_sync answers
        self._report_summaries = {}   # list_reports: file name -> (stat, report without its series)
        self._report_names = (None, [])   # list_reports: (directory stat, report paths newest first)
        self._sample_stats_cache = {}   # _sample_stats: flight id -> (stat, (samples, max gap))

    def _safe_path(self, name):
        p = (self.dir / name).resolve()
        if p.parent != self.dir.resolve():
            return None
        return p

    def list_reports(self, drone=None, limit=50):
        out = []
        dir_sig = self._stat_sig(self.dir)
        if self._report_names[0] != dir_sig or dir_sig is None:   # the file list changes only by a create/rename
            self._report_names = (dir_sig, sorted(self.dir.glob("*.report.json"), reverse=True))
        for p in self._report_names[1]:
            try:
                # parsed once per file version: the onboard sync's time match lists them for each flight it checks
                sig = self._stat_sig(p)
                hit = self._report_summaries.get(p.name)
                if hit is None or hit[0] != sig:
                    r = json.loads(p.read_text())
                    hit = (sig, {k: v for k, v in r.items() if k != "series"})
                    self._report_summaries[p.name] = hit
                r = hit[1]
                if drone and r.get("drone") != drone:
                    continue
                out.append(dict(r))
                if len(out) >= limit:
                    break
            except Exception:
                continue
        return out

    def get_report(self, flight_id):
        if not _is_safe_id(flight_id):
            return None
        p = self._safe_path(f"{flight_id}.report.json")
        if not p or not p.exists():
            return None
        return json.loads(p.read_text())

    def get_raw_path(self, flight_id):
        if not _is_safe_id(flight_id):
            return None
        p = self._safe_path(f"{flight_id}.jsonl")
        return p if (p and p.exists()) else None

    def read_samples(self, flight_id):
        raw_path = self.get_raw_path(flight_id)
        if not raw_path:
            return []
        samples = []
        for line in raw_path.read_text().splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                samples.append(json.loads(line))
            except Exception:
                continue
        return samples

    def _sample_stats(self, flight_id):
        """(number of samples, max_sample_gap) of the flight's `.jsonl`, parsed once per file version."""
        p = self.get_raw_path(flight_id)
        sig = self._stat_sig(p) if p else None
        hit = self._sample_stats_cache.get(flight_id)
        if hit is None or hit[0] != sig:
            samples = self.read_samples(flight_id) if p else []
            hit = (sig, (len(samples), self.max_sample_gap(samples)))
            self._sample_stats_cache[flight_id] = hit
        return hit[1]

    @staticmethod
    def max_sample_gap(samples):
        if len(samples) < 2:
            return 0.0
        ts = sorted([_f(s.get("t")) for s in samples if isinstance(s, dict) and _f(s.get("t")) is not None])
        if len(ts) < 2:
            return 0.0
        return max(ts[i] - ts[i - 1] for i in range(1, len(ts)))

    def _atomic_write_text(self, filename, content):
        target = self._safe_path(filename)
        if not target:
            raise ValueError(f"unsafe flight filename: {filename}")
        tmp = target.with_name(f".{target.name}.{os.getpid()}.tmp")
        tmp.write_text(content, encoding="utf-8")
        os.replace(tmp, target)
        return target

    def find_matching_flight_id(self, drone, onboard_entry, preferred_id=None, claimed_ids=()):
        """The local flight that `onboard_entry` belongs to: its own id, else one recorded at the same time.
        claimed_ids: the drone's other onboard flight ids. A local flight named after one of them is that flight's, so
        the time match skips it: two back-to-back flights (< 5 s apart) both matched one local flight, and each sync
        stamped its own ulog digest over the other's, forever (one fleet API core busy re-writing reports)."""
        if _is_safe_id(preferred_id):
            return preferred_id
        oid = (onboard_entry or {}).get("id")
        if _is_safe_id(oid):
            rp = self._safe_path(f"{oid}.report.json")
            jp = self._safe_path(f"{oid}.jsonl")
            if (rp and rp.exists()) or (jp and jp.exists()):
                return oid
        t0 = _f((onboard_entry or {}).get("start_time"))
        t1 = _f((onboard_entry or {}).get("end_time"))
        if t0 is None or t1 is None:
            return None
        for rep in self.list_reports(drone=drone, limit=50):
            if rep.get("id") in claimed_ids:
                continue
            rt0 = _f(rep.get("start_time"))
            rt1 = _f(rep.get("end_time"))
            if rt0 is not None and rt1 is not None:
                if rt0 <= t1 + 5.0 and t0 <= rt1 + 5.0:
                    return rep.get("id")
        # Also match an interrupted pre-disarm `.jsonl` file whose arm timestamp crossed a 1 s UTC boundary
        suffix = f"_{drone}.jsonl"
        for jp in sorted(self.dir.glob(f"*{suffix}"), reverse=True)[:20]:
            cand_id = jp.name[: -len(".jsonl")]
            if not _is_safe_id(cand_id) or cand_id in claimed_ids:
                continue
            try:
                with jp.open("r", encoding="utf-8") as fp:
                    first_line = fp.readline().strip()
                if not first_line:
                    continue
                first_t = _f(json.loads(first_line).get("t"))
                if first_t is not None and (t0 - 15.0) <= first_t <= (t1 + 15.0):
                    return cand_id
            except Exception:
                continue
        return None

    def _stat_sig(self, path):
        try:
            st = path.stat()
        except OSError:
            return None
        return st.st_ino, st.st_mtime_ns, st.st_size

    def needs_onboard_sync(self, drone, onboard_entry, claimed_ids=()):
        """Return `(needs_samples, needs_ulog_only, target_flight_id)` for one `/onboard_flights` entry.
        claimed_ids: see find_matching_flight_id.

        The fleet asks this for every flight in every drone's onboard index each time an index arrives (every few
        seconds), and the answer reads the matched report and parses its whole `.jsonl` (plus every report for a time
        match): one CPU core for ~150 flights. So the answer is kept until the entry, the claimed ids or the files it
        read change (_sync_sig; every report is written by a rename)."""
        try:
            key = (drone, json.dumps(onboard_entry, sort_keys=True, default=str), frozenset(claimed_ids))
        except (TypeError, ValueError):
            return self._needs_onboard_sync(drone, onboard_entry, claimed_ids)
        memo = self._sync_memo
        hit = memo.get(key)
        if hit is not None:
            sig, result = hit
            if sig == self._sync_sig(onboard_entry.get("id"), result[2]):
                return result
        result = self._needs_onboard_sync(drone, onboard_entry, claimed_ids)
        if len(memo) > 5000:   # entries that changed (e.g. ulog download progress) leave old keys behind
            memo.clear()
        memo[key] = (self._sync_sig(onboard_entry.get("id"), result[2]), result)
        return result

    def _sync_sig(self, oid, flight_id):
        """The files a needs_onboard_sync answer read: the matched flight's two files, and when the onboard flight has
        no files of its own (a time match, find_matching_flight_id), also the store's file list."""
        files = lambda f: (self._stat_sig(self.dir / f"{f}.report.json"), self._stat_sig(self.dir / f"{f}.jsonl"))
        own = files(oid) if _is_safe_id(oid) else (None, None)
        sig = own if own != (None, None) else (self._stat_sig(self.dir),) + own
        return sig + (files(flight_id) if _is_safe_id(flight_id) and flight_id != oid else ())

    def _needs_onboard_sync(self, drone, onboard_entry, claimed_ids=()):
        if not isinstance(onboard_entry, dict) or not onboard_entry.get("complete"):
            return False, False, ""
        oid = onboard_entry.get("id")
        if not _is_safe_id(oid):
            return False, False, ""
        matched_id = self.find_matching_flight_id(drone, onboard_entry, claimed_ids=claimed_ids)
        if matched_id is None:
            return True, False, oid
        rep = self.get_report(matched_id)
        n_samples, max_gap = self._sample_stats(matched_id)
        onboard_count = int(onboard_entry.get("samples_count") or 0)
        if rep is None or (not n_samples and onboard_count > 0):
            return True, False, matched_id
        rec = rep.get("recording") if isinstance(rep.get("recording"), dict) else {}
        ver = rep.get("version") if isinstance(rep.get("version"), dict) else {}
        already_synced_this_id = rec.get("onboard_flight_id") == oid and (
            rec.get("onboard_backfilled")
            or (onboard_count == 0 and n_samples == 0)
            or n_samples >= max(1, onboard_count - 2)
        )
        has_deficit = not already_synced_this_id and (
            (onboard_count > 0 and n_samples < onboard_count - 2)
            or (not rec.get("onboard_backfilled") and max_gap > 1.5 and onboard_count > 0)
        )
        if has_deficit:
            return True, False, matched_id
        if int(onboard_entry.get("events_count") or 0) > int(rec.get("onboard_events") or 0):
            return True, False, matched_id      # the drone logged DAA / mode events the report doesn't have yet
        ulog_sha = onboard_entry.get("px4_ulog_sha256")
        cur_sha = rec.get("px4_ulog_sha256") or ver.get("px4_ulog_sha256")
        ulog_status = onboard_entry.get("px4_ulog_status")
        cur_status = rec.get("px4_ulog_status") or ver.get("px4_ulog_status")
        ulog_log_id = onboard_entry.get("px4_log_id")
        cur_log_id = rec.get("px4_log_id") if rec.get("px4_log_id") is not None else ver.get("px4_log_id")
        ulog_mtime = onboard_entry.get("px4_log_mtime_utc")
        cur_mtime = rec.get("px4_log_mtime_utc") or ver.get("px4_log_mtime_utc")
        if (
            (ulog_sha and cur_sha != ulog_sha)
            or (ulog_status and cur_status != ulog_status)
            or (ulog_log_id is not None and cur_log_id != ulog_log_id)
            or (ulog_mtime and cur_mtime != ulog_mtime)
            or (onboard_entry.get("px4_ulog_bytes") is not None and onboard_entry.get("px4_ulog_bytes") != rec.get("px4_ulog_bytes"))
            or (onboard_entry.get("px4_ulog_download_s") is not None and onboard_entry.get("px4_ulog_download_s") != rec.get("px4_ulog_download_s"))
            or (onboard_entry.get("px4_ulog_rate_Bps") is not None and onboard_entry.get("px4_ulog_rate_Bps") != rec.get("px4_ulog_rate_Bps"))
            or (onboard_entry.get("px4_ulog_crosscheck") and onboard_entry.get("px4_ulog_crosscheck") != rec.get("px4_ulog_crosscheck"))
            or (onboard_entry.get("px4_ulog_error") and onboard_entry.get("px4_ulog_error") != rec.get("px4_ulog_error"))
            or ("samples_missing" in onboard_entry and bool(onboard_entry.get("samples_missing")) != bool(rec.get("samples_missing")))
            or ("home_unknown" in onboard_entry and bool(onboard_entry.get("home_unknown")) != bool(rec.get("home_unknown")))
            or ("truncated_lines" in onboard_entry and int(onboard_entry.get("truncated_lines") or 0) != int(rec.get("truncated_lines") or 0))
            or ("unknown_arming_samples" in onboard_entry and int(onboard_entry.get("unknown_arming_samples") or 0) != int(rec.get("unknown_arming_samples") or 0))
            or ("resumed_after_gap" in onboard_entry and onboard_entry.get("resumed_after_gap") != rec.get("resumed_after_gap"))
        ):
            return False, True, matched_id
        return False, False, matched_id

    def _stamp_ulog_progress(self, target_id, rep, rec):
        """A running PX4 log download moved on: put its progress into the report as build_report would
        (the recording fields and the pending finding) without re-reading the samples."""
        rep = dict(rep)
        n = rec.get("px4_ulog_bytes")
        rec["px4_ulog_bytes"] = int(n) if n is not None and not isinstance(n, bool) else None
        for k in ("px4_ulog_download_s", "px4_ulog_rate_Bps"):
            rec[k] = _f(rec.get(k)) if rec.get(k) is not None and not isinstance(rec.get(k), bool) else None
        rep["recording"] = rec
        new_f = _ulog_pending_finding(rec["px4_ulog_bytes"], rec.get("px4_ulog_error"))
        findings = list(rep.get("findings") or [])
        for i, f in enumerate(findings):
            if isinstance(f, dict) and f.get("code") == new_f["code"]:
                if rep.get("headline") == f.get("title"):
                    rep["headline"] = new_f["title"]
                findings[i] = new_f
        rep["findings"] = findings
        self._atomic_write_text(f"{target_id}.report.json", json.dumps(rep, indent=2) + "\n")
        return rep

    def sync_onboard_flight(
        self,
        drone,
        onboard_entry,
        onboard_samples=None,
        extra_cloud_samples=None,
        events_fn=None,
        version=None,
        preferred_id=None,
        claimed_ids=(),
    ):
        """Merge onboard samples and/or stamp `.ulg` SHA-256 into `FlightStore`, rewriting atomically.
        claimed_ids: see find_matching_flight_id."""
        oid = (onboard_entry or {}).get("id")
        if not _is_safe_id(oid):
            raise ValueError(f"invalid onboard flight id: {oid!r}")
        target_id = self.find_matching_flight_id(drone, onboard_entry, preferred_id=preferred_id,
                                                 claimed_ids=claimed_ids) or oid
        existing_rep = self.get_report(target_id)

        ulog_file = onboard_entry.get("px4_ulog_file")
        ulog_sha = onboard_entry.get("px4_ulog_sha256")
        ulog_size = onboard_entry.get("px4_ulog_size")
        ulog_bytes = onboard_entry.get("px4_ulog_bytes")
        ulog_status = onboard_entry.get("px4_ulog_status")
        ulog_dl_s = onboard_entry.get("px4_ulog_download_s")
        ulog_rate = onboard_entry.get("px4_ulog_rate_Bps")
        ulog_crosscheck = onboard_entry.get("px4_ulog_crosscheck")
        ulog_error = onboard_entry.get("px4_ulog_error")
        ulog_log_id = onboard_entry.get("px4_log_id")
        ulog_mtime = onboard_entry.get("px4_log_mtime_utc")
        samples_missing = bool(onboard_entry.get("samples_missing")) if "samples_missing" in onboard_entry else None
        home_unknown = bool(onboard_entry.get("home_unknown")) if "home_unknown" in onboard_entry else None
        interrupted = bool(onboard_entry.get("interrupted")) if "interrupted" in onboard_entry else None
        truncated_lines = int(onboard_entry.get("truncated_lines") or 0) if "truncated_lines" in onboard_entry else None
        unknown_arming = int(onboard_entry.get("unknown_arming_samples") or 0) if "unknown_arming_samples" in onboard_entry else None
        resumed_gap = onboard_entry.get("resumed_after_gap") if "resumed_after_gap" in onboard_entry else None

        if onboard_samples is None:
            # Metadata-only `.ulg` digest / status update on an already-complete sample set
            if not existing_rep:
                return None
            ver = dict(existing_rep.get("version") or {})
            rec = dict(existing_rep.get("recording") or {})
            if ulog_file:
                ver["px4_ulog_file"] = ulog_file
                rec["px4_ulog_file"] = ulog_file
            if ulog_sha:
                ver["px4_ulog_sha256"] = ulog_sha
                rec["px4_ulog_sha256"] = ulog_sha
                rec.pop("px4_ulog_error", None)
            elif ulog_status in ("pending", "error", "not_found"):
                ver["px4_ulog_sha256"] = None
                rec["px4_ulog_sha256"] = None
            if ulog_size is not None:
                rec["px4_ulog_size"] = ulog_size
            if ulog_bytes is not None:
                rec["px4_ulog_bytes"] = ulog_bytes
            if ulog_status:
                ver["px4_ulog_status"] = ulog_status
                rec["px4_ulog_status"] = ulog_status
            if ulog_dl_s is not None:
                rec["px4_ulog_download_s"] = ulog_dl_s
            if ulog_rate is not None:
                rec["px4_ulog_rate_Bps"] = ulog_rate
            if ulog_crosscheck is not None:
                rec["px4_ulog_crosscheck"] = ulog_crosscheck
            if ulog_error is not None:
                rec["px4_ulog_error"] = ulog_error
            if ulog_log_id is not None:
                ver["px4_log_id"] = ulog_log_id
                rec["px4_log_id"] = ulog_log_id
            if ulog_mtime:
                ver["px4_log_mtime_utc"] = ulog_mtime
                rec["px4_log_mtime_utc"] = ulog_mtime
            if samples_missing is not None:
                rec["samples_missing"] = samples_missing
            if home_unknown is not None:
                rec["home_unknown"] = home_unknown
            if interrupted is not None:
                rec["interrupted"] = interrupted
            if truncated_lines is not None:
                rec["truncated_lines"] = truncated_lines
            if unknown_arming is not None:
                rec["unknown_arming_samples"] = unknown_arming
            if resumed_gap is not None:
                rec["resumed_after_gap"] = resumed_gap
            rec.setdefault("onboard_flight_id", oid)
            old_rec = existing_rep.get("recording") if isinstance(existing_rep.get("recording"), dict) else {}
            changed = {k for k in set(rec) | set(old_rec) if rec.get(k) != old_rec.get(k)}
            if (changed and changed <= set(ULOG_PROGRESS_KEYS) and ver == (existing_rep.get("version") or {})
                    and rec.get("px4_ulog_status") == "pending"):
                return self._stamp_ulog_progress(target_id, existing_rep, rec)
            existing_samples = self.read_samples(target_id)
            t0 = _f(existing_rep.get("start_time"), _f(existing_samples[0].get("t"), time.time()) if existing_samples else time.time())
            t1 = _f(existing_rep.get("end_time"), _f(existing_samples[-1].get("t"), t0) if existing_samples else t0)
            evs = existing_rep.get("events") if isinstance(existing_rep.get("events"), list) else []
            updated_rep = build_report(target_id, drone, t0, t1, existing_samples, evs, version=ver, recording=rec)
            self._atomic_write_text(f"{target_id}.report.json", json.dumps(updated_rep, indent=2) + "\n")
            return updated_rep

        existing_samples = self.read_samples(target_id)
        if extra_cloud_samples:
            existing_samples = list(existing_samples) + list(extra_cloud_samples)
        merged, backfilled_n = merge_flight_samples(
            existing_samples,
            onboard_samples,
            onboard_complete=bool(onboard_entry.get("complete", True)),
        )
        onboard_events = [e for e in (onboard_entry.get("events") or []) if isinstance(e, dict)]
        is_zero_sample_flight = bool(
            onboard_entry.get("samples_missing")
            or (int(onboard_entry.get("samples_count") or 0) == 0 and onboard_entry.get("complete"))
        )
        if not merged and not is_zero_sample_flight and not onboard_events:
            return existing_rep

        prev_rec = (existing_rep or {}).get("recording") if isinstance((existing_rep or {}).get("recording"), dict) else {}
        total_backfilled = max(int(prev_rec.get("backfilled_samples") or 0), int(backfilled_n))
        was_backfilled = bool(total_backfilled > 0 or prev_rec.get("onboard_backfilled"))

        if merged:
            start_t = _f(merged[0].get("t"), _f(onboard_entry.get("start_time"), time.time()))
            end_t = _f(merged[-1].get("t"), _f(onboard_entry.get("end_time"), start_t))
        else:
            start_t = _f(onboard_entry.get("start_time"), _f((existing_rep or {}).get("start_time"), time.time()))
            end_t = _f(onboard_entry.get("end_time"), _f((existing_rep or {}).get("end_time"), start_t))

        if events_fn is not None:
            events = events_fn(drone, start_t - 5.0, end_t + 5.0)
        elif isinstance(existing_rep, dict) and isinstance(existing_rep.get("events"), list):
            events = existing_rep["events"]
        else:
            events = []
        events = merge_onboard_events(events, onboard_events)

        existing_ver = existing_rep.get("version") if isinstance(existing_rep, dict) else None
        base_ver = _merge_sync_version(existing_ver, version)

        prev_log_id = prev_rec.get("px4_log_id") if prev_rec.get("px4_log_id") is not None else base_ver.get("px4_log_id")
        rec_info = {
            "onboard_backfilled": was_backfilled,
            "backfilled_samples": total_backfilled,
            "samples_missing": bool(samples_missing) if samples_missing is not None else (not merged),
            "home_unknown": bool(home_unknown) if home_unknown is not None else bool(prev_rec.get("home_unknown")),
            "interrupted": bool(interrupted) if interrupted is not None else bool(prev_rec.get("interrupted")),
            "truncated_lines": truncated_lines if truncated_lines is not None else int(prev_rec.get("truncated_lines") or 0),
            "unknown_arming_samples": unknown_arming if unknown_arming is not None else int(prev_rec.get("unknown_arming_samples") or 0),
            "resumed_after_gap": resumed_gap if resumed_gap is not None else prev_rec.get("resumed_after_gap"),
            "px4_ulog_file": ulog_file or prev_rec.get("px4_ulog_file") or base_ver.get("px4_ulog_file"),
            "px4_ulog_sha256": (
                None
                if ulog_status in ("pending", "error", "not_found") and not ulog_sha
                else (ulog_sha or prev_rec.get("px4_ulog_sha256") or base_ver.get("px4_ulog_sha256"))
            ),
            "px4_ulog_size": ulog_size if ulog_size is not None else prev_rec.get("px4_ulog_size"),
            "px4_ulog_bytes": ulog_bytes if ulog_bytes is not None else prev_rec.get("px4_ulog_bytes"),
            "px4_ulog_status": ulog_status or prev_rec.get("px4_ulog_status") or base_ver.get("px4_ulog_status"),
            "px4_ulog_download_s": ulog_dl_s if ulog_dl_s is not None else prev_rec.get("px4_ulog_download_s"),
            "px4_ulog_rate_Bps": ulog_rate if ulog_rate is not None else prev_rec.get("px4_ulog_rate_Bps"),
            "px4_ulog_crosscheck": ulog_crosscheck if ulog_crosscheck is not None else prev_rec.get("px4_ulog_crosscheck"),
            "px4_ulog_error": None if ulog_sha else (ulog_error if ulog_error is not None else prev_rec.get("px4_ulog_error")),
            "px4_log_id": ulog_log_id if ulog_log_id is not None else prev_log_id,
            "px4_log_mtime_utc": ulog_mtime or prev_rec.get("px4_log_mtime_utc") or base_ver.get("px4_log_mtime_utc"),
            "onboard_flight_id": oid,
            "onboard_events": max(len(onboard_events), int(prev_rec.get("onboard_events") or 0)),
        }

        report = build_report(
            target_id,
            drone,
            start_t,
            end_t,
            merged,
            events,
            version=base_ver,
            recording=rec_info,
        )
        if merged:
            jsonl_body = "".join(json.dumps(row, separators=(",", ":")) + "\n" for row in merged)
            self._atomic_write_text(f"{target_id}.jsonl", jsonl_body)
        self._atomic_write_text(f"{target_id}.report.json", json.dumps(report, indent=2) + "\n")
        return report

    def reanalyze(self, flight_id):
        """Recompute `<id>.report.json` from `<id>.jsonl`, preserving existing version & recording metadata."""
        if not _is_safe_id(flight_id):
            return None
        samples = self.read_samples(flight_id)
        if not samples:
            return None
        existing = self.get_report(flight_id) or {}
        drone = existing.get("drone") or (flight_id.split("_", 1)[1] if "_" in flight_id else "unknown")
        start_t = _f(samples[0].get("t"), _f(existing.get("start_time"), time.time()))
        end_t = _f(samples[-1].get("t"), _f(existing.get("end_time"), start_t))
        events = existing.get("events") if isinstance(existing.get("events"), list) else []
        ver = existing.get("version") if _has_recorded_stamp(existing.get("version")) else None
        rec = existing.get("recording") if isinstance(existing.get("recording"), dict) else None
        report = build_report(flight_id, drone, start_t, end_t, samples, events, version=ver, recording=rec)
        self._atomic_write_text(f"{flight_id}.report.json", json.dumps(report, indent=2) + "\n")
        return report

    def get_csv(self, flight_id):
        samples = self.read_samples(flight_id)
        rep = self.get_report(flight_id)
        if not samples and not self.get_raw_path(flight_id) and rep is None:
            return None
        start_t = rep.get("start_time") if isinstance(rep, dict) else None
        return build_csv(samples, start_t=start_t, report=rep)


# -- FAA waiver evidence bundle -----------------------------------------
_ZIP_EPOCH = (1980, 1, 1, 0, 0, 0)


def _candidate_ulog_roots(drone=None):
    roots = []
    for env_k in ("FLEET_API_ULOG_DIR", "DRONEOS_ULOG_DIR"):
        val = (os.environ.get(env_k) or "").strip()
        if val:
            roots.append(Path(val).expanduser())
    px4_dir_env = (os.environ.get("PX4_DIR") or "").strip()
    px4_root = Path(px4_dir_env).expanduser() if px4_dir_env else (Path.home() / "PX4-Autopilot-1.18")  # PX4 v1.18.0 SITL
    sitl_base = px4_root / "build" / "px4_sitl_default" / "rootfs"
    if isinstance(drone, str) and drone.startswith("drone") and drone[5:].isdigit():
        inst = max(0, int(drone[5:]) - 1)
        roots.append(sitl_base / str(inst) / "log")
    roots.append(sitl_base / "0" / "log")
    roots.append(sitl_base / "log")
    return roots


def _read_local_ulog_for_bundle(ulog_file, drone=None, expected_sha256=None):
    if not isinstance(ulog_file, str) or not ulog_file.strip():
        return None, None, None
    raw_p = Path(ulog_file.strip())
    if ".." in raw_p.parts or raw_p.suffix.lower() != ".ulg" or not raw_p.name:
        return None, None, None
    candidates = []
    if raw_p.is_absolute():
        candidates.append((raw_p, None))
    else:
        for r in _candidate_ulog_roots(drone=drone):
            candidates.append((r / raw_p, r))
    mismatch_sha = None
    for cand, root in candidates:
        try:
            resolved = cand.resolve()
            if root is not None:
                root_resolved = root.resolve()
                if not resolved.is_relative_to(root_resolved):
                    continue
            if not resolved.is_file():
                continue
            data = resolved.read_bytes()
        except OSError:
            continue
        actual_sha = hashlib.sha256(data).hexdigest()
        if expected_sha256 and actual_sha != expected_sha256:
            mismatch_sha = actual_sha
            continue
        return data, raw_p.name, None
    return None, None, mismatch_sha


def _summary_md(rep, manifest, manifest_source="flight_time", manifest_changed=False, ulog_included_name=None, ulog_mismatch_sha=None):
    v, rec = rep.get("version") or {}, rep.get("recording") or {}
    alt, nav, fs = rep.get("altitude") or {}, rep.get("navigation") or {}, rep.get("failsafes") or {}
    pr = rep.get("preflight_receipt")
    q = "`"
    stamp_status = v.get("stamp_status")
    git_label = "not recorded" if stamp_status == "not_recorded" else str(v.get("git_sha"))
    sync_note = (
        f" (sync-time backfilled keys: {', '.join(v['sync_time_keys'])})"
        if v.get("sync_time_keys") else ""
    )
    man_hash = _manifest_hash(manifest)
    man_line = f"- Waiver manifest: release {q}{(manifest or {}).get('release')}{q} (hash {q}{man_hash}{q})"
    if manifest_source == "export_time":
        man_line += " — export-time manifest (not snapshotted at flight time)"
    if manifest_changed:
        rec_h = ((pr or {}).get("manifest") or {}).get("hash")
        man_line += f"; **manifest changed since flight** (receipt hash {q}{rec_h}{q})"

    ulog_file = rec.get("px4_ulog_file") or v.get("px4_ulog_file")
    ulog_sha = rec.get("px4_ulog_sha256") or v.get("px4_ulog_sha256")
    ulog_status = rec.get("px4_ulog_status") or v.get("px4_ulog_status")
    log_id = rec.get("px4_log_id") if rec.get("px4_log_id") is not None else v.get("px4_log_id")
    log_mtime = rec.get("px4_log_mtime_utc") or v.get("px4_log_mtime_utc")
    if ulog_included_name:
        ulog_line = f"- PX4 log: {q}{ulog_included_name}{q} included in bundle (sha256 {q}{ulog_sha}{q})"
    elif ulog_mismatch_sha:
        ulog_line = (
            f"- PX4 log not included: local file {q}{ulog_file}{q} sha256 {q}{ulog_mismatch_sha}{q} "
            f"mismatches recorded flight sha256 {q}{ulog_sha}{q}"
        )
    elif ulog_status == "pending":
        ulog_line = (
            f"- PX4 log not included: log hash pending on the drone "
            f"(log id {q}{log_id}{q}, mtime {q}{log_mtime}{q}, "
            f"bytes {q}{rec.get('px4_ulog_bytes')}{q}, status {q}pending{q})"
        )
    else:
        ulog_line = (
            f"- PX4 log not included: stored on the drone "
            f"(log id {q}{log_id}{q}, mtime {q}{log_mtime}{q}, file {q}{ulog_file}{q}, "
            f"sha256 {q}{ulog_sha}{q}, status {q}{ulog_status}{q})"
        )

    lines = [
        f"# Flight {rep['id']}: compliance summary",
        "",
        f"- **Drone:** {rep.get('drone')}   **Operator:** {rep.get('operator')}",
        f"- **Time (UTC):** {rep.get('start_iso')} to {rep.get('end_iso')} ({rep.get('duration_s')} s, airborne {rep.get('airborne_s')} s)",
        f"- **Verdict:** {rep.get('verdict')}: {rep.get('headline')}",
        "",
        "## Software that flew (frozen version)",
        f"- fleet API {q}{git_label}{q} (image {q}{v.get('fleet_api_image_digest')}{q}){sync_note}",
        f"- drone_core {q}{v.get('drone_core_git_sha')}{q} ({v.get('drone_core_build')})",
        f"- PX4 parameters: {len(v.get('px4_params') or {})} safety-critical values, source {q}{v.get('px4_params_source')}{q}, sha256 {q}{v.get('px4_params_sha256')}{q}",
        man_line,
        f"- Onboard geofence hash {q}{v.get('geofence_onboard_hash')}{q} (configured {q}{v.get('geofence_configured_hash')}{q})",
        ulog_line,
        "",
        "## BVLOS pre-flight gate",
        (f"- Passed {sum(1 for x in (pr.get('checks') or {}).values() if x)}/{len(pr.get('checks') or {})} checks at {pr.get('time')} "
         f"(manifest {q}{(pr.get('manifest') or {}).get('hash')}{q}), signature {q}{str(pr.get('signature'))[:16]}...{q}") if pr else
        "- No pre-flight receipt (BVLOS Mode was off for this flight).",
        "",
        "## Flight",
        f"- Peak {alt.get('reported_max_agl_m')} m above Home (commanded {alt.get('commanded_agl_m')}); GPS {nav.get('gps_fix')}, "
        f"{nav.get('satellites_min')}-{nav.get('satellites_max')} sats, HDOP max {nav.get('hdop_max')}",
        f"- Failsafes: {', '.join(fs.get('reasons') or []) or 'none'}",
        f"- Samples: {rep.get('samples_count')} ({'includes ' + str(rec.get('backfilled_samples')) + ' backfilled from the drone' if rec.get('onboard_backfilled') else 'cloud live'})",
        "",
        "## Findings",
    ]
    for f in rep.get("findings") or []:
        lines.append(f"- **{f.get('severity')}** {(q + f['code'] + q + ' ') if f.get('code') else ''}{f.get('title')}")
    lines += ["", f"Integrity: every file in this archive is listed with its SHA-256 in {q}SHA256SUMS.txt{q}."]
    return "\n".join(lines) + "\n"


def build_bundle(store, flight_id, manifest=None):
    """Deterministic .zip bytes for one flight, or None if unknown: report, CSV, JSONL, flight-time waiver manifest,
    readable local .ulg (or PX4_ULOG.sha256 when stored on the drone), SUMMARY.md and SHA256SUMS.txt."""
    import zipfile
    if not _is_safe_id(flight_id):
        return None
    stored_rep = store.get_report(flight_id)
    if stored_rep is None:
        return None
    rep = json.loads(json.dumps(stored_rep))
    ver = rep.get("version") or {}
    rec = rep.get("recording") or {}
    pr = rep.get("preflight_receipt") if isinstance(rep.get("preflight_receipt"), dict) else None
    receipt_hash = ((pr or {}).get("manifest") or {}).get("hash") if isinstance((pr or {}).get("manifest"), dict) else None

    ft_man = ver.get("manifest") if isinstance(ver.get("manifest"), dict) and ver.get("manifest") else None
    if ft_man is not None:
        manifest_source = "flight_time"
        chosen_body = _clean_manifest_body(ft_man) or {k: v for k, v in ft_man.items() if not str(k).startswith("_")}
        chosen_hash = _manifest_hash(ft_man)
    else:
        manifest_source = "export_time"
        chosen_body = {k: v for k, v in (manifest or {}).items() if not str(k).startswith("_") and k != "hash"}
        chosen_hash = _manifest_hash(manifest)

    manifest_changed = bool(receipt_hash and chosen_hash != receipt_hash)
    if manifest_changed and not any(f.get("code") == "manifest_changed_since_flight" for f in (rep.get("findings") or [])):
        findings = [f for f in (rep.get("findings") or []) if f.get("severity") != "OK"]
        findings.append({
            "code": "manifest_changed_since_flight",
            "severity": "CRITICAL",
            "subsystem": "Release Freeze / Waiver Manifest",
            "title": f"Waiver manifest changed since flight (receipt {receipt_hash} != {chosen_hash or 'unknown'})",
            "detail": f"Pre-flight receipt signed manifest hash {receipt_hash}, but bundled manifest has hash {chosen_hash or 'unknown'} (manifest changed since flight).",
            "recommendation": "Export against the exact frozen release manifest that flew; do not submit mismatched manifest evidence.",
        })
        findings = _sort_findings(findings)
        rep["findings"] = findings
        rep["verdict"] = "ANOMALY"
        rep["headline"] = findings[0]["title"]

    ulog_file = rec.get("px4_ulog_file") or ver.get("px4_ulog_file")
    ulog_sha = rec.get("px4_ulog_sha256") or ver.get("px4_ulog_sha256")
    ulog_bytes, ulog_arcname, ulog_mismatch_sha = _read_local_ulog_for_bundle(
        ulog_file, drone=rep.get("drone"), expected_sha256=ulog_sha
    )
    if ulog_mismatch_sha:
        findings = [f for f in (rep.get("findings") or []) if f.get("severity") != "OK"]
        findings.append({
            "code": "px4_ulog_sha256_mismatch",
            "severity": "CRITICAL",
            "subsystem": "Flight Recording (PX4 ULog)",
            "title": "Local PX4 ULog SHA-256 mismatches recorded flight digest",
            "detail": f"Local file {ulog_file!r} hashed to {ulog_mismatch_sha}, expected {ulog_sha}; excluded from bundle.",
            "recommendation": "Do not export tampered or mismatched ULog files; verify the original PX4 log.",
        })
        findings = _sort_findings(findings)
        rep["findings"] = findings
        rep["verdict"] = "ANOMALY"
        rep["headline"] = findings[0]["title"]
    if ulog_bytes is not None and not ulog_sha:
        ulog_sha = hashlib.sha256(ulog_bytes).hexdigest()
        rec["px4_ulog_sha256"] = ulog_sha
        ver["px4_ulog_sha256"] = ulog_sha

    files_bytes = {
        f"{flight_id}.report.json": (json.dumps(rep, indent=2, sort_keys=True) + "\n").encode("utf-8"),
    }
    raw = store.get_raw_path(flight_id)
    samples = store.read_samples(flight_id)
    csv_text = build_csv(samples, start_t=rep.get("start_time"), report=rep)
    files_bytes[f"{flight_id}.csv"] = csv_text.encode("utf-8")
    if raw:
        files_bytes[f"{flight_id}.jsonl"] = Path(raw).read_bytes()
    files_bytes["bvlos_release.json"] = (json.dumps(chosen_body, indent=2, sort_keys=True) + "\n").encode("utf-8")
    summary_manifest = dict(chosen_body)
    if chosen_hash and "hash" not in summary_manifest:
        summary_manifest["hash"] = chosen_hash
    files_bytes["SUMMARY.md"] = _summary_md(
        rep,
        summary_manifest,
        manifest_source=manifest_source,
        manifest_changed=manifest_changed,
        ulog_included_name=ulog_arcname,
        ulog_mismatch_sha=ulog_mismatch_sha,
    ).encode("utf-8")
    if ulog_bytes is not None and ulog_arcname:
        files_bytes[ulog_arcname] = ulog_bytes
    elif ulog_sha:
        files_bytes["PX4_ULOG.sha256"] = f"{ulog_sha}  {Path(ulog_file or 'px4.ulg').name}\n".encode("utf-8")

    sums = [f"{hashlib.sha256(files_bytes[n]).hexdigest()}  {n}" for n in sorted(files_bytes)]
    files_bytes["SHA256SUMS.txt"] = ("\n".join(sums) + "\n").encode("utf-8")
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for n in sorted(files_bytes):
            zi = zipfile.ZipInfo(f"{flight_id}/{n}", date_time=_ZIP_EPOCH)
            zi.compress_type = zipfile.ZIP_DEFLATED
            zi.external_attr = 0o644 << 16
            z.writestr(zi, files_bytes[n])
    return buf.getvalue()
