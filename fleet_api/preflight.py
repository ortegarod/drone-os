"""BVLOS Mode pre-flight readiness gate.

evaluate() runs 13 checks for one drone against the frozen waiver manifest (config/bvlos_release.json,
or the runtime copy written by POST /api/v1/bvlos/freeze):
  software   PX4 firmware version, fleet API + drone_core git SHA (prefix match), PX4 link fresh
  px4_params every pinned PX4 parameter matches live PX4 (exact, or {"min", "max"})
  can_arm    PX4 reports health.can_arm is true (missing counts as false)
  failsafe   no active PX4 failsafe or failsafe_reasons (including GCS/data link loss)
  geofence   fence onboard & verified (hash match, no error), >= min Rally Points that PX4 will use
             (>= 10 m from Home), above-tree cruise floor set, and the fence inside the site's
             operating band when the release config sets one (min_cruise_floor_m / max_ceiling_m)
  gps        3D fix or better, satellites >= min, HDOP <= max
  battery    >= min percent
  battery_reserve  >= min percent plus two RTL_LAND_DELAY pauses at PX4's own draw estimate
  airspace   ADS-B feed healthy, no caution/warning traffic for this drone
  logger     onboard flight logger running
  remote_id  PX4 Open Drone ID healthy with COM_ARM_ODID >= min, or an operator attestation of a
             standalone FAA DoC-listed broadcast module made within remote_id_attestation_max_age_h
  onboard_checks  PATROL, LZ_CHECK and both DAA arming checks (DAA_PATROL, DAA_LANDING) in force in PX4
  landing_check   drone_landing has the landing pads; a silent detector only warns ("warn": true), because
             landing "not checked" is the designed fallback
A check may carry "warn": true while ok: it doesn't block, the pilot should know.
In BVLOS Mode the fleet API refuses takeoff and job start (HTTP 409) with the failing checks, and
stamps a signed receipt (HMAC-SHA256) into the command log, which the flight report picks up.
"""

import calendar
import hashlib
import hmac
import json
import logging
import math
import os
import secrets
import tempfile
import threading
import time
from pathlib import Path

import geofence as geomod

log = logging.getLogger("preflight")

_LOCAL_BUNDLED = Path(__file__).resolve().parent / "config" / "bvlos_release.json"
BUNDLED = _LOCAL_BUNDLED if _LOCAL_BUNDLED.parent.is_dir() else Path(__file__).resolve().parent.parent / "config" / "bvlos_release.json"
AIRSPACE_MAX_AGE_S = 15.0   # same limit as an armed drone: older traffic data counts as no feed
MAVLINK_MAX_AGE_S = 5.0     # companion MAVLink link must have seen a PX4 packet within 5 s
GOOD_FIX = ("3D", "DGPS", "RTK_FLOAT", "RTK_FIXED")
CHECK_IDS = ("software", "px4_params", "can_arm", "failsafe", "geofence", "gps", "battery", "battery_reserve", "airspace",
             "logger", "remote_id", "onboard_checks", "landing_check")
RESERVE_PAUSES = 2   # a crash of the landing check sends PX4 into a full second RTL_LAND_DELAY pause (bvlos-safety.mdx)
_NUM_MANIFEST_KEYS = ("min_battery_percent", "max_hdop", "min_satellites", "min_rally_points", "remote_id_min_com_arm_odid")
_BOOL_MANIFEST_KEYS = ("require_cruise_floor", "require_adsb_feed")
# Optional (number or null): the site's operating band and how long a Remote ID attestation lasts.
_OPT_NUM_MANIFEST_KEYS = ("min_cruise_floor_m", "max_ceiling_m", "remote_id_attestation_max_age_h")
_FENCE_MARGIN_KEYS = geomod.FENCE_MARGIN_KEYS
_MARGIN_LIVE_PARAMS = ("MPC_XY_VEL_MAX", "MPC_ACC_HOR", "MPC_JERK_AUTO", "MPC_Z_VEL_MAX_UP", "MPC_ACC_DOWN_MAX")
RALLY_MIN_FROM_HOME_M = 10.0   # PX4 RTL ignores rally points closer than this to Home (rtl.cpp findRtlDestination)
PX4_DEFAULT_MAX_SPEED_MPS = 12.0   # PX4 v1.18 MPC_XY_VEL_MAX default (mc_pos_control/multicopter_position_control_limits_params.yaml:5-12)
_speed_warn_lock = threading.Lock()
_speed_warned = set()
_speed_cache = {}   # str(path) -> (mtime_ns, size, val)


def _is_finite_number(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))


def _valid_param_spec(spec):
    if _is_finite_number(spec):
        return True
    if not isinstance(spec, dict) or not spec:
        return False
    lo, hi = spec.get("min"), spec.get("max")
    if lo is None and hi is None:
        return False
    if lo is not None and not _is_finite_number(lo):
        return False
    if hi is not None and not _is_finite_number(hi):
        return False
    return True


def manifest_error(m):
    """Empty string if `m` is a valid BVLOS release manifest dict, else a clear fail-closed reason."""
    if not isinstance(m, dict) or not m:
        return "release manifest missing/unreadable"
    if m.get("_error"):
        return str(m["_error"])
    for k in ("release", "px4_firmware_version"):
        if not isinstance(m.get(k), str) or not m[k].strip():
            return f"release manifest missing/unreadable: invalid {k}"
    params = m.get("px4_params")
    if not isinstance(params, dict) or not params or not all(_valid_param_spec(v) for v in params.values()):
        return "release manifest missing/unreadable: invalid px4_params"
    for k in _NUM_MANIFEST_KEYS:
        if not _is_finite_number(m.get(k)):
            return f"release manifest missing/unreadable: invalid {k}"
    for k in _BOOL_MANIFEST_KEYS:
        if not isinstance(m.get(k), bool):
            return f"release manifest missing/unreadable: invalid {k}"
    for k in _OPT_NUM_MANIFEST_KEYS:
        if m.get(k) is not None and not _is_finite_number(m.get(k)):
            return f"release manifest missing/unreadable: invalid {k}"
    fm = m.get("fence_margin")
    if not isinstance(fm, dict):
        return "release manifest missing/unreadable: invalid fence_margin"
    for k in _FENCE_MARGIN_KEYS:
        v = fm.get(k)
        if not _is_finite_number(v) or (float(v) <= 0 if k == "reaction_time_s" else float(v) < 0):
            return f"release manifest missing/unreadable: invalid fence_margin.{k}"
    for k, v in fm.items():
        if k not in _FENCE_MARGIN_KEYS and (not _is_finite_number(v) or float(v) < 0):
            return f"release manifest missing/unreadable: invalid fence_margin.{k}"
    return ""


def _load_manifest_file(path, label):
    p = Path(path)
    try:
        raw = p.read_text(encoding="utf-8")
    except OSError:
        return {"_error": f"release manifest missing/unreadable ({label} not found)"}
    try:
        obj = json.loads(raw)
    except ValueError:
        return {"_error": f"release manifest missing/unreadable ({label} invalid JSON)"}
    err = manifest_error(obj)
    if err:
        return {"_error": f"{err} ({label})"}
    return obj


def pinned_max(manifest, param):
    """The upper value a release manifest pins for a PX4 param: the number itself, or `max` of a {min, max}
    spec. None when the manifest is unreadable or doesn't pin an upper value."""
    if not isinstance(manifest, dict) or manifest.get("_error"):
        return None
    params = manifest.get("px4_params")
    spec = params.get(param) if isinstance(params, dict) else None
    if not _valid_param_spec(spec):
        return None
    v = spec if _is_finite_number(spec) else spec.get("max")
    return float(v) if _is_finite_number(v) else None


def max_speed_mps(manifest_path=None):
    """Top horizontal speed (m/s) from the bundled manifest's MPC_XY_VEL_MAX pin, or PX4's 12.0 default."""
    p = Path(BUNDLED if manifest_path is None else manifest_path)
    key = str(p)
    why = None
    val = None
    st_sig = None
    try:
        st = p.stat()
        st_sig = (st.st_mtime_ns, st.st_size)
        with _speed_warn_lock:
            cached = _speed_cache.get(key)
        if cached is not None and cached[:2] == st_sig:
            return cached[2]
        obj = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, ValueError) as exc:
        why = f"cannot read {p} ({exc})"
    else:
        params = obj.get("px4_params") if isinstance(obj, dict) else None
        spec = params.get("MPC_XY_VEL_MAX") if isinstance(params, dict) else None
        if _is_finite_number(spec) and float(spec) > 0:
            val = float(spec)
        elif isinstance(spec, dict) and _valid_param_spec(spec) and _is_finite_number(spec.get("max")) and float(spec["max"]) > 0:
            if spec.get("min") is None or float(spec["min"]) <= float(spec["max"]):
                val = float(spec["max"])
            else:
                why = f"invalid MPC_XY_VEL_MAX pin {spec!r} in {p}"
        else:
            why = f"missing or invalid MPC_XY_VEL_MAX pin in {p}"
    if val is not None:
        with _speed_warn_lock:
            _speed_warned.discard(key)
            if st_sig is not None:
                _speed_cache[key] = (st_sig[0], st_sig[1], val)
        return val
    with _speed_warn_lock:
        _speed_cache.pop(key, None)
        should_warn = key not in _speed_warned
        if should_warn:
            _speed_warned.add(key)
    if should_warn:
        log.warning("falling back to PX4 default MPC_XY_VEL_MAX=%g m/s: %s", PX4_DEFAULT_MAX_SPEED_MPS, why)
    return PX4_DEFAULT_MAX_SPEED_MPS


def _canon(obj):
    return json.dumps(obj, sort_keys=True, separators=(",", ":"))


def manifest_hash(m):
    if manifest_error(m):
        return None
    return hashlib.sha256(_canon({k: v for k, v in m.items() if not k.startswith("_")}).encode()).hexdigest()[:12]


def _param_ok(spec, live):
    if live is None or isinstance(live, bool):
        return False
    try:
        live = float(live)
    except (TypeError, ValueError):
        return False
    if not math.isfinite(live):
        return False
    if isinstance(spec, dict):
        return (spec.get("min") is None or live >= float(spec["min"]) - 1e-6) and \
               (spec.get("max") is None or live <= float(spec["max"]) + 1e-6)
    return abs(live - float(spec)) <= max(1e-3, abs(float(spec)) * 1e-6)


_HEX = set("0123456789abcdef")


def _sha_ok(pin, live):
    if not pin or not live:
        return False
    pin, live = str(pin).strip().lower(), str(live).strip().lower()
    if pin.endswith("-dirty") or live.endswith("-dirty"):
        return False
    if not set(pin) <= _HEX or not set(live) <= _HEX:   # "unknown" or a tag is not a commit id
        return False
    n = min(len(pin), len(live))
    return n >= 7 and pin[:n] == live[:n]


def _attestation_fresh(att, max_age_h, now=None):
    """An attestation counts only for max_age_h hours (null = no expiry); the operator re-confirms the module."""
    if max_age_h is None:
        return True
    try:
        t = calendar.timegm(time.strptime(att.get("time") or "", "%Y-%m-%dT%H:%M:%SZ"))
    except (TypeError, ValueError):
        return False
    return -60.0 <= (now if now is not None else time.time()) - t <= float(max_age_h) * 3600.0


def onboard_check_problems(caps, landing):
    """Why the onboard PX4 registrations are not in force: PATROL + DAA_PATROL (drone_patrol, through drone_core's
    capabilities) and LZ_CHECK + DAA_LANDING (drone_landing's lz_status). PX4 v1.18 drops a plain arming check silently
    after 4 unanswered 300 ms requests (~1.2 s; 11 before its first reply; src/modules/commander/
    HealthAndArmingChecks/checks/externalChecks.cpp:275-283, externalChecks.hpp:72-75) and arming is then not blocked;
    the nodes report that and register again once disarmed. [] = all in force."""
    problems = []
    patrol = next((x for x in (caps or {}).get("modes") or [] if isinstance(x, dict) and x.get("name") == "PATROL"), None)
    if not patrol:
        problems.append("drone_patrol not reporting: no onboard DAA arming check")
    elif not patrol.get("heartbeat_fresh"):
        problems.append("drone_patrol heartbeat stale: onboard DAA arming check unknown")
    else:
        out = [w for w, ok in (("PATROL mode", patrol.get("registered") is True),
                               ("DAA arming check", patrol.get("daa_check_registered") is True)) if not ok]
        if out:
            problems.append(patrol.get("problem") or f"{' and '.join(out)} not in force in PX4")
    # drone_core judges drone_landing's lz_status onboard, as it does drone_patrol's heartbeat (1 s); the lz_status
    # copy here crosses the radio link and only counts as missing after LZ_STATUS_STALE_S.
    onboard_landing = (caps or {}).get("landing")
    if not isinstance(landing, dict):
        problems.append("drone_landing not reporting: no onboard landing-spot check or second DAA arming check")
    elif isinstance(onboard_landing, dict) and onboard_landing.get("heartbeat_fresh") is False:
        problems.append("drone_landing heartbeat stale: onboard landing-spot check and DAA_LANDING arming check unknown")
    else:
        if not landing.get("registered"):
            problems.append(landing.get("registration_problem") or "LZ_CHECK mode not in force in PX4")
        if landing.get("daa_check_registered") is not True:
            problems.append(landing.get("daa_check_problem") or "DAA_LANDING DAA arming check not in force in PX4")
    return problems


def landing_check_problems(landing):
    """-> (problems, warnings) for the onboard landing-spot check being usable on this flight. landing: drone_landing's
    lz_status. Registration itself is onboard_checks'."""
    if not isinstance(landing, dict):
        return ["drone_landing not reporting: no onboard landing-spot check"], []
    problems, warnings = [], []
    if not landing.get("pads_valid"):
        problems.append("drone_landing has no landing pads from the onboard fence loader: every Return lands unchecked")
    if not landing.get("detector_ok"):
        warnings.append("object detector not reporting to the landing check: Returns land after the "
                        "RTL_LAND_DELAY pause marked 'not checked' (the designed fallback), with no look at the pad")
    return problems, warnings


def battery_reserve(view, caps, min_percent):
    """-> (ok, detail). The launch minimum plus RESERVE_PAUSES x RTL_LAND_DELAY of hover. The draw is PX4's own
    estimate: battery_status.time_remaining_s = state_of_charge x BAT1_CAPACITY / average current, where the average
    starts at BAT_AVRG_CURRENT and is learnt in flight (PX4 v1.18 src/lib/battery/battery.cpp:383-419), so
    remaining / time_remaining is the fraction PX4 expects to use per second of flight."""
    bat = (view or {}).get("battery") or {}
    pct, t_rem = bat.get("percent"), bat.get("time_remaining_s")
    delay = ((caps or {}).get("px4_params") or {}).get("RTL_LAND_DELAY")
    if not _is_finite_number(delay):
        return False, "RTL_LAND_DELAY not reported by the drone: the landing pause can't be budgeted"
    if float(delay) < 0:
        return False, f"RTL_LAND_DELAY {float(delay):g} s holds without limit: the landing pause can't be budgeted"
    if not _is_finite_number(pct) or not _is_finite_number(t_rem) or float(t_rem) <= 0 or float(pct) <= 0:
        return False, ("PX4 gives no flight-time estimate, so the two landing pauses can't be budgeted. Set the PX4 "
                       "params BAT1_CAPACITY (the pack's capacity in mAh; the default -1 means unset) and "
                       "BAT_AVRG_CURRENT (hover current in A from a flight log; default 15 A), then reboot PX4")
    per_s = float(pct) / float(t_rem)                     # % per second of flight
    pauses_pct = RESERVE_PAUSES * float(delay) * per_s
    need = float(min_percent or 0) + pauses_pct
    detail = (f"{float(pct):g}%, needs {need:.1f}%: launch minimum {float(min_percent or 0):g}% + "
              f"{RESERVE_PAUSES} x RTL_LAND_DELAY {float(delay):g} s at {per_s * 60:.2f}%/min "
              f"(PX4 estimate {float(t_rem) / 60:.1f} min left) = {pauses_pct:.1f}%")
    return float(pct) >= need, detail


def evaluate(drone, view, caps, fence_drone, fence, traffic, manifest, attestation=None, fleet_api_sha=None, landing=None):
    """-> {"drone", "ready", "checks": [{"id", "ok", "detail"}], "manifest": {...}}
    landing: drone_landing's latest lz_status (fleet.lz_status), None when it isn't reporting."""
    m = manifest if isinstance(manifest, dict) else {}
    m_err = manifest_error(m)
    caps = caps or {}
    checks = []

    def add(cid, ok, detail):
        checks.append({"id": cid, "ok": bool(ok), "detail": detail})

    if m_err:
        for cid in CHECK_IDS:
            if cid == "logger":
                add("logger", caps.get("onboard_logger_ok") is True,
                    "onboard flight logger running" if caps.get("onboard_logger_ok") else f"onboard logger not ok ({caps.get('onboard_logger_ok')})")
            else:
                add(cid, False, m_err)
        return {"drone": drone, "ready": False, "checks": checks,
                "failing": [c["id"] for c in checks if not c["ok"]],
                "manifest": {"release": None, "hash": None}, "time": round(time.time(), 2)}

    # 1 software
    fw, want_fw = caps.get("px4_firmware_version"), m.get("px4_firmware_version")
    mav_age = caps.get("mavlink_rx_age_s")
    problems = []
    if not view.get("online"):
        problems.append("drone offline")
    if fw is None:
        problems.append("PX4 link stale (no firmware version)")
    elif want_fw and fw != want_fw:
        problems.append(f"PX4 {fw}, waiver requires {want_fw}")
    if _is_finite_number(mav_age) and float(mav_age) > MAVLINK_MAX_AGE_S:
        problems.append(f"PX4 MAVLink link stale ({float(mav_age):.1f} s)")
    elif "mavlink_rx_age_s" in caps and mav_age is None and fw is not None:
        problems.append("PX4 MAVLink link stale (no packets received)")
    for key, live, label in (("git_sha", fleet_api_sha, "fleet API"), ("drone_core_git_sha", caps.get("drone_core_git_sha"), "drone_core")):
        pin = m.get(key)
        live_s = str(live or "unknown").strip()
        pin_s = str(pin or "").strip()
        if not pin_s:
            problems.append(f"{label} version not pinned (freeze a release)")
        elif live_s.lower().endswith("-dirty"):
            problems.append(f"{label} {live_s[:24]} has uncommitted code (dirty working tree)")
        elif pin_s.lower().endswith("-dirty"):
            problems.append(f"pinned {label} {pin_s[:24]} has uncommitted code (re-freeze from a clean commit)")
        elif not _sha_ok(pin_s, live_s):
            problems.append(f"{label} {live_s[:18]} is not the frozen {pin_s[:12]}")
    add("software", not problems, "; ".join(problems) or
        f"PX4 {fw}, fleet API {str(fleet_api_sha)[:12]}, drone_core {str(caps.get('drone_core_git_sha'))[:12]} = frozen release")

    # 2 px4_params
    live = caps.get("px4_params") or {}
    bad = []
    for k, spec in (m.get("px4_params") or {}).items():
        if not _param_ok(spec, live.get(k)):
            bad.append(f"{k}={live.get(k)!r} (needs {spec})")
    live_rtl, live_ver = live.get("RTL_RETURN_ALT"), live.get("GF_MAX_VER_DIST")
    if _is_finite_number(live_rtl) and _is_finite_number(live_ver):
        rtl_f, ver_f = float(live_rtl), float(live_ver)
        fa_ceil = ((fence or {}).get("flight_area") or {}).get("max_altitude_m") if isinstance(fence, dict) else None
        eff_ceil = (
            min(ver_f, float(fa_ceil))
            if (isinstance(fence, dict) and (fence_drone or {}).get("applies") and not (fence_drone or {}).get("fence_error") and _is_finite_number(fa_ceil))
            else ver_f
        )
        lim_f = eff_ceil - geomod.RTL_CEILING_MARGIN_M
        ceil_desc = (
            f"GF_MAX_VER_DIST={ver_f:g} m / flight-area ceiling {eff_ceil:g} m"
            if eff_ceil != ver_f
            else f"GF_MAX_VER_DIST={ver_f:g} m"
        )
        if rtl_f > lim_f + 1e-6:
            bad.append(
                f"RTL_RETURN_ALT={rtl_f:g} m exceeds {ceil_desc} - {geomod.RTL_CEILING_MARGIN_M:g} m ({lim_f:g} m)"
            )
        elif isinstance(fence, dict) and (fence_drone or {}).get("applies") and not (fence_drone or {}).get("fence_error"):
            max_rally_alt = max(
                (0.0, *(float(rp.get("alt_m") or 0.0) for rp in (fence.get("rally_points") or []) if _is_finite_number(rp.get("alt_m") or 0.0)))
            )
            if rtl_f + max_rally_alt > lim_f + 1e-6:
                bad.append(
                    f"RTL_RETURN_ALT={rtl_f:g} m + rally alt_m {max_rally_alt:g} m ({rtl_f + max_rally_alt:g} m) "
                    f"exceeds {ceil_desc} - {geomod.RTL_CEILING_MARGIN_M:g} m ({lim_f:g} m)"
                )
    if (isinstance(fence, dict) and (fence_drone or {}).get("applies") and not (fence_drone or {}).get("fence_error")
            and _is_finite_number(fence.get("rtl_return_alt_m")) and _is_finite_number(live_rtl)):
        want_rtl = float(fence["rtl_return_alt_m"])
        if not _param_ok(want_rtl, live_rtl):
            bad.append(f"RTL_RETURN_ALT={float(live_rtl):g} m differs from fence rtl_return_alt_m={want_rtl:g} m")
    # The onboard landing-spot check takes over during Return's pause RTL_DESCEND_ALT above the pad's ground: that
    # pause must be above the trees (the site's cruise floor) and PX4 never descends to it from below RTL_RETURN_ALT.
    live_desc = live.get("RTL_DESCEND_ALT")
    fence_floor = (fence or {}).get("min_cruise_altitude_m") if isinstance(fence, dict) else None
    if _is_finite_number(live_desc):
        desc_f = float(live_desc)
        if (isinstance(fence, dict) and (fence_drone or {}).get("applies") and not (fence_drone or {}).get("fence_error")
                and _is_finite_number(fence_floor) and desc_f + 1e-6 < float(fence_floor)):
            bad.append(f"RTL_DESCEND_ALT={desc_f:g} m is below the cruise floor {float(fence_floor):g} m "
                       "(the landing-spot check pauses there)")
        if _is_finite_number(live_rtl) and desc_f > float(live_rtl) + 1e-6:
            bad.append(f"RTL_DESCEND_ALT={desc_f:g} m is above RTL_RETURN_ALT={float(live_rtl):g} m")
    n_checked = len(m.get("px4_params") or {})
    add("px4_params", not bad, ("drifted: " + ", ".join(bad)) if bad
        else f"{n_checked} pinned PX4 params match live PX4")

    # 3 can_arm
    health = view.get("health") or {}
    can_arm = health.get("can_arm")
    if can_arm is True:
        add("can_arm", True, "PX4 pre-flight checks pass (can_arm=true)")
    else:
        why = ["PX4 arming readiness unknown (can_arm missing)" if can_arm is None
               else "PX4 refuses arming (can_arm=false)"]
        failures = [str(x) for x in (health.get("failures") or []) if x]
        warnings = [str(x) for x in (health.get("warnings") or []) if x]
        if failures:
            why.append("failures: " + ", ".join(failures))
        elif warnings:
            why.append("warnings: " + ", ".join(warnings))
        add("can_arm", False, "; ".join(why))

    # 4 failsafe
    raw_reasons = view.get("failsafe_reasons")
    if isinstance(raw_reasons, (list, tuple, set)):
        fs_reasons = [str(r) for r in raw_reasons if r]
    elif raw_reasons:
        fs_reasons = [str(raw_reasons)]
    else:
        fs_reasons = []
    fs_active = bool(view.get("failsafe")) or bool(fs_reasons)
    if not fs_active:
        add("failsafe", True, "no active PX4 failsafe")
    else:
        named = ", ".join(fs_reasons) if fs_reasons else "PX4 failsafe flag set"
        add("failsafe", False, f"PX4 failsafe active: {named}")

    # 5 geofence
    fd, f = fence_drone or {}, fence or {}
    problems = []
    rally = 0
    floor_m = float(f.get("min_cruise_altitude_m") or 0) if isinstance(f, dict) else 0.0
    ceil_m = f.get("max_altitude_m") if isinstance(f, dict) else None
    if fd.get("fence_error"):
        problems.append(str(fd["fence_error"]))
    else:
        if not f:
            problems.append("no property fence")
        if not fd.get("applies"):
            problems.append("Home is not inside the fence")
        if not fd.get("onboard"):
            onb_err = fd.get("onboard_error")
            problems.append(f"fence not confirmed onboard PX4 ({onb_err})" if onb_err else "fence not confirmed onboard PX4")
        onboard_rally = int(fd.get("rally_points") or 0)
        usable = fd.get("rally_points_usable")
        rally = min(onboard_rally, int(usable)) if usable is not None else 0
        if rally < int(m.get("min_rally_points") or 0):
            why = ("Home unknown" if usable is None else
                   f"{onboard_rally - rally} closer than {RALLY_MIN_FROM_HOME_M:g} m to Home, PX4 ignores those" if rally < onboard_rally else "")
            problems.append(f"{rally} usable backup landing spot(s) onboard, needs {m.get('min_rally_points')}"
                            + (f" ({why})" if why else ""))
        if m.get("require_cruise_floor") and not floor_m > 0:
            problems.append("no above-tree cruise floor set")
        if m.get("min_cruise_floor_m") is not None and f and floor_m < float(m["min_cruise_floor_m"]):
            problems.append(f"cruise floor {floor_m:g} m is below the release's {float(m['min_cruise_floor_m']):g} m")
        if m.get("max_ceiling_m") is not None and f and (ceil_m is None or float(ceil_m) > float(m["max_ceiling_m"])):
            problems.append(f"fence ceiling {ceil_m} m is above the release's {float(m['max_ceiling_m']):g} m")
        if f and fd.get("applies"):
            if any(not _is_finite_number(live.get(k)) or float(live[k]) <= 0 for k in _MARGIN_LIVE_PARAMS):
                problems.append("live PX4 speed limits unknown: cannot confirm the fence margin")
            else:
                need_m = geomod.contingency_margins({k: float(live[k]) for k in _MARGIN_LIVE_PARAMS}, m["fence_margin"])
                fg_margin = f.get("margin") if isinstance(f.get("margin"), dict) else {}
                stored_h = fg_margin.get("horizontal_m")
                if not _is_finite_number(stored_h) or int(stored_h) < need_m["horizontal_m"]:
                    sh_txt = "0" if not _is_finite_number(stored_h) else f"{int(stored_h)}"
                    problems.append(
                        f"fence margin {sh_txt} m is less than the {need_m['horizontal_m']} m "
                        f"this drone needs at its live MPC_XY_VEL_MAX {float(live['MPC_XY_VEL_MAX']):g} m/s"
                    )
                stored_v = fg_margin.get("vertical_m")
                if not _is_finite_number(stored_v) or int(stored_v) < need_m["vertical_m"]:
                    sv_txt = "0" if not _is_finite_number(stored_v) else f"{int(stored_v)}"
                    problems.append(
                        f"vertical fence margin {sv_txt} m is less than the {need_m['vertical_m']} m "
                        f"this drone needs at its live MPC_Z_VEL_MAX_UP {float(live['MPC_Z_VEL_MAX_UP']):g} m/s"
                    )
    add("geofence", not problems, "; ".join(problems) or
        f"onboard hash {fd.get('hash')}, {rally} usable backup spot(s), floor {floor_m:g} m"
        + (f", ceiling {float(ceil_m):g} m" if ceil_m is not None else ""))

    # 4 gps
    g = view.get("gps") or {}
    problems = []
    if g.get("fix") not in GOOD_FIX:
        problems.append(f"fix {g.get('fix')}")
    if (g.get("satellites") or 0) < m.get("min_satellites", 0):
        problems.append(f"{g.get('satellites')} satellites < {m.get('min_satellites')}")
    hd = g.get("hdop")
    if hd is None or hd > m.get("max_hdop", 99):
        problems.append(f"HDOP {hd} > {m.get('max_hdop')}")
    if g.get("jamming_detected"):
        problems.append("GPS jamming detected")
    if g.get("spoofing_detected"):
        problems.append("GPS spoofing detected")
    add("gps", not problems, "; ".join(problems) or f"{g.get('fix')} fix, {g.get('satellites')} sats, HDOP {hd}")

    # 5 battery
    pct = (view.get("battery") or {}).get("percent")
    # DroneOS's own launch rule from the release manifest, not a PX4 threshold (PX4 warns at BAT_LOW_THR etc.).
    add("battery", pct is not None and pct >= m.get("min_battery_percent", 0),
        f"{pct}% (DroneOS launch minimum {m.get('min_battery_percent')}%)")
    add("battery_reserve", *battery_reserve(view, caps, m.get("min_battery_percent", 0)))

    # 6 airspace
    t = traffic or {}
    feed = t.get("feed") or {}
    near = [c for c in (t.get("conflicts") or {}).get(drone, []) if c.get("tier") in ("caution", "warning")]
    onboard_st = (t.get("onboard_status") or {}).get(drone)
    problems = []
    if m.get("require_adsb_feed") and not feed.get("ok"):
        age = feed.get("age_s")
        problems.append(f"ADS-B feed not healthy ({feed.get('error') or 'stale'}; "
                        f"{'no data yet' if age is None else f'data {age:g} s old'}, refreshing)")
    elif m.get("require_adsb_feed") and (feed.get("age_s") is None or feed["age_s"] > AIRSPACE_MAX_AGE_S):
        problems.append(f"ADS-B data {feed.get('age_s')} s old (needs <= {AIRSPACE_MAX_AGE_S:g} s)")
    if isinstance(onboard_st, dict) and onboard_st.get("fresh") and not onboard_st.get("surveillance_ok", True):
        problems.append(f"onboard DAA: {onboard_st.get('surveillance_problem') or 'surveillance unhealthy'}")
    if near:
        problems.append("traffic: " + ", ".join(f"{c.get('callsign') or c['icao']} {c['tier']} {c['range_m']:.0f} m" for c in near))
    add("airspace", not problems, "; ".join(problems) or
        f"{feed.get('source')} feed {feed.get('age_s')} s old, no caution/warning traffic")

    # 7 logger
    add("logger", caps.get("onboard_logger_ok") is True,
        "onboard flight logger running" if caps.get("onboard_logger_ok") else f"onboard logger not ok ({caps.get('onboard_logger_ok')})")

    # 8 remote_id
    rid = caps.get("remote_id") or {}
    odid = int(rid.get("com_arm_odid") or 0)
    need = int(m.get("remote_id_min_com_arm_odid") or 1)
    if rid.get("status_ok") and odid >= need:
        add("remote_id", True, f"PX4 Open Drone ID healthy, COM_ARM_ODID={odid}")
    elif attestation and _attestation_fresh(attestation, m.get("remote_id_attestation_max_age_h")):
        add("remote_id", True, f"operator attests standalone broadcast module {attestation.get('module')} "
                               f"serial {attestation.get('serial')} ({attestation.get('by')}, {attestation.get('time')}); "
                               f"not monitored by PX4")
    elif attestation:
        add("remote_id", False, f"Remote ID attestation for {attestation.get('module')} serial {attestation.get('serial')} "
                                f"from {attestation.get('time')} is older than {m.get('remote_id_attestation_max_age_h'):g} h: "
                                f"check the module is fitted and broadcasting, then attest again")
    else:
        add("remote_id", False, f"no Remote ID: PX4 says {rid.get('error') or 'unknown'}, COM_ARM_ODID={odid}; "
                                f"needs COM_ARM_ODID >= {need} with a healthy module, or an attested broadcast module")

    # 11 onboard_checks
    problems = onboard_check_problems(caps, landing)
    add("onboard_checks", not problems, "; ".join(problems) or
        "PATROL mode, LZ_CHECK mode and both DAA arming checks in force in PX4")

    # 12 landing_check
    problems, warnings = landing_check_problems(landing)
    add("landing_check", not problems, "; ".join(problems + warnings) or
        "landing pads loaded, object detector reporting: every Return looks at the pad before landing")
    if warnings and not problems:
        checks[-1]["warn"] = True

    return {"drone": drone, "ready": all(c["ok"] for c in checks), "checks": checks,
            "failing": [c["id"] for c in checks if not c["ok"]],
            "manifest": {"release": m.get("release"), "hash": manifest_hash(m)}, "time": round(time.time(), 2)}


class Gate:
    """BVLOS Mode on/off, the active manifest (runtime freeze over bundled), attestations, receipt signing."""

    def __init__(self, state_dir):
        self.dir = Path(state_dir).expanduser()
        self.dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        self.mode_path = self.dir / "fleet_api_bvlos.json"
        self.frozen_path = self.dir / "fleet_api_bvlos_release.json"
        self.key_path = self.dir / "fleet_api_bvlos.key"

    def _read(self, p, default):
        try:
            return json.loads(p.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError, ValueError):
            return default

    def _write(self, p, obj, mode=0o600):
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp_name = None
        try:
            with tempfile.NamedTemporaryFile(
                "w", dir=p.parent, prefix=f".{p.name}.", suffix=".tmp", delete=False, encoding="utf-8"
            ) as fp:
                tmp_name = fp.name
                fp.write(json.dumps(obj, indent=2) + "\n")
            os.chmod(tmp_name, mode)
            os.replace(tmp_name, p)
        except BaseException:
            if tmp_name is not None:
                try:
                    os.unlink(tmp_name)
                except OSError:
                    pass
            raise

    def _load_mode(self):
        """Returns (normalized_state_dict, error_or_None). Fails closed (enabled=True) if an existing mode file
        cannot be read or parsed; env default applies only when the mode file does not exist."""
        try:
            raw = self.mode_path.read_text(encoding="utf-8")
        except FileNotFoundError:
            if not self.mode_path.is_symlink():
                return {"enabled": os.environ.get("FLEET_API_BVLOS_MODE", "off") == "on",
                        "by": None, "updated": None, "attestations": {}}, None
            err = f"BVLOS mode file unreadable: broken symlink {self.mode_path}"
            log.error("%s", err)
            return {"enabled": True, "by": None, "updated": None, "attestations": {}}, err
        except (OSError, UnicodeDecodeError) as e:
            err = f"BVLOS mode file unreadable: {e}"
            log.error("%s (%s)", err, self.mode_path)
            return {"enabled": True, "by": None, "updated": None, "attestations": {}}, err
        try:
            s = json.loads(raw)
        except ValueError as e:
            err = f"BVLOS mode file unreadable: {e}"
            log.error("%s (%s)", err, self.mode_path)
            return {"enabled": True, "by": None, "updated": None, "attestations": {}}, err
        if not isinstance(s, dict):
            err = "BVLOS mode file unreadable: expected a JSON object"
            log.error("%s (%s)", err, self.mode_path)
            return {"enabled": True, "by": None, "updated": None, "attestations": {}}, err
        if not isinstance(s.get("enabled"), bool):
            err = "BVLOS mode file unreadable: missing or invalid 'enabled' boolean"
            log.error("%s (%s)", err, self.mode_path)
            return {"enabled": True, "by": None, "updated": None, "attestations": {}}, err
        att = s.get("attestations")
        if att is not None and (not isinstance(att, dict) or not all(isinstance(v, dict) for v in att.values())):
            err = "BVLOS mode file unreadable: invalid 'attestations' object"
            log.error("%s (%s)", err, self.mode_path)
            return {"enabled": True, "by": None, "updated": None, "attestations": {}}, err
        return {"enabled": s["enabled"], "by": s.get("by"), "updated": s.get("updated"),
                "attestations": dict(att or {})}, None

    def state(self):
        with self._lock:
            s, err = self._load_mode()
        out = {"enabled": s["enabled"], "by": s["by"], "updated": s["updated"], "attestations": s["attestations"]}
        if err:
            out["error"] = err
        return out

    def set_enabled(self, enabled, by):
        with self._lock:
            s, _ = self._load_mode()
            s.update(enabled=bool(enabled), by=by, updated=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()))
            self._write(self.mode_path, s)
            return {"enabled": s["enabled"], "by": s["by"], "updated": s["updated"],
                    "attestations": dict(s["attestations"])}

    def attest(self, drone, body, by):
        with self._lock:
            s, _ = self._load_mode()
            att = s.setdefault("attestations", {})
            if body is None:
                att.pop(drone, None)
            else:
                att[drone] = {"module": str(body.get("module") or "")[:80], "serial": str(body.get("serial") or "")[:80],
                              "faa_doc": str(body.get("faa_doc") or "")[:80], "by": by,
                              "time": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
            self._write(self.mode_path, s)
            return att.get(drone)

    def manifest(self):
        bundled = _load_manifest_file(BUNDLED, "config/bvlos_release.json")
        if manifest_error(bundled):
            return bundled
        if self.frozen_path.exists():
            return _load_manifest_file(self.frozen_path, self.frozen_path.name)
        return bundled

    def freeze(self, fleet_api_sha, drone_core_sha, by):
        with self._lock:
            bundled = _load_manifest_file(BUNDLED, "config/bvlos_release.json")
            err = manifest_error(bundled)
            if err:
                raise ValueError(err)
            m = dict(bundled)
            m.update(git_sha=fleet_api_sha, drone_core_git_sha=drone_core_sha, release=f"frozen-{fleet_api_sha[:7] if fleet_api_sha else 'unknown'}",
                     frozen_at=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), frozen_by=by)
            self._write(self.frozen_path, m, 0o644)
            return m

    def unfreeze(self):
        with self._lock:
            try:
                self.frozen_path.unlink()
            except FileNotFoundError:
                pass

    def _key(self):
        with self._lock:
            if not self.key_path.exists():
                self._write(self.key_path, {"key": secrets.token_hex(32)})
            return bytes.fromhex(self._read(self.key_path, {})["key"])

    def receipt(self, result, operator, command):
        body = {"drone": result["drone"], "operator": operator, "command": command, "time": result["time"],
                "manifest": result["manifest"], "checks": {c["id"]: c["ok"] for c in result["checks"]}}
        body["signature"] = hmac.new(self._key(), _canon(body).encode(), hashlib.sha256).hexdigest()
        return body

    def verify(self, receipt):
        r = {k: v for k, v in receipt.items() if k != "signature"}
        return hmac.compare_digest(receipt.get("signature", ""), hmac.new(self._key(), _canon(r).encode(), hashlib.sha256).hexdigest())
