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
import math
import os
import re
import subprocess
import time
from pathlib import Path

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
    "agl_m",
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


def build_version_stamp(
    caps=None,
    fence_st=None,
    git_sha=None,
    params_path=None,
    fleet_api_image_digest=None,
    fence_configured_hash=None,
    onboard_backfilled=False,
    backfilled_samples=0,
    px4_ulog_file=None,
    px4_ulog_sha256=None,
):
    params, params_sha = load_px4_params(params_path)
    caps = caps or {}
    live_params = caps.get("px4_params")
    params_source = "config_file"
    if isinstance(live_params, dict) and live_params:
        # Only what PX4 actually reported: never fill gaps with the sim params file under a "live" label.
        params = {k: v for k, v in live_params.items()
                  if isinstance(k, str) and isinstance(v, (int, float, str, bool))}
        params_sha = hashlib.sha256(
            json.dumps(params, sort_keys=True, separators=(",", ":")).encode()
        ).hexdigest()[:12]
        params_source = "live_px4"
    api_digest = fleet_api_image_digest if fleet_api_image_digest is not None else resolve_image_digest()
    dc_digest = caps.get("drone_core_image_digest") or None
    return {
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
        "onboard_backfilled": bool(onboard_backfilled),
        "backfilled_samples": int(backfilled_samples or 0),
        "px4_ulog_file": px4_ulog_file,
        "px4_ulog_sha256": px4_ulog_sha256,
    }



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


RALLY_MIN_DIST_M = 10.0   # PX4 rtl.cpp: safe points closer than this to Home are not used (MAX_DIST_FROM_HOME_FOR_LAND_APPROACHES)
_AIRBORNE = ("IN_AIR", "AIRBORNE", "TAKING_OFF", "LANDING")


def _landed(s):
    return s.get("landing_state") in ("LANDED", "ON_GROUND", "MAYBE_LANDED") or s.get("arming_state") == "DISARMED"


def classify_bvlos_events(samples, ver=None):
    """BVLOS waiver events, each a finding with a stable "code":
    geofence_breach_rtl        PX4 flagged a fence breach (failsafe geofence_*) and flew AUTO_RTL
    rally_point_landing        AUTO_RTL ended landed > 10 m from Home: PX4 picked a Rally Point (RTL_TYPE 0)
    gps_loss_controlled_descent GPS fix lost in the air and PX4 came down in AUTO_DESCEND
    Severity INFO when PX4 handled it end to end, WARNING/CRITICAL when it did not."""
    out = []
    if not samples:
        return out
    params = (ver or {}).get("px4_params") or {}
    rtl_alt = _f(params.get("RTL_RETURN_ALT"))
    last = samples[-1]
    ended_landed = _landed(last)

    def idx(pred, start=0):
        return next((i for i in range(start, len(samples)) if pred(samples[i])), None)

    # 1. geofence breach -> RTL
    ib = idx(lambda s: any("geofence" in str(r) for r in (s.get("failsafe_reasons") or [])))
    if ib is not None:
        ir = idx(lambda s: s.get("nav_state") == "AUTO_RTL", ib)
        if ir is not None:
            t_react = round(_f(samples[ir].get("t"), 0.0) - _f(samples[ib].get("t"), 0.0), 2)
            peak = max(_f(s.get("agl"), 0.0) for s in samples[ir:])
            sev = "INFO" if ended_landed else "WARNING"
            out.append({"code": "geofence_breach_rtl", "severity": sev, "subsystem": "Geofence (PX4 onboard, GF_ACTION)",
                        "title": f"Geofence breach handled: PX4 switched to AUTO_RTL {t_react:.1f} s after the breach"
                                 + (" and landed" if ended_landed else " (not landed at end of log)"),
                        "detail": f"Breach flagged at +{_f(samples[ib].get('t'), 0.0) - _f(samples[0].get('t'), 0.0):.1f} s; "
                                  f"RTL peak {peak:.1f} m AGL" + (f" (RTL_RETURN_ALT {rtl_alt:g} m)" if rtl_alt is not None else "") + ".",
                        "recommendation": "Expected waiver behaviour. Keep GF_ACTION = 3 and the onboard fence synced (onboard: true)."})
        else:
            out.append({"code": "geofence_breach_rtl", "severity": "CRITICAL", "subsystem": "Geofence (PX4 onboard, GF_ACTION)",
                        "title": "Geofence breach without AUTO_RTL",
                        "detail": "PX4 flagged a fence breach but the log never shows AUTO_RTL.",
                        "recommendation": "Check GF_ACTION (must be 3 = Return) and the onboard fence upload."})

    # 2. RTL that landed away from Home = Rally Point
    ir = idx(lambda s: s.get("nav_state") == "AUTO_RTL")
    if ir is not None and ended_landed:
        x0, y0 = _f(samples[0].get("local_x"), 0.0), _f(samples[0].get("local_y"), 0.0)
        valid = [s for s in samples[ir:] if s.get("position_valid") is not False and _f(s.get("local_x")) is not None]
        if valid:
            xe, ye = _f(valid[-1].get("local_x"), 0.0), _f(valid[-1].get("local_y"), 0.0)
            d_home = math.hypot(xe - x0, ye - y0)
            if d_home > RALLY_MIN_DIST_M:
                peak = max(_f(s.get("agl"), 0.0) for s in samples[ir:])
                out.append({"code": "rally_point_landing", "severity": "INFO", "subsystem": "Return / Rally Points (RTL_TYPE 0)",
                            "title": f"RTL landed at a backup landing spot {d_home:.1f} m from Home",
                            "detail": f"AUTO_RTL climbed to {peak:.1f} m AGL" + (f" (RTL_RETURN_ALT {rtl_alt:g} m)" if rtl_alt is not None else "")
                                      + " and PX4 chose the closer Rally Point over Home.",
                            "recommendation": "Expected. Check the landing spot is clear before the next flight."})

    # 3. GPS lost in the air -> AUTO_DESCEND
    def gps_lost(s):
        return s.get("gps_fix_type") == "NONE" or (s.get("gps_satellites_used") is not None and int(s.get("gps_satellites_used") or 0) == 0)

    ig = idx(lambda s: gps_lost(s) and (_f(s.get("agl"), 0.0) > 2.0 or s.get("landing_state") in _AIRBORNE))
    if ig is not None:
        loss_agl = _f(samples[ig].get("agl"), 0.0)
        idsc = idx(lambda s: s.get("nav_state") == "AUTO_DESCEND", ig)
        if idsc is not None:
            itd = idx(lambda s: _landed(s) or _f(s.get("agl"), 99.0) < 0.6, idsc)
            peak_after = max(_f(s.get("agl"), 0.0) for s in samples[ig:])
            runaway = peak_after - loss_agl
            t0 = _f(samples[ig].get("t"), 0.0)
            if itd is not None:
                a0, a1 = _f(samples[idsc].get("agl"), 0.0), _f(samples[itd].get("agl"), 0.0)
                dt = max(0.1, _f(samples[itd].get("t"), 0.0) - _f(samples[idsc].get("t"), 0.0))
                rate = (a0 - a1) / dt
                ok = ended_landed and runaway <= 2.0 and 0.3 <= rate <= 1.5
                out.append({"code": "gps_loss_controlled_descent", "severity": "INFO" if ok else "WARNING",
                            "subsystem": "Navigation / GPS loss (EKF2 baro height, AUTO_DESCEND)",
                            "title": f"GPS lost at {loss_agl:.1f} m AGL: AUTO_DESCEND at {rate:.2f} m/s to touchdown",
                            "detail": f"AUTO_DESCEND {(_f(samples[idsc].get('t'), 0.0) - t0):.1f} s after GPS loss; "
                                      f"climb after loss {max(0.0, runaway):.2f} m; touchdown {(_f(samples[itd].get('t'), 0.0) - t0):.1f} s after loss"
                                      + ("; disarmed." if last.get("arming_state") == "DISARMED" else "."),
                            "recommendation": "Expected waiver behaviour." if ok else
                                              "Check EKF2_HGT_REF=1, EKF2_BARO_CTRL=1, MPC_LAND_SPEED and the descent profile."})
            else:
                out.append({"code": "gps_loss_controlled_descent", "severity": "CRITICAL",
                            "subsystem": "Navigation / GPS loss (EKF2 baro height, AUTO_DESCEND)",
                            "title": f"GPS lost at {loss_agl:.1f} m AGL: AUTO_DESCEND did not reach the ground in the log",
                            "detail": "PX4 entered AUTO_DESCEND but the log ends before touchdown.",
                            "recommendation": "Check the onboard log (.ulg) for the rest of the descent."})
        elif not ended_landed or max(_f(s.get("agl"), 0.0) for s in samples[ig:]) > 2.0:
            out.append({"code": "gps_loss_controlled_descent", "severity": "CRITICAL",
                        "subsystem": "Navigation / GPS loss (EKF2 baro height, AUTO_DESCEND)",
                        "title": f"GPS lost at {loss_agl:.1f} m AGL without AUTO_DESCEND",
                        "detail": "GPS fix went to NONE in the air and PX4 never entered AUTO_DESCEND.",
                        "recommendation": "Check COM_POS_FS_* and EKF2_NOAID_TOUT."})
    return out


DAA_EVENTS = ("traffic_alert", "traffic_avoidance_triggered", "landing_zone_occupied")


def daa_summary(events, samples=None):
    """Detect-and-avoid audit for one flight from its command-log events: counts, closest aircraft,
    every avoidance and landing-zone hazard, and a compact time line (UTC strings from the log)."""
    evs = [e for e in (events or []) if e.get("command") in DAA_EVENTS]
    alerts = [e for e in evs if e.get("command") == "traffic_alert"]
    caution = [e for e in alerts if (e.get("args") or {}).get("tier") == "caution"]
    warning = [e for e in alerts if (e.get("args") or {}).get("tier") == "warning"]
    avoid = [e for e in evs if e.get("command") == "traffic_avoidance_triggered"]
    lz = [e for e in evs if e.get("command") == "landing_zone_occupied"]
    ranges = [_f((e.get("args") or {}).get("range_m")) for e in alerts + avoid if _f((e.get("args") or {}).get("range_m")) is not None]
    icaos = sorted({str((e.get("args") or {}).get("icao")) for e in alerts + avoid if (e.get("args") or {}).get("icao")})
    timeline = []
    for e in evs:
        a = e.get("args") or {}
        kind = {"traffic_alert": "traffic_conflict_warning" if a.get("tier") == "warning" else "traffic_advisory"}.get(e["command"], e["command"])
        timeline.append({"time": e.get("time"), "event": kind, "icao": a.get("icao"), "callsign": a.get("callsign"),
                         "tier": a.get("tier"), "range_m": a.get("range_m"), "action": a.get("action"), "message": e.get("message")})
    rtl_after = bool(samples) and any(s.get("nav_state") in ("AUTO_RTL", "AUTO_LAND", "AUTO_LOITER") for s in samples)
    return {"caution_alerts": len(caution), "warning_alerts": len(warning), "avoidance_triggered": len(avoid),
            "landing_zone_occupied": len(lz), "aircraft": icaos, "closest_range_m": round(min(ranges), 1) if ranges else None,
            "recovered": rtl_after if (warning or avoid) else None, "timeline": timeline}


def daa_findings(d):
    out = []
    if d["avoidance_triggered"]:
        t = next(x for x in d["timeline"] if x["event"] == "traffic_avoidance_triggered")
        out.append({"code": "traffic_avoidance_triggered", "severity": "INFO", "subsystem": "Detect-and-avoid (drone_core / PX4 NAV_TRAFF_AVOID)",
                    "title": f"Traffic avoidance: drone left its mission for {t.get('action') or 'RTL'} ({t.get('callsign') or t.get('icao')} at {t.get('range_m')} m)",
                    "detail": f"{d['avoidance_triggered']} avoidance event(s); closest aircraft {d['closest_range_m']} m.",
                    "recommendation": "Expected waiver behaviour. Review the aircraft track before the next flight."})
    if d["warning_alerts"]:
        ok = d["avoidance_triggered"] or d["recovered"]
        out.append({"code": "traffic_conflict_warning", "severity": "INFO" if ok else "WARNING", "subsystem": "Detect-and-avoid (ADS-B)",
                    "title": f"Traffic conflict warning: {len(d['aircraft'])} aircraft inside PX4's traffic limits (closest {d['closest_range_m']} m)",
                    "detail": f"{d['warning_alerts']} warning and {d['caution_alerts']} caution alert(s)." + ("" if ok else " No avoidance or return followed."),
                    "recommendation": "Expected: PX4 / drone_core returned." if ok else "Check NAV_TRAFF_AVOID and the traffic bridge."})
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
    def t_of(e):
        t = _f(e.get("t"))
        if t is None:
            try:
                t = float(calendar.timegm(time.strptime(e.get("time") or "", "%Y-%m-%dT%H:%M:%SZ")))
            except (TypeError, ValueError):
                t = None
        return t

    def key(e):
        a = e.get("args") or {}
        icao = re.sub(r"[^0-9a-f]", "", str(a.get("icao") or "").lower())   # "~f00001" (fleet API sim) == "f00001" (bridge)
        return e.get("command"), icao or a.get("mode")

    out = [e for e in (ground_events or []) if isinstance(e, dict)]
    seen = [(key(e), t_of(e)) for e in out]
    for e in onboard_events or []:
        if not isinstance(e, dict) or not e.get("command"):
            continue
        k, t = key(e), t_of(e)
        if any(k == k2 and t is not None and t2 is not None and abs(t - t2) <= window_s for k2, t2 in seen):
            continue
        out.append(e)
        seen.append((k, t))
    return sorted(out, key=lambda e: (t_of(e) is None, t_of(e) or 0.0))


def build_report(flight_id, drone, start_t, end_t, home_z, samples, events, version=None, recording=None):
    ver = dict(version) if isinstance(version, dict) else build_version_stamp()
    rec_in = dict(recording) if isinstance(recording, dict) else {}
    onboard_backfilled = bool(rec_in.get("onboard_backfilled", ver.get("onboard_backfilled", False)))
    backfilled_samples = int(rec_in.get("backfilled_samples", ver.get("backfilled_samples", 0)) or 0)
    px4_ulog_file = rec_in.get("px4_ulog_file") or ver.get("px4_ulog_file")
    px4_ulog_sha256 = rec_in.get("px4_ulog_sha256") or ver.get("px4_ulog_sha256")
    ver["onboard_backfilled"] = onboard_backfilled
    ver["backfilled_samples"] = backfilled_samples
    ver["px4_ulog_file"] = px4_ulog_file
    ver["px4_ulog_sha256"] = px4_ulog_sha256
    rec_meta = {
        "source": "onboard_backfill" if onboard_backfilled else "cloud_live",
        "onboard_backfilled": onboard_backfilled,
        "backfilled_samples": backfilled_samples,
        "px4_ulog_file": px4_ulog_file,
        "px4_ulog_sha256": px4_ulog_sha256,
        "px4_ulog_size": rec_in.get("px4_ulog_size"),
        "onboard_flight_id": rec_in.get("onboard_flight_id"),
        "onboard_events": int(rec_in.get("onboard_events") or 0),
        "backfill_pending": bool(rec_in.get("backfill_pending")),
    }
    dur = max(0.0, round(end_t - start_t, 2))
    airborne_s = 0.0
    for i in range(1, len(samples)):
        prev, cur = samples[i - 1], samples[i]
        dt = max(0.0, _f(cur.get("t"), 0.0) - _f(prev.get("t"), 0.0))
        if prev.get("landing_state") in ("IN_AIR", "AIRBORNE", "TAKING_OFF", "LANDING") or _f(prev.get("agl"), 0.0) > 0.5:
            airborne_s += dt
    airborne_s = round(airborne_s, 2)

    agls = [_f(s.get("agl")) for s in samples if _f(s.get("agl")) is not None]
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
    fixed_samples = [s for s in samples if s.get("gps_fix_type") not in ("NONE", "UNKNOWN")]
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
    amsl_drift = round(end_amsl - start_amsl, 2) if (start_amsl is not None and end_amsl is not None) else None
    max_agl = round(max(agls) if agls else 0.0, 2)

    # Commanded takeoff / goto / orbit / patrol altitude from events
    cmd_alt = None
    operator = "unknown"
    for ev in events:
        if ev.get("operator") and ev.get("operator") not in ("px4", "unknown"):
            operator = ev["operator"]
        if ev.get("command") in ("takeoff", "goto", "orbit", "patrol") and isinstance(ev.get("args"), dict):
            a = _f(ev["args"].get("altitude"))
            if a is not None:
                cmd_alt = max(cmd_alt or 0.0, a)

    has_rtl = any(s.get("nav_state") == "AUTO_RTL" for s in samples)
    rtl_return_alt = _f((ver.get("px4_params") or {}).get("RTL_RETURN_ALT")) if has_rtl else None
    pre_rtl_samples = list(itertools.takewhile(lambda s: s.get("nav_state") != "AUTO_RTL", samples))
    pre_rtl_agls = [_f(s.get("agl")) for s in pre_rtl_samples if _f(s.get("agl")) is not None]

    # Effective true peak height accounting for downward AMSL reference drift when holding AMSL target
    effective_peak_agl = max_agl
    if cmd_alt is not None and amsl_drift is not None and amsl_drift < -1.0:
        effective_peak_agl = round(max(max_agl, cmd_alt + abs(amsl_drift)), 2)

    overshoot_ref_alt = cmd_alt
    if cmd_alt is not None:
        if rtl_return_alt is not None and rtl_return_alt > cmd_alt:
            pre_peak = max(pre_rtl_agls) if pre_rtl_agls else cmd_alt
            if amsl_drift is not None and amsl_drift < -1.0:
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
    verdict = "NOMINAL"

    if amsl_drift is not None and abs(amsl_drift) >= 1.5:
        verdict = "ANOMALY"
        findings.append({
            "severity": "CRITICAL" if abs(amsl_drift) >= 3.0 else "WARNING",
            "subsystem": "EKF2 / Altitude Estimator (Baro-GPS AMSL)",
            "title": f"AMSL altitude reference drifted {amsl_drift:+.2f} m during flight ({start_amsl:.2f} m -> {end_amsl:.2f} m AMSL)",
            "detail": (
                f"Takeoff locked target AMSL at {start_amsl + cmd_alt:.2f} m ({start_amsl:.2f} m + {cmd_alt:.1f} m). "
                f"Because the EKF/barometer AMSL estimate drifted {amsl_drift:+.2f} m before touchdown ({end_amsl:.2f} m AMSL on ground), "
                f"holding the fixed AMSL setpoint caused the vehicle to climb to ~{effective_peak_agl:.1f} m true AGL "
                f"(+{alt_overshoot:.1f} m overshoot above the {cmd_alt:.1f} m command)."
            ) if (cmd_alt and not (rtl_return_alt is not None and rtl_return_alt > cmd_alt)) else f"Ground AMSL shifted by {amsl_drift:+.2f} m between arm and disarm.",
            "recommendation": "Allow EKF2 barometer/GPS height innovation to settle on ground before arming, shield barometer foam from prop wash/sun heating, and check EKF2_HGT_REF (Baro vs GPS)."
        })

    if alt_overshoot is not None and alt_overshoot > 1.5 and not any(f["subsystem"].startswith("EKF2") for f in findings):
        verdict = "ANOMALY"
        findings.append({
            "severity": "WARNING",
            "subsystem": "Vertical Position Controller",
            "title": f"Altitude overshoot of +{alt_overshoot:.2f} m above commanded {overshoot_ref_alt:.1f} m",
            "detail": f"Commanded {overshoot_ref_alt:.1f} m AGL, reached {effective_peak_agl:.2f} m AGL.",
            "recommendation": "Inspect MPC_Z_P / MPC_Z_VEL_P gains and takeoff ramp (MPC_TKO_SPEED)."
        })

    if failsafes_seen:
        if verdict == "NOMINAL":
            verdict = "WARNING"
        recovery_modes = [
            m
            for m in ("AUTO_LOITER", "AUTO_RTL", "AUTO_LAND", "AUTO_DESCEND")
            if any(s.get("nav_state") == m for s in samples)
        ]
        rec_note = f" Recovery modes observed: {', '.join(recovery_modes)}." if recovery_modes else ""
        findings.append({
            "severity": "WARNING",
            "subsystem": "Failsafe / Link & Safety Monitor",
            "title": f"PX4 failsafe triggered in flight: {', '.join(failsafes_seen)}",
            "detail": f"PX4 active failsafe flag(s) ({', '.join(failsafes_seen)}) asserted during the armed window.{rec_note}",
            "recommendation": "Verify GCS/cloud link stability, failsafe parameters (NAV_DLL_ACT, COM_DL_LOSS_T, GF_ACTION), and confirm safe hold/RTL/land recovery in the timeline."
        })

    if pos_invalid_samples > 0 or untrusted_samples > 0 or warnings_seen:
        if verdict == "NOMINAL":
            verdict = "WARNING"
        findings.append({
            "severity": "WARNING",
            "subsystem": "Navigation / EKF2 Position Aiding",
            "title": f"Position validity/trust dropouts ({pos_invalid_samples}/{len(samples)} samples invalid, warnings: {', '.join(warnings_seen) or 'none'})",
            "detail": "PX4 reported position_valid=false or estimator warnings during/after the flight window.",
            "recommendation": "Verify GPS sky view, HDOP/VDOP, and magnetometer interference before autonomous goto/orbit."
        })

    if bats_v and (max(bats_v) - min(bats_v)) > 1.8:
        if verdict == "NOMINAL":
            verdict = "WARNING"
        findings.append({
            "severity": "WARNING",
            "subsystem": "Power / Battery Under Load",
            "title": f"Voltage sag of {max(bats_v) - min(bats_v):.2f} V under load ({max(bats_v):.2f} V -> {min(bats_v):.2f} V)",
            "detail": "Significant LiPo voltage drop during climb.",
            "recommendation": "Check cell balance and internal resistance before high-climb missions."
        })

    daa = daa_summary(events, samples)
    bvlos = classify_bvlos_events(samples, ver) + daa_findings(daa)
    for b in bvlos:
        if b["severity"] == "CRITICAL":
            verdict = "ANOMALY"
        elif b["severity"] == "WARNING" and verdict == "NOMINAL":
            verdict = "WARNING"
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
        if verdict == "NOMINAL":
            verdict = "WARNING"

    if not findings:
        findings.append({
            "severity": "OK",
            "subsystem": "All Subsystems",
            "title": "All flight parameters within PX4 nominal tolerances",
            "detail": "Altitude tracking, EKF2 position trust, GPS lock, and battery voltage remained nominal from arm to disarm.",
            "recommendation": "Cleared for next flight operation."
        })

    # Compact time-series profile (up to 60 points) for UI charts
    step = max(1, len(samples) // 60) if samples else 1
    series = []
    for s in samples[::step]:
        series.append({
            "t": round(_f(s.get("t"), start_t) - start_t, 2),
            "agl": round(_f(s.get("agl"), 0.0), 2),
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
        },
        "dynamics": {
            "max_horizontal_speed_mps": vh_max,
            "max_climb_rate_mps": vz_max_up,
            "max_descent_rate_mps": vz_max_dn,
            "max_roll_deg": round(max(rolls) if rolls else 0.0, 1),
            "max_pitch_deg": round(max(pitches) if pitches else 0.0, 1),
        },
        "navigation": {
            "gps_fix": next((s.get("gps_fix_type") for s in samples if s.get("gps_fix_type")), "3D"),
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
        "preflight_receipt": next((e.get("args") for e in reversed(events or []) if e.get("command") == "preflight_receipt"), None),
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
        elif k == "backfilled_samples":
            try:
                meta[k] = int(v)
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
    ver = (
        version
        if isinstance(version, dict)
        else (rep.get("version") if isinstance(rep.get("version"), dict) else build_version_stamp())
    )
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
        ("git_sha", ver.get("git_sha")),
        ("fleet_api_image_digest", ver.get("fleet_api_image_digest") or digests.get("fleet_api")),
        ("drone_core_git_sha", ver.get("drone_core_git_sha")),
        ("drone_core_image_digest", ver.get("drone_core_image_digest") or digests.get("drone_core")),
        ("px4_params_source", ver.get("px4_params_source")),
        ("px4_params_sha256", ver.get("px4_params_sha256")),
        ("px4_params", ver.get("px4_params") or {}),
        ("geofence_onboard_hash", ver.get("geofence_onboard_hash")),
        ("geofence_configured_hash", ver.get("geofence_configured_hash")),
        ("onboard_backfilled", bool(rec.get("onboard_backfilled", ver.get("onboard_backfilled", False)))),
        ("backfilled_samples", int(rec.get("backfilled_samples", ver.get("backfilled_samples", 0)) or 0)),
        ("px4_ulog_file", rec.get("px4_ulog_file") or ver.get("px4_ulog_file")),
        ("px4_ulog_sha256", rec.get("px4_ulog_sha256") or ver.get("px4_ulog_sha256")),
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
            s.get("agl", ""),
            s.get("local_x", ""),
            s.get("local_y", ""),
            s.get("local_z", ""),
            s.get("velocity_x", ""),
            s.get("velocity_y", ""),
            s.get("velocity_z", ""),
            s.get("roll_deg", ""),
            s.get("pitch_deg", ""),
            s.get("heading_deg") if s.get("heading_deg") is not None else s.get("compass_heading", ""),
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
        except OSError:
            pass

    def _safe_path(self, name):
        p = (self.dir / name).resolve()
        if p.parent != self.dir.resolve():
            return None
        return p

    def list_reports(self, drone=None, limit=50):
        out = []
        for p in sorted(self.dir.glob("*.report.json"), reverse=True):
            try:
                r = json.loads(p.read_text())
                if drone and r.get("drone") != drone:
                    continue
                out.append({k: v for k, v in r.items() if k != "series"})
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

    def find_matching_flight_id(self, drone, onboard_entry, preferred_id=None):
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
            rt0 = _f(rep.get("start_time"))
            rt1 = _f(rep.get("end_time"))
            if rt0 is not None and rt1 is not None:
                if rt0 <= t1 + 5.0 and t0 <= rt1 + 5.0:
                    return rep.get("id")
        # Also match an interrupted pre-disarm `.jsonl` file whose arm timestamp crossed a 1 s UTC boundary
        suffix = f"_{drone}.jsonl"
        for jp in sorted(self.dir.glob(f"*{suffix}"), reverse=True)[:20]:
            cand_id = jp.name[: -len(".jsonl")]
            if not _is_safe_id(cand_id):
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

    def needs_onboard_sync(self, drone, onboard_entry):
        """Return `(needs_samples, needs_ulog_only, target_flight_id)` for one `/onboard_flights` entry."""
        if not isinstance(onboard_entry, dict) or not onboard_entry.get("complete"):
            return False, False, ""
        oid = onboard_entry.get("id")
        if not _is_safe_id(oid):
            return False, False, ""
        matched_id = self.find_matching_flight_id(drone, onboard_entry)
        if matched_id is None:
            return True, False, oid
        rep = self.get_report(matched_id)
        raw_samples = self.read_samples(matched_id)
        if rep is None or not raw_samples:
            return True, False, matched_id
        onboard_count = int(onboard_entry.get("samples_count") or 0)
        rec = rep.get("recording") if isinstance(rep.get("recording"), dict) else {}
        ver = rep.get("version") if isinstance(rep.get("version"), dict) else {}
        already_synced_this_id = rec.get("onboard_flight_id") == oid and (
            rec.get("onboard_backfilled") or len(raw_samples) >= max(1, onboard_count - 2)
        )
        has_deficit = not already_synced_this_id and (
            (onboard_count > 0 and len(raw_samples) < onboard_count - 2)
            or (not rec.get("onboard_backfilled") and self.max_sample_gap(raw_samples) > 1.5 and onboard_count > 0)
        )
        if has_deficit:
            return True, False, matched_id
        if int(onboard_entry.get("events_count") or 0) > int(rec.get("onboard_events") or 0):
            return True, False, matched_id      # the drone logged DAA / mode events the report doesn't have yet
        ulog_sha = onboard_entry.get("px4_ulog_sha256")
        cur_sha = rec.get("px4_ulog_sha256") or ver.get("px4_ulog_sha256")
        if ulog_sha and cur_sha != ulog_sha:
            return False, True, matched_id
        return False, False, matched_id

    def sync_onboard_flight(
        self,
        drone,
        onboard_entry,
        onboard_samples=None,
        extra_cloud_samples=None,
        events_fn=None,
        version=None,
        preferred_id=None,
    ):
        """Merge onboard samples and/or stamp `.ulg` SHA-256 into `FlightStore`, rewriting atomically."""
        oid = (onboard_entry or {}).get("id")
        if not _is_safe_id(oid):
            raise ValueError(f"invalid onboard flight id: {oid!r}")
        target_id = self.find_matching_flight_id(drone, onboard_entry, preferred_id=preferred_id) or oid
        existing_rep = self.get_report(target_id)
        existing_samples = self.read_samples(target_id)
        if extra_cloud_samples:
            existing_samples = list(existing_samples) + list(extra_cloud_samples)

        ulog_file = onboard_entry.get("px4_ulog_file")
        ulog_sha = onboard_entry.get("px4_ulog_sha256")
        ulog_size = onboard_entry.get("px4_ulog_size")

        if onboard_samples is None:
            # Metadata-only `.ulg` digest update on an already-complete sample set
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
            if ulog_size is not None:
                rec["px4_ulog_size"] = ulog_size
            rec.setdefault("onboard_flight_id", oid)
            existing_rep["version"] = ver
            existing_rep["recording"] = rec
            self._atomic_write_text(f"{target_id}.report.json", json.dumps(existing_rep, indent=2) + "\n")
            return existing_rep

        merged, backfilled_n = merge_flight_samples(
            existing_samples,
            onboard_samples,
            onboard_complete=bool(onboard_entry.get("complete", True)),
        )
        if not merged:
            return existing_rep

        prev_rec = (existing_rep or {}).get("recording") if isinstance((existing_rep or {}).get("recording"), dict) else {}
        total_backfilled = max(int(prev_rec.get("backfilled_samples") or 0), int(backfilled_n))
        was_backfilled = bool(total_backfilled > 0 or prev_rec.get("onboard_backfilled"))

        start_t = _f(merged[0].get("t"), _f(onboard_entry.get("start_time"), time.time()))
        end_t = _f(merged[-1].get("t"), _f(onboard_entry.get("end_time"), start_t))
        home_z = _f(onboard_entry.get("home_z"), 0.0)

        if events_fn is not None:
            events = events_fn(drone, start_t - 5.0, end_t + 5.0)
        elif isinstance(existing_rep, dict) and isinstance(existing_rep.get("events"), list):
            events = existing_rep["events"]
        else:
            events = []
        onboard_events = [e for e in (onboard_entry.get("events") or []) if isinstance(e, dict)]
        events = merge_onboard_events(events, onboard_events)

        base_ver = {}
        if isinstance(existing_rep, dict) and isinstance(existing_rep.get("version"), dict):
            base_ver.update(existing_rep["version"])
        if isinstance(version, dict):
            for k, v in version.items():
                if v is not None or k not in base_ver:
                    base_ver[k] = v
        if not base_ver:
            base_ver = build_version_stamp()

        rec_info = {
            "onboard_backfilled": was_backfilled,
            "backfilled_samples": total_backfilled,
            "px4_ulog_file": ulog_file or prev_rec.get("px4_ulog_file") or base_ver.get("px4_ulog_file"),
            "px4_ulog_sha256": ulog_sha or prev_rec.get("px4_ulog_sha256") or base_ver.get("px4_ulog_sha256"),
            "px4_ulog_size": ulog_size if ulog_size is not None else prev_rec.get("px4_ulog_size"),
            "onboard_flight_id": oid,
            "onboard_events": max(len(onboard_events), int(prev_rec.get("onboard_events") or 0)),
        }

        report = build_report(
            target_id,
            drone,
            start_t,
            end_t,
            home_z,
            merged,
            events,
            version=base_ver,
            recording=rec_info,
        )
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
        ver = existing.get("version") if isinstance(existing.get("version"), dict) else build_version_stamp()
        rec = existing.get("recording") if isinstance(existing.get("recording"), dict) else None
        report = build_report(flight_id, drone, start_t, end_t, 0.0, samples, events, version=ver, recording=rec)
        self._atomic_write_text(f"{flight_id}.report.json", json.dumps(report, indent=2) + "\n")
        return report

    def get_csv(self, flight_id):
        samples = self.read_samples(flight_id)
        if not samples and not self.get_raw_path(flight_id):
            return None
        rep = self.get_report(flight_id)
        start_t = rep.get("start_time") if isinstance(rep, dict) else None
        return build_csv(samples, start_t=start_t, report=rep)


# -- FAA waiver evidence bundle -----------------------------------------
_ZIP_EPOCH = (1980, 1, 1, 0, 0, 0)


def _summary_md(rep, manifest):
    v, rec = rep.get("version") or {}, rep.get("recording") or {}
    alt, nav, fs = rep.get("altitude") or {}, rep.get("navigation") or {}, rep.get("failsafes") or {}
    pr = rep.get("preflight_receipt")
    q = "`"
    lines = [
        f"# Flight {rep['id']}: compliance summary",
        "",
        f"- **Drone:** {rep.get('drone')}   **Operator:** {rep.get('operator')}",
        f"- **Time (UTC):** {rep.get('start_iso')} to {rep.get('end_iso')} ({rep.get('duration_s')} s, airborne {rep.get('airborne_s')} s)",
        f"- **Verdict:** {rep.get('verdict')}: {rep.get('headline')}",
        "",
        "## Software that flew (frozen version)",
        f"- fleet API {q}{v.get('git_sha')}{q} (image {q}{v.get('fleet_api_image_digest')}{q})",
        f"- drone_core {q}{v.get('drone_core_git_sha')}{q} ({v.get('drone_core_build')})",
        f"- PX4 parameters: {len(v.get('px4_params') or {})} safety-critical values, source {q}{v.get('px4_params_source')}{q}, sha256 {q}{v.get('px4_params_sha256')}{q}",
        f"- Waiver manifest: release {q}{(manifest or {}).get('release')}{q}",
        f"- Onboard geofence hash {q}{v.get('geofence_onboard_hash')}{q} (configured {q}{v.get('geofence_configured_hash')}{q})",
        f"- PX4 log: {q}{rec.get('px4_ulog_file') or v.get('px4_ulog_file')}{q} sha256 {q}{rec.get('px4_ulog_sha256') or v.get('px4_ulog_sha256')}{q}",
        "",
        "## BVLOS pre-flight gate",
        (f"- Passed {sum(1 for x in (pr.get('checks') or {}).values() if x)}/{len(pr.get('checks') or {})} checks at {pr.get('time')} "
         f"(manifest {q}{(pr.get('manifest') or {}).get('hash')}{q}), signature {q}{str(pr.get('signature'))[:16]}...{q}") if pr else
        "- No pre-flight receipt (BVLOS Mode was off for this flight).",
        "",
        "## Flight",
        f"- Peak {alt.get('reported_max_agl_m')} m AGL (commanded {alt.get('commanded_agl_m')}); GPS {nav.get('gps_fix')}, "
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
    """Deterministic .zip bytes for one flight, or None if unknown: report, CSV, JSONL, waiver manifest,
    SUMMARY.md and SHA256SUMS.txt (fixed timestamps, sorted names: same inputs give the same bytes)."""
    import zipfile
    if not _is_safe_id(flight_id):
        return None
    rep = store.get_report(flight_id)
    if rep is None:
        return None
    files = {f"{flight_id}.report.json": json.dumps(rep, indent=2, sort_keys=True) + "\n"}
    csv_text = store.get_csv(flight_id)
    if csv_text is not None:
        files[f"{flight_id}.csv"] = csv_text
    raw = store.get_raw_path(flight_id)
    if raw:
        files[f"{flight_id}.jsonl"] = Path(raw).read_text(encoding="utf-8")
    files["bvlos_release.json"] = json.dumps({k: v for k, v in (manifest or {}).items() if not str(k).startswith("_")},
                                            indent=2, sort_keys=True) + "\n"
    files["SUMMARY.md"] = _summary_md(rep, manifest)
    rec = rep.get("recording") or {}
    ulog = rec.get("px4_ulog_sha256") or (rep.get("version") or {}).get("px4_ulog_sha256")
    if ulog:
        # The .ulg stays on the drone; this file lets "sha256sum -c" check it once it is copied next to it.
        files["PX4_ULOG.sha256"] = f"{ulog}  {Path(rec.get('px4_ulog_file') or 'px4.ulg').name}\n"
    sums = [f"{hashlib.sha256(files[n].encode('utf-8')).hexdigest()}  {n}" for n in sorted(files)]
    files["SHA256SUMS.txt"] = "\n".join(sums) + "\n"
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for n in sorted(files):
            zi = zipfile.ZipInfo(f"{flight_id}/{n}", date_time=_ZIP_EPOCH)
            zi.compress_type = zipfile.ZIP_DEFLATED
            zi.external_attr = 0o644 << 16
            z.writestr(zi, files[n].encode("utf-8"))
    return buf.getvalue()
