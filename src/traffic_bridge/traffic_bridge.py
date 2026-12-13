#!/usr/bin/env python3
"""Onboard ADS-B traffic bridge and detect-and-avoid detector for DroneOS.

  Sub : /<drone>/traffic/feed     (drone_interfaces/TrafficFeed, RELIABLE + VOLATILE) from fleet_api
        /<drone>/drone_state      (drone_interfaces/DroneState, BEST_EFFORT) own position, HAE, NED velocity
        /<drone>/capabilities     (std_msgs/String JSON, RELIABLE + TRANSIENT_LOCAL) live NAV_TRAFF_* params
  Pub : /<drone>/traffic/onboard  (drone_interfaces/TrafficFeed, RELIABLE, 1 Hz) non-echo ADSB_VEHICLE from PX4
        /<drone>/traffic/status   (drone_interfaces/TrafficStatus, RELIABLE, 4 Hz) surveillance health + conflicts
  MAV : ADSB_VEHICLE (#246) out, HEARTBEAT / ADSB_VEHICLE / ALTITUDE / SCALED_PRESSURE in over local mavlink_hub.
        Never sends HEARTBEAT.

PX4 v1.18.0 notes (PX4-Autopilot tag v1.18.0, paths under src/modules/):
  - DroneOS onboard is the single traffic-avoidance authority (`NAV_TRAFF_AVOID = 1` warn-only: PX4 logs
    `transponder_report` and announces traffic, while `navigator/navigator_main.cpp:1260-1289` acts only for 2/3/4).
  - `mavlink/mavlink_receiver.cpp:2888-2927` stores `ADSB_VEHICLE.heading` (true course in cdeg per the MAVLink spec)
    as the true course in rad, 0..2pi (:2902), and `mavlink/streams/ADSB_VEHICLE.hpp:80` re-emits it unchanged
    (the old -pi/+pi offset was removed upstream in v1.17.0), so neither side needs a correction. PX4's own
    `src/lib/adsb/AdsbConflict.cpp` gates altitude against `NAV_TRAFF_A_VER` (:79-80, set from
    navigator_main.cpp:147-148) and ignores `altitude_type`.
  - `mavlink/streams/ADSB_VEHICLE.hpp:68-72` re-emits every MAVLink-received `ADSB_VEHICLE` with `RETRANSLATE`, so
    ICAOs we sent within `ECHO_WINDOW_S` are suppressed from `/<drone>/traffic/onboard`.
  - Own standard pressure altitude (1013.25 hPa) comes from MAVLink `SCALED_PRESSURE.press_abs` = raw
    `sensor_baro` instance 0 pressure (`mavlink/streams/SCALED_PRESSURE.hpp:64,75`; 1 Hz in Onboard mode,
    `mavlink/mavlink_main.cpp:1798`). `ALTITUDE.altitude_monotonic` is no longer used for it: it is the
    *calibrated* baro altitude (`sensors/vehicle_air_data/VehicleAirData.cpp:212,304`), and with
    `SENS_BAR_AUTOCAL` = 1 (default since v1.17) PX4 shifts and saves the baro offset on the ground so that
    altitude matches GNSS altitude (:263-264, :484-569) — no longer a pressure altitude, whatever SENS_BARO_QNH is.
    Own HAE comes from `DroneState.altitude_ellipsoid`. AMSL is never used.
"""

import argparse
import json
import math
import os
import re
import threading
import time

import daa_geometry as dg

EARTH_R = dg.EARTH_R
MAX_AGE_S = 10.0              # do not evaluate or re-send an aircraft whose position_age_s > 10
SEND_PERIOD_S = 1.0
ONBOARD_PUB_PERIOD_S = 1.0
EVAL_PERIOD_S = 0.25          # 4 Hz TrafficStatus
FEED_STALE_S = 5.0            # feed rx older than 5 s is stale
PX4_FEED_STALE_S = 3.0        # px4_feed_ok=false when no PX4 MAVLink packet arrives for > 3 s
PRESSURE_STALE_S = 3.0        # MAVLink SCALED_PRESSURE (1 Hz) older than 3 s (two lost) invalidates own pressure altitude
OWN_STATE_STALE_S = 2.0       # DroneState older than 2 s invalidates own position
ONBOARD_STALE_S = 10.0
ECHO_WINDOW_S = 5.0           # suppress PX4 retranslations of ICAOs we sent within 5 s

SOURCE_UNKNOWN = 0
SOURCE_NETWORK_FEED = 1
SOURCE_ONBOARD_RECEIVER = 2
SOURCE_INJECTED = 3

# MAVLink ADSB_FLAGS (common.xml)
ADSB_FLAGS_VALID_COORDS = 1
ADSB_FLAGS_VALID_ALTITUDE = 2
ADSB_FLAGS_VALID_HEADING = 4
ADSB_FLAGS_VALID_VELOCITY = 8
ADSB_FLAGS_VALID_CALLSIGN = 16
ADSB_FLAGS_VALID_SQUAWK = 32
REQUIRED_FLAGS = (
    ADSB_FLAGS_VALID_COORDS
    | ADSB_FLAGS_VALID_ALTITUDE
    | ADSB_FLAGS_VALID_HEADING
    | ADSB_FLAGS_VALID_VELOCITY
)
ADSB_ALTITUDE_TYPE_PRESSURE_QNH = 0
ADSB_ALTITUDE_TYPE_GEOMETRIC = 1

DEFAULT_PARAMS = {
    "NAV_TRAFF_AVOID": 1,
    "NAV_TRAFF_A_HOR": dg.DEFAULT_H_WC_M,
    "NAV_TRAFF_A_VER": dg.DEFAULT_V_WC_M,
    "NAV_TRAFF_COLL_T": dg.DEFAULT_LOOKAHEAD_S,
    "SENS_BARO_QNH": dg.STD_PRESSURE_HPA,
}


def _f(v, d=None):
    res = dg.clean_float(v)
    return d if res is None else res


def _f_or_nan(v):
    res = dg.clean_float(v)
    return float("nan") if res is None else float(res)


# Optional TrafficReport values and their validity flags. Unknown is sent as 0 with the flag false, never NaN:
# rosbridge's JSON parser rejects NaN and then drops everything else on that connection.
REPORT_FLAGGED_FIELDS = (
    ("alt_pressure_m", "alt_pressure_valid"),
    ("alt_hae_m", "alt_hae_valid"),
    ("course_deg", "course_valid"),
    ("ground_speed_mps", "ground_speed_valid"),
    ("vertical_rate_mps", "vertical_rate_valid"),
    ("baro_rate_mps", "baro_rate_valid"),
    ("geom_rate_mps", "geom_rate_valid"),
)


def value_and_flag(v):
    """(value, valid) for a flagged message field: (0.0, False) when v is unknown (None/NaN/Inf)."""
    res = dg.clean_float(v)
    return (0.0, False) if res is None else (float(res), True)


def flagged(g, key, flag):
    """Read a flagged message field: None when its *_valid flag is false (unknown, never 0). A dict without the
    flag falls back to the value itself, with NaN/null as unknown."""
    if g(flag) is False:
        return None
    return _f(g(key))


def icao_to_int(icao):
    """'a1b2c3' / '~00f001' -> 24-bit int (strip non-hex, keep low 24 bits). None if no hex digits."""
    if isinstance(icao, bool) or icao is None:
        return None
    if isinstance(icao, int):
        return icao & 0xFFFFFF
    hexs = re.sub(r"[^0-9a-fA-F]", "", str(icao or ""))
    if not hexs:
        return None
    return int(hexs, 16) & 0xFFFFFF


def source_code_for(source_name, raw_code=None):
    if raw_code in (SOURCE_NETWORK_FEED, SOURCE_ONBOARD_RECEIVER, SOURCE_INJECTED):
        return int(raw_code)
    s = str(source_name or "").strip().lower()
    if s == "inject":
        return SOURCE_INJECTED
    if s == "onboard":
        return SOURCE_ONBOARD_RECEIVER
    if s:
        return SOURCE_NETWORK_FEED
    return SOURCE_UNKNOWN


def aircraft_to_adsb(ac):
    """Aircraft dict -> kwargs for mavlink `adsb_vehicle_send`, or None if unusable/stale.

    Sends `ADSB_ALTITUDE_TYPE_PRESSURE_QNH` only when `alt_pressure_m` (ADS-B baro) is present,
    else `ADSB_ALTITUDE_TYPE_GEOMETRIC` when `alt_hae_m` is present. Sends true course in cdeg.
    """
    icao = icao_to_int(ac.get("icao"))
    lat, lon = _f(ac.get("lat")), _f(ac.get("lon"))
    course = _f(ac.get("course_deg"))
    if course is None:
        course = _f(ac.get("heading_deg"))
    gs = _f(ac.get("ground_speed_mps"))
    age = _f(ac.get("position_age_s"))
    if age is None:
        age = _f(ac.get("age_s"), 0.0)

    alt_p = _f(ac.get("alt_pressure_m"))
    alt_h = _f(ac.get("alt_hae_m"))
    if alt_p is not None:
        alt_type = ADSB_ALTITUDE_TYPE_PRESSURE_QNH
        alt_m = alt_p
        vr = _f(ac.get("baro_rate_mps"))
        if vr is None:
            vr = _f(ac.get("vertical_rate_mps"), 0.0)
    elif alt_h is not None:
        alt_type = ADSB_ALTITUDE_TYPE_GEOMETRIC
        alt_m = alt_h
        vr = _f(ac.get("geom_rate_mps"))
        if vr is None:
            vr = _f(ac.get("vertical_rate_mps"), 0.0)
    else:
        return None

    if icao is None or lat is None or lon is None or course is None or gs is None or gs < 0.0:
        return None
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0) or age is None or age > MAX_AGE_S or age < 0.0:
        return None

    callsign = str(ac.get("callsign") or "").strip()[:8]
    squawk = ac.get("squawk")
    flags = REQUIRED_FLAGS
    if callsign:
        flags |= ADSB_FLAGS_VALID_CALLSIGN
    sq = 0
    if squawk is not None and not isinstance(squawk, bool) and str(squawk).strip() != "":
        try:
            sq = int(squawk) & 0xFFFF
            flags |= ADSB_FLAGS_VALID_SQUAWK
        except (TypeError, ValueError):
            sq = 0
    return {
        "ICAO_address": icao,
        "lat": int(round(lat * 1e7)),
        "lon": int(round(lon * 1e7)),
        "altitude_type": alt_type,
        "altitude": int(round(alt_m * 1000.0)),                       # mm
        "heading": int(round((course % 360.0) * 100.0)) % 36000,      # cdeg, MAVLink spec (true course)
        "hor_velocity": max(0, min(65535, int(round(gs * 100.0)))),   # cm/s
        "ver_velocity": max(-32768, min(32767, int(round((vr or 0.0) * 100.0)))),
        "callsign": callsign.encode("ascii", "ignore").ljust(9, b"\0")[:9],
        "emitter_type": int(_f(ac.get("emitter_type"), 0) or 0) & 0xFF,
        "tslc": max(0, min(255, int(round(age)))),
        "flags": flags,
        "squawk": sq,
    }


def adsb_msg_to_aircraft(m):
    """MAVLink ADSB_VEHICLE (dict or pymavlink msg) from PX4 -> onboard receiver aircraft dict."""
    g = (lambda k, d=None: m.get(k, d)) if isinstance(m, dict) else (lambda k, d=None: getattr(m, k, d))
    flags = int(g("flags", 0) or 0)
    if not (flags & ADSB_FLAGS_VALID_COORDS):
        return None
    cs = g("callsign", b"")
    if isinstance(cs, (bytes, bytearray)):
        cs = cs.split(b"\0")[0].decode("ascii", "ignore")
    cs = str(cs or "").strip("\0 ").strip()
    alt_val = round(int(g("altitude", 0)) / 1000.0, 2) if (flags & ADSB_FLAGS_VALID_ALTITUDE) else None
    is_baro = int(g("altitude_type", 1)) == ADSB_ALTITUDE_TYPE_PRESSURE_QNH
    vr = round(int(g("ver_velocity", 0)) / 100.0, 2) if (flags & ADSB_FLAGS_VALID_VELOCITY) else None
    course = round(int(g("heading", 0)) / 100.0, 2) if (flags & ADSB_FLAGS_VALID_HEADING) else None
    age_s = float(max(0, int(g("tslc", 0))))
    return {
        "icao": f"{int(g('ICAO_address', 0)) & 0xFFFFFF:06x}",
        "callsign": cs or None,
        "source": "onboard",
        "source_code": SOURCE_ONBOARD_RECEIVER,
        "feed_name": "onboard",
        "lat": round(int(g("lat", 0)) * 1e-7, 7),
        "lon": round(int(g("lon", 0)) * 1e-7, 7),
        "alt_pressure_m": alt_val if is_baro else None,
        "alt_hae_m": None if is_baro else alt_val,
        "course_deg": course,
        "ground_speed_mps": round(int(g("hor_velocity", 0)) / 100.0, 2) if (flags & ADSB_FLAGS_VALID_VELOCITY) else None,
        "vertical_rate_mps": vr,
        "baro_rate_mps": vr if is_baro else None,
        "geom_rate_mps": None if is_baro else vr,
        "squawk": int(g("squawk", 0)) if (flags & ADSB_FLAGS_VALID_SQUAWK) else None,
        "emitter_type": int(g("emitter_type", 0)) & 0xFF,
        "age_s": age_s,
        "position_age_s": age_s,
        "extrapolated": False,
    }


def report_msg_to_dict(r, fallback_feed_name=""):
    """Convert a `drone_interfaces/TrafficReport` message (or dict) to internal aircraft dict."""
    g = (lambda k, d=None: r.get(k, d)) if isinstance(r, dict) else (lambda k, d=None: getattr(r, k, d))
    icao_int = icao_to_int(g("icao_address") if g("icao_address") is not None else g("icao"))
    if icao_int is None:
        return None
    raw_src = g("source")
    feed_name = str(g("feed_name") or fallback_feed_name or "").strip()
    src_code = source_code_for(feed_name or raw_src, raw_src if isinstance(raw_src, int) else None)
    if src_code == SOURCE_INJECTED:
        src_str = "inject"
    elif src_code == SOURCE_ONBOARD_RECEIVER:
        src_str = "onboard"
    else:
        src_str = feed_name or (str(raw_src) if isinstance(raw_src, str) and raw_src else "feed")
    pos_age = _f(g("position_age_s"))
    if pos_age is None:
        pos_age = _f(g("age_s"), 0.0)
    pos_age = max(0.0, pos_age or 0.0)
    course = flagged(g, "course_deg", "course_valid")
    if course is None:
        course = _f(g("heading_deg"))
    sq_valid = g("squawk_valid")
    sq_raw = g("squawk")
    if sq_valid is True:
        squawk = int(sq_raw or 0) & 0xFFFF
    elif sq_valid is False:
        squawk = None
    elif sq_raw is not None and not isinstance(sq_raw, bool) and str(sq_raw).strip().isdigit():
        squawk = int(sq_raw) & 0xFFFF
    else:
        squawk = None
    em = g("emitter_type", 0)
    em_int = int(em) & 0xFF if isinstance(em, (int, float)) and not isinstance(em, bool) else 0
    cs = str(g("callsign") or "").strip() or None
    return {
        "icao": f"{icao_int:06x}",
        "callsign": cs,
        "source": src_str,
        "source_code": src_code,
        "feed_name": feed_name or src_str,
        "lat": _f(g("lat")),
        "lon": _f(g("lon")),
        "alt_pressure_m": flagged(g, "alt_pressure_m", "alt_pressure_valid"),
        "alt_hae_m": flagged(g, "alt_hae_m", "alt_hae_valid"),
        "course_deg": course,
        "ground_speed_mps": flagged(g, "ground_speed_mps", "ground_speed_valid"),
        "vertical_rate_mps": flagged(g, "vertical_rate_mps", "vertical_rate_valid"),
        "baro_rate_mps": flagged(g, "baro_rate_mps", "baro_rate_valid"),
        "geom_rate_mps": flagged(g, "geom_rate_mps", "geom_rate_valid"),
        "position_age_s": pos_age,
        "age_s": pos_age,
        "extrapolated": bool(g("extrapolated", False)),
        "emitter_type": em_int,
        "squawk": squawk,
    }


def dict_to_report_fields(ac):
    """Build field dict matching `drone_interfaces/TrafficReport`."""
    icao_int = icao_to_int(ac.get("icao_address") if ac.get("icao_address") is not None else ac.get("icao")) or 0
    feed_name = str(ac.get("feed_name") or ac.get("source") or "")
    src_code = source_code_for(ac.get("source") or feed_name, ac.get("source_code"))
    course = _f(ac.get("course_deg"))
    if course is None:
        course = _f(ac.get("heading_deg"))
    pos_age = _f(ac.get("position_age_s"))
    if pos_age is None:
        pos_age = _f(ac.get("age_s"), 0.0)
    sq = ac.get("squawk")
    sq_valid = sq is not None and not isinstance(sq, bool) and str(sq).strip().isdigit()
    em = ac.get("emitter_type", 0)
    em_int = int(em) & 0xFF if isinstance(em, (int, float)) and not isinstance(em, bool) else 0
    out = {
        "icao_address": int(icao_int),
        "callsign": str(ac.get("callsign") or ""),
        "source": int(src_code),
        "feed_name": feed_name,
        "lat": float(_f(ac.get("lat"), 0.0)),
        "lon": float(_f(ac.get("lon"), 0.0)),
    }
    values = {k: ac.get(k) for k, _ in REPORT_FLAGGED_FIELDS}
    values["course_deg"] = course
    for key, flag in REPORT_FLAGGED_FIELDS:
        out[key], out[flag] = value_and_flag(values[key])
    out.update({
        "position_age_s": float(max(0.0, pos_age or 0.0)),
        "extrapolated": bool(ac.get("extrapolated", False)),
        "emitter_type": int(em_int),
        "squawk": int(sq) & 0xFFFF if sq_valid else 0,
        "squawk_valid": bool(sq_valid),
    })
    return out


def params_from_capabilities(caps, prev=None):
    out = dict(prev or DEFAULT_PARAMS)
    p = (caps or {}).get("px4_params") if isinstance(caps, dict) else None
    if isinstance(p, dict):
        for k in DEFAULT_PARAMS:
            if k in p and _f(p[k]) is not None:
                out[k] = float(p[k]) if k != "NAV_TRAFF_AVOID" else int(round(float(p[k])))
    return out


def drone_state_to_own(msg):
    """Extract ownship state from `DroneState`. Reads `altitude_ellipsoid` (HAE) only; never reads AMSL `altitude`."""
    alt_hae = _f(getattr(msg, "altitude_ellipsoid", None))
    pos_valid = bool(getattr(msg, "global_position_valid", False))
    lat = _f(getattr(msg, "latitude", None))
    lon = _f(getattr(msg, "longitude", None))
    coords_ok = pos_valid and lat is not None and lon is not None and (-90.0 <= lat <= 90.0) and (-180.0 <= lon <= 180.0)
    return {
        "lat": lat,
        "lon": lon,
        "valid": coords_ok,
        "own_hae_valid": bool(coords_ok and alt_hae is not None),
        "own_alt_hae_m": alt_hae if (coords_ok and alt_hae is not None) else None,
        "vn": _f(getattr(msg, "velocity_x", 0.0), 0.0),
        "ve": _f(getattr(msg, "velocity_y", 0.0), 0.0),
        "vd": _f(getattr(msg, "velocity_z", 0.0), 0.0),
    }


class TrafficBridge:
    """Transport-free detector core: holds feed/onboard tracks, own datums, params; computes TrafficStatus."""

    def __init__(self, _drone=None):
        self.lock = threading.RLock()
        self.feeds = {}            # source -> {"rx", "feed_ok", "feed_age_s", "bvlos_mode", "aircraft"}
        self.onboard = {}          # icao -> (rx_mono, aircraft)
        self.sent_icao = {}        # icao int -> last send mono (echo suppression)
        self.own = None
        self.last_own_rx = None
        self.last_pressure_alt_m = None
        self.last_pressure_rx = None
        self.last_px4_rx = None
        self.params = dict(DEFAULT_PARAMS)
        self.active_warnings = set()

    def on_feed_msg(self, msg, now=None):
        """Ingest a `drone_interfaces/TrafficFeed` message or dict equivalent."""
        now = time.monotonic() if now is None else now
        g = (lambda k, d=None: msg.get(k, d)) if isinstance(msg, dict) else (lambda k, d=None: getattr(msg, k, d))
        raw_acs = g("aircraft")
        if raw_acs is None:
            return False
        src = str(g("source") or "unknown").strip() or "unknown"
        feed_ok = bool(g("feed_ok", True))
        feed_age_s = flagged(g, "feed_age_s", "feed_age_valid")
        bvlos_mode = bool(g("bvlos_mode", False))
        parsed = []
        for item in raw_acs:
            ac = report_msg_to_dict(item, fallback_feed_name=src)
            if ac is not None and ac["lat"] is not None and ac["lon"] is not None:
                parsed.append(ac)
        with self.lock:
            self.feeds[src] = {
                "rx": now,
                "feed_ok": feed_ok,
                "feed_age_s": feed_age_s,
                "bvlos_mode": bvlos_mode,
                "aircraft": parsed,
            }
        return True

    def on_px4_rx(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            self.last_px4_rx = now

    def on_px4_pressure(self, press_abs_hpa, now=None):
        """MAVLink SCALED_PRESSURE.press_abs (hPa, raw baro) -> own standard pressure altitude."""
        now = time.monotonic() if now is None else now
        val = dg.pressure_alt_from_pressure(press_abs_hpa)
        with self.lock:
            self.last_px4_rx = now
            if val is not None:
                self.last_pressure_alt_m = val
                self.last_pressure_rx = now

    def on_onboard_adsb(self, m, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            self.last_px4_rx = now
        ac = adsb_msg_to_aircraft(m)
        if ac is None:
            return None
        with self.lock:
            if now - self.sent_icao.get(icao_to_int(ac["icao"]), -1e9) <= ECHO_WINDOW_S:
                return None        # PX4 retranslation of our own ADSB_VEHICLE (ADSB_VEHICLE.hpp:70-72)
            self.onboard[ac["icao"]] = (now, ac)
        return ac

    def on_own_state(self, own, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            self.own = dict(own)
            self.last_own_rx = now

    def on_capabilities(self, caps):
        with self.lock:
            self.params = params_from_capabilities(caps, self.params)

    def feed_aircraft(self, now=None):
        now = time.monotonic() if now is None else now
        best = {}
        with self.lock:
            for src, fd in self.feeds.items():
                elapsed = max(0.0, now - fd["rx"])
                if elapsed > FEED_STALE_S:
                    continue
                is_inject_src = src == "inject"
                for ac in fd["aircraft"]:
                    key = icao_to_int(ac.get("icao"))
                    if key is None:
                        continue
                    is_inject = is_inject_src or ac.get("source_code") == SOURCE_INJECTED or ac.get("source") == "inject"
                    base_age = max(0.0, _f(ac.get("position_age_s"), _f(ac.get("age_s"), 0.0)) or 0.0)
                    total_age = base_age if is_inject else (base_age + elapsed)
                    if is_inject:
                        dr_dt = elapsed if ac.get("extrapolated") else 0.0
                    elif ac.get("extrapolated"):
                        dr_dt = elapsed
                    else:
                        dr_dt = total_age
                    cur = dg.dead_reckon_track(ac, dr_dt)
                    cur["age_s"] = round(total_age, 2)
                    cur["position_age_s"] = round(total_age, 2)
                    cur["extrapolated"] = bool(ac.get("extrapolated") or dr_dt > 0.0)
                    if key not in best or cur["position_age_s"] < best[key]["position_age_s"]:
                        best[key] = cur
        return list(best.values())

    def adsb_to_send(self, now=None):
        now = time.monotonic() if now is None else now
        out = []
        for ac in self.feed_aircraft(now):
            kw = aircraft_to_adsb(ac)
            if kw is not None:
                out.append(kw)
                with self.lock:
                    self.sent_icao[int(kw["ICAO_address"])] = now
        return out

    def onboard_feed_snapshot(self, now=None):
        """Return dict for `/<drone>/traffic/onboard` (`TrafficFeed`)."""
        now = time.monotonic() if now is None else now
        with self.lock:
            px4_ok = self.last_px4_rx is not None and (now - self.last_px4_rx) <= PX4_FEED_STALE_S
            for k in [k for k, (rx, _) in self.onboard.items() if now - rx > ONBOARD_STALE_S]:
                del self.onboard[k]
            acs = []
            min_age = None
            for rx, ac in self.onboard.values():
                elapsed = max(0.0, now - rx)
                total_age = round((_f(ac.get("position_age_s"), 0.0) or 0.0) + elapsed, 2)
                cur = dg.dead_reckon_track(ac, elapsed)
                cur["position_age_s"] = total_age
                cur["age_s"] = total_age
                cur["extrapolated"] = elapsed > 0.0
                acs.append(cur)
                if min_age is None or total_age < min_age:
                    min_age = total_age
        return {
            "source": "onboard",
            "feed_ok": bool(px4_ok),
            "px4_feed_ok": bool(px4_ok),
            "feed_age_s": min_age,
            "bvlos_mode": False,
            "aircraft": acs,
        }

    def _surveillance_health_locked(self, now, own_pos_valid, own_p_valid, own_h_valid):
        if not own_pos_valid:
            if self.own is None or not self.own.get("valid", True):
                return False, "own global position unavailable"
            return False, f"own position {now - self.last_own_rx:.1f} s old"
        if not own_p_valid and not own_h_valid:
            return False, "own pressure and HAE altitudes unavailable"

        onboard_fresh = any((now - rx) <= ONBOARD_STALE_S for rx, _ in self.onboard.values())
        feed_healthy = False
        stale_reason = ""
        for src, fd in self.feeds.items():
            rx_age = max(0.0, now - fd["rx"])
            if rx_age > FEED_STALE_S:
                if not stale_reason:
                    stale_reason = f"traffic feed {rx_age:.1f} s old"
                continue
            if src == "inject":
                if fd.get("feed_ok", True) or not fd.get("bvlos_mode", False):
                    feed_healthy = True
                elif not stale_reason:
                    stale_reason = "ADS-B feed disabled in BVLOS mode"
            else:
                if fd.get("feed_ok", True):
                    feed_healthy = True
                elif not stale_reason:
                    f_age = _f(fd.get("feed_age_s"))
                    stale_reason = (
                        f"traffic feed {f_age:.1f} s old" if f_age is not None else f"traffic feed ({src}) unhealthy"
                    )

        if not feed_healthy and not onboard_fresh:
            return False, (stale_reason or "no traffic feed received")

        if not own_p_valid:
            return True, "own pressure altitude unavailable"
        return True, ""

    def evaluate_status(self, now=None):
        """Compute full `TrafficStatus` dict + list of newly entered warning ICAOs."""
        now = time.monotonic() if now is None else now
        with self.lock:
            params = dict(self.params)
            px4_ok = self.last_px4_rx is not None and (now - self.last_px4_rx) <= PX4_FEED_STALE_S
            h_wc, v_wc, lookahead_s = dg.thresholds_from_params(params)

            pressure_fresh = (
                self.last_pressure_alt_m is not None
                and self.last_pressure_rx is not None
                and (now - self.last_pressure_rx) <= PRESSURE_STALE_S
            )
            own_p = self.last_pressure_alt_m if pressure_fresh else None
            own_p_valid = own_p is not None

            own_raw = dict(self.own) if self.own else None
            own_fresh = (
                own_raw is not None
                and own_raw.get("valid", True) is not False
                and _f(own_raw.get("lat")) is not None
                and _f(own_raw.get("lon")) is not None
                and (self.last_own_rx is None or (now - self.last_own_rx) <= OWN_STATE_STALE_S)
            )
            own_h = None
            if own_fresh and own_raw.get("own_hae_valid", True) is not False:
                own_h = _f(own_raw.get("own_alt_hae_m"))
                if own_h is None:
                    own_h = _f(own_raw.get("alt_hae_m"))
            own_h_valid = bool(own_fresh and own_h is not None)

            surv_ok, surv_problem = self._surveillance_health_locked(now, own_fresh, own_p_valid, own_h_valid)

            onboard_tracks = []
            for rx, ac in list(self.onboard.items()):
                elapsed = max(0.0, now - rx)
                if elapsed <= ONBOARD_STALE_S:
                    total_age = max(0.0, _f(ac.get("position_age_s"), _f(ac.get("age_s"), 0.0)) or 0.0) + elapsed
                    cur = dg.dead_reckon_track(ac, elapsed)
                    cur["age_s"] = round(total_age, 2)
                    cur["position_age_s"] = round(total_age, 2)
                    onboard_tracks.append(cur)

        feed_tracks = self.feed_aircraft(now)
        conflicts = []
        new_warnings = []

        if own_fresh:
            own_eval = {
                "lat": own_raw["lat"],
                "lon": own_raw["lon"],
                "own_pressure_valid": own_p_valid,
                "own_alt_pressure_m": own_p,
                "own_hae_valid": own_h_valid,
                "own_alt_hae_m": own_h,
                "vn": _f(own_raw.get("vn"), 0.0),
                "ve": _f(own_raw.get("ve"), 0.0),
                "vd": _f(own_raw.get("vd"), 0.0),
            }
            merged = {}
            for ac in feed_tracks:
                if (_f(ac.get("position_age_s"), 0.0) or 0.0) > MAX_AGE_S:
                    continue
                key = icao_to_int(ac.get("icao"))
                if key is not None:
                    merged[key] = ac
            for ac in onboard_tracks:
                if (_f(ac.get("position_age_s"), 0.0) or 0.0) > MAX_AGE_S:
                    continue
                key = icao_to_int(ac.get("icao"))
                if key is None:
                    continue
                cur = merged.get(key)
                if cur is None or ac["position_age_s"] <= cur["position_age_s"] + 0.5:
                    merged[key] = ac

            cur_warnings = set()
            for key, ac in merged.items():
                ev = dg.evaluate_aircraft(own_eval, ac, params)
                if ev is None or ev["tier_code"] < dg.TIER_ADVISORY:
                    continue
                src_code = source_code_for(ac.get("source"), ac.get("source_code"))
                item = {
                    **ev,
                    "icao_address": int(key),
                    "icao": f"{key:06x}",
                    "callsign": str(ac.get("callsign") or ""),
                    "source": int(src_code),
                }
                conflicts.append(item)
                if ev["tier_code"] == dg.TIER_WARNING:
                    cur_warnings.add(key)

            conflicts.sort(key=lambda c: (-c["tier_code"], c["range_m"]))
            with self.lock:
                for c in conflicts:
                    if c["tier_code"] == dg.TIER_WARNING and c["icao_address"] not in self.active_warnings:
                        new_warnings.append(c)
                self.active_warnings = cur_warnings
        else:
            with self.lock:
                self.active_warnings = set()

        return {
            "surveillance_ok": bool(surv_ok),
            "surveillance_problem": str(surv_problem),
            "px4_feed_ok": bool(px4_ok),
            "own_pressure_valid": bool(own_p_valid),
            "own_alt_pressure_m": float(own_p) if own_p_valid else float("nan"),
            "own_hae_valid": bool(own_h_valid),
            "own_alt_hae_m": float(own_h) if own_h_valid else float("nan"),
            "h_wc_m": float(h_wc),
            "v_wc_m": float(v_wc),
            "lookahead_s": float(lookahead_s),
            "conflicts": conflicts,
            "new_warnings": new_warnings,
        }


def run_ros_node(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from drone_interfaces.msg import (
        DroneState,
        TrafficConflict,
        TrafficFeed,
        TrafficReport,
        TrafficStatus,
    )
    from pymavlink import mavutil

    class TrafficBridgeNode(Node):
        def __init__(self, a):
            super().__init__(f"traffic_bridge_{a.drone}")
            self.a = a
            self.core = TrafficBridge(a.drone)
            self.mav = mavutil.mavlink_connection(
                a.mavlink,
                source_system=a.source_system,
                source_component=mavutil.mavlink.MAV_COMP_ID_ADSB,
            )
            self.mav_lock = threading.Lock()
            rel_1 = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
            d = a.drone
            self.create_subscription(TrafficFeed, f"/{d}/traffic/feed", self._on_feed, rel_1)
            self.create_subscription(DroneState, f"/{d}/drone_state", self._on_state, be)
            self.create_subscription(String, f"/{d}/capabilities", self._on_caps, latched)
            self.onboard_pub = self.create_publisher(TrafficFeed, f"/{d}/traffic/onboard", rel_1)
            self.status_pub = self.create_publisher(TrafficStatus, f"/{d}/traffic/status", rel_1)
            self.create_timer(SEND_PERIOD_S, self._tick_send)
            self.create_timer(ONBOARD_PUB_PERIOD_S, self._tick_onboard)
            self.create_timer(EVAL_PERIOD_S, self._tick_eval)
            self._stop = threading.Event()
            self._rx = threading.Thread(target=self._rx_loop, daemon=True)
            self._rx.start()
            self.get_logger().info(f"{d}: traffic bridge on {a.mavlink} (PX4 sysid {a.sysid}); no HEARTBEAT")

        def _on_feed(self, msg):
            self.core.on_feed_msg(msg)

        def _on_state(self, msg):
            self.core.on_own_state(drone_state_to_own(msg))

        def _on_caps(self, msg):
            try:
                self.core.on_capabilities(json.loads(msg.data))
            except ValueError as exc:
                self.get_logger().warning(f"invalid capabilities JSON: {type(exc).__name__}")

        def _rx_loop(self):
            while not self._stop.is_set():
                try:
                    m = self.mav.recv_match(type=["HEARTBEAT", "ADSB_VEHICLE", "SCALED_PRESSURE"], blocking=True,
                                            timeout=0.5)
                except Exception:
                    time.sleep(0.5)
                    continue
                if m is not None and m.get_srcSystem() == self.a.sysid:
                    mtype = m.get_type()
                    if mtype == "HEARTBEAT":
                        if getattr(m, "autopilot", 12) != 8:
                            self.core.on_px4_rx()
                    elif mtype == "SCALED_PRESSURE":
                        self.core.on_px4_pressure(getattr(m, "press_abs", None))
                    elif mtype == "ADSB_VEHICLE":
                        self.core.on_onboard_adsb(m)

        def _tick_send(self):
            for kw in self.core.adsb_to_send():
                try:
                    with self.mav_lock:
                        self.mav.mav.adsb_vehicle_send(**kw)
                except Exception as exc:
                    self.get_logger().warning(f"ADSB_VEHICLE send failed: {type(exc).__name__}")

        def _tick_onboard(self):
            snap = self.core.onboard_feed_snapshot()
            stamp = self.get_clock().now().to_msg()
            msg = TrafficFeed()
            msg.header.stamp = stamp
            msg.source = snap["source"]
            msg.feed_ok = snap["feed_ok"]
            msg.px4_feed_ok = snap["px4_feed_ok"]
            msg.feed_age_s, msg.feed_age_valid = value_and_flag(snap["feed_age_s"])
            msg.bvlos_mode = snap["bvlos_mode"]
            reports = []
            for ac in snap["aircraft"]:
                fields = dict_to_report_fields(ac)
                rep = TrafficReport()
                rep.header.stamp = stamp
                for k, v in fields.items():
                    setattr(rep, k, v)
                reports.append(rep)
            msg.aircraft = reports
            self.onboard_pub.publish(msg)

        def _tick_eval(self):
            st = self.core.evaluate_status()
            stamp = self.get_clock().now().to_msg()
            msg = TrafficStatus()
            msg.header.stamp = stamp
            msg.surveillance_ok = st["surveillance_ok"]
            msg.surveillance_problem = st["surveillance_problem"]
            msg.px4_feed_ok = st["px4_feed_ok"]
            msg.own_pressure_valid = st["own_pressure_valid"]
            msg.own_alt_pressure_m = st["own_alt_pressure_m"]
            msg.own_hae_valid = st["own_hae_valid"]
            msg.own_alt_hae_m = st["own_alt_hae_m"]
            msg.h_wc_m = st["h_wc_m"]
            msg.v_wc_m = st["v_wc_m"]
            msg.lookahead_s = st["lookahead_s"]
            c_msgs = []
            for c in st["conflicts"]:
                cm = TrafficConflict()
                cm.icao_address = int(c["icao_address"])
                cm.callsign = str(c["callsign"])
                cm.source = int(c["source"])
                cm.tier = int(c["tier_code"])
                cm.alt_datum = int(c["alt_datum_code"])
                cm.range_m = float(c["range_m"])
                cm.bearing_deg = float(c["bearing_deg"])
                cm.rel_alt_m = _f_or_nan(c["rel_alt_m"])
                cm.vertical_rate_mps = float(c["vertical_rate_mps"])
                cm.range_rate_mps = _f_or_nan(c["range_rate_mps"])
                cm.time_to_loss_of_wc_s = _f_or_nan(c["time_to_loss_of_wc_s"])
                cm.t_cpa_s = float(c["t_cpa_s"])
                cm.hmd_m = float(c["hmd_m"])
                cm.vmd_m = _f_or_nan(c["vmd_m"])
                cm.position_age_s = float(c["position_age_s"])
                cm.kinematics_assumed = bool(c["kinematics_assumed"])
                c_msgs.append(cm)
            msg.conflicts = c_msgs
            self.status_pub.publish(msg)

            for w in st["new_warnings"]:
                self.get_logger().warning(
                    f"traffic warning {w['icao']} datum={w['alt_datum']} range={w['range_m']}m "
                    f"rel_alt={w['rel_alt_m']}m t_lowc={w['time_to_loss_of_wc_s']}s"
                )

    rclpy.init()
    node = TrafficBridgeNode(args)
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
        node._stop.set()
        node._rx.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()  # no-op if the signal handler already shut the context down


def parse_args(argv=None):
    import sys

    p = argparse.ArgumentParser(description="DroneOS onboard ADS-B traffic bridge")
    p.add_argument("--drone", default=os.environ.get("DRONE_NAME", "drone1"))
    p.add_argument(
        "--mavlink",
        default=os.environ.get("TRAFFIC_MAVLINK_URL", "udpin:127.0.0.1:14542"),
        help="mavlink_hub peer endpoint (SITL 14602+i*10, prod 14542)",
    )
    p.add_argument("--sysid", type=int, default=int(os.environ.get("MAV_SYS_ID", "1")), help="PX4 MAV_SYS_ID")
    p.add_argument("--source-system", type=int, default=244, help="our MAVLink source system id")
    raw = list(sys.argv[1:] if argv is None else argv)
    if "--ros-args" in raw:
        raw = raw[: raw.index("--ros-args")]
    return p.parse_args(raw)


def main(argv=None):
    run_ros_node(parse_args(argv))


if __name__ == "__main__":
    main()
