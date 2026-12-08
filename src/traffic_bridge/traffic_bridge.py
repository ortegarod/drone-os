#!/usr/bin/env python3
"""Onboard ADS-B traffic bridge for DroneOS.

  Sub : /<drone>/traffic_feed       (std_msgs/String JSON from fleet_api)
        /<drone>/drone_state        (drone_interfaces/DroneState, BEST_EFFORT) own position/velocity
        /<drone>/capabilities       (std_msgs/String JSON) live NAV_TRAFF_* params
  Pub : /<drone>/traffic_in         (std_msgs/String JSON, source "onboard") ADSB_VEHICLE from PX4 that we did not send
        /<drone>/traffic_conflict   (std_msgs/String JSON, RELIABLE) drone-internal: action-level conflict -> drone_core
  MAV : ADSB_VEHICLE (#246) to PX4 over the local mavlink_hub. Never sends HEARTBEAT (cannot mask NAV_DLL_ACT).

PX4 v1.15.4 references (PX4-Autopilot tag v1.15.4):
  - mavlink_receiver.cpp:2498-2537 handle_message_adsb_vehicle -> uORB transponder_report:
      lat/lon = deg*1e7 (:2508-2509), altitude = mm (:2511), heading = cdeg -> rad - pi (:2512),
      hor/ver_velocity = cm/s (:2513-2514), callsign char[9] (:2515), tslc s (:2517), squawk (:2518); flags always get
      PX4_ADSB_FLAGS_RETRANSLATE (:2520) plus VALID_* mapped 1:1 (:2522-2532).
  - streams/ADSB_VEHICLE.hpp:68-72 PX4 re-emits ONLY reports WITH RETRANSLATE, i.e. every ADSB_VEHICLE it received
    on any MAVLink link (a MAVLink ADS-B receiver such as pingRX, or our own injected traffic) goes back out on all
    links. Serial-driver receivers publish without RETRANSLATE and never reach MAVLink. So we drop echoes: an
    ICAO we sent in the last ECHO_WINDOW_S is ignored; the rest -> /<drone>/traffic_in (SITL-verified 2026-11-23).
    Streamed in MAVLINK_MODE_ONBOARD (mavlink_main.cpp:1460-1475), the SITL offboard link (px4-rc.mavlink:26).
  - navigator_main.cpp:753-754 check_traffic() runs every navigator cycle in every nav_state;
    :1255-1279 requires VALID_COORDS|HEADING|VELOCITY|ALTITUDE; :1216-1228 NAV_TRAFF_AVOID=2 publishes
    VEHICLE_CMD_NAV_RETURN_TO_LAUNCH.
  - lib/adsb/AdsbConflict.cpp:45-93 conflict = crosstrack < NAV_TRAFF_A_HOR along the predicted track (not past
    its end, geo.cpp:241-246) AND |dalt| < NAV_TRAFF_A_HOR (:79-80, PX4 uses the HORIZONTAL param for the vertical
    check; NAV_TRAFF_A_VER is unused) AND d_xyz/(v_traffic+v_uav) < NAV_TRAFF_COLL_T (:82-89).
    Our own check below uses NAV_TRAFF_A_VER for the vertical gate (stricter, as the param describes).
"""

import argparse
import json
import math
import os
import re
import threading
import time

EARTH_R = 6371000.0
MAX_AGE_S = 10.0              # contract: do not re-send an aircraft whose age_s > 10
SEND_PERIOD_S = 1.0
TRAFFIC_IN_PERIOD_S = 1.0
FEED_STALE_S = 5.0            # drop a feed that has not been refreshed
ONBOARD_STALE_S = 10.0
ECHO_WINDOW_S = 5.0          # PX4 retranslates our own ADSB_VEHICLE back to us; ignore ICAOs we sent this recently
PREDICT_EXTENSION_M = 1000.0  # AdsbConflict.h:63 TRAFFIC_TO_UAV_DISTANCE_EXTENSION

# MAVLink ADSB_FLAGS (common.xml)
ADSB_FLAGS_VALID_COORDS = 1
ADSB_FLAGS_VALID_ALTITUDE = 2
ADSB_FLAGS_VALID_HEADING = 4
ADSB_FLAGS_VALID_VELOCITY = 8
ADSB_FLAGS_VALID_CALLSIGN = 16
ADSB_FLAGS_VALID_SQUAWK = 32
REQUIRED_FLAGS = ADSB_FLAGS_VALID_COORDS | ADSB_FLAGS_VALID_ALTITUDE | ADSB_FLAGS_VALID_HEADING | ADSB_FLAGS_VALID_VELOCITY
ADSB_ALTITUDE_TYPE_PRESSURE_QNH = 0
ADSB_ALTITUDE_TYPE_GEOMETRIC = 1

DEFAULT_PARAMS = {"NAV_TRAFF_AVOID": 1, "NAV_TRAFF_A_HOR": 500.0, "NAV_TRAFF_A_VER": 500.0, "NAV_TRAFF_COLL_T": 60}


def _f(v, d=None):
    try:
        x = float(v)
        return d if (math.isnan(x) or math.isinf(x)) else x
    except (TypeError, ValueError):
        return d


def icao_to_int(icao):
    """'a1b2c3' / '~00f001' -> 24-bit int (strip non-hex, keep low 24 bits). None if no hex digits."""
    if isinstance(icao, int):
        return icao & 0xFFFFFF
    hexs = re.sub(r"[^0-9a-fA-F]", "", str(icao or ""))
    if not hexs:
        return None
    return int(hexs, 16) & 0xFFFFFF


def aircraft_to_adsb(ac):
    """Contract aircraft dict -> kwargs for mavlink adsb_vehicle_send, or None if unusable/stale."""
    icao = icao_to_int(ac.get("icao"))
    lat, lon, alt = _f(ac.get("lat")), _f(ac.get("lon")), _f(ac.get("alt_m"))
    hdg, gs = _f(ac.get("heading_deg")), _f(ac.get("ground_speed_mps"))
    age = _f(ac.get("age_s"), 0.0)
    if icao is None or lat is None or lon is None or alt is None or hdg is None or gs is None:
        return None
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0) or age is None or age > MAX_AGE_S or age < 0:
        return None
    vr = _f(ac.get("vertical_rate_mps"), 0.0)
    callsign = str(ac.get("callsign") or "").strip()[:8]
    squawk = ac.get("squawk")
    flags = REQUIRED_FLAGS
    if callsign:
        flags |= ADSB_FLAGS_VALID_CALLSIGN
    sq = 0
    if squawk is not None and str(squawk).strip() != "":
        try:
            sq = int(squawk) & 0xFFFF
            flags |= ADSB_FLAGS_VALID_SQUAWK
        except (TypeError, ValueError):
            sq = 0
    alt_type = ADSB_ALTITUDE_TYPE_PRESSURE_QNH if str(ac.get("alt_type", "")).lower() == "baro" else ADSB_ALTITUDE_TYPE_GEOMETRIC
    return {
        "ICAO_address": icao,
        "lat": int(round(lat * 1e7)),
        "lon": int(round(lon * 1e7)),
        "altitude_type": alt_type,
        "altitude": int(round(alt * 1000.0)),                       # mm
        "heading": int(round((hdg % 360.0) * 100.0)) % 36000,        # cdeg, MAVLink spec (true course)
        "hor_velocity": max(0, min(65535, int(round(gs * 100.0)))),  # cm/s
        "ver_velocity": max(-32768, min(32767, int(round(vr * 100.0)))),
        "callsign": callsign.encode("ascii", "ignore").ljust(9, b"\0")[:9],
        "emitter_type": int(_f(ac.get("emitter_type"), 0) or 0) & 0xFF,
        "tslc": max(0, min(255, int(round(age)))),
        "flags": flags,
        "squawk": sq,
    }


def adsb_msg_to_aircraft(m, now=None):
    """MAVLink ADSB_VEHICLE (as dict or pymavlink msg) from PX4 -> contract aircraft dict (onboard receiver)."""
    g = (lambda k, d=None: m.get(k, d)) if isinstance(m, dict) else (lambda k, d=None: getattr(m, k, d))
    flags = int(g("flags", 0) or 0)
    if not (flags & ADSB_FLAGS_VALID_COORDS):
        return None
    cs = g("callsign", b"")
    if isinstance(cs, (bytes, bytearray)):
        cs = cs.split(b"\0")[0].decode("ascii", "ignore")
    cs = str(cs or "").strip("\0 ").strip()
    return {
        "icao": f"{int(g('ICAO_address', 0)) & 0xFFFFFF:06x}",
        "callsign": cs or None,
        "lat": round(int(g("lat", 0)) * 1e-7, 7),
        "lon": round(int(g("lon", 0)) * 1e-7, 7),
        "alt_m": round(int(g("altitude", 0)) / 1000.0, 2) if flags & ADSB_FLAGS_VALID_ALTITUDE else None,
        "alt_type": "baro" if int(g("altitude_type", 1)) == ADSB_ALTITUDE_TYPE_PRESSURE_QNH else "geometric",
        "heading_deg": round(int(g("heading", 0)) / 100.0, 2) if flags & ADSB_FLAGS_VALID_HEADING else None,
        "ground_speed_mps": round(int(g("hor_velocity", 0)) / 100.0, 2) if flags & ADSB_FLAGS_VALID_VELOCITY else None,
        "vertical_rate_mps": round(int(g("ver_velocity", 0)) / 100.0, 2) if flags & ADSB_FLAGS_VALID_VELOCITY else None,
        "squawk": int(g("squawk", 0)) if flags & ADSB_FLAGS_VALID_SQUAWK else None,
        "emitter_type": int(g("emitter_type", 0)),
        "age_s": float(int(g("tslc", 0))),
        "tier": None,
    }


def _ne_offset(lat0, lon0, lat, lon):
    """Local flat-earth north/east metres of (lat, lon) relative to (lat0, lon0). Fine for < 30 km."""
    dn = math.radians(lat - lat0) * EARTH_R
    de = math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0))
    return dn, de


def _latlon_offset(lat0, lon0, dn, de):
    """Offset (lat0, lon0) by (dn, de) metres north/east."""
    cos_lat = math.cos(math.radians(lat0))
    dlat = math.degrees(dn / EARTH_R)
    dlon = math.degrees(de / (EARTH_R * cos_lat)) if abs(cos_lat) > 1e-12 else 0.0
    return lat0 + dlat, lon0 + dlon


def dead_reckon_aircraft(ac, dt):
    """Extrapolate aircraft position forward by dt seconds along heading_deg, ground_speed_mps, vertical_rate_mps."""
    dt = max(0.0, _f(dt, 0.0) or 0.0)
    lat, lon, alt = _f(ac.get("lat")), _f(ac.get("lon")), _f(ac.get("alt_m"))
    hdg, gs = _f(ac.get("heading_deg")), _f(ac.get("ground_speed_mps"))
    vr = _f(ac.get("vertical_rate_mps"), 0.0)
    out = dict(ac)
    if dt > 0.0 and lat is not None and lon is not None and hdg is not None and gs is not None and gs >= 0.0:
        rad = math.radians(hdg)
        out["lat"], out["lon"] = _latlon_offset(lat, lon, gs * dt * math.cos(rad), gs * dt * math.sin(rad))
    if dt > 0.0 and alt is not None and vr is not None:
        out["alt_m"] = alt + vr * dt
    return out


def assess_conflict(own, ac, params):
    """DroneOS onboard conflict geometry (AdsbConflict.cpp:45-93 with vertical gate on NAV_TRAFF_A_VER).

    own: {lat, lon, alt_m, vn, ve, vd}; ac: contract aircraft dict. Missing altitude is treated as co-altitude
    (never 0 m MSL); missing heading or speed falls back to conservative 1x horizontal/vertical proximity.
    Returns dict with range_m, rel_alt_m, crosstrack_m, ttc_s, conflict (bool) or None if coordinates are unusable.
    """
    lat, lon, alt = _f(own.get("lat")), _f(own.get("lon")), _f(own.get("alt_m"))
    alat, alon, aalt = _f(ac.get("lat")), _f(ac.get("lon")), _f(ac.get("alt_m"))
    if None in (lat, lon, alat, alon):
        return None
    a_hor = _f(params.get("NAV_TRAFF_A_HOR"), 500.0)
    a_ver = _f(params.get("NAV_TRAFF_A_VER"), 500.0)
    coll_t = _f(params.get("NAV_TRAFF_COLL_T"), 60.0)
    hdg = _f(ac.get("heading_deg"))
    gs_raw = _f(ac.get("ground_speed_mps"))
    gs = gs_raw if (gs_raw is not None and gs_raw >= 0.0) else None
    vr = _f(ac.get("vertical_rate_mps"), 0.0)

    # Drone position relative to the aircraft (aircraft at origin).
    dn, de = _ne_offset(alat, alon, lat, lon)
    d_hor = math.hypot(dn, de)
    # Unknown altitude fails closed: treat as co-altitude, never 0 m MSL.
    rel_alt = 0.0 if (aalt is None or alt is None) else (aalt - alt)
    d_xyz = math.hypot(d_hor, rel_alt)
    v_uav = math.sqrt(sum((_f(own.get(k), 0.0) or 0.0) ** 2 for k in ("vn", "ve", "vd")))

    if hdg is None or gs is None:
        crosstrack = abs(-dn * math.sin(math.radians(hdg)) + de * math.cos(math.radians(hdg))) if hdg is not None else None
        v_rel = (math.hypot(gs, vr) + v_uav) if gs is not None else 0.0
        ttc = d_xyz / v_rel if v_rel > 1e-6 else float("inf")
        conflict = d_hor <= a_hor and abs(rel_alt) <= a_ver
        return {
            "range_m": round(d_hor, 1),
            "rel_alt_m": round(rel_alt, 1),
            "crosstrack_m": round(crosstrack, 1) if crosstrack is not None else None,
            "ttc_s": round(ttc, 1) if math.isfinite(ttc) else None,
            "conflict": bool(conflict),
        }

    # Predicted straight track from the aircraft along its true course for d_hor + extension.
    length = d_hor + PREDICT_EXTENSION_M
    tn, te = math.cos(math.radians(hdg)), math.sin(math.radians(hdg))
    along = dn * tn + de * te
    crosstrack = abs(-dn * te + de * tn)
    past_end = along > length
    behind = along < 0.0  # aircraft moving away from us: no closing geometry (PX4 does not check this)

    v_ac = math.hypot(gs, vr)
    v_rel = v_ac + v_uav
    ttc = d_xyz / v_rel if v_rel > 1e-6 else float("inf")

    closing_conflict = (
        gs > 0.5 and (not past_end) and (not behind) and crosstrack < a_hor
        and abs(rel_alt) < a_ver
        and ttc < coll_t
    )
    hover_conflict = gs <= 0.5 and d_hor <= a_hor and abs(rel_alt) <= a_ver
    conflict = closing_conflict or hover_conflict
    return {
        "range_m": round(d_hor, 1),
        "rel_alt_m": round(rel_alt, 1),
        "crosstrack_m": round(crosstrack, 1),
        "ttc_s": round(ttc, 1) if math.isfinite(ttc) else None,
        "conflict": bool(conflict),
    }


def params_from_capabilities(caps, prev=None):
    out = dict(prev or DEFAULT_PARAMS)
    p = (caps or {}).get("px4_params") if isinstance(caps, dict) else None
    if isinstance(p, dict):
        for k in DEFAULT_PARAMS:
            if k in p and _f(p[k]) is not None:
                out[k] = p[k]
    return out


class TrafficBridge:
    """Transport-free core: holds feed/onboard tracks, own state, params; decides what to send and flag."""

    def __init__(self, _drone=None):
        self.lock = threading.RLock()
        # Per-source feeds (fleet_api "adsb.lol"/"readsb", test "inject"): one source's empty list never wipes another's.
        # Tracks are gated individually by age_s <= MAX_AGE_S and now - rx <= FEED_STALE_S rather than feed_ok so a
        # transient cloud poll failure never drops a still-fresh track already published to the drone.
        self.feeds = {}            # source -> {"t", "rx", "aircraft"}
        self.onboard = {}          # icao -> (rx_mono, aircraft)
        self.sent_icao = {}        # icao int -> last send mono (echo suppression)
        self.own = None
        self.params = dict(DEFAULT_PARAMS)
        self.active_conflicts = {}  # icao -> last assessment

    def on_feed(self, payload, now=None):
        now = time.monotonic() if now is None else now
        try:
            d = json.loads(payload) if isinstance(payload, str) else dict(payload)
        except (ValueError, TypeError):
            return False
        acs = d.get("aircraft")
        if not isinstance(acs, list):
            return False
        src = str(d.get("source") or "unknown")
        with self.lock:
            self.feeds[src] = {"t": _f(d.get("t"), 0.0), "rx": now, "aircraft": [a for a in acs if isinstance(a, dict)]}
        return True

    def on_onboard_adsb(self, m, now=None):
        now = time.monotonic() if now is None else now
        ac = adsb_msg_to_aircraft(m)
        if ac is None:
            return None
        with self.lock:
            if now - self.sent_icao.get(icao_to_int(ac["icao"]), -1e9) <= ECHO_WINDOW_S:
                return None        # our own injected/cloud traffic retranslated by PX4 (ADSB_VEHICLE.hpp:70-72)
            self.onboard[ac["icao"]] = (now, ac)
        return ac

    def on_own_state(self, own):
        with self.lock:
            self.own = dict(own)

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
                    is_inject = is_inject_src or ac.get("source") == "inject"
                    base_age = max(0.0, _f(ac.get("age_s"), 0.0) or 0.0)
                    total_age = base_age if is_inject else (base_age + elapsed)
                    if is_inject:
                        dr_dt = elapsed if ac.get("extrapolated") else 0.0
                    elif ac.get("extrapolated"):
                        dr_dt = elapsed
                    else:
                        dr_dt = total_age
                    cur = dead_reckon_aircraft(ac, dr_dt)
                    cur["age_s"] = round(total_age, 2)
                    if key not in best or cur["age_s"] < best[key]["age_s"]:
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

    def traffic_in_payload(self, wall=None, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            for k in [k for k, (rx, _) in self.onboard.items() if now - rx > ONBOARD_STALE_S]:
                del self.onboard[k]
            acs = []
            for rx, ac in self.onboard.values():
                a = dict(ac)
                a["age_s"] = round((a.get("age_s") or 0.0) + max(0.0, now - rx), 1)
                acs.append(a)
        return {"t": round(time.time() if wall is None else wall, 3), "source": "onboard", "feed_ok": True, "aircraft": acs}

    def evaluate(self, now=None):
        """Return list of NEW conflict events (icao entering conflict). Keeps state per icao."""
        now = time.monotonic() if now is None else now
        with self.lock:
            own = dict(self.own) if self.own else None
            params = dict(self.params)
            onboard = []
            for rx, ac in self.onboard.values():
                elapsed = max(0.0, now - rx)
                if elapsed <= ONBOARD_STALE_S:
                    total_age = max(0.0, _f(ac.get("age_s"), 0.0) or 0.0) + elapsed
                    cur = dead_reckon_aircraft(ac, total_age)
                    cur["age_s"] = round(total_age, 2)
                    onboard.append(cur)
        if own is None:
            return []
        tracks = {}
        for src, acs in (("feed", self.feed_aircraft(now)), ("onboard", onboard)):
            for ac in acs:
                if (_f(ac.get("age_s"), 0.0) or 0.0) > MAX_AGE_S:
                    continue
                key = icao_to_int(ac.get("icao"))
                if key is None:
                    continue
                tracks[key] = (src, ac)
        new_events, still = [], {}
        with self.lock:
            for key, (src, ac) in tracks.items():
                a = assess_conflict(own, ac, params)
                if not a or not a["conflict"]:
                    continue
                still[key] = a
                if key not in self.active_conflicts:
                    new_events.append({
                        "icao": f"{key:06x}", "callsign": ac.get("callsign"), "source": src,
                        "range_m": a["range_m"], "rel_alt_m": a["rel_alt_m"], "crosstrack_m": a["crosstrack_m"],
                        "ttc_s": a["ttc_s"], "nav_traff_avoid": params.get("NAV_TRAFF_AVOID"),
                    })
            self.active_conflicts = still
        return new_events


def drone_state_to_own(msg):
    return {"lat": float(msg.latitude), "lon": float(msg.longitude), "alt_m": float(msg.altitude),
            "valid": bool(msg.global_position_valid),
            "vn": float(msg.velocity_x), "ve": float(msg.velocity_y), "vd": float(msg.velocity_z)}


def run_ros_node(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from drone_interfaces.msg import DroneState
    from pymavlink import mavutil

    class TrafficBridgeNode(Node):
        def __init__(self, a):
            super().__init__(f"traffic_bridge_{a.drone}")
            self.a = a
            self.core = TrafficBridge(a.drone)
            self.mav = mavutil.mavlink_connection(a.mavlink, source_system=a.source_system,
                                                  source_component=mavutil.mavlink.MAV_COMP_ID_ADSB)
            self.mav_lock = threading.Lock()
            rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
            d = a.drone
            self.create_subscription(String, f"/{d}/traffic_feed", lambda m: self.core.on_feed(m.data), rel)
            self.create_subscription(DroneState, f"/{d}/drone_state", self._on_state, be)
            self.create_subscription(String, f"/{d}/capabilities", self._on_caps, latched)
            self.traffic_in_pub = self.create_publisher(String, f"/{d}/traffic_in", rel)
            self.conflict_pub = self.create_publisher(String, f"/{d}/traffic_conflict", rel)
            self.create_timer(SEND_PERIOD_S, self._tick_send)
            self.create_timer(TRAFFIC_IN_PERIOD_S, self._tick_in)
            self.create_timer(0.25, self._tick_eval)
            self._stop = threading.Event()
            self._rx = threading.Thread(target=self._rx_loop, daemon=True)
            self._rx.start()
            self.get_logger().info(f"{d}: traffic bridge on {a.mavlink} (PX4 sysid {a.sysid}); no HEARTBEAT")

        def _on_state(self, msg):
            own = drone_state_to_own(msg)
            if own["valid"]:
                self.core.on_own_state(own)

        def _on_caps(self, msg):
            try:
                self.core.on_capabilities(json.loads(msg.data))
            except ValueError:
                pass

        def _rx_loop(self):
            while not self._stop.is_set():
                try:
                    m = self.mav.recv_match(type=["ADSB_VEHICLE"], blocking=True, timeout=0.5)
                except Exception:
                    time.sleep(0.5)
                    continue
                if m is not None and m.get_srcSystem() == self.a.sysid:
                    self.core.on_onboard_adsb(m)

        def _tick_send(self):
            for kw in self.core.adsb_to_send():
                try:
                    with self.mav_lock:
                        self.mav.mav.adsb_vehicle_send(**kw)
                except Exception as exc:
                    self.get_logger().warning(f"ADSB_VEHICLE send failed: {type(exc).__name__}")

        def _tick_in(self):
            self.traffic_in_pub.publish(String(data=json.dumps(self.core.traffic_in_payload(), separators=(",", ":"))))

        def _tick_eval(self):
            for ev in self.core.evaluate():
                ev["t"] = round(time.time(), 3)
                self.get_logger().warning(
                    f"traffic conflict {ev['icao']} range={ev['range_m']}m rel_alt={ev['rel_alt_m']}m ttc={ev['ttc_s']}s")
                self.conflict_pub.publish(String(data=json.dumps(ev, separators=(",", ":"))))

    rclpy.init()
    node = TrafficBridgeNode(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node._stop.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def parse_args(argv=None):
    import sys
    p = argparse.ArgumentParser(description="DroneOS onboard ADS-B traffic bridge")
    p.add_argument("--drone", default=os.environ.get("DRONE_NAME", "drone1"))
    p.add_argument("--mavlink", default=os.environ.get("TRAFFIC_MAVLINK_URL", "udpin:127.0.0.1:14542"),
                   help="mavlink_hub peer endpoint (SITL 14602+i*10, prod 14542)")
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
