"""Live air traffic (ADS-B) for detect-and-avoid: ingest, merge, conflict geometry, SITL injector.

Sources, merged by ICAO address:
- a readsb-compatible feed (default https://api.adsb.lol v2 API, ODbL; or a local readsb/dump1090
  SDR box: FLEET_API_ADSB_URL=http://<box>:8080/data/aircraft.json; or "off"). Polled every POLL_S
  only while a drone is online with a valid GPS position, with 429 / Retry-After backoff.
- onboard receivers: /<drone>/traffic_in (drone side), preferred when fresher.
- injected tracks (POST /api/v1/traffic/inject): dead-reckoned from their start, for SITL drills.

Every track's position is dead-reckoned to "now" along its heading, ground speed and vertical rate,
while age_s keeps the true age of the underlying position report.

Conflict tiers per drone are DroneOS's own test using the drone's live PX4 params: closing along
the aircraft's heading line (within NAV_TRAFF_A_HOR horizontally for d_hor + 1000 m, within
NAV_TRAFF_A_VER vertically, and d_xyz / (|v_aircraft| + |v_drone|) under NAV_TRAFF_COLL_T), with
conservative proximity rules when heading, speed or altitude is missing:
  warning  = DroneOS's action test at 1x limits, missing-kinematics within 1x limits, OR px4_acts
  caution  = DroneOS's test or missing-kinematics proximity with limits doubled (pilot alert)
  advisory = any aircraft within RADIUS_NM
PX4 v1.15.4 may also act on its own via NAV_TRAFF_AVOID (AdsbConflict.cpp:45-93): it turns
ADSB_VEHICLE heading by 180 deg (mavlink_receiver.cpp:2512), uses NAV_TRAFF_A_HOR as the vertical
gate (:79-80), and rejects only positions past_end of the reciprocal track (geo.cpp:241-246), so it
can trigger on receding traffic as well. px4_acts reproduces that PX4 test per aircraft.
Never logs positions: only counts, ICAO, tiers.
"""

import json
import logging
import math
import os
import threading
import time
import urllib.error
import urllib.request

log = logging.getLogger("fleet_api.traffic")

POLL_S = 10.0                # while a drone is armed (adsb.lol anonymous quota: 500 requests / 24 h; or FLEET_API_ADSB_URL for a local readsb/dump1090 receiver, FLEET_API_ADSB_API_KEY, or off)
IDLE_POLL_S = None           # fleet on the ground: no periodic polling; the pre-flight check refreshes on demand
STALE_S = 15.0               # feed or aircraft position older than this = stale while flying
IDLE_STALE_S = 120.0         # ... feed staleness while every drone is on the ground
RADIUS_NM = 15.0
MAX_AGE_S = 30.0             # drop aircraft not seen for this long
INJECT_TTL_S = 900.0
MAX_BACKOFF_S = 86400.0      # cap any server-provided Retry-After / ratelimit reset wait at 24 h
EPOCH_MIN = 1e9              # header values above this are Unix epoch seconds
EARTH_R = 6371000.0          # PX4 CONSTANTS_RADIUS_OF_EARTH (src/lib/geo/geo.h:57)
EXTENSION_M = 1000.0         # PX4 TRAFFIC_TO_UAV_DISTANCE_EXTENSION (src/lib/adsb/AdsbConflict.h:63)
DEFAULT_LIMITS = {"NAV_TRAFF_A_HOR": 500.0, "NAV_TRAFF_A_VER": 500.0, "NAV_TRAFF_COLL_T": 60.0}
TIERS = ("none", "advisory", "caution", "warning")
FT, KT, FPM = 0.3048, 0.514444, 0.00508
M_PER_DEG = 111320.0
NM = 1852.0


def _num(v):
    if isinstance(v, bool):
        return None
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def _wrap_pi(rad):
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def server_backoff_s(code, headers, now, fails):
    """Compute retry wait (s) from HTTP error status and headers; epoch (>1e9) subtracts now, capped at 24 h."""
    exp_wait = min(300.0, 10.0 * 2 ** max(0, fails - 1))
    if code != 429 or not headers:
        return exp_wait
    ra = _num(headers.get("Retry-After"))
    reset = _num(headers.get("x-ratelimit-reset"))
    remaining = _num(headers.get("x-ratelimit-remaining"))
    raw = None
    if ra is not None:
        raw = ra
    elif reset is not None and (remaining is None or remaining <= 0):
        raw = reset
    if raw is None:
        return exp_wait
    wait = (raw - now) if raw > EPOCH_MIN else raw
    if wait <= 0.0:
        return exp_wait
    return min(MAX_BACKOFF_S, wait)


def parse_feed(data, source="adsb.lol"):
    """readsb / adsb.lol v2 JSON ({"ac": [...]} or {"aircraft": [...]}) -> contract aircraft dicts.
    Skips aircraft with no position or on the ground; missing altitude stays None (co-altitude)."""
    rows = (data or {}).get("ac")
    if rows is None:
        rows = (data or {}).get("aircraft") or []
    out = []
    for a in rows:
        icao = str(a.get("hex") or "").strip().lower()
        lat, lon = _num(a.get("lat")), _num(a.get("lon"))
        if not icao or lat is None or lon is None:
            continue
        if a.get("alt_baro") == "ground" or a.get("alt_geom") == "ground":
            continue
        geom, baro = _num(a.get("alt_geom")), _num(a.get("alt_baro"))
        if geom is not None:
            alt_m, alt_type = round(geom * FT, 1), "geometric"
        elif baro is not None:
            alt_m, alt_type = round(baro * FT, 1), "baro"
        else:
            alt_m, alt_type = None, None
        rate = _num(a.get("geom_rate"))
        if rate is None:
            rate = _num(a.get("baro_rate"))
        gs = _num(a.get("gs"))
        sq = a.get("squawk")
        seen = _num(a.get("seen_pos"))
        if seen is None:
            seen = _num(a.get("seen"))
        out.append({
            "icao": icao,
            "callsign": (str(a.get("flight") or "").strip() or None),
            "lat": lat, "lon": lon,
            "alt_m": alt_m, "alt_type": alt_type,
            "heading_deg": _num(a.get("track")) if _num(a.get("track")) is not None else _num(a.get("true_heading")),
            "ground_speed_mps": round(gs * KT, 2) if gs is not None else None,
            "vertical_rate_mps": round(rate * FPM, 2) if rate is not None else 0.0,
            "squawk": int(sq) if str(sq or "").isdigit() else None,
            "emitter_type": a.get("category"),
            "age_s": round(max(0.0, seen or 0.0), 1),
            "source": source,
        })
    return out


def _ne(lat0, lon0, lat, lon):
    """North/east metres of (lat, lon) from (lat0, lon0): flat earth, fine within ~30 nm."""
    return (lat - lat0) * M_PER_DEG, (lon - lon0) * M_PER_DEG * math.cos(math.radians(lat0))


def _offset(lat0, lon0, n, e):
    cos_lat = math.cos(math.radians(lat0))
    return lat0 + n / M_PER_DEG, lon0 + (e / (M_PER_DEG * cos_lat) if abs(cos_lat) > 1e-12 else 0.0)


def dead_reckon(ac, dt):
    """Extrapolate aircraft position forward by dt seconds along heading_deg, ground_speed_mps, vertical_rate_mps."""
    dt = max(0.0, _num(dt) or 0.0)
    lat, lon = _num(ac.get("lat")), _num(ac.get("lon"))
    alt = _num(ac.get("alt_m"))
    hdg = _num(ac.get("heading_deg"))
    gs = _num(ac.get("ground_speed_mps"))
    vr = _num(ac.get("vertical_rate_mps"))
    if dt > 0.0 and lat is not None and lon is not None and hdg is not None and gs is not None and gs >= 0.0:
        rad = math.radians(hdg)
        lat, lon = _offset(lat, lon, gs * dt * math.cos(rad), gs * dt * math.sin(rad))
    if dt > 0.0 and alt is not None and vr is not None:
        alt = round(alt + vr * dt, 1)
    elif alt is not None:
        alt = round(alt, 1)
    return {**ac, "lat": lat, "lon": lon, "alt_m": alt}


def px4_conflict(drone, ac, limits=None):
    """Exact reproduction of PX4 v1.15.4 AdsbConflict::detect_traffic_conflict after handle_message_adsb_vehicle.

    References (PX4-Autopilot tag v1.15.4):
    - mavlink_receiver.cpp:2512: t.heading = adsb.heading_rad - pi (reciprocal heading)
    - navigator_main.cpp:1262-1266: requires VALID_COORDS | VALID_HEADING | VALID_VELOCITY | VALID_ALTITUDE
    - AdsbConflict.cpp:45-93: prediction_distance = d_hor + 1000 m (:65), get_distance_to_line (:72-77;
      geo.cpp:218-260 rejects only past_end), |alt_now - tr.altitude| < crosstrack_separation (A_HOR, :79-80),
      and d_xyz / (xyz_traffic_speed + xyz_uav_speed) < NAV_TRAFF_COLL_T (:84-89).
    """
    uav_lat, uav_lon, uav_alt = _num(drone.get("lat")), _num(drone.get("lon")), _num(drone.get("alt_m"))
    ac_lat, ac_lon, ac_alt = _num(ac.get("lat")), _num(ac.get("lon")), _num(ac.get("alt_m"))
    hdg_deg, gs = _num(ac.get("heading_deg")), _num(ac.get("ground_speed_mps"))
    if None in (uav_lat, uav_lon, uav_alt, ac_lat, ac_lon, ac_alt, hdg_deg, gs) or gs < 0.0:
        return False
    lim = {**DEFAULT_LIMITS, **{k: v for k, v in (limits or {}).items() if _num(v) is not None}}
    a_hor = float(lim["NAV_TRAFF_A_HOR"])
    coll_t = float(lim["NAV_TRAFF_COLL_T"])

    # get_distance_to_point_global_wgs84 (geo.cpp:366-388)
    uav_lat_r, uav_lon_r = math.radians(uav_lat), math.radians(uav_lon)
    ac_lat_r, ac_lon_r = math.radians(ac_lat), math.radians(ac_lon)
    d_lat = uav_lat_r - ac_lat_r
    d_lon = uav_lon_r - ac_lon_r
    a = math.sin(d_lat / 2.0) ** 2 + math.sin(d_lon / 2.0) ** 2 * math.cos(ac_lat_r) * math.cos(uav_lat_r)
    d_hor = abs(EARTH_R * 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a))))
    d_vert = abs(uav_alt - ac_alt)

    vr = _num(ac.get("vertical_rate_mps")) or 0.0
    vn, ve, vd = _num(drone.get("vn")) or 0.0, _num(drone.get("ve")) or 0.0, _num(drone.get("vd")) or 0.0
    rel_speed = math.hypot(gs, vr) + math.sqrt(vn * vn + ve * ve + vd * vd)

    # waypoint_from_heading_and_distance (geo.cpp:141-158) with reciprocal heading (mavlink_receiver.cpp:2512)
    bearing = (math.radians(hdg_deg % 360.0) - math.pi) % (2.0 * math.pi)
    rr = (d_hor + EXTENSION_M) / EARTH_R
    sin_end_lat = math.sin(ac_lat_r) * math.cos(rr) + math.cos(ac_lat_r) * math.sin(rr) * math.cos(bearing)
    end_lat_r = math.asin(max(-1.0, min(1.0, sin_end_lat)))
    end_lon_r = ac_lon_r + math.atan2(
        math.sin(bearing) * math.sin(rr) * math.cos(ac_lat_r),
        math.cos(rr) - math.sin(ac_lat_r) * math.sin(end_lat_r),
    )

    # get_distance_to_line (geo.cpp:218-260)
    dl_end = end_lat_r - uav_lat_r
    do_end = end_lon_r - uav_lon_r
    a_end = math.sin(dl_end / 2.0) ** 2 + math.sin(do_end / 2.0) ** 2 * math.cos(uav_lat_r) * math.cos(end_lat_r)
    dist_to_end = EARTH_R * 2.0 * math.atan2(math.sqrt(a_end), math.sqrt(max(0.0, 1.0 - a_end)))
    if dist_to_end < 0.1:
        cs_ok = False
    else:
        b_end = _wrap_pi(math.atan2(
            math.sin(end_lon_r - uav_lon_r) * math.cos(end_lat_r),
            math.cos(uav_lat_r) * math.sin(end_lat_r) - math.sin(uav_lat_r) * math.cos(end_lat_r) * math.cos(end_lon_r - uav_lon_r),
        ))
        b_trk = _wrap_pi(math.atan2(
            math.sin(end_lon_r - ac_lon_r) * math.cos(end_lat_r),
            math.cos(ac_lat_r) * math.sin(end_lat_r) - math.sin(ac_lat_r) * math.cos(end_lat_r) * math.cos(end_lon_r - ac_lon_r),
        ))
        b_diff = _wrap_pi(b_trk - b_end)
        past_end = b_diff > (math.pi / 2.0) or b_diff < -(math.pi / 2.0)
        cs_ok = (not past_end) and (abs(dist_to_end * math.sin(b_diff)) < a_hor)

    vert_ok = d_vert < a_hor
    d_xyz = math.hypot(d_hor, d_vert)
    ttc_ok = rel_speed > 1.1920929e-7 and (d_xyz / rel_speed) < coll_t
    return bool(cs_ok and vert_ok and ttc_ok)


def geometry(drone, ac, limits=None):
    """Drone {lat, lon, alt_m, vn, ve, vd} vs aircraft -> range/CPA numbers, px4_acts, and conflict tier."""
    lim = {**DEFAULT_LIMITS, **{k: v for k, v in (limits or {}).items() if _num(v) is not None}}
    a_hor, a_ver, coll_t = float(lim["NAV_TRAFF_A_HOR"]), float(lim["NAV_TRAFF_A_VER"]), float(lim["NAV_TRAFF_COLL_T"])
    n, e = _ne(drone["lat"], drone["lon"], ac["lat"], ac["lon"])          # aircraft rel. to drone
    d_hor = math.hypot(n, e)
    ac_alt, dr_alt = _num(ac.get("alt_m")), _num(drone.get("alt_m"))
    # Unknown altitude fails closed: treat as co-altitude, never 0 m MSL.
    d_vert = 0.0 if (ac_alt is None or dr_alt is None) else (ac_alt - dr_alt)
    hdg_deg = _num(ac.get("heading_deg"))
    gs_raw = _num(ac.get("ground_speed_mps"))
    gs = gs_raw if (gs_raw is not None and gs_raw >= 0.0) else None
    tvu = _num(ac.get("vertical_rate_mps")) or 0.0
    vn, ve, vd = _num(drone.get("vn")) or 0.0, _num(drone.get("ve")) or 0.0, _num(drone.get("vd")) or 0.0
    uav_speed = math.sqrt(vn * vn + ve * ve + vd * vd)
    d_xyz = math.hypot(d_hor, d_vert)
    px4_acts = px4_conflict(drone, ac, lim)

    if hdg_deg is not None and gs is not None:
        hdg = math.radians(hdg_deg)
        tvn, tve = gs * math.cos(hdg), gs * math.sin(hdg)
        along = -n * math.cos(hdg) - e * math.sin(hdg)                  # drone ahead of the aircraft (m)
        cross = abs(-n * math.sin(hdg) + e * math.cos(hdg))
        length = d_hor + EXTENSION_M
        on_line = gs > 0.5 and 0.0 <= along <= length
        speed = math.hypot(gs, tvu) + uav_speed
        ttc = d_xyz / speed if speed > 1e-6 else None

        def hit(k):
            return on_line and cross < a_hor * k and abs(d_vert) < a_ver * k and ttc is not None and ttc < coll_t * k

        # classic closest approach (horizontal), for display
        rvn, rve = tvn - vn, tve - ve
        rv2 = rvn * rvn + rve * rve
        t_cpa = max(0.0, -(n * rvn + e * rve) / rv2) if rv2 > 1e-6 else 0.0
        cpa = math.hypot(n + rvn * t_cpa, e + rve * t_cpa)
        closing = -(n * rvn + e * rve) / d_hor if d_hor > 1e-6 else 0.0
        prox_warn = gs <= 0.5 and d_hor <= a_hor and abs(d_vert) <= a_ver
        prox_caut = gs <= 0.5 and d_hor <= 2.0 * a_hor and abs(d_vert) <= 2.0 * a_ver
        tier = (
            "warning" if (hit(1.0) or px4_acts or prox_warn)
            else "caution" if (hit(2.0) or prox_caut)
            else "advisory" if d_hor <= RADIUS_NM * NM
            else "none"
        )
        return {
            "icao": ac["icao"], "callsign": ac.get("callsign"), "tier": tier, "px4_acts": px4_acts,
            "stale": bool(ac.get("stale", False)),
            "range_m": round(d_hor, 1), "rel_alt_m": round(d_vert, 1), "crosstrack_m": round(cross, 1),
            "closing_mps": round(closing, 2), "ttc_s": round(ttc, 1) if ttc is not None else None,
            "t_cpa_s": round(t_cpa, 1), "cpa_m": round(cpa, 1),
        }

    # Unknown heading or speed fails closed via proximity rule (1x both -> warning; 2x both -> caution).
    cross = abs(-n * math.sin(math.radians(hdg_deg)) + e * math.cos(math.radians(hdg_deg))) if hdg_deg is not None else None
    speed = (math.hypot(gs, tvu) + uav_speed) if gs is not None else None
    ttc = (d_xyz / speed) if (speed is not None and speed > 1e-6) else None
    if d_hor <= a_hor and abs(d_vert) <= a_ver:
        tier = "warning"
    elif d_hor <= 2.0 * a_hor and abs(d_vert) <= 2.0 * a_ver:
        tier = "caution"
    elif d_hor <= RADIUS_NM * NM:
        tier = "advisory"
    else:
        tier = "none"
    return {
        "icao": ac["icao"], "callsign": ac.get("callsign"), "tier": tier, "px4_acts": False,
        "stale": bool(ac.get("stale", False)),
        "range_m": round(d_hor, 1), "rel_alt_m": round(d_vert, 1),
        "crosstrack_m": round(cross, 1) if cross is not None else None,
        "closing_mps": None, "ttc_s": round(ttc, 1) if ttc is not None else None,
        "t_cpa_s": None, "cpa_m": None,
    }


class TrafficService:
    """One per fleet API. drones_fn() -> {name: {lat, lon, alt_m, vn, ve, vd, limits}} (online drones
    with a valid position); publish_fn(name, msg) sends /<name>/traffic_feed; alert_fn(name, conflict)
    is told when a drone's conflict with an aircraft rises to caution or warning."""

    _advance = staticmethod(dead_reckon)

    def __init__(self, drones_fn, publish_fn=None, alert_fn=None, base_url=None, api_key=None,
                 fetch_fn=None, clock=time.time):
        url = base_url if base_url is not None else os.environ.get("FLEET_API_ADSB_URL", "https://api.adsb.lol")
        self.base_url = (url or "").rstrip("/")
        self.enabled = self.base_url.lower() not in ("", "off", "none")
        self.local = self.base_url.endswith(".json")     # e.g. http://<sdr-box>:8080/data/aircraft.json
        self.api_key = api_key if api_key is not None else os.environ.get("FLEET_API_ADSB_API_KEY")
        self.drones_fn, self.publish_fn, self.alert_fn = drones_fn, publish_fn, alert_fn
        self.fetch_fn = fetch_fn or self._http_fetch
        self.clock = clock
        self._lock = threading.RLock()
        self._tick_lock = threading.Lock()
        self._poll_lock = threading.Lock()
        self._feed = {}        # icao -> raw aircraft (from the feed), with "_t"
        self._onboard = {}     # (drone, icao) -> raw aircraft (from that drone), with "_t"
        self._inject = {}      # icao -> {"start": aircraft, "t0": t}
        self._tiers = {}       # (drone, icao) -> last tier
        self._conflicts = {}
        self.last_ok = None
        self.last_poll = None
        self.last_error = None
        self.backoff_until = 0.0
        self._fails = 0
        self.polls = 0
        self._stop = threading.Event()

    # -- feed ------------------------------------------------------------------
    def _http_fetch(self, lat, lon, radius_nm):
        if self.local:
            url = self.base_url                              # local readsb / dump1090 aircraft.json
        else:
            url = f"{self.base_url}/v2/point/{lat:.4f}/{lon:.4f}/{int(math.ceil(radius_nm))}"
        headers = {"User-Agent": "DroneOS-fleet-api (+https://droneos.dev)", "Accept": "application/json"}
        if self.api_key:
            headers["api-auth"] = self.api_key
        req = urllib.request.Request(url, headers=headers)
        with urllib.request.urlopen(req, timeout=5) as r:
            return json.loads(r.read())

    @staticmethod
    def _flying(drones):
        return any(d.get("armed", True) for d in (drones or {}).values())

    def should_poll(self, drones, now):
        with self._lock:
            every = POLL_S if self._flying(drones) else IDLE_POLL_S
            if every is None or not self.enabled or not drones or now < self.backoff_until:
                return False
            return self.last_poll is None or now - self.last_poll >= every

    def ensure_fresh(self, max_age=60.0, now=None):
        """Poll once now if the feed is older than max_age (the pre-flight check), quota/backoff permitting."""
        if not self.enabled:
            return False
        drones = self.drones_fn() or {}
        if not drones:
            return False
        with self._poll_lock:
            now_val = self.clock() if now is None else now
            with self._lock:
                if now_val < self.backoff_until:
                    return False
                if self.last_ok is not None and now_val - self.last_ok <= max_age:
                    return False
                if self.last_poll is not None and now_val - self.last_poll < 5.0:
                    return False
            return self._poll_locked(drones, now_val, force=True)

    def poll(self, drones, now, force=False):
        """One poll if due. Centre = mean of the active drones, radius covers them all + RADIUS_NM."""
        if not drones:
            return False
        with self._poll_lock:
            return self._poll_locked(drones, now, force=force)

    def _poll_locked(self, drones, now, force=False):
        with self._lock:
            if not drones or (not force and not self.should_poll(drones, now)):
                return False
            self.last_poll = now
        lat0 = sum(d["lat"] for d in drones.values()) / len(drones)
        lon0 = sum(d["lon"] for d in drones.values()) / len(drones)
        spread = max(math.hypot(*_ne(lat0, lon0, d["lat"], d["lon"])) for d in drones.values()) / NM
        try:
            data = self.fetch_fn(lat0, lon0, min(250.0, RADIUS_NM + spread))
        except urllib.error.HTTPError as e:
            with self._lock:
                self._fails += 1
                wait = server_backoff_s(e.code, e.headers, now, self._fails)
                self.backoff_until = now + wait
                self.last_error = f"HTTP {e.code}; retry in {wait:.0f} s"
                err = self.last_error
            log.warning("ADS-B feed: %s", err)
            return False
        except Exception as e:  # network, JSON
            with self._lock:
                self._fails += 1
                wait = min(300.0, 10.0 * 2 ** (self._fails - 1))
                self.backoff_until = now + wait
                self.last_error = f"{type(e).__name__}; retry in {wait:.0f} s"
                err = self.last_error
            log.warning("ADS-B feed: %s", err)
            return False
        acs = parse_feed(data, self._source())
        with self._lock:
            self._feed = {a["icao"]: {**a, "_t": now - (a.get("age_s") or 0.0)} for a in acs}
            self._fails, self.last_error, self.last_ok = 0, None, now
            self.polls += 1
        log.info("ADS-B feed: %d aircraft", len(acs))
        return True

    def _feed_ok_locked(self, now, drones):
        limit = STALE_S if self._flying(drones) else IDLE_STALE_S
        return self.last_ok is not None and now - self.last_ok <= limit

    def feed_ok(self, now=None, drones=None):
        if drones is None:
            drones = self.drones_fn() or {}
        with self._lock:
            now = self.clock() if now is None else now
            return self._feed_ok_locked(now, drones)

    # -- other sources -----------------------------------------------------------
    def on_traffic_in(self, drone, msg, now=None):
        with self._lock:
            now = self.clock() if now is None else now
            for a in (msg or {}).get("aircraft") or []:
                icao = str(a.get("icao") or "").strip().lower()
                if icao and _num(a.get("lat")) is not None and _num(a.get("lon")) is not None:
                    age = max(0.0, _num(a.get("age_s")) or 0.0)
                    self._onboard[(drone, icao)] = {
                        **a, "icao": icao, "source": "onboard", "via": drone, "_t": now - age,
                    }

    def inject(self, spec, drones, now=None):
        """spec: {drone, north_m, east_m, rel_alt_m} (relative to a drone) or {lat, lon, alt_m};
        heading_deg, speed_mps, vertical_rate_mps, callsign, icao optional."""
        def _req_num(val, name):
            f = _num(val)
            if f is None:
                raise ValueError(f"invalid numeric {name}: {val!r}")
            return f

        with self._lock:
            now = self.clock() if now is None else now
            if spec.get("lat") is not None and spec.get("lon") is not None:
                lat, lon = _req_num(spec["lat"], "lat"), _req_num(spec["lon"], "lon")
                if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
                    raise ValueError("lat/lon out of range")
                alt = _req_num(spec["alt_m"], "alt_m") if spec.get("alt_m") is not None else 0.0
            else:
                d = (drones or {}).get(spec.get("drone") or "")
                if not d:
                    raise ValueError(f"drone {spec.get('drone')!r} has no live position; give lat/lon or an online drone")
                n_m = _req_num(spec["north_m"], "north_m") if spec.get("north_m") is not None else 0.0
                e_m = _req_num(spec["east_m"], "east_m") if spec.get("east_m") is not None else 0.0
                rel_alt = _req_num(spec["rel_alt_m"], "rel_alt_m") if spec.get("rel_alt_m") is not None else 0.0
                lat, lon = _offset(d["lat"], d["lon"], n_m, e_m)
                alt = (d.get("alt_m") or 0.0) + rel_alt
            hdg = (_req_num(spec["heading_deg"], "heading_deg") % 360.0) if spec.get("heading_deg") is not None else 0.0
            spd = _req_num(spec["speed_mps"], "speed_mps") if spec.get("speed_mps") is not None else 0.0
            vrate = _req_num(spec["vertical_rate_mps"], "vertical_rate_mps") if spec.get("vertical_rate_mps") is not None else 0.0
            icao = str(spec.get("icao") or f"~f0{len(self._inject) + 1:04x}").lower()
            ac = {"icao": icao, "callsign": spec.get("callsign") or "DRILL", "lat": lat, "lon": lon,
                  "alt_m": round(alt, 1), "alt_type": "geometric",
                  "heading_deg": hdg,
                  "ground_speed_mps": spd,
                  "vertical_rate_mps": vrate,
                  "squawk": spec.get("squawk"), "emitter_type": spec.get("emitter_type") or "A1",
                  "age_s": 0.0, "source": "inject"}
            self._inject[icao] = {"start": ac, "t0": now}
            log.info("traffic inject %s", icao)
            return dead_reckon(ac, 0.0)

    def clear_inject(self, icao=None):
        with self._lock:
            if icao:
                target = str(icao).lower()
                removed = 1 if self._inject.pop(target, None) else 0
                if removed and target not in self._feed and not any(k[1] == target for k in self._onboard):
                    for key in [k for k in self._tiers if k[1] == target]:
                        del self._tiers[key]
                return removed
            cleared = set(self._inject)
            n = len(cleared)
            self._inject.clear()
            for key in [k for k in self._tiers if k[1] in cleared and k[1] not in self._feed
                        and not any(ok[1] == k[1] for ok in self._onboard)]:
                del self._tiers[key]
            return n

    def _merged_tracks(self, now, drones):
        flying = self._flying(drones)
        self._inject = {k: v for k, v in self._inject.items() if now - v["t0"] <= INJECT_TTL_S}
        self._feed = {k: v for k, v in self._feed.items() if now - v["_t"] <= MAX_AGE_S}
        self._onboard = {k: v for k, v in self._onboard.items() if now - v["_t"] <= MAX_AGE_S}
        best = {}
        non_onboard = {}
        seen_onboard = {}
        for icao, a in self._feed.items():
            age = max(0.0, now - a["_t"])
            dr = dead_reckon({k: v for k, v in a.items() if k != "_t"}, age)
            entry = {**dr, "age_s": round(age, 1), "stale": bool(flying and age > STALE_S), "extrapolated": True}
            best[icao] = entry
            non_onboard[icao] = entry
        for (via_drone, icao), a in self._onboard.items():
            age = max(0.0, now - a["_t"])
            seen_onboard.setdefault(via_drone, set()).add(icao)
            dr = dead_reckon({k: v for k, v in a.items() if k != "_t"}, age)
            entry = {**dr, "age_s": round(age, 1), "stale": bool(flying and age > STALE_S), "extrapolated": True}
            cur = best.get(icao)
            slack = 0.5 if (cur is not None and cur.get("source") != "onboard") else 0.0
            if cur is None or age <= cur["age_s"] + slack:
                best[icao] = entry
        for icao, v in self._inject.items():
            dr = dead_reckon(v["start"], max(0.0, now - v["t0"]))
            entry = {**dr, "age_s": 0.0, "stale": False, "extrapolated": True}
            best[icao] = entry
            non_onboard[icao] = entry
        return list(best.values()), non_onboard, seen_onboard

    def aircraft(self, now=None, drones=None):
        """Merged picture: one entry per ICAO, dead-reckoned to now; freshest source wins (onboard RF on a tie)."""
        if drones is None:
            drones = self.drones_fn() or {}
        with self._lock:
            now = self.clock() if now is None else now
            acs, _, _ = self._merged_tracks(now, drones)
            return [{k: v for k, v in a.items() if k != "extrapolated"} for a in acs]

    # -- per tick ------------------------------------------------------------------
    def tick(self, now=None):
        """Poll if due, compute every drone's conflicts, publish traffic_feed, raise alerts."""
        with self._tick_lock:
            now = self.clock() if now is None else now
            drones = self.drones_fn() or {}
            self.poll(drones, now)
            with self._lock:
                acs_raw, non_onboard, seen_onboard = self._merged_tracks(now, drones)
                by_icao = {a["icao"]: a for a in acs_raw}
                conflicts = {}
                pending_publishes = []
                pending_alerts = []
                f_ok = self._feed_ok_locked(now, drones)
                src_name = self._source()
                for name, d in drones.items():
                    rows = [geometry(d, a, d.get("limits")) for a in acs_raw]
                    rows = [r for r in rows if r["tier"] != "none"]
                    rows.sort(key=lambda r: (-TIERS.index(r["tier"]), r["range_m"]))
                    conflicts[name] = rows
                    tiers = {r["icao"]: r["tier"] for r in rows}
                    for r in rows:
                        prev = self._tiers.get((name, r["icao"]), "none")
                        if TIERS.index(r["tier"]) > TIERS.index(prev) and r["tier"] in ("caution", "warning"):
                            pending_alerts.append((name, r))
                    for key in [k for k in self._tiers if k[0] == name and k[1] not in tiers]:
                        del self._tiers[key]
                    for i, t in tiers.items():
                        self._tiers[(name, i)] = t
                    if self.publish_fn:
                        own_onb = seen_onboard.get(name, ())
                        feed_acs = []
                        for r in rows:
                            icao = r["icao"]
                            if icao in own_onb:
                                continue
                            base_ac = non_onboard.get(icao) or by_icao[icao]
                            if base_ac.get("source") == "onboard" and base_ac.get("via") == name:
                                continue
                            feed_acs.append({
                                **{k: v for k, v in base_ac.items() if k != "via"},
                                "tier": r["tier"],
                                "px4_acts": r["px4_acts"],
                            })
                        msg = {"t": round(now, 2), "source": src_name, "feed_ok": f_ok, "aircraft": feed_acs}
                        pending_publishes.append((name, msg))
                for key in [k for k in self._tiers if k[1] not in by_icao]:
                    del self._tiers[key]
                self._conflicts = conflicts
            if self.publish_fn:
                for name, msg in pending_publishes:
                    try:
                        self.publish_fn(name, msg)
                    except Exception:
                        log.exception("traffic_feed publish failed for %s", name)
            if self.alert_fn:
                for name, r in pending_alerts:
                    try:
                        self.alert_fn(name, r)
                    except Exception:
                        log.exception("traffic alert handler failed")
            return conflicts

    def _source(self):
        if not self.enabled:
            return "inject"
        return "readsb" if self.local else "adsb.lol"

    def snapshot(self, now=None):
        drones = self.drones_fn() or {}
        with self._lock:
            now = self.clock() if now is None else now
            conflicts = {k: list(v) for k, v in self._conflicts.items()}
            acs, _, _ = self._merged_tracks(now, drones)
            aircraft = [{k: v for k, v in a.items() if k != "extrapolated"} for a in acs]
            ok = self._feed_ok_locked(now, drones)
            age_s = round(now - self.last_ok, 1) if self.last_ok is not None else None
            polls = self.polls
            error = self.last_error
            backoff_s = round(max(0.0, self.backoff_until - now), 1)
        return {"feed": {"source": self._source(), "enabled": self.enabled, "ok": ok,
                         "age_s": age_s,
                         "polling": bool(drones) and self.enabled,
                         "polls": polls, "error": error,
                         "backoff_s": backoff_s},
                "aircraft": aircraft, "conflicts": conflicts}

    def run(self, every=1.0):
        while not self._stop.wait(every):
            try:
                self.tick()
            except Exception:
                log.exception("traffic tick failed")

    def stop(self):
        self._stop.set()
