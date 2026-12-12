"""Live air traffic (ADS-B) for detect-and-avoid: ingest, merge, datum-preserving feed, SITL injector.

Sources, merged by ICAO address:
- a readsb-compatible feed (default https://api.adsb.lol v2 API, ODbL; or a local readsb/dump1090
  SDR box: FLEET_API_ADSB_URL=http://<box>:8080/data/aircraft.json; or "off"). Polled every POLL_S
  only while a drone is online with a valid GPS position, with 429 / Retry-After backoff.
- onboard receivers: /<drone>/traffic/onboard (typed drone_interfaces/TrafficFeed), preferred when fresher.
- injected tracks (POST /api/v1/traffic/inject): dead-reckoned from their start, for SITL drills.

Altitude datums are never mixed and AMSL is never used:
- alt_pressure_m (ADS-B alt_baro, standard 1013.25 hPa) vs own standard pressure altitude
- alt_hae_m (ADS-B alt_geom, WGS84 ellipsoid) vs own vehicle_global_position.alt_ellipsoid

The onboard traffic_bridge + drone_core stack is the single traffic-avoidance authority. This service
ingests/merges tracks, publishes typed /<drone>/traffic/feed, displays conflicts (using the drone's
fresh onboard TrafficStatus for warning tier when available, and shared daa_geometry for advisory/caution
and fallback), and emits pilot alerts without commanding any manoeuvre.
Never logs positions: only counts, ICAO, tiers.
"""

import json
import logging
import math
import os
import re
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

_TB_DIR = str(Path(__file__).resolve().parent.parent / "src" / "traffic_bridge")
if _TB_DIR not in sys.path and Path(_TB_DIR).is_dir():
    sys.path.insert(0, _TB_DIR)

import daa_geometry as dg  # noqa: E402

log = logging.getLogger("fleet_api.traffic")

# One failed or timed-out fetch must never make the feed stale, two in a row always must:
# POLL_S + FETCH_TIMEOUT_S + FETCH_TIMEOUT_S < STALE_S < 3 * POLL_S. A fetch starts every POLL_S on its own thread
# (not on the 1 Hz tick), the first failure adds no backoff, and FETCH_TIMEOUT_S is a hard deadline for the whole
# request (DNS, TLS, read), so the retry after a failure always ends before STALE_S.
POLL_S = 5.0                 # while a drone is armed. adsb.lol publishes daily quotas, no per-request rate (keyless
                             # 500 requests / 24 h = 41 min of flight at this cadence; feeder key 7,200 = 10 h). Use
                             # FLEET_API_ADSB_URL for a local readsb/dump1090 receiver, FLEET_API_ADSB_API_KEY, or off.
FETCH_TIMEOUT_S = 4.0        # whole-request deadline for one fetch
IDLE_POLL_S = None           # fleet on the ground: no periodic polling; the pre-flight check refreshes on demand
STALE_S = 15.0               # feed or aircraft position older than this = stale while flying (safety threshold)
IDLE_STALE_S = 120.0         # ... feed staleness while every drone is on the ground
STATUS_STALE_S = 3.0         # onboard /<drone>/traffic/status freshness window over rosbridge
RADIUS_NM = dg.RADIUS_NM
MAX_AGE_S = 30.0             # drop aircraft not seen for this long in ground display
INJECT_TTL_S = 900.0
MAX_BACKOFF_S = 86400.0      # cap any server-provided Retry-After / ratelimit reset wait at 24 h
EPOCH_MIN = 1e9              # header values above this are Unix epoch seconds
EARTH_R = dg.EARTH_R
DEFAULT_LIMITS = {
    "NAV_TRAFF_A_HOR": dg.DEFAULT_H_WC_M,
    "NAV_TRAFF_A_VER": dg.DEFAULT_V_WC_M,
    "NAV_TRAFF_COLL_T": dg.DEFAULT_LOOKAHEAD_S,
}
TIERS = dg.TIER_NAMES
FT, KT, FPM = 0.3048, 0.514444, 0.00508
M_PER_DEG = 111320.0
NM = dg.NM

SOURCE_UNKNOWN = 0
SOURCE_NETWORK_FEED = 1
SOURCE_ONBOARD_RECEIVER = 2
SOURCE_INJECTED = 3

_ADSB_CATEGORY_TO_EMITTER = {
    "A0": 0, "A1": 1, "A2": 2, "A3": 3, "A4": 4, "A5": 5, "A6": 6, "A7": 7,
    "B0": 0, "B1": 9, "B2": 10, "B3": 11, "B4": 12, "B6": 14, "B7": 15,
    "C0": 0, "C1": 17, "C2": 18, "C3": 19,
}


def _num(v):
    return dg.clean_float(v)


# Optional TrafficReport values and their validity flags (drone_interfaces/msg/TrafficReport). Unknown is sent as 0
# with the flag false, never NaN: rosbridge's JSON parser rejects NaN and then drops everything else on the connection.
REPORT_FLAGGED_FIELDS = (
    ("alt_pressure_m", "alt_pressure_valid"),
    ("alt_hae_m", "alt_hae_valid"),
    ("course_deg", "course_valid"),
    ("ground_speed_mps", "ground_speed_valid"),
    ("vertical_rate_mps", "vertical_rate_valid"),
    ("baro_rate_mps", "baro_rate_valid"),
    ("geom_rate_mps", "geom_rate_valid"),
)


def _value_and_flag(v):
    f = _num(v)
    return (0.0, False) if f is None else (float(f), True)


def _flagged(msg, key, flag):
    """None when the *_valid flag is false (unknown, never 0); without the flag, NaN/null is unknown."""
    if msg.get(flag) is False:
        return None
    return _num(msg.get(key))


def _icao_int(icao):
    if isinstance(icao, bool) or icao is None:
        return None
    if isinstance(icao, int):
        return icao & 0xFFFFFF
    hexs = re.sub(r"[^0-9a-fA-F]", "", str(icao or ""))
    if not hexs:
        return None
    return int(hexs, 16) & 0xFFFFFF


def _emitter_uint8(val):
    if isinstance(val, int) and not isinstance(val, bool):
        return val & 0xFF
    if isinstance(val, str):
        s = val.strip().upper()
        if s in _ADSB_CATEGORY_TO_EMITTER:
            return _ADSB_CATEGORY_TO_EMITTER[s]
        if s.isdigit():
            return int(s) & 0xFF
    return 0


def _source_uint8(src):
    if isinstance(src, int) and src in (SOURCE_NETWORK_FEED, SOURCE_ONBOARD_RECEIVER, SOURCE_INJECTED):
        return src
    s = str(src or "").strip().lower()
    if s == "inject":
        return SOURCE_INJECTED
    if s == "onboard":
        return SOURCE_ONBOARD_RECEIVER
    if s:
        return SOURCE_NETWORK_FEED
    return SOURCE_UNKNOWN


def _ros_header(now):
    sec = int(max(0.0, now))
    nanosec = int(round((max(0.0, now) - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return {"stamp": {"sec": sec, "nanosec": nanosec}, "frame_id": ""}


def _aircraft_to_ros_report(ac, now):
    """Build a dict matching drone_interfaces/msg/TrafficReport for /<drone>/traffic/feed."""
    icao_int = _icao_int(ac.get("icao_address") if ac.get("icao_address") is not None else ac.get("icao")) or 0
    src_str = str(ac.get("source") or "")
    course = _num(ac.get("course_deg"))
    if course is None:
        course = _num(ac.get("heading_deg"))
    sq = ac.get("squawk")
    sq_valid = sq is not None and not isinstance(sq, bool) and str(sq).strip().isdigit()
    pos_age = _num(ac.get("position_age_s"))
    if pos_age is None:
        pos_age = _num(ac.get("age_s"))
    out = {
        "header": _ros_header(now),
        "icao_address": int(icao_int),
        "callsign": str(ac.get("callsign") or ""),
        "source": int(_source_uint8(src_str)),
        "feed_name": str(ac.get("feed_name") or src_str),
        "lat": float(_num(ac.get("lat")) or 0.0),
        "lon": float(_num(ac.get("lon")) or 0.0),
    }
    values = {k: ac.get(k) for k, _ in REPORT_FLAGGED_FIELDS}
    values["course_deg"] = course
    for key, flag in REPORT_FLAGGED_FIELDS:
        out[key], out[flag] = _value_and_flag(values[key])
    out.update({
        "position_age_s": float(max(0.0, pos_age or 0.0)),
        "extrapolated": bool(ac.get("extrapolated", False)),
        "emitter_type": int(_emitter_uint8(ac.get("emitter_type"))),
        "squawk": (int(sq) & 0xFFFF) if sq_valid else 0,
        "squawk_valid": bool(sq_valid),
    })
    return out


def server_backoff_s(code, headers, now, fails):
    """Compute retry wait (s) from HTTP error status and headers; epoch (>1e9) subtracts now, capped at 24 h.
    Without a server-given wait, the first failure retries at the normal cadence (no extra wait: one failed fetch
    must not make the feed stale), then 10, 20, 40 ... s up to 300 s."""
    exp_wait = 0.0 if fails <= 1 else min(300.0, 10.0 * 2 ** (fails - 2))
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
    """readsb / adsb.lol v2 JSON ({"ac": [...]} or {"aircraft": [...]}) -> datum-preserving aircraft dicts.
    Skips aircraft with no position or on the ground; keeps alt_pressure_m and alt_hae_m separately."""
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
        baro = _num(a.get("alt_baro"))
        geom = _num(a.get("alt_geom"))
        alt_pressure_m = round(baro * FT, 1) if baro is not None else None
        alt_hae_m = round(geom * FT, 1) if geom is not None else None
        baro_rate = _num(a.get("baro_rate"))
        geom_rate = _num(a.get("geom_rate"))
        baro_rate_mps = round(baro_rate * FPM, 2) if baro_rate is not None else None
        geom_rate_mps = round(geom_rate * FPM, 2) if geom_rate is not None else None
        vrate_mps = (
            baro_rate_mps
            if baro_rate_mps is not None
            else (geom_rate_mps if geom_rate_mps is not None else 0.0)
        )
        course = _num(a.get("track")) if _num(a.get("track")) is not None else _num(a.get("true_heading"))
        gs = _num(a.get("gs"))
        sq = a.get("squawk")
        seen = _num(a.get("seen_pos"))
        if seen is None:
            seen = _num(a.get("seen"))
        age = round(max(0.0, seen or 0.0), 1)
        out.append({
            "icao": icao,
            "callsign": (str(a.get("flight") or "").strip() or None),
            "lat": lat,
            "lon": lon,
            "alt_pressure_m": alt_pressure_m,
            "alt_hae_m": alt_hae_m,
            "course_deg": course,
            "heading_deg": course,
            "ground_speed_mps": round(gs * KT, 2) if gs is not None else None,
            "vertical_rate_mps": vrate_mps,
            "baro_rate_mps": baro_rate_mps,
            "geom_rate_mps": geom_rate_mps,
            "squawk": int(sq) if str(sq or "").isdigit() else None,
            "emitter_type": a.get("category"),
            "age_s": age,
            "position_age_s": age,
            "source": source,
        })
    return out


def _ne(lat0, lon0, lat, lon):
    """North/east metres of (lat, lon) from (lat0, lon0): flat earth, fine within ~30 nm."""
    return dg.ne_offset_m(lat0, lon0, lat, lon)


def _offset(lat0, lon0, n, e):
    return dg.latlon_offset(lat0, lon0, n, e)


def dead_reckon(ac, dt):
    """Extrapolate aircraft position and datum altitudes forward by dt seconds."""
    out = dg.dead_reckon_track(ac, dt)
    out.pop("alt_m", None)
    out.pop("alt_type", None)
    if out.get("course_deg") is not None or "heading_deg" in ac:
        out["heading_deg"] = out.get("course_deg")
    return out


def _own_from_drone(drone):
    """Build ownship state for daa_geometry using pressure and HAE datums only (never AMSL)."""
    own_p = _num(drone.get("own_alt_pressure_m"))
    own_p_ok = drone.get("own_pressure_valid", own_p is not None) is not False and own_p is not None
    own_h = _num(drone.get("own_alt_hae_m"))
    if own_h is None:
        own_h = _num(drone.get("alt_hae_m"))
    own_h_ok = drone.get("own_hae_valid", own_h is not None) is not False and own_h is not None
    return {
        "lat": _num(drone.get("lat")),
        "lon": _num(drone.get("lon")),
        "own_pressure_valid": own_p_ok,
        "own_alt_pressure_m": own_p if own_p_ok else None,
        "own_hae_valid": own_h_ok,
        "own_alt_hae_m": own_h if own_h_ok else None,
        "vn": _num(drone.get("vn")) or 0.0,
        "ve": _num(drone.get("ve")) or 0.0,
        "vd": _num(drone.get("vd")) or 0.0,
    }


def geometry(drone, ac, limits=None):
    """Evaluate conflict geometry in a common altitude datum (pressure first, then HAE, else co-altitude)."""
    lim = {
        **DEFAULT_LIMITS,
        **{k: v for k, v in (drone.get("limits") or {}).items() if _num(v) is not None},
        **{k: v for k, v in (limits or {}).items() if _num(v) is not None},
    }
    ev = dg.evaluate_aircraft(_own_from_drone(drone), ac, lim)
    if ev is None:
        return None
    rr = ev["range_rate_mps"]
    closing = round(-rr, 2) if rr is not None else None
    t_lowc = ev["time_to_loss_of_wc_s"]
    return {
        "icao": ac["icao"],
        "callsign": ac.get("callsign"),
        "tier": ev["tier"],
        "alt_datum": ev["alt_datum"],
        "stale": bool(ac.get("stale", False)),
        "kinematics_assumed": bool(ev["kinematics_assumed"]),
        "range_m": ev["range_m"],
        "bearing_deg": ev["bearing_deg"],
        "rel_alt_m": ev["rel_alt_m"],
        "vertical_rate_mps": ev["vertical_rate_mps"],
        "range_rate_mps": rr,
        "closing_mps": closing,
        "time_to_loss_of_wc_s": t_lowc,
        "ttc_s": t_lowc,
        "t_cpa_s": ev["t_cpa_s"],
        "hmd_m": ev["hmd_m"],
        "cpa_m": ev["hmd_m"],
        "vmd_m": ev["vmd_m"],
    }


class TrafficService:
    """One per fleet API. drones_fn() -> {name: {lat, lon, own_alt_pressure_m, own_alt_hae_m, vn, ve, vd, limits}};
    publish_fn(name, msg) sends typed /<name>/traffic/feed; alert_fn(name, conflict) is told when a drone's
    conflict with an aircraft rises to caution or warning."""

    _advance = staticmethod(dead_reckon)

    def __init__(self, drones_fn, publish_fn=None, alert_fn=None, base_url=None, api_key=None,
                 fetch_fn=None, clock=time.time, bvlos_fn=None):
        url = base_url if base_url is not None else os.environ.get("FLEET_API_ADSB_URL", "https://api.adsb.lol")
        self.base_url = (url or "").rstrip("/")
        self.enabled = self.base_url.lower() not in ("", "off", "none")
        self.local = self.base_url.endswith(".json")     # e.g. http://<sdr-box>:8080/data/aircraft.json
        self.api_key = api_key if api_key is not None else os.environ.get("FLEET_API_ADSB_API_KEY")
        self.drones_fn, self.publish_fn, self.alert_fn = drones_fn, publish_fn, alert_fn
        self.bvlos_fn = bvlos_fn
        self.fetch_fn = fetch_fn or self._http_fetch
        self.clock = clock
        self._lock = threading.RLock()
        self._tick_lock = threading.Lock()
        self._poll_lock = threading.Lock()
        self._refreshing = False   # refresh_async: one background refresh at a time
        self._feed = {}        # icao -> raw aircraft (from the feed), with "_t"
        self._onboard = {}     # (drone, icao) -> raw aircraft (from that drone), with "_t"
        self._status = {}      # drone -> (rx_time, parsed TrafficStatus dict)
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
            headers["x-api-key"] = self.api_key       # adsb.lol's documented key header (raises the daily quota)
            headers["api-auth"] = self.api_key        # the older name, kept for readsb-style re-APIs that use it
        req = urllib.request.Request(url, headers=headers)
        with urllib.request.urlopen(req, timeout=FETCH_TIMEOUT_S) as r:
            return json.loads(r.read())

    def _fetch_with_deadline(self, *args):
        """fetch_fn with a hard FETCH_TIMEOUT_S deadline: urllib's timeout is per socket operation and DNS has none,
        so a slow handshake could otherwise run into the next poll. A late answer is dropped."""
        box = {}

        def call():
            try:
                box["data"] = self.fetch_fn(*args)
            except BaseException as e:  # handed to the poller below
                box["error"] = e

        t = threading.Thread(target=call, name="adsb-fetch", daemon=True)
        t.start()
        t.join(FETCH_TIMEOUT_S)
        if t.is_alive():
            raise TimeoutError(f"no answer in {FETCH_TIMEOUT_S:.0f} s")
        if "error" in box:
            raise box["error"]
        return box["data"]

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

    def refresh_async(self, max_age=60.0):
        """ensure_fresh on a background thread. GET /preflight reads the cached feed (its age is in the check detail)
        and never waits for the network: one adsb.lol fetch can take the whole FETCH_TIMEOUT_S."""
        if not self.enabled:
            return False
        with self._lock:
            if self._refreshing:
                return False
            self._refreshing = True

        def run():
            try:
                self.ensure_fresh(max_age)
            except Exception:
                log.exception("background ADS-B refresh failed")
            finally:
                with self._lock:
                    self._refreshing = False

        threading.Thread(target=run, name="adsb-refresh", daemon=True).start()
        return True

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
            data = self._fetch_with_deadline(lat0, lon0, min(250.0, RADIUS_NM + spread))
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
                wait = server_backoff_s(None, None, now, self._fails)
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

    # -- onboard topics & injector --------------------------------------------
    def on_traffic_onboard(self, drone, msg, now=None):
        """Ingest typed /<drone>/traffic/onboard (drone_interfaces/TrafficFeed) from rosbridge."""
        if not isinstance(msg, dict):
            return
        with self._lock:
            now = self.clock() if now is None else now
            for a in msg.get("aircraft") or []:
                if not isinstance(a, dict):
                    continue
                raw_icao = a.get("icao")
                if raw_icao:
                    icao = str(raw_icao).strip().lower()
                else:
                    icao_int = _icao_int(a.get("icao_address"))
                    icao = f"{icao_int:06x}" if icao_int is not None else ""
                lat, lon = _num(a.get("lat")), _num(a.get("lon"))
                if not icao or lat is None or lon is None:
                    continue
                age = max(0.0, _num(a.get("position_age_s")) if _num(a.get("position_age_s")) is not None else (_num(a.get("age_s")) or 0.0))
                course = _flagged(a, "course_deg", "course_valid")
                if course is None:
                    course = _num(a.get("heading_deg"))
                sq_valid = a.get("squawk_valid")
                sq_raw = a.get("squawk")
                if sq_valid is False:
                    squawk = None
                elif sq_raw is not None and not isinstance(sq_raw, bool) and str(sq_raw).strip().isdigit():
                    squawk = int(sq_raw) & 0xFFFF
                else:
                    squawk = None
                self._onboard[(drone, icao)] = {
                    "icao": icao,
                    "callsign": (str(a.get("callsign") or "").strip() or None),
                    "lat": lat,
                    "lon": lon,
                    "alt_pressure_m": _flagged(a, "alt_pressure_m", "alt_pressure_valid"),
                    "alt_hae_m": _flagged(a, "alt_hae_m", "alt_hae_valid"),
                    "course_deg": course,
                    "heading_deg": course,
                    "ground_speed_mps": _flagged(a, "ground_speed_mps", "ground_speed_valid"),
                    "vertical_rate_mps": _flagged(a, "vertical_rate_mps", "vertical_rate_valid") or 0.0,
                    "baro_rate_mps": _flagged(a, "baro_rate_mps", "baro_rate_valid"),
                    "geom_rate_mps": _flagged(a, "geom_rate_mps", "geom_rate_valid"),
                    "squawk": squawk,
                    "emitter_type": a.get("emitter_type"),
                    "age_s": round(age, 1),
                    "position_age_s": round(age, 1),
                    "source": "onboard",
                    "via": drone,
                    "_t": now - age,
                }

    def on_traffic_status(self, drone, msg, now=None):
        """Ingest typed /<drone>/traffic/status (drone_interfaces/TrafficStatus) from rosbridge."""
        if not isinstance(msg, dict):
            return
        now = self.clock() if now is None else now
        own_p_ok = bool(msg.get("own_pressure_valid", False))
        own_p = _num(msg.get("own_alt_pressure_m")) if own_p_ok else None
        own_h_ok = bool(msg.get("own_hae_valid", False))
        own_h = _num(msg.get("own_alt_hae_m")) if own_h_ok else None
        parsed_conflicts = []
        for c in msg.get("conflicts") or []:
            if not isinstance(c, dict):
                continue
            icao_int = _icao_int(c.get("icao_address") if c.get("icao_address") is not None else c.get("icao"))
            if icao_int is None:
                continue
            t_raw = c.get("tier", 0)
            if isinstance(t_raw, str) and t_raw in TIERS:
                tier_str = t_raw
            else:
                ti = int(t_raw or 0)
                tier_str = TIERS[ti] if 0 <= ti < len(TIERS) else "none"
            d_raw = c.get("alt_datum", 0)
            if isinstance(d_raw, str) and d_raw in dg.DATUM_NAMES:
                datum_str = d_raw
            else:
                di = int(d_raw or 0)
                datum_str = dg.DATUM_NAMES[di] if 0 <= di < len(dg.DATUM_NAMES) else "unknown"
            rr = _num(c.get("range_rate_mps"))
            t_lowc = _num(c.get("time_to_loss_of_wc_s"))
            hmd = _num(c.get("hmd_m"))
            parsed_conflicts.append({
                "icao": f"{icao_int:06x}",
                "callsign": (str(c.get("callsign") or "").strip() or None),
                "tier": tier_str,
                "alt_datum": datum_str,
                "range_m": _num(c.get("range_m")) or 0.0,
                "bearing_deg": _num(c.get("bearing_deg")),
                "rel_alt_m": _num(c.get("rel_alt_m")) if datum_str != "unknown" else None,
                "vertical_rate_mps": _num(c.get("vertical_rate_mps")) or 0.0,
                "range_rate_mps": rr,
                "closing_mps": round(-rr, 2) if rr is not None else None,
                "time_to_loss_of_wc_s": t_lowc,
                "ttc_s": t_lowc,
                "t_cpa_s": _num(c.get("t_cpa_s")),
                "hmd_m": hmd,
                "cpa_m": hmd,
                "vmd_m": _num(c.get("vmd_m")),
                "position_age_s": _num(c.get("position_age_s")) or 0.0,
                "kinematics_assumed": bool(c.get("kinematics_assumed", False)),
                "stale": (_num(c.get("position_age_s")) or 0.0) > STALE_S,
            })
        entry = {
            "surveillance_ok": bool(msg.get("surveillance_ok", False)),
            "surveillance_problem": str(msg.get("surveillance_problem") or ""),
            "px4_feed_ok": bool(msg.get("px4_feed_ok", False)),
            "own_pressure_valid": own_p is not None,
            "own_alt_pressure_m": own_p,
            "own_hae_valid": own_h is not None,
            "own_alt_hae_m": own_h,
            "h_wc_m": _num(msg.get("h_wc_m")),
            "v_wc_m": _num(msg.get("v_wc_m")),
            "lookahead_s": _num(msg.get("lookahead_s")),
            "conflicts": parsed_conflicts,
        }
        with self._lock:
            self._status[drone] = (now, entry)

    def status_for(self, drone, now=None):
        with self._lock:
            rec = self._status.get(drone)
            if rec is None:
                return None
            now = self.clock() if now is None else now
            rx, st = rec
            age = max(0.0, now - rx)
            return {**st, "age_s": round(age, 2), "fresh": age <= STATUS_STALE_S}

    def inject(self, spec, drones, now=None):
        """spec: {drone, north_m, east_m, rel_alt_m} (sets pressure & HAE from drone's own datums)
        or {lat, lon, alt_pressure_m?, alt_hae_m?} (requires at least one explicit datum altitude)."""
        def _req_num(val, name):
            f = _num(val)
            if f is None:
                raise ValueError(f"invalid numeric {name}: {val!r}")
            return f

        if not isinstance(spec, dict):
            raise ValueError("inject spec must be an object")
        if spec.get("alt_m") is not None:
            raise ValueError("ambiguous alt_m is not supported; provide rel_alt_m with drone, or alt_pressure_m / alt_hae_m with lat/lon")

        with self._lock:
            now = self.clock() if now is None else now
            if spec.get("lat") is not None and spec.get("lon") is not None:
                lat, lon = _req_num(spec["lat"], "lat"), _req_num(spec["lon"], "lon")
                if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
                    raise ValueError("lat/lon out of range")
                alt_p = _req_num(spec["alt_pressure_m"], "alt_pressure_m") if spec.get("alt_pressure_m") is not None else None
                alt_h = _req_num(spec["alt_hae_m"], "alt_hae_m") if spec.get("alt_hae_m") is not None else None
                if alt_p is None and alt_h is None:
                    raise ValueError("lat/lon injection requires alt_pressure_m and/or alt_hae_m")
            else:
                d = (drones or {}).get(spec.get("drone") or "")
                if not d:
                    raise ValueError(f"drone {spec.get('drone')!r} has no live position; give lat/lon or an online drone")
                n_m = _req_num(spec["north_m"], "north_m") if spec.get("north_m") is not None else 0.0
                e_m = _req_num(spec["east_m"], "east_m") if spec.get("east_m") is not None else 0.0
                rel_alt = _req_num(spec["rel_alt_m"], "rel_alt_m") if spec.get("rel_alt_m") is not None else 0.0
                lat, lon = _offset(d["lat"], d["lon"], n_m, e_m)
                own = _own_from_drone(d)
                own_p = own["own_alt_pressure_m"] if own["own_pressure_valid"] else None
                own_h = own["own_alt_hae_m"] if own["own_hae_valid"] else None
                if own_p is None and own_h is None:
                    raise ValueError(f"drone {spec.get('drone')!r} has no valid pressure or HAE altitude")
                alt_p = round(own_p + rel_alt, 1) if own_p is not None else None
                alt_h = round(own_h + rel_alt, 1) if own_h is not None else None

            raw_course = spec["course_deg"] if spec.get("course_deg") is not None else spec.get("heading_deg")
            course = (_req_num(raw_course, "course_deg") % 360.0) if raw_course is not None else 0.0
            spd = _req_num(spec["speed_mps"], "speed_mps") if spec.get("speed_mps") is not None else 0.0
            if spd < 0.0:
                raise ValueError("speed_mps must be >= 0")
            vrate = _req_num(spec["vertical_rate_mps"], "vertical_rate_mps") if spec.get("vertical_rate_mps") is not None else 0.0
            icao = str(spec.get("icao") or f"~f0{len(self._inject) + 1:04x}").lower()
            ac = {
                "icao": icao,
                "callsign": spec.get("callsign") or "DRILL",
                "lat": lat,
                "lon": lon,
                "alt_pressure_m": round(alt_p, 1) if alt_p is not None else None,
                "alt_hae_m": round(alt_h, 1) if alt_h is not None else None,
                "course_deg": course,
                "heading_deg": course,
                "ground_speed_mps": spd,
                "vertical_rate_mps": vrate,
                "baro_rate_mps": vrate if alt_p is not None else None,
                "geom_rate_mps": vrate if alt_h is not None else None,
                "squawk": spec.get("squawk"),
                "emitter_type": spec.get("emitter_type") or "A1",
                "age_s": 0.0,
                "position_age_s": 0.0,
                "source": "inject",
            }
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
            entry = {**dr, "age_s": round(age, 1), "position_age_s": round(age, 1),
                     "stale": bool(flying and age > STALE_S), "extrapolated": True}
            best[icao] = entry
            non_onboard[icao] = entry
        for (via_drone, icao), a in self._onboard.items():
            age = max(0.0, now - a["_t"])
            seen_onboard.setdefault(via_drone, set()).add(icao)
            dr = dead_reckon({k: v for k, v in a.items() if k != "_t"}, age)
            entry = {**dr, "age_s": round(age, 1), "position_age_s": round(age, 1),
                     "stale": bool(flying and age > STALE_S), "extrapolated": True}
            cur = best.get(icao)
            slack = 0.5 if (cur is not None and cur.get("source") != "onboard") else 0.0
            if cur is None or age <= cur["age_s"] + slack:
                best[icao] = entry
        for icao, v in self._inject.items():
            dr = dead_reckon(v["start"], max(0.0, now - v["t0"]))
            entry = {**dr, "age_s": 0.0, "position_age_s": 0.0, "stale": False, "extrapolated": True}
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
            return [{k: v for k, v in a.items() if k not in ("extrapolated", "via")} for a in acs]

    # -- per tick ------------------------------------------------------------------
    def tick(self, now=None, poll=True):
        """Poll if due (unless poll=False), compute every drone's conflicts, publish typed /<drone>/traffic/feed,
        raise alerts."""
        with self._tick_lock:
            now = self.clock() if now is None else now
            drones = self.drones_fn() or {}
            if poll:
                self.poll(drones, now)
            bvlos_on = bool(self.bvlos_fn()) if callable(self.bvlos_fn) else False
            with self._lock:
                acs_raw, non_onboard, seen_onboard = self._merged_tracks(now, drones)
                by_icao = {a["icao"]: a for a in acs_raw}
                by_icao_int = {_icao_int(a["icao"]): a for a in acs_raw if _icao_int(a["icao"]) is not None}
                conflicts = {}
                pending_publishes = []
                pending_alerts = []
                f_ok = self._feed_ok_locked(now, drones)
                feed_age = round(max(0.0, now - self.last_ok), 2) if self.last_ok is not None else None
                src_name = self._source()
                for name, d in drones.items():
                    st = self.status_for(name, now)
                    d_eval = dict(d)
                    if st and st.get("fresh") and st.get("own_pressure_valid"):
                        d_eval["own_pressure_valid"] = True
                        d_eval["own_alt_pressure_m"] = st["own_alt_pressure_m"]
                    local_rows = [geometry(d_eval, a, d_eval.get("limits")) for a in acs_raw]
                    local_rows = [r for r in local_rows if r is not None and r["tier"] != "none"]
                    if st and st.get("fresh"):
                        # Authoritative warning tier comes from the drone's onboard TrafficStatus;
                        # local daa_geometry provides advisory/caution display for merged tracks.
                        onboard_warns = {}
                        for oc in st.get("conflicts") or []:
                            if oc.get("tier") != "warning":
                                continue
                            o_int = _icao_int(oc.get("icao"))
                            matched_ac = by_icao.get(oc.get("icao")) or (by_icao_int.get(o_int) if o_int is not None else None)
                            canon_icao = matched_ac["icao"] if matched_ac is not None else oc["icao"]
                            row = dict(oc)
                            row["icao"] = canon_icao
                            if not row.get("callsign") and matched_ac is not None:
                                row["callsign"] = matched_ac.get("callsign")
                            if matched_ac is not None:
                                row["stale"] = bool(matched_ac.get("stale", False))
                            onboard_warns[canon_icao] = row
                        rows = list(onboard_warns.values())
                        for lr in local_rows:
                            if lr["icao"] in onboard_warns:
                                continue
                            if lr["tier"] == "warning":
                                rows.append({**lr, "tier": "caution"})
                            else:
                                rows.append(lr)
                    else:
                        rows = local_rows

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
                        feed_reports = []
                        # Publish all non-own-onboard tracks within RADIUS_NM so onboard traffic_bridge evaluates everything.
                        for a in acs_raw:
                            icao = a["icao"]
                            if icao in own_onb:
                                continue
                            base_ac = non_onboard.get(icao) or by_icao[icao]
                            if base_ac.get("source") == "onboard" and base_ac.get("via") == name:
                                continue
                            dn, de = _ne(d_eval["lat"], d_eval["lon"], base_ac["lat"], base_ac["lon"])
                            if math.hypot(dn, de) > RADIUS_NM * NM:
                                continue
                            feed_reports.append(_aircraft_to_ros_report(base_ac, now))
                        has_injected = any(r.get("source") == SOURCE_INJECTED for r in feed_reports)
                        eff_source = "inject" if (src_name == "inject" or (not f_ok and has_injected)) else src_name
                        eff_ok = bool(f_ok or (eff_source == "inject" and (has_injected or not bvlos_on)))
                        eff_age = 0.0 if (eff_source == "inject" and has_injected and feed_age is None) else feed_age
                        age_s, age_valid = _value_and_flag(eff_age)
                        msg = {
                            "header": _ros_header(now),
                            "source": eff_source,
                            "feed_ok": eff_ok,
                            "px4_feed_ok": False,
                            "feed_age_s": age_s,
                            "feed_age_valid": age_valid,
                            "bvlos_mode": bvlos_on,
                            "aircraft": feed_reports,
                        }
                        pending_publishes.append((name, msg))
                active_icaos = set(by_icao) | {r["icao"] for rs in conflicts.values() for r in rs}
                for key in [k for k in self._tiers if k[1] not in active_icaos]:
                    del self._tiers[key]
                self._conflicts = conflicts
            if self.publish_fn:
                for name, msg in pending_publishes:
                    try:
                        self.publish_fn(name, msg)
                    except Exception:
                        log.exception("traffic/feed publish failed for %s", name)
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
            aircraft = [{k: v for k, v in a.items() if k not in ("extrapolated", "via")} for a in acs]
            ok = self._feed_ok_locked(now, drones)
            age_s = round(now - self.last_ok, 1) if self.last_ok is not None else None
            polls = self.polls
            error = self.last_error
            backoff_s = round(max(0.0, self.backoff_until - now), 1)
            onboard_status = {
                n: {k: v for k, v in self.status_for(n, now).items() if k != "conflicts"}
                for n in self._status
                if self.status_for(n, now) is not None
            }
        return {
            "feed": {
                "source": self._source(),
                "enabled": self.enabled,
                "ok": ok,
                "age_s": age_s,
                "polling": bool(drones) and self.enabled,
                "polls": polls,
                "error": error,
                "backoff_s": backoff_s,
            },
            "aircraft": aircraft,
            "conflicts": conflicts,
            "onboard_status": onboard_status,
        }

    def poll_in_background(self, now=None):
        """Start a due ADS-B poll on its own thread; False when none is due or one is already running (the
        pre-flight check's ensure_fresh holds the same lock)."""
        drones = self.drones_fn() or {}
        now = self.clock() if now is None else now
        if not drones or not self._poll_lock.acquire(blocking=False):
            return False
        try:
            with self._lock:
                due = self.should_poll(drones, now)
        except BaseException:
            self._poll_lock.release()
            raise
        if not due:
            self._poll_lock.release()
            return False

        def work():
            try:
                self._poll_locked(drones, now)
            except Exception:
                log.exception("ADS-B poll failed")
            finally:
                self._poll_lock.release()

        threading.Thread(target=work, name="adsb-poll", daemon=True).start()
        return True

    def run_once(self):
        """One cycle of the 1 Hz loop. The HTTP fetch never runs on this thread: a slow or failing ADS-B source must
        not hold up /<drone>/traffic/feed, which traffic_bridge counts as lost after 5 s without a message
        (surveillance lost)."""
        self.poll_in_background()
        self.tick(poll=False)

    def next_poll_in(self, now=None):
        """Seconds until the next periodic poll is due (POLL_S after the last one started), or None if none is."""
        drones = self.drones_fn() or {}
        with self._lock:
            now = self.clock() if now is None else now
            every = POLL_S if self._flying(drones) else IDLE_POLL_S
            if every is None or not self.enabled or not drones:
                return None
            due = max(self.backoff_until, (self.last_poll + every) if self.last_poll is not None else now)
            return max(0.0, due - now)

    def poll_loop(self, idle_check=1.0):
        """Polls exactly when due, not at the next 1 Hz tick: a tick-late start would push the retry after one
        failed fetch past STALE_S."""
        while not self._stop.is_set():
            try:
                self.poll_in_background()
                wait = self.next_poll_in()
            except Exception:
                log.exception("ADS-B poll scheduling failed")
                wait = None
            self._stop.wait(idle_check if wait is None else min(idle_check, max(0.02, wait)))

    def run(self, every=1.0):
        threading.Thread(target=self.poll_loop, name="adsb-poller", daemon=True).start()
        while not self._stop.wait(every):
            try:
                self.tick(poll=False)
            except Exception:
                log.exception("traffic tick failed")

    def stop(self):
        self._stop.set()
