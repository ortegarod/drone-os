"""Live air traffic (ADS-B) for detect-and-avoid: ingest, merge, conflict geometry, SITL injector.

Sources, merged by ICAO address:
- a readsb-compatible feed (default https://api.adsb.lol v2 API, ODbL; or a local readsb/dump1090
  SDR box: FLEET_API_ADSB_URL=http://<box>:8080/data/aircraft.json; or "off"). Polled every POLL_S
  only while a drone is online with a valid GPS position, with 429 / Retry-After backoff.
- onboard receivers: /<drone>/traffic_in (drone side), preferred when fresher.
- injected tracks (POST /api/v1/traffic/inject): dead-reckoned from their start, for SITL drills.

Conflict tiers per drone mirror PX4's AdsbConflict::detect_traffic_conflict (PX4 src/lib/adsb/
AdsbConflict.cpp:50-92): the drone is within NAV_TRAFF_A_HOR of the line the aircraft is flying
(from it, along its heading, for d_hor + 1000 m), within the vertical limit, and the
time-to-collision d_xyz / (|v_aircraft| + |v_drone|) is under NAV_TRAFF_COLL_T.
  warning  = that test with the drone's live PX4 params (PX4 itself acts: NAV_TRAFF_AVOID)
  caution  = the same test with every limit doubled (pilot alert)
  advisory = any aircraft within RADIUS_NM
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
STALE_S = 15.0               # feed older than this = not healthy (while flying)
IDLE_STALE_S = 120.0         # ... while every drone is on the ground
RADIUS_NM = 15.0
MAX_AGE_S = 30.0             # drop aircraft not seen for this long
INJECT_TTL_S = 900.0
EXTENSION_M = 1000.0         # PX4 TRAFFIC_TO_UAV_DISTANCE_EXTENSION (AdsbConflict.h:66)
DEFAULT_LIMITS = {"NAV_TRAFF_A_HOR": 500.0, "NAV_TRAFF_A_VER": 500.0, "NAV_TRAFF_COLL_T": 60.0}
TIERS = ("none", "advisory", "caution", "warning")
FT, KT, FPM = 0.3048, 0.514444, 0.00508
M_PER_DEG = 111320.0
NM = 1852.0


def _num(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def parse_feed(data, source="adsb.lol"):
    """readsb / adsb.lol v2 JSON ({"ac": [...]} or {"aircraft": [...]}) -> contract aircraft dicts.
    Skips aircraft with no position or on the ground."""
    rows = (data or {}).get("ac")
    if rows is None:
        rows = (data or {}).get("aircraft") or []
    out = []
    for a in rows:
        icao = str(a.get("hex") or "").strip().lower()
        lat, lon = _num(a.get("lat")), _num(a.get("lon"))
        if not icao or lat is None or lon is None:
            continue
        if a.get("alt_baro") == "ground":
            continue
        geom, baro = _num(a.get("alt_geom")), _num(a.get("alt_baro"))
        if geom is not None:
            alt_m, alt_type = geom * FT, "geometric"
        elif baro is not None:
            alt_m, alt_type = baro * FT, "baro"
        else:
            continue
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
            "alt_m": round(alt_m, 1), "alt_type": alt_type,
            "heading_deg": _num(a.get("track")) if _num(a.get("track")) is not None else _num(a.get("true_heading")),
            "ground_speed_mps": round(gs * KT, 2) if gs is not None else None,
            "vertical_rate_mps": round(rate * FPM, 2) if rate is not None else 0.0,
            "squawk": int(sq) if str(sq or "").isdigit() else None,
            "emitter_type": a.get("category"),
            "age_s": round(seen or 0.0, 1),
            "source": source,
        })
    return out


def _ne(lat0, lon0, lat, lon):
    """North/east metres of (lat, lon) from (lat0, lon0): flat earth, fine within ~30 nm."""
    return (lat - lat0) * M_PER_DEG, (lon - lon0) * M_PER_DEG * math.cos(math.radians(lat0))


def _offset(lat0, lon0, n, e):
    return lat0 + n / M_PER_DEG, lon0 + e / (M_PER_DEG * math.cos(math.radians(lat0)))


def geometry(drone, ac, limits=None):
    """Drone {lat, lon, alt_m, vn, ve, vd} vs aircraft -> range/CPA numbers and the conflict tier."""
    lim = {**DEFAULT_LIMITS, **{k: v for k, v in (limits or {}).items() if _num(v) is not None}}
    a_hor, a_ver, coll_t = float(lim["NAV_TRAFF_A_HOR"]), float(lim["NAV_TRAFF_A_VER"]), float(lim["NAV_TRAFF_COLL_T"])
    n, e = _ne(drone["lat"], drone["lon"], ac["lat"], ac["lon"])          # aircraft rel. to drone
    d_hor = math.hypot(n, e)
    d_vert = (ac.get("alt_m") or 0.0) - (drone.get("alt_m") or 0.0)
    hdg = math.radians(ac.get("heading_deg") or 0.0)
    gs = ac.get("ground_speed_mps") or 0.0
    tvn, tve, tvu = gs * math.cos(hdg), gs * math.sin(hdg), ac.get("vertical_rate_mps") or 0.0
    vn, ve, vd = drone.get("vn") or 0.0, drone.get("ve") or 0.0, drone.get("vd") or 0.0
    # PX4 test: drone's cross-track distance from the aircraft's heading line, not past its end
    along = -n * math.cos(hdg) - e * math.sin(hdg)                  # drone ahead of the aircraft (m)
    cross = abs(-n * math.sin(hdg) + e * math.cos(hdg))
    length = d_hor + EXTENSION_M
    on_line = gs > 0.5 and 0.0 <= along <= length
    speed = math.sqrt(gs * gs + tvu * tvu) + math.sqrt(vn * vn + ve * ve + vd * vd)
    d_xyz = math.hypot(d_hor, d_vert)
    ttc = d_xyz / speed if speed > 1e-6 else None

    def hit(k):
        return on_line and cross < a_hor * k and abs(d_vert) < a_ver * k and ttc is not None and ttc < coll_t * k

    # classic closest approach (horizontal), for display
    rvn, rve = tvn - vn, tve - ve
    rv2 = rvn * rvn + rve * rve
    t_cpa = max(0.0, -(n * rvn + e * rve) / rv2) if rv2 > 1e-6 else 0.0
    cpa = math.hypot(n + rvn * t_cpa, e + rve * t_cpa)
    closing = -(n * rvn + e * rve) / d_hor if d_hor > 1e-6 else 0.0
    tier = "warning" if hit(1.0) else "caution" if hit(2.0) else "advisory" if d_hor <= RADIUS_NM * NM else "none"
    return {"icao": ac["icao"], "callsign": ac.get("callsign"), "tier": tier,
            "range_m": round(d_hor, 1), "rel_alt_m": round(d_vert, 1), "crosstrack_m": round(cross, 1),
            "closing_mps": round(closing, 2), "ttc_s": round(ttc, 1) if ttc is not None else None,
            "t_cpa_s": round(t_cpa, 1), "cpa_m": round(cpa, 1)}


class TrafficService:
    """One per fleet API. drones_fn() -> {name: {lat, lon, alt_m, vn, ve, vd, limits}} (online drones
    with a valid position); publish_fn(name, msg) sends /<name>/traffic_feed; alert_fn(name, conflict)
    is told when a drone's conflict with an aircraft rises to caution or warning."""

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
        self._lock = threading.Lock()
        self._feed = {}        # icao -> aircraft (from the feed)
        self._onboard = {}     # icao -> aircraft (from drones), with "_t"
        self._inject = {}      # icao -> {"start": aircraft, "t0": t}
        self._tiers = {}       # (drone, icao) -> last tier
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
        every = POLL_S if self._flying(drones) else IDLE_POLL_S
        if every is None or not self.enabled or not drones or now < self.backoff_until:
            return False
        return self.last_poll is None or now - self.last_poll >= every

    def ensure_fresh(self, max_age=60.0, now=None):
        """Poll once now if the feed is older than max_age (the pre-flight check), quota/backoff permitting."""
        now = self.clock() if now is None else now
        drones = self.drones_fn() or {}
        if not self.enabled or not drones or now < self.backoff_until:
            return False
        if self.last_ok is not None and now - self.last_ok <= max_age:
            return False
        if self.last_poll is not None and now - self.last_poll < 5.0:
            return False
        self.last_poll = None
        return self.poll(drones, now, force=True)

    def poll(self, drones, now, force=False):
        """One poll if due. Centre = mean of the active drones, radius covers them all + RADIUS_NM."""
        if not force and not self.should_poll(drones, now):
            return False
        self.last_poll = now
        lat0 = sum(d["lat"] for d in drones.values()) / len(drones)
        lon0 = sum(d["lon"] for d in drones.values()) / len(drones)
        spread = max(math.hypot(*_ne(lat0, lon0, d["lat"], d["lon"])) for d in drones.values()) / NM
        try:
            data = self.fetch_fn(lat0, lon0, min(250.0, RADIUS_NM + spread))
        except urllib.error.HTTPError as e:
            self._fails += 1
            ra = _num(e.headers.get("Retry-After")) if e.headers else None
            reset = _num(e.headers.get("x-ratelimit-reset")) if e.headers else None
            remaining = _num(e.headers.get("x-ratelimit-remaining")) if e.headers else None
            if e.code == 429 and ra:
                wait = ra
            elif e.code == 429 and reset and remaining == 0:
                wait = reset                      # daily quota used up: wait for the window to reset
            else:
                wait = min(300.0, 10.0 * 2 ** (self._fails - 1))
            self.backoff_until = now + wait
            self.last_error = f"HTTP {e.code}; retry in {wait:.0f} s"
            log.warning("ADS-B feed: %s", self.last_error)
            return False
        except Exception as e:  # network, JSON
            self._fails += 1
            wait = min(300.0, 10.0 * 2 ** (self._fails - 1))
            self.backoff_until = now + wait
            self.last_error = f"{type(e).__name__}; retry in {wait:.0f} s"
            log.warning("ADS-B feed: %s", self.last_error)
            return False
        acs = parse_feed(data, self._source())
        with self._lock:
            self._feed = {a["icao"]: {**a, "_t": now - (a.get("age_s") or 0.0)} for a in acs}
        self._fails, self.last_error, self.last_ok = 0, None, now
        self.polls += 1
        log.info("ADS-B feed: %d aircraft", len(acs))
        return True

    def feed_ok(self, now=None, drones=None):
        now = self.clock() if now is None else now
        if drones is None:
            drones = self.drones_fn() or {}
        limit = STALE_S if self._flying(drones) else IDLE_STALE_S
        return self.last_ok is not None and now - self.last_ok <= limit

    # -- other sources -----------------------------------------------------------
    def on_traffic_in(self, drone, msg, now=None):
        now = self.clock() if now is None else now
        with self._lock:
            for a in (msg or {}).get("aircraft") or []:
                if a.get("icao") and _num(a.get("lat")) is not None and _num(a.get("lon")) is not None:
                    self._onboard[str(a["icao"]).lower()] = {**a, "icao": str(a["icao"]).lower(), "source": "onboard",
                                                           "via": drone, "_t": now - (_num(a.get("age_s")) or 0.0)}

    def inject(self, spec, drones, now=None):
        """spec: {drone, north_m, east_m, rel_alt_m} (relative to a drone) or {lat, lon, alt_m};
        heading_deg, speed_mps, vertical_rate_mps, callsign, icao optional."""
        now = self.clock() if now is None else now
        if spec.get("lat") is not None and spec.get("lon") is not None:
            lat, lon, alt = float(spec["lat"]), float(spec["lon"]), float(spec.get("alt_m") or 0.0)
        else:
            d = drones.get(spec.get("drone") or "")
            if not d:
                raise ValueError(f"drone {spec.get('drone')!r} has no live position; give lat/lon or an online drone")
            lat, lon = _offset(d["lat"], d["lon"], float(spec.get("north_m") or 0.0), float(spec.get("east_m") or 0.0))
            alt = (d.get("alt_m") or 0.0) + float(spec.get("rel_alt_m") or 0.0)
        with self._lock:
            icao = str(spec.get("icao") or f"~f0{len(self._inject) + 1:04x}").lower()
            ac = {"icao": icao, "callsign": spec.get("callsign") or "DRILL", "lat": lat, "lon": lon,
                  "alt_m": round(alt, 1), "alt_type": "geometric",
                  "heading_deg": float(spec.get("heading_deg") or 0.0) % 360.0,
                  "ground_speed_mps": float(spec.get("speed_mps") or 0.0),
                  "vertical_rate_mps": float(spec.get("vertical_rate_mps") or 0.0),
                  "squawk": spec.get("squawk"), "emitter_type": spec.get("emitter_type") or "A1",
                  "age_s": 0.0, "source": "inject"}
            self._inject[icao] = {"start": ac, "t0": now}
        log.info("traffic inject %s", icao)
        return self._advance(ac, 0.0)

    def clear_inject(self, icao=None):
        with self._lock:
            if icao:
                return 1 if self._inject.pop(str(icao).lower(), None) else 0
            n = len(self._inject)
            self._inject.clear()
            return n

    @staticmethod
    def _advance(ac, dt):
        hdg = math.radians(ac["heading_deg"])
        lat, lon = _offset(ac["lat"], ac["lon"], ac["ground_speed_mps"] * dt * math.cos(hdg),
                           ac["ground_speed_mps"] * dt * math.sin(hdg))
        return {**ac, "lat": lat, "lon": lon, "alt_m": round(ac["alt_m"] + ac["vertical_rate_mps"] * dt, 1)}

    def aircraft(self, now=None):
        """Merged picture: one entry per ICAO, the freshest source wins (onboard RF on a tie)."""
        now = self.clock() if now is None else now
        with self._lock:
            self._inject = {k: v for k, v in self._inject.items() if now - v["t0"] <= INJECT_TTL_S}
            best = {}
            for src in (self._feed, self._onboard):
                for icao, a in src.items():
                    age = now - a["_t"]
                    if age > MAX_AGE_S:
                        continue
                    cur = best.get(icao)
                    if cur is None or age <= cur["age_s"] + (0.5 if a.get("source") == "onboard" else 0.0):
                        best[icao] = {**{k: v for k, v in a.items() if k != "_t"}, "age_s": round(age, 1)}
            for icao, v in self._inject.items():
                best[icao] = self._advance(v["start"], now - v["t0"])
        return list(best.values())

    # -- per tick ------------------------------------------------------------------
    def tick(self, now=None):
        """Poll if due, compute every drone's conflicts, publish traffic_feed, raise alerts."""
        now = self.clock() if now is None else now
        drones = self.drones_fn() or {}
        self.poll(drones, now)
        acs = self.aircraft(now)
        conflicts = {}
        for name, d in drones.items():
            rows = [geometry(d, a, d.get("limits")) for a in acs]
            rows = [r for r in rows if r["tier"] != "none"]
            rows.sort(key=lambda r: (-TIERS.index(r["tier"]), r["range_m"]))
            conflicts[name] = rows
            tiers = {r["icao"]: r["tier"] for r in rows}
            for r in rows:
                prev = self._tiers.get((name, r["icao"]), "none")
                if TIERS.index(r["tier"]) > TIERS.index(prev) and r["tier"] in ("caution", "warning") and self.alert_fn:
                    try:
                        self.alert_fn(name, r)
                    except Exception:
                        log.exception("traffic alert handler failed")
            for key in [k for k in self._tiers if k[0] == name]:
                if key[1] not in tiers:
                    del self._tiers[key]
            self._tiers.update({(name, i): t for i, t in tiers.items()})
            if self.publish_fn:
                near = {r["icao"]: r["tier"] for r in rows}
                msg = {"t": round(now, 2), "source": self._source(), "feed_ok": self.feed_ok(now),
                       "aircraft": [{**{k: v for k, v in a.items() if k != "via"}, "tier": near[a["icao"]]}
                                    for a in acs if a["icao"] in near and a.get("source") != "onboard"]}
                try:
                    self.publish_fn(name, msg)
                except Exception:
                    log.exception("traffic_feed publish failed for %s", name)
        with self._lock:
            self._conflicts = conflicts
        return conflicts

    def _source(self):
        if not self.enabled:
            return "inject"
        return "readsb" if self.local else "adsb.lol"

    def snapshot(self, now=None):
        now = self.clock() if now is None else now
        with self._lock:
            conflicts = dict(getattr(self, "_conflicts", {}))
        return {"feed": {"source": self._source(), "enabled": self.enabled, "ok": self.feed_ok(now),
                         "age_s": round(now - self.last_ok, 1) if self.last_ok else None,
                         "polling": bool(self.drones_fn() or {}) and self.enabled,
                         "polls": self.polls, "error": self.last_error,
                         "backoff_s": round(max(0.0, self.backoff_until - now), 1)},
                "aircraft": self.aircraft(now), "conflicts": conflicts}

    def run(self, every=1.0):
        while not self._stop.wait(every):
            try:
                self.tick()
            except Exception:
                log.exception("traffic tick failed")

    def stop(self):
        self._stop.set()
