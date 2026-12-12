"""High-level control of DroneOS drones through the fleet API.

    from droneos import Drone, fleet

    for d in fleet():
        print(d["name"], d["battery"]["percent"])

    with Drone("drone1") as d:
        d.takeoff(10)
        d.goto(20, 0)
        d.land()

Positions are meters north/east of PX4 Home; altitude is meters above PX4 Home (not above
the ground below the drone), None while Home is unknown. A drone counts as landed when it is
disarmed (PX4 treats a disarmed vehicle as landed); state()["landed_state"] gives PX4's land
detector while armed: ON_GROUND, AIRBORNE, LANDED (touched down, before auto-disarm) or UNKNOWN.
"""

import math
import time

from urllib.parse import quote

from .client import Client, DroneError


def fleet(client=None):
    """All drones: position, battery, GPS, health, and who controls each."""
    return (client or Client()).request("GET", "/api/v1/drones")


def flights(drone=None, limit=20, client=None):
    """Recorded arm-to-disarm post-flight reports (newest first)."""
    q = f"?limit={int(limit)}" + (f"&drone={quote(str(drone), safe='')}" if drone else "")
    return (client or Client()).request("GET", "/api/v1/flights" + q)


def flight(flight_id, fmt="json", client=None):
    """Fetch one flight log: structured report (`fmt='json'`), FAA CSV (`'csv'`), or JSONL (`'raw'`)."""
    c = client or Client()
    fid = quote(str(flight_id), safe="")
    if fmt == "json":
        return c.request("GET", f"/api/v1/flights/{fid}")
    if fmt not in ("csv", "raw"):
        raise ValueError("fmt must be 'json', 'csv', or 'raw'")
    return c.request("GET", f"/api/v1/flights/{fid}/{fmt}", raw=True).decode("utf-8")


def flight_bundle(flight_id, client=None):
    """FAA waiver evidence bundle (.zip bytes): report, CSV, JSONL, waiver manifest, SUMMARY.md, SHA256SUMS.txt."""
    c = client or Client()
    return c.request("GET", f"/api/v1/flights/{quote(str(flight_id), safe='')}/bundle.zip", raw=True)


FENCE_KEYS = ("inclusion", "exclusions", "max_altitude_m", "min_cruise_altitude_m", "rtl_return_alt_m", "rally_points")


def geofence(client=None):
    """The property geofence (`fence`, or None) and, per drone, whether it applies and is loaded onboard PX4."""
    return (client or Client()).request("GET", "/api/v1/geofence")


def set_geofence(fence, client=None):
    """Save the whole fence (admins): inclusion, exclusions, max_altitude_m, min_cruise_altitude_m,
    rtl_return_alt_m, rally_points. The fleet API pushes it to every drone whose home is inside it."""
    return (client or Client()).request("PUT", "/api/v1/geofence", {k: fence[k] for k in FENCE_KEYS if k in fence})


def sync_geofence(client=None):
    """Push the saved fence to every drone again and ask the drones to reload it into PX4."""
    return (client or Client()).request("POST", "/api/v1/geofence/sync")


def _rally(p, i):
    if isinstance(p, dict):
        return {"name": str(p.get("name") or f"R{i + 1}"), "lat": float(p["lat"]), "lon": float(p["lon"]),
                "alt_m": float(p.get("alt_m") or 0.0)}
    p = list(p)
    if p and isinstance(p[0], str):
        name, rest = p[0], p[1:]
    else:
        name, rest = f"R{i + 1}", p
    if len(rest) not in (2, 3):
        raise ValueError("a backup landing spot is (lat, lon), (lat, lon, alt_m) or (name, lat, lon[, alt_m])")
    return {"name": name, "lat": float(rest[0]), "lon": float(rest[1]), "alt_m": float(rest[2]) if len(rest) == 3 else 0.0}


def _update_fence(client, **changes):
    c = client or Client()
    f = geofence(c).get("fence")
    if not f:
        raise DroneError("no geofence saved yet: draw one in the Command Center (Dev tab) first", 404)
    return set_geofence({**{k: f[k] for k in FENCE_KEYS if k in f}, **changes}, c)


def set_rally_points(points, client=None):
    """Replace the backup safe landing spots (PX4 rally points). Each is a dict {name, lat, lon, alt_m}
    or a tuple (lat, lon[, alt_m]) / (name, lat, lon[, alt_m]). [] removes them all."""
    return _update_fence(client, rally_points=[_rally(p, i) for i, p in enumerate(points)])


def set_cruise_floor(min_cruise_altitude_m, rtl_return_alt_m=None, client=None):
    """Set the minimum safe cruise altitude (above the trees) and, optionally, the return-home altitude."""
    ch = {"min_cruise_altitude_m": float(min_cruise_altitude_m)}
    if rtl_return_alt_m is not None:
        ch["rtl_return_alt_m"] = float(rtl_return_alt_m)
    return _update_fence(client, **ch)


def geofence_synced(info):
    """True when every drone the fence applies to has it onboard (None if it applies to no drone)."""
    on = [s for s in (info.get("drones") or {}).values() if s.get("applies")]
    return all(s.get("onboard") for s in on) if on else None


def wait_geofence_synced(timeout=10.0, client=None, interval=0.5):
    """Poll until geofence_synced(); returns the last GET /api/v1/geofence answer either way."""
    c = client or Client()
    end = time.time() + timeout
    while True:
        info = geofence(c)
        if geofence_synced(info) is not False or time.time() >= end:
            return info
        time.sleep(interval)


class Drone:
    def __init__(self, name="drone1", client=None):
        self.name = name
        self._c = client or Client()
        self.state()  # fail fast on unknown drone / bad token

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        """Release control so other operators can fly this drone."""
        try:
            self._c.request("DELETE", f"/api/v1/drones/{self.name}/control")
        except DroneError:
            pass

    # -- state -------------------------------------------------------------

    def state(self):
        """Operator view of the drone (position, battery, GPS, health, controller), plus PX4's own
        configuration from its live params: "limits" (GF_MAX_HOR_DIST, GF_MAX_VER_DIST, MPC_XY_CRUISE),
        battery["thresholds"] (BAT_*_THR) and "px4_failsafes" (what PX4 does on link loss, RC loss, low
        battery, a fence breach and flight time). Values are None when PX4 doesn't report them."""
        return self._c.request("GET", f"/api/v1/drones/{self.name}")

    @property
    def position(self):
        """(north, east, altitude) in meters: north/east from PX4 Home, altitude above PX4 Home (the point
        PX4 armed or took off at; not height above the ground below the drone). Each is None while the
        drone has no valid Home."""
        p = self.state()["position"]
        return p["north"], p["east"], p["altitude"]

    @property
    def armed(self):
        return self.state()["armed"]

    # -- flight ------------------------------------------------------------

    def _cmd(self, command, **args):
        return self._c.request("POST", f"/api/v1/drones/{self.name}/{command}", args)["message"]

    def takeoff(self, altitude=10.0, tolerance=1.0, timeout=60.0, wait=True):
        """Take off in place to `altitude` meters above PX4 Home (PX4 Takeoff mode)."""
        self._cmd("takeoff", altitude=altitude)
        if wait:
            self._wait(lambda s: s["armed"] and _near(s["position"]["altitude"], altitude, tolerance),
                       timeout, f"reach {altitude:g} m above Home")

    def goto(self, north, east, altitude=None, heading=None, tolerance=1.0, timeout=120.0, wait=True, speed=None):
        """Fly to (north, east) m from PX4 Home and hold there (PX4 reposition). `altitude` m above PX4
        Home, defaults to the last commanded one; heading in degrees; speed in m/s (1-8, default PX4 cruise)."""
        args = {"north": north, "east": east}
        if speed is not None:
            args["speed"] = speed
        if altitude is not None:
            args["altitude"] = altitude
        if heading is not None:
            args["heading"] = heading
        self._cmd("goto", **args)
        if wait:
            def arrived(s):
                p = s["position"]
                if p["north"] is None or p["east"] is None:
                    return False   # PX4 Home unknown: position from Home unknown, not arrived
                d = math.dist((p["north"], p["east"]), (north, east))
                return d <= tolerance and (altitude is None or _near(p["altitude"], altitude, tolerance))
            self._wait(arrived, timeout, f"reach N{north:g} E{east:g}")

    def hold(self):
        """Stop and hover where it is (PX4 Hold). Ends a go-to, orbit or patrol."""
        return self._cmd("hold")

    def orbit(self, north, east, radius=20.0, speed=3.0, altitude=None, clockwise=True, face_center=True):
        """Circle (north, east) m from PX4 Home at `radius` m, nose to the centre (PX4 Orbit). Runs until hold(),
        return_home() or land(). PX4 caps speed at sqrt(2*radius) m/s."""
        args = dict(north=north, east=east, radius=radius, speed=speed, clockwise=clockwise, face_center=face_center)
        if altitude is not None:
            args["altitude"] = altitude
        return self._cmd("orbit", **args)

    def land(self, timeout=120.0, wait=True, force=False):
        """Land here. Blocks until disarmed, unless wait=False. force=True overrides the landing-zone check."""
        self._cmd("land", **({"force": True} if force else {}))
        if wait:
            self._wait(lambda s: not s["armed"], timeout, "land")

    def return_home(self, timeout=300.0, wait=True):
        """Fly back to the takeoff point and land."""
        self._cmd("return_home")
        if wait:
            self._wait(lambda s: not s["armed"], timeout, "return home")

    def patrol(self, route=None, altitude=30.0, loops=1, hold=0.0, radius=2.0, wait=True, timeout=None, speed=None):
        """Start a Patrol job: fly `route` (list of (north, east) points; None = the drone's shared
        route, the one on the map) `loops` times, then return home and land.

        Runs as a job of the patrol plugin: the plugin holds the drone's control and records a report
        (a photo at every point). The flying happens onboard (PX4 PATROL mode), so it finishes even if
        this script exits or the link drops. Takes off first if needed. Stop it with land() or
        return_home(). With wait=True, blocks until the job has ended and returns it.
        """
        args = {"altitude": altitude, "loops": loops, "hold": hold, "radius": radius}
        if speed is not None:
            args["speed"] = speed
        if route is not None:
            args["route"] = [[float(n), float(e)] for n, e in route]
        job = self._c.request("POST", f"/api/v1/drones/{self.name}/job", {"plugin": "patrol", "args": args}, timeout=200)
        if not wait:
            return job
        deadline = time.time() + (timeout or 600.0 * loops)
        while time.time() < deadline:
            if (self.job() or {}).get("id") != job["id"]:
                return next((j for j in self._c.request("GET", f"/api/v1/jobs?drone={self.name}&limit=5") if j["id"] == job["id"]), None)
            time.sleep(2.0)
        raise DroneError(f"{self.name}: patrol still running after {timeout or 600.0 * loops:.0f} s")

    def dispatch(self, incident_id, altitude=50.0):
        """Start a Dispatch job: the dispatch plugin climbs to `altitude`, flies to the incident and
        sends the drone home once the incident is resolved. Returns the job right away."""
        return self._c.request("POST", f"/api/v1/drones/{self.name}/job",
                               {"plugin": "dispatch", "args": {"incident_id": str(incident_id), "altitude": altitude}}, timeout=200)

    def job(self):
        """The drone's current job (patrol, ...) or None."""
        return self._c.request("GET", f"/api/v1/drones/{self.name}/job")

    def route(self):
        """The drone's shared patrol route: {"points": [[north, east], ...], "operator", "updated"}.
        Everyone sees and edits the same one (the UI shows it as draggable points on the map)."""
        return self._c.request("GET", f"/api/v1/plugins/patrol/drones/{self.name}/route")

    def set_route(self, points):
        """Replace the shared route; points are (north, east) meters from PX4 Home. [] clears it."""
        return self._c.request("PUT", f"/api/v1/plugins/patrol/drones/{self.name}/route",
                               {"points": [[float(n), float(e)] for n, e in points]})

    def patrol_status(self):
        """Onboard patrol progress: loaded, running, finished, item, items, progress."""
        return self._c.request("GET", f"/api/v1/drones/{self.name}/patrol")

    def arm(self):
        self._cmd("arm")

    def disarm(self):
        self._cmd("disarm")

    def kill(self):
        """Emergency stop (PX4 force-disarm): stops the motors at once (if flying, the drone falls); recoverable by arming again, not flight termination.
        Returns only after PX4 accepts and reports DISARMED, or raises DroneError with PX4's reason if not confirmed."""
        self._cmd("kill")

    # -- control -----------------------------------------------------------

    def take_control(self, force=False):
        self._c.request("POST", f"/api/v1/drones/{self.name}/control", {"force": force})

    def release_control(self):
        self._c.request("DELETE", f"/api/v1/drones/{self.name}/control")

    # -- internals ---------------------------------------------------------

    def _wait(self, done, timeout, what, interval=0.5):
        deadline = time.monotonic() + timeout
        while True:
            s = self.state()
            if not s["online"]:
                raise DroneError(f"{self.name} went offline while waiting to {what}")
            if done(s):
                return s
            if time.monotonic() > deadline:
                pos = s.get("position") or {}
                why = (" (PX4 Home is not known, so the position from Home and height above it are unknown)"
                       if pos.get("altitude") is None or pos.get("north") is None else "")
                raise DroneError(f"{self.name}: timed out waiting to {what}{why}")
            time.sleep(interval)


def _near(value, target, tolerance):
    """True when `value` (None while PX4 Home is unknown: never reached) is within tolerance of target."""
    return value is not None and abs(value - target) <= tolerance


def preflight(name, client=None):
    """The 8 BVLOS pre-flight checks for one drone: {"ready", "failing", "checks": [{"id", "ok", "detail"}], ...}."""
    return (client or Client()).request("GET", f"/api/v1/drones/{name}/preflight")


def bvlos(client=None):
    """BVLOS Mode state and the active waiver manifest."""
    return (client or Client()).request("GET", "/api/v1/bvlos")


def set_bvlos(enabled, client=None):
    """Admins: BVLOS Mode on (takeoff / job start need every pre-flight check green) or off."""
    return (client or Client()).request("POST", "/api/v1/bvlos", {"enabled": bool(enabled)})


def freeze_bvlos(client=None):
    """Admins: pin the running fleet API + drone_core versions into the waiver manifest."""
    return (client or Client()).request("POST", "/api/v1/bvlos/freeze")


def unfreeze_bvlos(client=None):
    return (client or Client()).request("DELETE", "/api/v1/bvlos/freeze")


def attest_remote_id(name, module, serial, faa_doc=None, client=None):
    """Admins: record the standalone FAA DoC-listed Remote ID broadcast module fitted to this drone."""
    return (client or Client()).request("POST", f"/api/v1/bvlos/remote_id/{name}",
                                        {"module": module, "serial": serial, "faa_doc": faa_doc})
