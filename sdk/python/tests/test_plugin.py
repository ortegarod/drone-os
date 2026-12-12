"""Tests for droneos.plugin (the plugin SDK). Needs fastapi + httpx (TestClient)."""

import threading
import time

import pytest
from fastapi.testclient import TestClient

from droneos.plugin import EventStream, Plugin, Stopped, arg

FLEET = {"X-DroneOS-Caller": "fleet-api"}


class Fleet:
    """A fake fleet API: records calls, drone climbs instantly."""
    api, _token = "http://fleet", "t"

    def __init__(self, armed=False):
        self.calls, self.armed, self.alt = [], armed, 50.0 if armed else 0.0

    def request(self, method, path, body=None, timeout=30, raw=False):
        self.calls.append((method, path, body))
        if method == "GET" and path == "/api/v1/geofence":
            return {"fence": None, "drones": {"drone1": {"applies": False}}}
        if path.endswith("/sightings?since=" + path.rsplit("=", 1)[-1]):
            return [{"id": "s9", "label": "car", "first_seen": time.time() + 1}]
        if method == "GET":
            return {"armed": self.armed, "online": True, "landed_state": "AIRBORNE" if self.alt > 0 else "ON_GROUND",
                    "mode": "AUTO_LOITER", "detections": {"objects": [{"label": "person"}]},
                    "position": {"altitude": self.alt, "north": 3.0, "east": 4.0}}
        if path.endswith("/takeoff"):
            self.armed, self.alt = True, body["altitude"]
        if path.endswith("/return_home"):
            self.armed, self.alt = False, 0.0
        return {"message": path.rsplit("/", 1)[-1] + " ok"}

    def posts(self):
        return [p.rsplit("/", 1)[-1] for m, p, b in self.calls if m == "POST"]

    def end(self):
        return [b for m, p, b in self.calls if m == "DELETE"]


def make(tmp_path, fleet=None, **kw):
    p = Plugin("demo", root=tmp_path)
    p.configure(client=fleet or Fleet(), reports=tmp_path / "r", fetch_photo=lambda d: b"\xff\xd8jpg",
                sleep=kw.pop("sleep", lambda job, s: job.stopped.wait(0.01)), **kw)
    return p, TestClient(p.app)


def run(c, p, args, jid="j1"):
    r = c.post("/jobs", json={"job": {"id": jid, "drone": "drone1", "operator": "op"}, "args": args}, headers=FLEET)
    if r.status_code == 200:
        p.running[jid][1].join(5)
    return r


def test_args_from_signature(tmp_path):
    p, c = make(tmp_path)
    got = {}

    @p.job(check=lambda a: a["low"] < a["high"] or (_ for _ in ()).throw(ValueError("low must be under high")))
    def demo(job, north: float, count: int = arg(3, min=1, max=8), fast: bool = False,
             low: float = 10, high: float = 20, points: list = arg([])):
        got.update(north=north, count=count, fast=fast, points=points)

    assert run(c, p, {"north": "1.5", "count": "4", "fast": "yes"}).status_code == 200
    assert got == {"north": 1.5, "count": 4, "fast": True, "points": []}
    bad = run(c, p, {"count": 9, "colour": "red", "fast": "maybe"}, "j2")
    assert bad.status_code == 422
    d = bad.json()["detail"]
    assert "unknown argument colour" in d and "north is required" in d and "count must be 1-8" in d
    assert "fast must be true or false" in d and "Arguments: north, count 1-8 (default 3)" in d
    assert "low must be under high" in run(c, p, {"north": 0, "low": 30}, "j3").json()["detail"]
    assert run(c, p, {"north": "nan"}, "j4").status_code == 422
    assert c.get("/args").json()["count"] == {"type": "int", "required": False, "default": 3, "min": 1,
                                              "max": 8, "help": ""}


def test_completed_job_ends_itself_with_its_report(tmp_path):
    f = Fleet()
    p, c = make(tmp_path, f)

    @p.job(text=lambda a: f"to {a['alt']:g} m")
    def demo(job, alt: float = 50):
        job.climb(alt)
        job.status("looking")
        job.photo(what="roof")
        job.report["seen"] = [d["label"] for d in job.detections()]
        job.home()
        return "1 photo"

    r = run(c, p, {})
    assert r.json() == {"text": "to 50 m", "links": {"report": "j1"}}
    assert f.posts() == ["takeoff", "return_home"]
    assert [b["text"] for m, pa, b in f.calls if m == "PATCH"] == ["looking"]
    assert f.end() == [{"id": "j1", "result": "completed", "reason": "1 photo", "links": {"report": "j1"}}]
    rep = c.get("/reports/j1").json()
    assert rep["status"] == "completed" and rep["summary"] == "1 photo" and rep["seen"] == ["person"]
    assert rep["photos"][0] | {"time": 0} == {"n": 1, "time": 0, "north": 3.0, "east": 4.0, "altitude": 50.0, "what": "roof",
                                              "heading": None, "lat": None, "lon": None, "alt_msl": None, "hdop": None}
    assert c.get("/reports/j1/photos/1.jpg").content == b"\xff\xd8jpg"
    assert [x["id"] for x in c.get("/reports?drone=drone1").json()] == ["j1"]
    assert c.get("/jobs/j1").json()["running"] is False
    assert c.get("/jobs/nope").status_code == 404


def test_failure_sends_a_flying_drone_home(tmp_path):
    f = Fleet()
    p, c = make(tmp_path, f)

    @p.job
    def demo(job):
        job.climb(50)
        raise RuntimeError("lost the plot")

    run(c, p, {})
    assert f.posts() == ["takeoff", "return_home"]
    assert f.end()[0]["result"] == "failed" and f.end()[0]["reason"] == "lost the plot; sent home"


def test_failure_on_the_ground_sends_nothing(tmp_path):
    f = Fleet(armed=True)
    f.alt = 0.0   # armed on the ground (e.g. just landed): an RTL there would block the next arming
    p, c = make(tmp_path, f)

    @p.job
    def demo(job):
        raise RuntimeError("nope")

    run(c, p, {})
    assert f.posts() == [] and f.end()[0]["reason"] == "nope"


def test_stop_unwinds_the_job_and_blocks_commands(tmp_path):
    f = Fleet(armed=True)
    p, c = make(tmp_path, f)
    inside, swallowed = threading.Event(), []

    @p.job
    def demo(job):
        try:
            inside.set()
            job.drone.goto(100, 100, wait=True)   # never gets there: the fake doesn't move
        except Exception as e:                    # a broad except must not swallow the stop
            swallowed.append(e)
        job.drone.hold()                          # would fly on after the stop

    c.post("/jobs", json={"job": {"id": "j1", "drone": "drone1"}, "args": {}}, headers=FLEET)
    inside.wait(2)
    time.sleep(0.1)
    assert c.post("/jobs/j1/stopped", json={"reason": "bob: land"}).status_code == 403
    assert c.post("/jobs/j1/stopped", json={"reason": "bob: land"}, headers=FLEET).json() == {"ok": True}
    p.running["j1"][1].join(5)
    assert not swallowed
    assert f.posts() == ["goto"] and not f.end()
    rep = c.get("/reports/j1").json()
    assert rep["status"] == "stopped" and rep["summary"] == "bob: land"


def test_sightings_listener_runs_for_the_job(tmp_path):
    started, stopped = [], []

    class Listener:
        def __init__(self, job, fn):
            self.fn, self.stop = fn, threading.Event()

        def start(self):
            started.append(1)
            self.fn({"id": "s1", "label": "person"})

    p, c = make(tmp_path, listen=Listener)
    seen = []

    @p.job
    def demo(job):
        job.on_sighting(lambda s: seen.append(s["label"]))
        seen.extend(s["label"] for s in job.sightings())
        stopped.append(job._listeners[0])

    run(c, p, {})
    assert seen == ["person", "car"] and started == [1] and stopped[0].stop.is_set()


def test_wait_until_times_out_on_the_clock(tmp_path):
    t = [0.0]
    p, c = make(tmp_path, clock=lambda: t[0], sleep=lambda job, s: t.__setitem__(0, t[0] + s))
    out = []

    @p.job
    def demo(job):
        out.append(job.wait_until(lambda s: False, 30, every=5))
        out.append(t[0])

    run(c, p, {})
    assert out == [None, 30.0]


def test_stopped_is_not_an_exception():
    assert not issubclass(Stopped, Exception)


def test_duplicate_start_and_no_ui(tmp_path):
    p, c = make(tmp_path)
    gate = threading.Event()

    @p.job
    def demo(job):
        gate.wait(2)

    body = {"job": {"id": "j1", "drone": "drone1"}, "args": {}}
    assert c.post("/jobs", json=body, headers=FLEET).status_code == 200
    assert c.post("/jobs", json=body, headers=FLEET).json()["text"] == "already running"
    assert c.get("/jobs/j1").json()["running"] is True
    gate.set()
    p.running["j1"][1].join(5)
    assert c.get("/ui/job.js").status_code == 404


def test_event_stream_reconnects_and_passes_detections():
    msgs = [['{"command": "hold"}', '{"command": "detected", "sighting": {"id": "d-1"}}'], ['{"command": "detected", "sighting": {"id": "d-2"}}']]
    got, urls, headers = [], [], []

    class WS:
        def __init__(self, batch):
            self.batch = list(batch)
        def __enter__(self):
            return self
        def __exit__(self, *a):
            return False
        def recv(self, timeout=None):
            if self.batch:
                return self.batch.pop(0)
            raise ConnectionError("dropped")

    def connect(url, open_timeout=5, additional_headers=None):
        urls.append(url)
        headers.append(additional_headers)
        if not msgs:
            raise ConnectionError("down")
        return WS(msgs.pop(0))

    class J:
        id = "j1"
        _c = type("C", (), {"api": "http://127.0.0.1:8090", "_token": "tok"})()
        drone = type("D", (), {"name": "drone1"})()

    lis = EventStream(J(), lambda s: got.append(s["id"]), connect=connect)
    lis.stop.wait = lambda s: time.sleep(0.01)   # don't wait 2 s between tries in the test
    lis.start()
    for _ in range(200):
        if len(got) == 2:
            break
        time.sleep(0.01)
    lis.stop.set()
    lis.join(2)
    assert got == ["d-1", "d-2"] and urls[0] == "ws://127.0.0.1:8090/api/v1/events?drone=drone1"
    assert headers[0] == {"Authorization": "Bearer tok"}  # never in the URL: query strings end up in access logs


def test_fence_in_the_drones_own_north_east(tmp_path):
    lat, lon, m = 45.0, 10.0, 111320.0
    k = __import__("math").cos(__import__("math").radians(lat))

    class F(Fleet):
        def request(self, method, path, body=None, timeout=30, raw=False):
            if path == "/api/v1/geofence":
                return {"fence": {"inclusion": [[lat + 100 / m, lon], [lat, lon + 50 / (m * k)], [lat - 20 / m, lon]],
                                  "exclusions": [], "max_altitude_m": 60},
                        "drones": {"drone1": {"applies": True}}}
            if path == "/api/v1/config":
                return {"geofence": {"radius_m": 300.0, "max_altitude_m": 120.0}}
            s = super().request(method, path, body, timeout, raw)
            if method == "GET":   # the drone is 3 m N, 4 m E of PX4 Home
                s["gps"] = {"lat": lat + 3 / m, "lon": lon + 4 / (m * k)}
                s["home"] = {"lat": lat, "lon": lon, "alt_amsl": 400.0, "valid": True}
            return s

    p, c = make(tmp_path, F())
    got = []

    @p.job
    def demo(job):
        got.append(job.fence())

    run(c, p, {})
    assert got == [{"inclusion": [[100.0, 0.0], [0.0, 50.0], [-20.0, 0.0]], "exclusions": [], "max_altitude": 60,
                    "radius": 300.0}]



class GpsFleet(Fleet):
    """Fleet whose drone reports a GPS position (valid unless told otherwise)."""

    def __init__(self, gps=None, **kw):
        super().__init__(**kw)
        self.gps = gps if gps is not None else {"lat": 45.0001, "lon": 10.0004, "alt_msl": 210.5, "valid": True, "hdop": 0.8}

    def request(self, method, path, body=None, timeout=30, raw=False):
        s = super().request(method, path, body, timeout, raw)
        if method == "GET" and isinstance(s, dict) and "position" in s:
            s["gps"] = dict(self.gps)
            s["position"]["heading"] = 92.0
        return s


def test_photo_is_tagged_with_gps_position(tmp_path):
    p, c = make(tmp_path, GpsFleet())

    @p.job
    def demo(job):
        job.climb(30)
        job.photo(what="roof, south side")

    run(c, p, {})
    ph = c.get("/reports/j1").json()["photos"][0]
    assert (ph["lat"], ph["lon"], ph["alt_msl"], ph["hdop"], ph["heading"]) == (45.0001, 10.0004, 210.5, 0.8, 92.0)
    assert (ph["north"], ph["east"], ph["what"]) == (3.0, 4.0, "roof, south side")


@pytest.mark.parametrize("gps", [{"lat": 45.0, "lon": 10.0, "valid": False},       # no fix: a stale last position
                                 {"lat": 0.0, "lon": 0.0, "valid": True},           # 0/0: never a real position
                                 {}])                                               # no gps block at all
def test_photo_without_a_good_fix_has_no_gps_position(tmp_path, gps):
    p, c = make(tmp_path, GpsFleet(gps=gps))

    @p.job
    def demo(job):
        job.photo()

    run(c, p, {})
    ph = c.get("/reports/j1").json()["photos"][0]
    assert ph["lat"] is None and ph["lon"] is None and ph["alt_msl"] is None
    assert ph["north"] == 3.0   # the local position is still there


def test_findings_and_the_customer_report_page(tmp_path):
    p, c = make(tmp_path, GpsFleet())

    @p.job
    def demo(job, site: str = "1200 Example Rd <test>"):
        job.climb(30)
        a = job.photo(what="NE corner")
        job.photo()
        job.finding("Lifted shingles near ridge", severity="major", photo=a["n"])
        job.finding("Gutter debris")
        with pytest.raises(ValueError):
            job.finding("x", severity="catastrophic")
        return "2 photos, 2 findings"

    run(c, p, {})
    rep = c.get("/reports/j1").json()
    assert [(f["n"], f["severity"], f["photo"]) for f in rep["findings"]] == [(1, "major", 1), (2, "note", None)]
    r = c.get("/reports/j1/report.html")
    assert r.status_code == 200 and r.headers["content-type"].startswith("text/html")
    page = r.text
    assert "Demo inspection" in page and "1200 Example Rd &lt;test&gt;" in page and "<test>" not in page
    assert "Lifted shingles near ridge" in page and page.index("Lifted shingles") < page.index("Gutter debris")
    assert "45.000100, 10.000400" in page and 'src="photos/1.jpg"' in page and "2/2" in page
    assert "<svg" in page and 'href="#photo-1"' in page
    d = c.get("/reports/j1/report.html?download=1")
    assert "attachment" in d.headers["content-disposition"] and "data:image/jpeg;base64," in d.text
    assert 'src="photos/' not in d.text
    assert c.get("/reports/nope/report.html").status_code == 404


def test_report_page_renders_an_empty_or_failed_job():
    from droneos.report import render_html
    page = render_html({"id": "x", "plugin": "inspect", "status": "failed", "photos": [], "events": []})
    assert "Inspect inspection" in page and "No photos." in page and "<svg" not in page
    page = render_html({"photos": [{"n": 1, "north": None, "east": None}], "findings": [{"what": "?", "severity": "odd"}]})
    assert "no GPS position" in page and "?" in page


@pytest.mark.parametrize("bad_state", [
    {"failsafe": True, "failsafe_reasons": ["gcs_connection_lost"], "mode": "AUTO_LOITER"},
    {"failsafe": False, "mode": "AUTO_RTL"},
    {"failsafe": False, "mode": "AUTO_LAND"},
    {"failsafe": False, "mode": "AUTO_DESCEND"},
])
def test_failsafe_state_stops_job_drone_movement_commands(tmp_path, bad_state):
    class FsFleet(Fleet):
        def __init__(self):
            super().__init__(armed=True)
            self.extra = {}

        def request(self, method, path, body=None, timeout=30, raw=False):
            if method == "POST" and path.endswith("/goto"):
                self.north, self.east = body["north"], body["east"]
            s = super().request(method, path, body, timeout, raw)
            if method == "GET" and isinstance(s, dict) and "position" in s:
                s["position"]["north"] = getattr(self, "north", 3.0)
                s["position"]["east"] = getattr(self, "east", 4.0)
                s.update(self.extra)
            return s

    f = FsFleet()
    p, c = make(tmp_path, f)

    @p.job
    def demo(job):
        for step, (n, e) in enumerate([(10.0, 0.0), (20.0, 0.0), (30.0, 0.0)]):
            job.drone.goto(n, e, wait=True)
            if step == 0:
                f.extra = dict(bad_state)
                job.state()
        job.drone.orbit(0.0, 0.0, radius=15.0)
        return "finished"

    run(c, p, {})
    assert f.posts() == ["goto"]
    assert not f.end()
    rep = c.get("/reports/j1").json()
    assert rep["status"] == "stopped"


class _FloorFleet(Fleet):
    def __init__(self, geofence_resp=None, geofence_exc=None):
        super().__init__()
        self.geofence_resp = geofence_resp
        self.geofence_exc = geofence_exc

    def request(self, method, path, body=None, timeout=30, raw=False):
        if method == "GET" and path == "/api/v1/geofence":
            if self.geofence_exc is not None:
                raise self.geofence_exc
            return self.geofence_resp
        return super().request(method, path, body, timeout, raw)


def test_floor_gate_refuses_altitude_below_cruise_floor(tmp_path):
    gf = {"fence": {"min_cruise_altitude_m": 25.0}, "drones": {"drone1": {"applies": True}}}
    p, c = make(tmp_path, _FloorFleet(geofence_resp=gf))

    @p.job
    def demo(job, altitude: float = 30.0):
        return f"flew at {altitude:g} m"

    r = run(c, p, {"altitude": 15.0})
    assert r.status_code == 422
    assert "below the site's 25 m minimum safe cruise altitude" in r.json()["detail"]


def test_floor_gate_allows_drone_fence_does_not_apply_to(tmp_path):
    gf = {"fence": {"min_cruise_altitude_m": 25.0}, "drones": {"drone1": {"applies": False}}}
    p, c = make(tmp_path, _FloorFleet(geofence_resp=gf))

    @p.job
    def demo(job, altitude: float = 30.0):
        return f"flew at {altitude:g} m"

    r = run(c, p, {"altitude": 15.0})
    assert r.status_code == 200
    assert c.get("/reports/j1").json()["status"] == "completed"


def test_floor_gate_refuses_job_when_geofence_fetch_fails(tmp_path):
    from droneos.client import DroneError

    p, c = make(tmp_path, _FloorFleet(geofence_exc=DroneError("503: fleet API unavailable", 503)))

    @p.job
    def demo(job, altitude: float = 30.0):
        return f"flew at {altitude:g} m"

    r = run(c, p, {"altitude": 30.0})
    assert r.status_code == 422
    assert "cannot verify cruise floor:" in r.json()["detail"]
    assert "503: fleet API unavailable" in r.json()["detail"]
    assert p.running == {}

    # Also fails closed if a site fence exists and the drone is missing from geofence["drones"]
    p2, c2 = make(tmp_path / "m2", _FloorFleet(geofence_resp={"fence": {"min_cruise_altitude_m": 25.0}, "drones": {}}))
    p2.job(demo)
    r2 = run(c2, p2, {"altitude": 30.0})
    assert r2.status_code == 422 and "cannot verify cruise floor:" in r2.json()["detail"]


def test_fence_for_fails_closed_on_missing_gps_or_local_position(tmp_path):
    gf = {
        "fence": {
            "inclusion": [[45.001, 10.0], [45.0, 10.001], [44.999, 10.0]],
            "exclusions": [],
            "min_cruise_altitude_m": 25.0,
            "max_altitude_m": 50.0,
        },
        "drones": {"drone1": {"applies": True}},
    }

    class BadPosFleet(_FloorFleet):
        def __init__(self, gps, pos):
            super().__init__(geofence_resp=gf)
            self._gps, self._pos = gps, pos

        def request(self, method, path, body=None, timeout=30, raw=False):
            s = super().request(method, path, body, timeout, raw)
            if method == "GET" and path.endswith("/drones/drone1"):
                s = {**s, "gps": self._gps, "position": self._pos}
            return s

    p_bad_gps, _ = make(tmp_path / "g1", BadPosFleet({"lat": 45.0, "lon": 10.0, "valid": False}, {"north": 0.0, "east": 0.0, "altitude": 0.0}))
    with pytest.raises(ValueError, match="no valid GPS"):
        p_bad_gps.fence_for("drone1")

    p_bad_local, _ = make(tmp_path / "g2", BadPosFleet({"lat": 45.0, "lon": 10.0, "valid": True}, {"north": None, "east": 0.0, "altitude": 0.0}))
    with pytest.raises(ValueError, match="no valid local position"):
        p_bad_local.fence_for("drone1")


def test_fence_for_job_fence_and_altitude_band_use_flight_area_and_drone_goto_docstring(tmp_path):
    import math
    from droneos.drone import Drone
    from droneos.plugin import Job, altitude_band

    assert "(1-8, default PX4 cruise)" in (Drone.goto.__doc__ or "")

    lat, lon, m = 1.0, 1.0, 111320.0
    k = math.cos(math.radians(lat))
    gf = {
        "fence": {
            "inclusion": [[lat + 80 / m, lon], [lat, lon + 80 / (m * k)], [lat - 80 / m, lon]],
            "exclusions": [],
            "min_cruise_altitude_m": 25.0,
            "max_altitude_m": 50.0,
            "flight_area": {
                "inclusion": [[lat + 48 / m, lon], [lat, lon + 48 / (m * k)], [lat - 48 / m, lon]],
                "exclusions": [[[lat + 20 / m, lon], [lat + 20 / m, lon + 10 / (m * k)], [lat + 10 / m, lon]]],
                "max_altitude_m": 42.0,
            },
        },
        "drones": {"drone1": {"applies": True}},
    }

    class FlightAreaFleet(_FloorFleet):
        def __init__(self):
            super().__init__(geofence_resp=gf)

        def request(self, method, path, body=None, timeout=30, raw=False):
            s = super().request(method, path, body, timeout, raw)
            if method == "GET" and path.endswith("/drones/drone1"):
                s = {**s, "gps": {"lat": lat, "lon": lon, "valid": True}, "position": {"north": 0.0, "east": 0.0, "altitude": 0.0},
                     "home": {"lat": lat, "lon": lon, "alt_amsl": 400.0, "valid": True}}
            return s

    p, _ = make(tmp_path, FlightAreaFleet())
    f = p.fence_for("drone1")
    assert f["max_altitude_m"] == 42.0
    assert f["inclusion"][0] == [48.0, 0.0]
    assert len(f["exclusions"]) == 1
    assert altitude_band(f, default_cap=40.0) == (25.0, 37.0, 37.0)
    assert altitude_band(gf["fence"], default_cap=40.0) == (25.0, 37.0, 37.0)

    job = Job(p, {"id": "jf1", "drone": "drone1", "operator": "alice"}, {})
    jf = job.fence()
    assert jf["max_altitude"] == 42.0
    assert jf["inclusion"][0] == [48.0, 0.0]
    assert len(jf["exclusions"]) == 1

    # Fallback when flight_area is absent preserves existing behavior
    legacy_fence = {"min_cruise_altitude_m": 25.0, "max_altitude_m": 50.0, "applies": True}
    assert altitude_band(legacy_fence, default_cap=40.0) == (25.0, 45.0, 40.0)

    # Job.fence() fails closed when geofence response carries an error for an applicable drone
    from droneos.client import DroneError

    err_gf = {"fence": None, "drones": {"drone1": {"applies": True}}, "error": "stored fence invalid: missing pin"}
    p_err, _ = make(tmp_path / "jerr", _FloorFleet(geofence_resp=err_gf))
    job_err = Job(p_err, {"id": "jf_err", "drone": "drone1", "operator": "alice"}, {})
    with pytest.raises(DroneError, match="cannot verify geofence"):
        job_err.fence()


def test_fence_for_uses_live_px4_limits_with_droneos_fallback(tmp_path):
    class Live(Fleet):
        def __init__(self, limits, pinned):
            super().__init__()
            self.limits, self.pinned = limits, pinned

        def request(self, method, path, body=None, timeout=30, raw=False):
            if path == "/api/v1/config":
                return {"geofence": self.pinned, "pinned": self.pinned, "live": {"drone1": self.limits}}
            s = super().request(method, path, body, timeout, raw)
            if method == "GET" and path == "/api/v1/drones/drone1":
                s["limits"] = self.limits
            return s

    pinned = {"radius_m": None, "max_altitude_m": 50.0}
    # Live PX4 limits tighter than the pins: they win
    p, _ = make(tmp_path / "a", Live({"gf_max_hor_dist": 250.0, "gf_max_ver_dist": 45.0, "mpc_xy_cruise": 8.0}, pinned))
    f = p.fence_for("drone1")
    assert f["max_altitude_m"] == 45.0 and f["radius"] == 250.0
    # PX4 limits disabled (0) or not reported: the pin, else DroneOS's own 120 m bound; no radius
    p, _ = make(tmp_path / "b", Live({"gf_max_hor_dist": 0.0, "gf_max_ver_dist": None, "mpc_xy_cruise": None}, pinned))
    f = p.fence_for("drone1")
    assert f["max_altitude_m"] == 50.0 and f["radius"] is None
    p, _ = make(tmp_path / "c", Live({"gf_max_hor_dist": None, "gf_max_ver_dist": 500.0, "mpc_xy_cruise": None},
                                     {"radius_m": None, "max_altitude_m": None}))
    assert p.fence_for("drone1")["max_altitude_m"] == 120.0
