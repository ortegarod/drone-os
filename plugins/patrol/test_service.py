# The plugin service: starting a job, routes, pause/resume, ending the job when the drone lands.
import math

from fastapi.testclient import TestClient

import service
from droneos.client import DroneError

OP = {"X-DroneOS-Operator": "alice"}
FLEET = {"X-DroneOS-Caller": "fleet-api"}


class FakeClient:
    def __init__(self):
        self.calls = []
        self.job = None

    def request(self, method, path, body=None, raw=False, timeout=30):
        self.calls.append((method, path, body))
        if method == "GET" and path == "/api/v1/geofence":
            return {"fence": None, "drones": {}}
        if method == "GET" and path == "/api/v1/config":
            return {"geofence": {"max_altitude_m": 120.0, "radius_m": 300.0}}
        if path.endswith("/patrol") and method == "POST":
            if len(body["route"]) < 2:
                raise DroneError("bad route", 422)
            return {"message": "patrol started"}
        if path.endswith("/job") and method == "GET":
            return self.job
        if path.endswith("/job") and method == "DELETE":
            return {}
        if path.startswith("/api/v1/log"):
            return []
        return {"message": "ok"}


def make(tmp_path):
    from conftest import FakeFleet
    fc, ff = FakeClient(), FakeFleet()
    app = service.create_app(client=fc, fleet=ff, reports_dir=str(tmp_path / "rep"), routes_path=tmp_path / "routes.json",
                             fetch_photo=lambda d: b"\xff\xd8x", background=False)
    return fc, ff, app, TestClient(app)


def test_routes_and_start(tmp_path):
    fc, ff, app, c = make(tmp_path)
    assert c.get("/routes").status_code == 401                       # only through the fleet API
    assert c.put("/drones/drone2/route", json={"points": [[1, 2, 3]]}, headers=OP).status_code == 422
    r = c.put("/drones/drone2/route", json={"points": [[40, 0], [40, 30.04]]}, headers=OP)
    assert r.json()["points"] == [[40.0, 0.0], [40.0, 30.0]] and r.json()["operator"] == "alice"
    job = {"id": "j1", "drone": "drone2", "operator": "alice"}
    assert c.post("/jobs", json={"job": job, "args": {}}).status_code == 403   # fleet API only
    r = c.post("/jobs", json={"job": job, "args": {"altitude": 50, "loops": 2, "speed": 6}}, headers=FLEET)
    assert r.status_code == 200, r.text
    assert fc.calls[-1] == ("POST", "/api/v1/drones/drone2/patrol", {"route": [[40.0, 0.0], [40.0, 30.0]], "altitude": 50.0, "loops": 2, "speed": 6})
    rid = r.json()["links"]["report"]
    assert c.get(f"/reports/{rid}", headers=OP).json()["job"] == "j1"
    # no route -> refused
    job3 = {"id": "j3", "drone": "drone3", "operator": "alice"}
    assert c.post("/jobs", json={"job": job3, "args": {}}, headers=FLEET).status_code == 422


def test_landing_ends_the_job(tmp_path):
    fc, ff, app, c = make(tmp_path)
    job = {"id": "j1", "drone": "drone2", "operator": "alice"}
    c.post("/jobs", json={"job": job, "args": {"route": [[10, 0], [10, 10]]}}, headers=FLEET)
    rec = app.state.recorder
    ff.status = {"mission_valid": True, "current_item": 0}
    rec.tick()
    ff.states["drone2"].update(local_x=10.0, local_y=0.0); ff.status["current_item"] = 1; rec.tick()
    ff.states["drone2"].update(local_x=10.0, local_y=10.0); ff.status["current_item"] = 2; rec.tick()
    ff.states["drone2"].update(arming_state="DISARMED", local_x=0.0, local_y=0.0, local_z=0.0); rec.tick()
    method, path, body = fc.calls[-1]
    assert (method, path) == ("DELETE", "/api/v1/drones/drone2/job") and body["id"] == "j1" and body["result"] == "completed"


def test_pause_needs_a_patrol_job(tmp_path):
    fc, ff, app, c = make(tmp_path)
    assert c.post("/drones/drone2/pause", headers=OP).status_code == 409
    fc.job = {"id": "j1", "plugin": "patrol"}
    assert c.post("/drones/drone2/pause", headers=OP).status_code == 200
    assert fc.calls[-1][:2] == ("POST", "/api/v1/drones/drone2/patrol_pause")


def test_px4_events_go_into_the_report(tmp_path):
    fc, ff, app, c = make(tmp_path)
    c.post("/jobs", json={"job": {"id": "j1", "drone": "drone2", "operator": "alice"}, "args": {"route": [[10, 0], [10, 10]]}}, headers=FLEET)
    app.state.on_event({"operator": "px4", "drone": "drone2", "command": "mode_completed", "message": "PX4: takeoff finished"})
    app.state.on_event({"operator": "px4", "drone": "drone1", "command": "mode_completed", "message": "other drone"})
    rid = app.state.recorder.list("drone2")[0]["id"]
    whats = [e["what"] for e in app.state.recorder.get(rid)["events"]]
    assert "PX4: takeoff finished" in whats and "other drone" not in whats


def test_altitude_defaults_and_bounds_from_fence_band(tmp_path):
    fc, ff, app, c = make(tmp_path)
    orig_req = fc.request

    def fenced_req(method, path, body=None, raw=False, timeout=30):
        if method == "GET" and path == "/api/v1/geofence":
            return {
                "fence": {"min_cruise_altitude_m": 25.0, "max_altitude_m": 50.0},
                "drones": {"drone2": {"applies": True}},
            }
        if method == "GET" and path == "/api/v1/config":
            return {"geofence": {"max_altitude_m": 50.0, "radius_m": 300.0}}
        return orig_req(method, path, body=body, raw=raw, timeout=timeout)

    fc.request = fenced_req
    job = {"id": "jb1", "drone": "drone2", "operator": "alice"}
    route = [[10, 0], [10, 10]]
    assert c.post("/jobs", json={"job": job, "args": {"route": route, "altitude": 20}}, headers=FLEET).status_code == 422
    assert c.post("/jobs", json={"job": job, "args": {"route": route, "altitude": 46}}, headers=FLEET).status_code == 422
    r_ok = c.post("/jobs", json={"job": job, "args": {"route": route}}, headers=FLEET)
    assert r_ok.status_code == 200, r_ok.text
    patrol_posts = [b for m, p, b in fc.calls if m == "POST" and p.endswith("/patrol")]
    assert len(patrol_posts) == 1 and 25.0 <= patrol_posts[0]["altitude"] <= 45.0


def test_ui_speed_max_matches_bvlos_release_pin(tmp_path):
    import json
    import re
    from pathlib import Path

    _, _, _, c = make(tmp_path)
    ui_js = c.get("/ui/job.js").text
    m = re.search(r"num\(\s*speed\s*,\s*setSpeed\s*,\s*[\d.]+\s*,\s*([\d.]+)", ui_js)
    assert m is not None
    speed_max = float(m.group(1))
    assert speed_max == 8.0

    release = json.loads((Path(__file__).resolve().parents[2] / "config" / "bvlos_release.json").read_text(encoding="utf-8"))
    pin = release["px4_params"]["MPC_XY_VEL_MAX"]
    want = float(pin["max"] if isinstance(pin, dict) else pin)
    assert speed_max == want


def test_patrol_and_ui_use_flight_area_ceiling_when_present(tmp_path):
    fc, ff, app, c = make(tmp_path)
    orig_req = fc.request

    def fa_req(method, path, body=None, raw=False, timeout=30):
        if method == "GET" and path == "/api/v1/geofence":
            return {
                "fence": {
                    "min_cruise_altitude_m": 25.0,
                    "max_altitude_m": 50.0,
                    "flight_area": {"inclusion": [], "exclusions": [], "max_altitude_m": 42.0},
                },
                "drones": {"drone2": {"applies": True}},
            }
        return orig_req(method, path, body=body, raw=raw, timeout=timeout)

    fc.request = fa_req
    job = {"id": "jb_fa", "drone": "drone2", "operator": "alice"}
    route = [[10, 0], [10, 10]]
    r_ceil = c.post("/jobs", json={"job": job, "args": {"route": route, "altitude": 40}}, headers=FLEET)
    assert r_ceil.status_code == 422 and "37" in r_ceil.json()["detail"]
    assert "f.flight_area" in c.get("/ui/job.js").text


def test_start_refused_without_home(tmp_path):
    fc, ff, app, c = make(tmp_path)
    ff.states["drone2"]["home_valid"] = False
    job = {"id": "jh", "drone": "drone2", "operator": "alice"}
    r = c.post("/jobs", json={"job": job, "args": {"route": [[10, 0], [10, 10]]}}, headers=FLEET)
    assert r.status_code == 422 and "PX4 Home is not known" in r.json()["detail"]
    assert not [x for x in fc.calls if x[1].endswith("/patrol")]


def test_api_snapshot_passes_the_api_home_not_a_height():
    class C:
        def request(self, method, path, body=None, raw=False, timeout=30):
            return {"online": True, "raw": {"local_z": -5.0}, "home": {"lat": None, "lon": None, "valid": False}}
    raw, online, home = service.ApiFleet(C()).snapshot("drone2")
    assert online and home == {"lat": None, "lon": None, "valid": False}


def test_report_positions_are_from_px4_home(tmp_path):
    fc, ff, app, c = make(tmp_path)
    # PX4 Home 20 m north, 5 m west and 1.2 m below the EKF origin
    ff.states["drone2"].update(home_x=20.0, home_y=-5.0, home_z=-1.2, local_x=30.0, local_y=-5.0, local_z=-16.2)
    job = {"id": "jp", "drone": "drone2", "operator": "alice"}
    c.post("/jobs", json={"job": job, "args": {"route": [[10, 0], [10, 10]]}}, headers=FLEET)
    rec = app.state.recorder
    ff.status = {"mission_valid": True, "current_item": 1}
    rec.tick()
    rid = rec.list(limit=1)[0]["id"]
    pt = rec.get(rid)["points"][0]
    assert (pt["north"], pt["east"], pt["altitude"]) == (10.0, 0.0, 15.0) and pt["status"] == "reached"
    ff.states["drone2"]["home_valid"] = False
    ff.states["drone2"].update(arming_state="DISARMED", local_z=0.0)
    rec.tick()
    rep = rec.get(rid)
    assert rep["landed"]["north"] is None and rep["landed"]["altitude"] is None
    assert "position from Home unknown" in rep["summary"]


def test_event_stream_sends_the_token_in_a_header_not_the_url(tmp_path, monkeypatch):
    """A ?token= query string ends up in the fleet API's access log."""
    import websockets

    fc, _, app, _ = make(tmp_path)
    fc.api, fc._token = "http://127.0.0.1:8090", "s3cret-plugin-token"
    seen = []

    class WS:
        def __aiter__(self):
            return self

        async def __anext__(self):
            raise StopAsyncIteration

    class Conn:
        async def __aenter__(self):
            app.state.stop.set()
            return WS()

        async def __aexit__(self, *a):
            return False

    def connect(url, **kw):
        seen.append((url, kw))
        return Conn()

    monkeypatch.setattr(websockets, "connect", connect)
    app.state.listen()
    url, kw = seen[0]
    assert url == "ws://127.0.0.1:8090/api/v1/events" and "s3cret" not in url
    headers = kw.get("additional_headers") or kw.get("extra_headers")
    assert headers == {"Authorization": "Bearer s3cret-plugin-token"}


LAT0, LON0 = 32.0, -97.0
M_EAST = 1.0 / (111320.0 * math.cos(math.radians(LAT0)))   # 1 m east, in degrees of longitude


def homes(ff, **east_m):
    """Put each drone on the ground at a Home lat/lon `east_m` metres east of LAT0/LON0."""
    for d, e in east_m.items():
        ff.states[d] = {"arming_state": "DISARMED", "nav_state": "POSCTL", "local_x": 0.0, "local_y": 0.0,
                        "local_z": 0.0, "home_lat": LAT0, "home_lon": LON0 + e * M_EAST}


def test_patrol_crossing_a_running_patrol_at_its_altitude_is_refused(tmp_path):
    # The SITL collision: drone3 (Home 4 m east of drone1's) flew this 4-point patrol at 30 m and drone1 was
    # given [[20, 0], [20, 20]] at 30 m; drone3's first leg ran through drone1's last point and they collided.
    fc, ff, app, c = make(tmp_path)
    homes(ff, drone1=0.0, drone3=4.0)
    r3 = c.post("/jobs", json={"job": {"id": "j3", "drone": "drone3", "operator": "alice"},
                               "args": {"route": [[20, 20], [20, -20], [-20, -20], [-20, 20]], "altitude": 30}},
                headers=FLEET)
    assert r3.status_code == 200, r3.text
    job1 = {"id": "j1", "drone": "drone1", "operator": "alice"}
    r1 = c.post("/jobs", json={"job": job1, "args": {"route": [[20, 0], [20, 20]], "altitude": 30}}, headers=FLEET)
    assert r1.status_code == 409, r1.text
    why = r1.json()["detail"]
    assert "drone3's running patrol at 30 m" in why and "passes 0.0 m" in why and "10 m above or below" in why
    assert not any(p == "/api/v1/drones/drone1/patrol" for _, p, _ in fc.calls)   # never sent to the drone
    # Within 10 m of altitude it still conflicts; 10 m apart it doesn't.
    assert c.post("/jobs", json={"job": job1, "args": {"route": [[20, 0], [20, 20]], "altitude": 39}},
                  headers=FLEET).status_code == 409
    r1 = c.post("/jobs", json={"job": job1, "args": {"route": [[20, 0], [20, 20]], "altitude": 40}}, headers=FLEET)
    assert r1.status_code == 200, r1.text


def test_patrol_separation_counts_homes_far_apart_and_patrols_still_taking_off(tmp_path):
    fc, ff, app, c = make(tmp_path)
    homes(ff, drone1=0.0, drone2=400.0, drone3=4.0)
    job2 = {"id": "j2", "drone": "drone2", "operator": "alice"}
    # drone2's Home is 400 m east: the same metres-from-Home route is far from drone1's, so both fly at 30 m.
    app.state.starting["drone1"] = ([[20, 0], [20, 20]], 30.0, 1)          # drone1 still climbing to 30 m
    assert c.post("/jobs", json={"job": job2, "args": {"route": [[20, 0], [20, 20]], "altitude": 30}},
                  headers=FLEET).status_code == 200
    # drone3 is next to drone1: refused while drone1's start is still in progress, not only once it runs.
    r = c.post("/jobs", json={"job": {"id": "j3", "drone": "drone3", "operator": "alice"},
                              "args": {"route": [[-20, 4], [-20, 30]], "altitude": 30}}, headers=FLEET)
    assert r.status_code == 409 and "drone1's running patrol" in r.json()["detail"], r.text


def test_patrol_next_to_one_with_unknown_home_is_refused(tmp_path):
    fc, ff, app, c = make(tmp_path)
    homes(ff, drone1=0.0, drone3=4.0)
    ff.states["drone3"]["home_lat"] = None
    app.state.starting["drone3"] = ([[20, 0], [20, 20]], 30.0, 1)
    r = c.post("/jobs", json={"job": {"id": "j1", "drone": "drone1", "operator": "alice"},
                              "args": {"route": [[-20, 0], [-20, -20]], "altitude": 30}}, headers=FLEET)
    assert r.status_code == 409 and "drone3's Home position is unknown" in r.json()["detail"], r.text
