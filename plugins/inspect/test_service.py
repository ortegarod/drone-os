import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(__file__))

import pytest  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402

import service  # noqa: E402

FLEET = {"X-DroneOS-Caller": "fleet-api"}


class FakeClient:
    api, _token = "http://fleet", "t"

    def __init__(self, fence=None):
        self.calls = []
        self.alt = 0.0
        self.north = 1.0
        self.east = 2.0
        self.heading = 0.0
        self.fence = fence

    def request(self, method, path, body=None, timeout=30, raw=False):
        self.calls.append((method, path, body))
        if method == "GET" and path == "/api/v1/geofence":
            if self.fence:
                return self.fence
            return {"fence": None, "drones": {"drone1": {"applies": False}}}
        if method == "GET" and path == "/api/v1/config":
            return {"geofence": {"radius_m": 300.0, "max_altitude_m": 120.0}}
        if method == "GET":
            lat = 47.397742 + self.north / 111320.0
            lon = 8.545594 + self.east / (111320.0 * math.cos(math.radians(47.397742)))
            return {
                "armed": self.alt > 0,
                "online": True,
                "position": {"altitude": self.alt, "north": self.north, "east": self.east, "heading": self.heading},
                "gps": {"lat": lat, "lon": lon, "alt_msl": 245.0 + self.alt, "valid": True, "hdop": 0.7},
            }
        if path.endswith("/takeoff"):
            self.alt = body["altitude"]
        elif path.endswith("/goto"):
            self.north, self.east = body["north"], body["east"]
            if body.get("altitude") is not None:
                self.alt = body["altitude"]
            if body.get("heading") is not None:
                self.heading = body["heading"]
        return {"message": path.rsplit("/", 1)[-1] + " ok"}


def setup(tmp_path, sleep=lambda job, s: None, fence=None):
    fc = FakeClient(fence=fence)
    service.plugin.configure(client=fc, reports=tmp_path, fetch_photo=lambda d: b"\xff\xd8x", sleep=sleep)
    return fc, TestClient(service.app)


def wait(jid):
    service.plugin.running[jid][1].join(5)


def test_inspection_job(tmp_path):
    fc, c = setup(tmp_path)
    job = {"id": "j1", "drone": "drone1", "operator": "alice"}
    r = c.post("/jobs", json={"job": job, "args": {"north": 10}}, headers=FLEET)
    assert r.status_code == 422 and "east is required" in r.json()["detail"]
    assert c.post("/jobs", json={"job": job, "args": {"north": 10, "east": 5, "radius": 500}}, headers=FLEET).status_code == 422
    assert c.post("/jobs", json={"job": job, "args": {"north": 10, "east": 5}}).status_code == 403
    r = c.post("/jobs", json={"job": job, "args": {"north": 10, "east": "5", "minutes": 0.2}}, headers=FLEET)
    assert r.status_code == 200, r.text
    assert r.json()["text"] == "circle N10 E5, r 20 m, 0.2 min"
    wait("j1")
    cmds = [p.rsplit("/", 1)[-1] for m, p, b in fc.calls if m == "POST"]
    assert cmds[:2] == ["takeoff", "orbit"] and cmds[-1] == "return_home"
    end = [b for m, p, b in fc.calls if m == "DELETE"][0]
    assert end["id"] == "j1" and end["result"] == "completed"
    rep = c.get("/reports/j1").json()
    assert rep["status"] == "completed" and len(rep["photos"]) >= 1
    assert c.get("/reports/j1/photos/1.jpg").content.startswith(b"\xff\xd8")
    assert c.get("/ui/job.js").text.startswith("// Inspect plugin UI")


def test_stopped_job_does_not_end_itself(tmp_path):
    fc, c = setup(tmp_path, sleep=lambda job, s: job.stopped.wait(0.05))
    c.post("/jobs", json={"job": {"id": "j2", "drone": "drone1"}, "args": {"north": 0, "east": 0, "minutes": 5}}, headers=FLEET)
    time.sleep(0.2)
    c.post("/jobs/j2/stopped", json={"reason": "bob: return home"}, headers=FLEET)
    wait("j2")
    assert c.get("/reports/j2").json()["status"] == "stopped"
    assert not [1 for m, p, b in fc.calls if m == "DELETE"]
    assert not [1 for m, p, b in fc.calls if p.endswith("/return_home")]


def test_survey_center_and_size_covers_area_with_45deg_camera(tmp_path):
    fc, c = setup(tmp_path)
    job = {"id": "s1", "drone": "drone1", "operator": "alice"}
    # Without a site fence floor, minimum operating altitude is 2 m and ceiling - 5 m is 115 m
    r_low = c.post("/jobs", json={"job": job, "args": {"north": 40, "east": 0, "size": "60x40", "altitude": 1}}, headers=FLEET)
    assert r_low.status_code == 422 and "2-115" in r_low.json()["detail"]

    r = c.post("/jobs", json={
        "job": job,
        "args": {
            "north": 40,
            "east": 0,
            "size": "60x40",
            "altitude": 50,
            "photo_every_m": 15,
            "speed": 4,
            "title": "Warehouse Roof Survey",
            "site": "Building 4 - North Lot",
        },
    }, headers=FLEET)
    assert r.status_code == 200, r.text
    assert "survey Building 4 - North Lot" in r.json()["text"]
    wait("s1")

    cmds = [p.rsplit("/", 1)[-1] for m, p, b in fc.calls if m == "POST"]
    assert cmds[0] == "takeoff" and cmds[-1] == "return_home" and "goto" in cmds
    gotos = [b for m, p, b in fc.calls if m == "POST" and p.endswith("/goto")]
    assert all(g["altitude"] >= 45 for g in gotos)

    rep = c.get("/reports/s1").json()
    assert rep["status"] == "completed"
    assert rep["mode"] == "survey"
    assert rep["title"] == "Warehouse Roof Survey"
    assert rep["site"] == "Building 4 - North Lot"
    photos = rep["photos"]
    # 60 m long (every 15 m -> 5 stations/pass) x 2 passes across 40 m = 10 photos
    assert len(photos) == 10
    # Alternating headings along the 60 m N-S axis (0 deg then 180 deg)
    headings = {round(p["heading"]) for p in photos}
    assert headings == {0, 180}

    # Verify 45-deg-down camera optical center (drone_pos + alt * heading_vec) covers [10..70] N x [-20..20] E
    ground_pts = []
    for p in photos:
        rad = math.radians(p["heading"])
        gn = p["north"] + p["altitude"] * math.cos(rad)
        ge = p["east"] + p["altitude"] * math.sin(rad)
        ground_pts.append((gn, ge))
        assert 9.5 <= gn <= 70.5 and -20.5 <= ge <= 20.5
        assert p["lat"] is not None and p["lon"] is not None

    # Along-pass photo spacing is <= 15 m
    pass1 = [p for p in photos if p["pass_num"] == 1]
    for a, b in zip(pass1, pass1[1:]):
        d = math.dist((a["north"], a["east"]), (b["north"], b["east"]))
        assert d <= 15.1

    # Customer HTML report includes custom title, site, embedded SVG map, and GPS links
    html = c.get("/reports/s1/report.html").text
    assert "Warehouse Roof Survey" in html
    assert "Building 4 - North Lot" in html
    assert "10/10" in html


def test_survey_polygon_outline_and_validation(tmp_path):
    fc, c = setup(tmp_path)
    job = {"id": "s2", "drone": "drone1", "operator": "alice"}
    # Bad outlines refused with 422
    for bad, why in [
        ({"outline": [[0, 0], [10, 0]]}, "3-50 corner points"),
        ({"outline": [[0, 0], [500, 0], [500, 20]]}, "within 290 m of PX4 Home"),
        ({"outline": [[0, 0], [40, 40], [40, 0], [0, 40]]}, "must not cross"),
        ({"outline": [[0, 0], [30, 0], [30, 30]], "size": 40}, "not both"),
        ({"mode": "survey", "north": 20, "east": 10}, "outline or size"),
    ]:
        r = c.post("/jobs", json={"job": job, "args": bad}, headers=FLEET)
        assert r.status_code == 422 and why in r.json()["detail"], (bad, r.text)

    # Concave L-shaped roof outline via CLI string syntax
    outline_str = "10,-20 60,-20 60,0 35,0 35,25 10,25"
    r = c.post("/jobs", json={
        "job": job,
        "args": {"outline": outline_str, "altitude": 48, "photo_every_m": 12, "title": "L-Wing Roof"},
    }, headers=FLEET)
    assert r.status_code == 200, r.text
    wait("s2")
    rep = c.get("/reports/s2").json()
    assert rep["status"] == "completed"
    assert len(rep["outline"]) == 6
    assert len(rep["photos"]) >= 6


def test_camera_standoff_clamped_inside_geofence():
    # Area right near the 290 m limit: drone stations must stay <= 290 m from PX4 Home
    poly = [[240, -15], [280, -15], [280, 15], [240, 15]]
    lanes = service.plan_survey(poly, altitude=50.0, step_m=20.0, fence={"radius": 300.0})   # GF_MAX_HOR_DIST pin
    assert lanes
    for ln in lanes:
        for st in ln["stations"]:
            dn, de = st["drone"]
            assert math.hypot(dn, de) <= 300.0 - service.RADIUS_MARGIN_M + 1e-6


@pytest.mark.parametrize("spec,expected", [
    (50, [50.0, 50.0]),
    ("60x40", [60.0, 40.0]),
    ("60,40", [60.0, 40.0]),
    ([70, 35], [70.0, 35.0]),
])
def test_area_size_parsing(spec, expected):
    assert service.area_size(spec) == expected


def test_survey_stops_without_next_goto_when_state_flips_to_failsafe(tmp_path):
    fc, c = setup(tmp_path)
    gotos_seen = 0
    orig_request = fc.request

    def request_with_mid_loop_failsafe(method, path, body=None, timeout=30, raw=False):
        nonlocal gotos_seen
        if method == "POST" and path.endswith("/goto"):
            gotos_seen += 1
        res = orig_request(method, path, body, timeout=timeout, raw=raw)
        if method == "GET" and path.endswith("/drones/drone1") and gotos_seen >= 1:
            res = {**res, "failsafe": True, "failsafe_reasons": ["gcs_connection_lost"], "mode": "AUTO_RTL"}
        return res

    fc.request = request_with_mid_loop_failsafe
    r = c.post("/jobs", json={
        "job": {"id": "s_fs", "drone": "drone1", "operator": "alice"},
        "args": {"north": 40, "east": 0, "size": "60x40", "altitude": 50, "photo_every_m": 15},
    }, headers=FLEET)
    assert r.status_code == 200
    wait("s_fs")
    cmds = [p.rsplit("/", 1)[-1] for m, p, b in fc.calls if m == "POST"]
    assert cmds == ["takeoff", "goto"]
    assert not [1 for m, p, b in fc.calls if m == "DELETE"]
    assert c.get("/reports/s_fs").json()["status"] == "stopped"


def _ne_to_latlon(n, e, home=(47.397742, 8.545594)):
    return [home[0] + n / 111320.0, home[1] + e / (111320.0 * math.cos(math.radians(home[0])))]


def _fence_resp(inc_ne, exc_ne=(), floor_m=25.0, ceil_m=50.0, applies=True):
    return {
        "fence": {
            "inclusion": [_ne_to_latlon(n, e) for n, e in inc_ne],
            "exclusions": [[_ne_to_latlon(n, e) for n, e in poly] for poly in exc_ne],
            "min_cruise_altitude_m": floor_m,
            "max_altitude_m": ceil_m,
            "rtl_return_alt_m": 30.0,
            "rally_points": [],
        },
        "drones": {"drone1": {"applies": applies, "onboard": True}},
    }


def test_altitude_band_from_fence_floor_and_ceiling_margin(tmp_path):
    box_150 = [[-150, -150], [150, -150], [150, 150], [-150, 150]]
    fc, c = setup(tmp_path, fence=_fence_resp(box_150, floor_m=25.0, ceil_m=50.0))

    # Below 25 m floor -> 422 naming the 25-45 m band
    r_low = c.post("/jobs", json={
        "job": {"id": "b_low", "drone": "drone1", "operator": "alice"},
        "args": {"north": 30, "east": 0, "size": "20x20", "altitude": 20},
    }, headers=FLEET)
    assert r_low.status_code == 422 and "25" in r_low.json()["detail"] and "45" in r_low.json()["detail"]

    # Above 50 - 5 = 45 m ceiling margin -> 422 naming the 25-45 m band
    r_high = c.post("/jobs", json={
        "job": {"id": "b_high", "drone": "drone1", "operator": "alice"},
        "args": {"north": 30, "east": 0, "size": "20x20", "altitude": 46},
    }, headers=FLEET)
    assert r_high.status_code == 422 and "25" in r_high.json()["detail"] and "45" in r_high.json()["detail"]

    # Altitude 30 m inside band -> accepted
    r_ok = c.post("/jobs", json={
        "job": {"id": "b_30", "drone": "drone1", "operator": "alice"},
        "args": {"north": 30, "east": 0, "size": "20x20", "altitude": 30},
    }, headers=FLEET)
    assert r_ok.status_code == 200, r_ok.text
    assert "at 30 m" in r_ok.json()["text"]
    wait("b_30")
    assert c.get("/reports/b_30").json()["args"]["altitude"] == 30.0

    # Omitted altitude -> defaults to min(40, max) = 40 m
    r_def = c.post("/jobs", json={
        "job": {"id": "b_def", "drone": "drone1", "operator": "alice"},
        "args": {"north": 30, "east": 0, "size": "20x20"},
    }, headers=FLEET)
    assert r_def.status_code == 200, r_def.text
    assert "at 40 m" in r_def.json()["text"]
    wait("b_def")
    assert c.get("/reports/b_def").json()["args"]["altitude"] == 40.0

    ui_js = c.get("/ui/job.js").text
    assert "trees" not in ui_js.lower()
    assert "num(alt, setAlt, 45, 120)" not in ui_js


def test_survey_respects_fence_inclusion_exclusions_and_disallowed_stations(tmp_path):
    inc = [[-20, -50], [80, -50], [80, 50], [-20, 50]]
    exc = [[25, -10], [35, -10], [35, 10], [25, 10]]
    _, c = setup(tmp_path, fence=_fence_resp(inc, exc_ne=[exc], floor_m=25.0, ceil_m=60.0))

    # 1) Outline leaving the inclusion polygon -> 422
    r_out = c.post("/jobs", json={
        "job": {"id": "f_out", "drone": "drone1", "operator": "alice"},
        "args": {"north": 70, "east": 0, "size": "30x20", "altitude": 45},
    }, headers=FLEET)
    assert r_out.status_code == 422 and "geofence" in r_out.json()["detail"]
    if "f_out" in service.plugin.running:
        wait("f_out")

    # 2) Outline edge crossing an exclusion polygon -> 422
    r_exc = c.post("/jobs", json={
        "job": {"id": "f_exc", "drone": "drone1", "operator": "alice"},
        "args": {"outline": [[15, -5], [45, -5], [45, 5], [15, 5]], "altitude": 45},
    }, headers=FLEET)
    assert r_exc.status_code == 422 and ("no-fly" in r_exc.json()["detail"] or "exclusion" in r_exc.json()["detail"])

    # 3) Outline corners/edges inside inclusion and outside exclusion, but every station's standoff & target disallowed -> 422
    tight_inc = [[-10, -17], [36, -17], [36, 17], [-10, 17]]
    inner_exc = [[8, -14], [32, -14], [32, 14], [8, 14]]
    assert service.plan_survey(
        [[6, -15], [34, -15], [34, 15], [6, 15]],
        altitude=45.0, step_m=15.0, lane_spacing=30.0,
        fence={"inclusion": tight_inc, "exclusions": [inner_exc], "radius": 300.0},
    ) == []
    _, c_none = setup(tmp_path / "none", fence=_fence_resp(tight_inc, exc_ne=[inner_exc], floor_m=25.0, ceil_m=60.0))
    r_none = c_none.post("/jobs", json={
        "job": {"id": "f_none", "drone": "drone1", "operator": "alice"},
        "args": {"outline": [[6, -15], [34, -15], [34, 15], [6, 15]], "altitude": 45, "lane_spacing": 30, "photo_every_m": 15},
    }, headers=FLEET)
    assert r_none.status_code == 422 and "station" in r_none.json()["detail"]


def test_survey_ignores_circle_photo_every_seconds(tmp_path):
    _, c = setup(tmp_path)
    r = c.post("/jobs", json={
        "job": {"id": "s_pe", "drone": "drone1", "operator": "alice"},
        "args": {"north": 40, "east": 0, "size": "60x40", "altitude": 45, "photo_every": 5},
    }, headers=FLEET)
    assert r.status_code == 200, r.text
    wait("s_pe")
    rep = c.get("/reports/s_pe").json()
    assert rep["photo_every_m"] == 15.0
    assert len(rep["photos"]) == 10


def test_inspect_and_ui_use_flight_area_ceiling_when_present(tmp_path):
    box_150 = [[-150, -150], [150, -150], [150, 150], [-150, 150]]
    resp = _fence_resp(box_150, floor_m=25.0, ceil_m=50.0)
    resp["fence"]["flight_area"] = {
        "inclusion": [_ne_to_latlon(n, e) for n, e in [[-118, -118], [118, -118], [118, 118], [-118, 118]]],
        "exclusions": [],
        "max_altitude_m": 42.0,
    }
    _, c = setup(tmp_path, fence=resp)
    # 40 m is below raw 50 - 5 = 45 m, but above flight-area 42 - 5 = 37 m -> 422
    r_high = c.post("/jobs", json={
        "job": {"id": "fa_hi", "drone": "drone1", "operator": "alice"},
        "args": {"north": 30, "east": 0, "size": "20x20", "altitude": 40},
    }, headers=FLEET)
    assert r_high.status_code == 422 and "37" in r_high.json()["detail"]
    assert service.altitude_band(resp["fence"]) == (25.0, 37.0, 37.0)
    assert "f.flight_area" in c.get("/ui/job.js").text


def _with_radius(fc, radius_m):
    fc.request_orig = fc.request

    def req(method, path, body=None, timeout=30, raw=False):
        if method == "GET" and path == "/api/v1/config":
            return {"geofence": {"radius_m": radius_m, "max_altitude_m": 120.0}}
        return fc.request_orig(method, path, body, timeout, raw)
    fc.request = req


@pytest.mark.parametrize("radius_m", [None, 0.0])
def test_no_distance_limit_when_the_release_pins_none(tmp_path, radius_m):
    # PX4's GF_MAX_HOR_DIST default 0 = no cylinder around Home: jobs plan without a distance limit.
    assert service.max_from_home({"radius": radius_m}) == math.inf
    far = [[400, -15], [440, -15], [440, 15], [400, 15]]
    lanes = service.plan_survey(far, altitude=30.0, step_m=20.0, fence={"radius": radius_m})
    assert lanes and max(math.hypot(*st["drone"]) for ln in lanes for st in ln["stations"]) > 300.0
    fc, c = setup(tmp_path)
    _with_radius(fc, radius_m)
    jobs = ({"north": 350, "east": 5, "minutes": 0.2}, {"outline": far, "altitude": 30})
    for i, args in enumerate(jobs):
        jid = f"nr{i}"
        r = c.post("/jobs", json={"job": {"id": jid, "drone": "drone1", "operator": "alice"}, "args": args},
                   headers=FLEET)
        assert r.status_code == 200, r.text
        wait(jid)
        assert c.get(f"/reports/{jid}").json()["status"] == "completed"


def test_distance_limit_applied_when_the_release_pins_one(tmp_path):
    assert service.max_from_home({"radius": 300.0}) == 300.0 - service.RADIUS_MARGIN_M
    with pytest.raises(ValueError, match="GF_MAX_HOR_DIST"):
        service.max_from_home({"radius": 5.0})
    fc, c = setup(tmp_path)
    _with_radius(fc, 300.0)
    for i, (args, msg) in enumerate((
        ({"north": 280, "east": 5}, "within 290 m of PX4 Home"),
        ({"outline": [[400, -15], [440, -15], [440, 15], [400, 15]]}, "within 290 m of PX4 Home"),
    )):
        r = c.post("/jobs", json={"job": {"id": f"lim{i}", "drone": "drone1", "operator": "alice"}, "args": args},
                   headers=FLEET)
        assert r.status_code == 422 and msg in r.json()["detail"], r.text
