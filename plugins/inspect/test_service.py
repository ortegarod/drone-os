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
            lat = 32.3885 + self.north / 111320.0
            lon = -97.3078 + self.east / (111320.0 * math.cos(math.radians(32.3885)))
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
    # Safe height >= 45 m (trees reach ~40 m)
    r_low = c.post("/jobs", json={"job": job, "args": {"north": 40, "east": 0, "size": "60x40", "altitude": 40}}, headers=FLEET)
    assert r_low.status_code == 422 and "altitude" in r_low.json()["detail"]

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
        ({"outline": [[0, 0], [500, 0], [500, 20]]}, "within 290 m"),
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
    # Area right near the 290 m limit: drone stations must stay <= 290 m from home
    poly = [[240, -15], [280, -15], [280, 15], [240, 15]]
    lanes = service.plan_survey(poly, altitude=50.0, step_m=20.0)
    assert lanes
    for ln in lanes:
        for st in ln["stations"]:
            dn, de = st["drone"]
            assert math.hypot(dn, de) <= service.GEOFENCE_M + 1e-6


@pytest.mark.parametrize("spec,expected", [
    (50, [50.0, 50.0]),
    ("60x40", [60.0, 40.0]),
    ("60,40", [60.0, 40.0]),
    ([70, 35], [70.0, 35.0]),
])
def test_area_size_parsing(spec, expected):
    assert service.area_size(spec) == expected
