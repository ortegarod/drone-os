"""Cruise floor for every job + the onboard landing-spot check as the fleet API shows it: status, pilot alerts from
its events, overrides sent to the drone, and the pilot `land` advice. The check itself runs on the drone
(src/drone_landing); the fleet API flies nothing for it."""

import os
import re
from pathlib import Path

os.environ["FLEET_API_NO_AUTOSTART"] = "1"

import pytest
from fastapi.testclient import TestClient

import app as appmod
import geofence as geomod
from test_app import FakeFleet, FakePlugins, SITE, _square, _ll

ADMIN = {"Authorization": "Bearer tr"}
PILOT = {"Authorization": "Bearer ta"}


@pytest.fixture
def site(tmp_path):
    f = FakeFleet()
    f.plugins = FakePlugins()
    for n in ("drone1", "drone2"):
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon)
    f.publish_geofence = lambda n, m: None
    f.geofence_status = lambda n: None
    f.on_traffic_onboard = f.on_traffic_status = f.on_traffic_avoidance = None
    f.lz = {}
    f.lz_status = lambda n: f.lz.get(n)
    a = appmod.create_app(fleet=f, tokens={"tr": "alice", "ta": "bob", "tp": "patrol"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "c.json", jobs_path=tmp_path / "j.json", admins="alice",
                          plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=tmp_path / "g.json")
    a.state.traffic.enabled = False
    c = TestClient(a)
    # drone1 home is at N1 E2 from SITE; R1 40 m north of it
    body = {"inclusion": _square(100), "max_altitude_m": 50, "min_cruise_altitude_m": 25, "rtl_return_alt_m": 30,
            "rally_points": [{"name": "R1", "lat": _ll(41, 2)[0], "lon": _ll(41, 2)[1], "alt_m": 0.0}]}
    armed2 = f.states["drone2"]["arming_state"]
    f.states["drone2"]["arming_state"] = "DISARMED"          # fences change on the ground only
    assert c.put("/api/v1/geofence", json=body, headers=ADMIN).status_code == 200
    f.states["drone2"]["arming_state"] = armed2
    return f, c, a


def pos(f, n, e, z, **kw):
    lat, lon = geomod.to_latlon(SITE, n, e)
    f.states["drone1"].update(local_x=n, local_y=e, local_z=z, latitude=lat, longitude=lon, **kw)


def log(c):
    return c.get("/api/v1/log", headers=ADMIN).json()


@pytest.mark.parametrize("args", [{"altitude": 15}, {"look_altitude": 10, "altitude": 50}, {"transit_altitude": 20}])
def test_job_start_below_floor_refused(site, args):
    f, c, a = site
    r = c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol", "args": args}, headers=PILOT)
    assert r.status_code == 422
    assert "below the site's 25 m minimum safe cruise altitude (above the trees)" in r.json()["detail"]


def test_patrol_and_goto_below_floor_refused_vertical_ok(site):
    f, c, a = site
    f.states["drone1"].update(arming_state="ARMED", local_z=-10.0)
    r = c.post("/api/v1/drones/drone1/patrol", json={"route": [[40, 0], [40, 30]], "altitude": 15}, headers=PILOT)
    assert r.status_code == 422 and "minimum safe cruise floor" in r.json()["detail"]
    r = c.post("/api/v1/drones/drone1/goto", json={"north": 40, "east": 0, "altitude": 10}, headers=PILOT)
    assert r.status_code == 422
    assert c.post("/api/v1/drones/drone1/goto", json={"north": 3, "east": 2, "altitude": 10}, headers=PILOT).status_code == 200  # inside the Home pad


def test_cruise_floor_with_unknown_altitude_raises_fence_error(site, tmp_path):
    gf = geomod.Geofence(tmp_path / "floor_unknown.json")
    gf.set({"inclusion": _square(80), "max_altitude_m": 50, "min_cruise_altitude_m": 25, "rtl_return_alt_m": 30}, "alice")
    # Staying inside the 10 m Home pad with unknown altitude is allowed
    gf.check(SITE, [(4.0, 3.0)], [((0.0, 0.0), (4.0, 3.0))], altitude=None, current_alt=None)
    # Leaving the pads with unknown altitude raises FenceError with the named reason
    with pytest.raises(geomod.FenceError, match="altitude unknown: cannot confirm the cruise floor"):
        gf.check(SITE, [(30.0, 0.0)], [((0.0, 0.0), (30.0, 0.0))], altitude=None, current_alt=None)

    # Through the fleet API: armed drone with unknown local_z and no target_alt leaving the pad
    f, c, a = site
    f.target_alt.pop("drone1", None)
    pos(f, 1.0, 2.0, None, arming_state="ARMED", nav_state="AUTO_LOITER")
    r = c.post("/api/v1/drones/drone1/goto", json={"north": 30, "east": 0}, headers=PILOT)
    assert r.status_code == 422
    assert "altitude unknown: cannot confirm the cruise floor" in r.json()["detail"]

    # Patrol with omitted altitude defaults to 15 m, which must also be checked against the 25 m floor even from 30 m
    pos(f, 1.0, 2.0, -30.0, arming_state="ARMED", nav_state="AUTO_LOITER")
    r_pat = c.post("/api/v1/drones/drone1/patrol", json={"route": [[30, 0], [30, 20]]}, headers=PILOT)
    assert r_pat.status_code == 422 and "minimum safe cruise floor" in r_pat.json()["detail"]


def lz(seq=0, state="IDLE", **kw):
    """An /<drone>/lz_status as rosbridge delivers it."""
    return {"drone": "drone1", "registered": True, "nav_state": 24, "pads_valid": True, "state": state,
            "pad_id": "", "pad_name": "", "outcome": "", "message": "", "occupants": [], "tried_pads": [],
            "look_height_m": float("nan"), "event_seq": seq, "alert": False, "occupied_pads": [],
            "occupied_text": [], "detector_ok": True, **kw}


def feed(f, a, msg, name="drone1"):
    f.lz[name] = {**msg, "received": 0.0, "age": 0.3}
    a.state.on_lz_status(name, msg)


def test_cloud_landing_guard_is_gone():
    src = (Path(__file__).resolve().parent / "app.py").read_text(encoding="utf-8")
    for gone in ("landing_guard_tick", "LZ_RADIUS_M", "lz_occupants", "_standoff_candidates", "_frame_sees_spot",
                 "ground at home height"):
        assert gone not in src, gone
    # the API never flies a landing check: no hold / goto / land issued from a landing-check status
    assert not re.search(r"def on_lz_status[\s\S]*?COMMANDS\[", src.split("def occupied_pad_here")[0])


def test_status_route_shows_the_onboard_check_and_the_pads(site):
    f, c, a = site
    r = c.get("/api/v1/drones/drone1/landing_check", headers=PILOT).json()
    assert r["reporting"] is False and r["state"] == "UNKNOWN" and r["overrides"] == []
    assert [p["id"] for p in r["pads"]] == ["home", "rally-1"] and r["pads"][1]["name"] == "R1"
    assert r["pads"][1]["north"] == pytest.approx(41.0, abs=0.2)
    feed(f, a, lz(3, "LOOK", pad_id="home", pad_name="Home", look_height_m=25.0,
                  message="looking at Home from 25 m above its ground"))
    r = c.get("/api/v1/drones/drone1/landing_check", headers=PILOT).json()
    assert r["reporting"] is True and r["active"] is True and r["state"] == "LOOK" and r["pad_name"] == "Home"
    assert r["look_height_m"] == 25.0 and r["overrides"] == ["land_now", "divert_to", "cancel_check"]
    view = c.get("/api/v1/drones/drone1", headers=PILOT).json()
    assert view["landing_check"]["state"] == "LOOK" and view["landing_check"]["message"].startswith("looking at Home")
    assert view["landing_check"]["pads"] == [{"id": "home", "name": "Home"}, {"id": "rally-1", "name": "R1"}]
    feed(f, a, lz(4, "IDLE"))
    assert c.get("/api/v1/drones/drone1", headers=PILOT).json()["landing_check"]["pads"] == []


def test_onboard_events_become_pilot_alerts_once_each(site):
    f, c, a = site
    feed(f, a, lz(7, "IDLE", outcome="clear", message="old event before the API started"))
    assert not [e for e in log(c) if e["command"].startswith("landing_zone")]          # history is not news
    occ = lz(8, "DIVERT", pad_id="rally-1", pad_name="R1", outcome="occupied", alert=True,
             occupants=["person 4.2 m"], tried_pads=["home"],
             message="landing spot Home occupied (person 4.2 m): diverting to R1 at 25 m above its ground")
    feed(f, a, occ)
    feed(f, a, occ)                                                               # 2 Hz repeats: logged once
    feed(f, a, lz(9, "STANDOFF", pad_id="rally-1", pad_name="R1",
                  message="checking landing spot R1: flying to a standoff 25 m away at 25 m above its ground"))
    feed(f, a, lz(10, "LANDING", pad_id="rally-1", pad_name="R1", outcome="not_checked", alert=True,
                  message="landing spot R1 NOT checked: no camera detections; landing anyway"))
    entries = [e for e in log(c) if e["command"].startswith("landing_zone")]
    entries.sort(key=lambda e: e["time"])
    occ_e = [e for e in entries if e["command"] == "landing_zone_occupied"]
    assert len(occ_e) == 1 and occ_e[0]["ok"] is False and occ_e[0]["drone"] == "drone1"
    assert occ_e[0]["args"]["action"] == "diverting to R1 at 25 m above its ground"
    assert occ_e[0]["args"]["occupants"] == ["person 4.2 m"] and occ_e[0]["args"]["tried"] == ["home"]
    nc = [e for e in entries if e["args"].get("landing_zone") == "not_checked"]
    assert len(nc) == 1 and nc[0]["command"] == "landing_zone_check" and nc[0]["ok"] is False
    assert any(e["ok"] is True and e["message"].startswith("checking landing spot R1") for e in entries)
    feed(f, a, lz(1, "HOLDING", pad_id="home", pad_name="Home", outcome="occupied", alert=True,
                  message="landing spot Home occupied (car 3.0 m): no clear landing spot left, holding above it for the pilot"))
    held = [e for e in log(c) if e["command"] == "landing_zone_occupied"]               # node restarted: seq 1 again
    assert len(held) == 2 and "holding above it" in held[0]["args"]["action"] + held[1]["args"]["action"]


def test_running_alert_is_shown_after_an_api_restart(site):
    f, c, a = site
    feed(f, a, lz(4, "HOLDING", pad_id="home", pad_name="Home", outcome="occupied", alert=True,
                  message="landing spot Home occupied (person 1.0 m): no clear landing spot left, holding above it"))
    assert [e["command"] for e in log(c) if e["command"].startswith("landing_zone")] == ["landing_zone_occupied"]


def test_overrides_go_to_the_drone_and_are_logged(site):
    f, c, a = site
    r = c.post("/api/v1/drones/drone1/landing_check", json={"command": "divert_to", "pad_id": "rally-1"}, headers=PILOT)
    assert r.status_code == 200 and r.json()["ok"] is True
    assert f.calls[-1] == ("drone1", "lz_command", {"command": 1, "pad_id": "rally-1"})
    assert c.post("/api/v1/drones/drone1/landing_check", json={"command": "land_now"}, headers=PILOT).status_code == 200
    assert f.calls[-1] == ("drone1", "lz_command", {"command": 0, "pad_id": ""})
    assert c.post("/api/v1/drones/drone1/landing_check", json={"command": "cancel_check"}, headers=PILOT).status_code == 200
    assert f.calls[-1] == ("drone1", "lz_command", {"command": 2, "pad_id": ""})
    overrides = [e for e in log(c) if e["command"] == "landing_check_override"]
    assert len(overrides) == 3 and all(e["ok"] and e["operator"] == "bob" for e in overrides)
    n = len(f.calls)
    assert c.post("/api/v1/drones/drone1/landing_check", json={"command": "divert_to"}, headers=PILOT).status_code == 422
    assert c.post("/api/v1/drones/drone1/landing_check", json={"command": "hover"}, headers=PILOT).status_code == 422
    assert len(f.calls) == n
    f.fail.add("lz_command")                                                  # drone: no check running
    r = c.post("/api/v1/drones/drone1/landing_check", json={"command": "land_now"}, headers=PILOT)
    assert r.status_code == 409
    assert any(e["command"] == "landing_check_override" and e["ok"] is False for e in log(c))


def test_plugins_and_viewers_cannot_override(site, tmp_path):
    f, c, a = site
    r = c.post("/api/v1/drones/drone1/landing_check", json={"command": "land_now"},
               headers={"Authorization": "Bearer tp"})
    assert r.status_code == 403 and "plugins cannot override" in r.json()["detail"]
    assert not [x for x in f.calls if x[1:2] == ("lz_command",)]


def test_pilot_land_advice_uses_the_onboard_assessment_and_flies_nothing(site):
    f, c, a = site
    pos(f, 1.5, 2.0, -26.0, arming_state="ARMED", nav_state="AUTO_LOITER")      # above Home
    feed(f, a, lz(0, occupied_pads=["home"], occupied_text=["Home: person 4.2 m"]))
    n = len(f.calls)
    r = c.post("/api/v1/drones/drone1/land", json={}, headers=PILOT)
    assert r.status_code == 409
    assert r.json()["detail"] == ("landing zone occupied per the onboard check (Home: person 4.2 m); "
                                  "land with force to land anyway")
    assert f.calls[n:] == []                                                  # advice only: no hold, no divert
    assert c.post("/api/v1/drones/drone1/land", json={"force": "false"}, headers=PILOT).status_code == 422
    r = c.post("/api/v1/drones/drone1/land", json={"force": True}, headers=PILOT)
    assert r.status_code == 200 and f.calls[n:] == [("drone1", "land")]
    assert r.json()["message"] == "pilot forced landing: landing-zone advice overridden"
    # above the backup spot, which is clear: lands
    pos(f, 41.0, 2.0, -26.0, arming_state="ARMED", nav_state="AUTO_LOITER")
    assert c.post("/api/v1/drones/drone1/land", json={}, headers=PILOT).status_code == 200
    # no onboard status (drone_landing not running): no advice, lands
    f.lz.clear()
    pos(f, 1.5, 2.0, -26.0, arming_state="ARMED", nav_state="AUTO_LOITER")
    assert c.post("/api/v1/drones/drone1/land", json={}, headers=PILOT).status_code == 200
