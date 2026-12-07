"""Cruise floor for every job + landing-zone guard (person/vehicle on the pad)."""

import os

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
    f.on_traffic_in = f.on_traffic_avoidance = None
    f.tracks = {}
    f.detections = lambda n: {"tracks": f.tracks.get(n, [])}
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


def rtl_land_kw(pad_n=0.0, pad_e=0.0, vz=0.7):
    tlat, tlon = geomod.to_latlon(SITE, pad_n, pad_e)
    return {"nav_state": "AUTO_RTL", "velocity_z": vz, "target_valid": True,
            "target_type": "LAND", "target_lat": tlat, "target_lon": tlon}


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


def test_land_on_occupied_pad_diverts_to_clear_backup_spot(site):
    f, c, a = site
    pos(f, 1.0, 2.0, -26.0, arming_state="ARMED", nav_state="AUTO_LOITER")
    f.tracks["drone1"] = [{"id": 7, "label": "person", "ground": {"north": 3.0, "east": 4.0}}]
    r = c.post("/api/v1/drones/drone1/land", json={}, headers=PILOT)
    assert r.status_code == 200 and "landing zone occupied (person" in r.json()["message"]
    assert ("drone1", "hold") in f.calls and ("drone1", "land") not in f.calls
    goto = next(x for x in f.calls if x[1] == "goto_location")
    assert goto[2]["north"] == pytest.approx(41.0, abs=0.5) and goto[2]["altitude"] == 26.0
    assert a.state.lz_state["drone1"]["phase"] == "diverting"
    pos(f, 41.2, 2.0, -26.0)
    a.state.landing_guard_tick()
    assert ("drone1", "land") not in f.calls and a.state.lz_state["drone1"]["phase"] == "looking"   # look first
    a.state.lz_state["drone1"]["t"] -= 10
    a.state.landing_guard_tick()
    assert ("drone1", "land") in f.calls


def test_land_refused_when_pad_and_backup_occupied(site):
    f, c, a = site
    pos(f, 1.0, 2.0, -26.0, arming_state="ARMED", nav_state="AUTO_LOITER")
    f.tracks["drone1"] = [{"id": 7, "label": "person", "ground": {"north": 3.0, "east": 4.0}},
                          {"id": 9, "label": "car", "ground": {"north": 41.0, "east": 3.0}}]
    r = c.post("/api/v1/drones/drone1/land", json={}, headers=PILOT)
    assert r.status_code == 409 and "landing zone occupied: person" in r.json()["detail"]
    assert ("drone1", "hold") in f.calls and ("drone1", "land") not in f.calls
    e = next(e for e in log(c) if e["command"] == "landing_zone_occupied")
    assert e["args"]["occupants"][0]["label"] == "person"
    a.state.lz_state.clear()
    f.tracks["drone1"] = [{"id": 8, "label": "dog", "ground": {"north": 1.0, "east": 2.0}}]      # not a person/vehicle
    n = len(f.calls)
    assert c.post("/api/v1/drones/drone1/land", json={}, headers=PILOT).status_code == 200
    assert ("drone1", "land") in f.calls[n:]


def test_descent_onto_occupied_pad_holds_diverts_and_lands_at_backup(site):
    f, c, a = site
    tick = a.state.landing_guard_tick
    pos(f, 1.2, 2.1, -40.0, arming_state="ARMED", **rtl_land_kw(0.0, 0.0))
    f.tracks["drone1"] = [{"id": 1, "label": "car", "ground": {"north": 2.0, "east": 5.0}}]
    tick()                                                    # still high above the floor: nothing yet
    assert not any(x[1] == "hold" for x in f.calls)
    pos(f, 1.2, 2.1, -27.5)                                   # descending past floor + 3 m
    tick()
    assert ("drone1", "hold") in f.calls
    goto = next(x for x in f.calls if x[1] == "goto_location")
    assert goto[2]["north"] == pytest.approx(41.0, abs=0.5) and goto[2]["altitude"] == 27.5
    e = next(e for e in log(c) if e["command"] == "landing_zone_occupied")
    assert "diverting to the backup spot" in e["message"] and e["args"]["occupants"][0]["label"] == "car"
    tick()
    assert sum(1 for x in f.calls if x[1] == "hold") == 1     # one alert per approach
    pos(f, 41.3, 2.1, -27.5, nav_state="AUTO_LOITER")
    tick()
    a.state.lz_state["drone1"]["t"] -= 10
    tick()
    assert ("drone1", "land") in f.calls


def test_backup_spot_occupied_on_arrival_holds_and_alerts(site):
    f, c, a = site
    tick = a.state.landing_guard_tick
    pos(f, 1.2, 2.1, -27.5, arming_state="ARMED", **rtl_land_kw(0.0, 0.0))
    f.tracks["drone1"] = [{"id": 1, "label": "car", "ground": {"north": 2.0, "east": 5.0}}]
    tick()
    assert a.state.lz_state["drone1"]["phase"] == "diverting"
    pos(f, 41.3, 2.1, -27.5, nav_state="AUTO_LOITER")
    f.tracks["drone1"] = [{"id": 2, "label": "person", "ground": {"north": 41.0, "east": 3.0}}]   # someone on R1 now
    tick()
    a.state.lz_state["drone1"]["t"] -= 10
    tick()
    assert ("drone1", "land") not in f.calls and a.state.lz_state["drone1"]["phase"] == "holding"
    assert "waiting for the pilot" in next(e for e in log(c) if e["command"] == "landing_zone_occupied")["message"]


def test_no_detector_output_is_reported_as_not_checked_never_clear(site):
    f, c, a = site
    tick = a.state.landing_guard_tick
    f.detections = lambda n: None                                # camera / detector down or stale
    pos(f, 1.0, 2.0, -27.0, arming_state="ARMED", nav_state="AUTO_LAND")
    tick()
    a.state.lz_state["drone1"]["t"] -= 10
    tick()
    assert ("drone1", "land") in f.calls
    e = next(e for e in log(c) if e["command"] == "land")
    assert e["ok"] is False and "NOT checked" in e["message"]
    assert not any("landing zone clear" in (x.get("message") or "") for x in log(c))


def test_no_clear_backup_spot_holds_for_pilot(site):
    f, c, a = site
    pos(f, 1.0, 2.0, -26.0, arming_state="ARMED", nav_state="AUTO_LAND")
    f.tracks["drone1"] = [{"id": 1, "label": "person", "ground": {"north": 1.0, "east": 2.5}},
                          {"id": 2, "label": "truck", "ground": {"north": 41.0, "east": 3.0}}]
    a.state.landing_guard_tick()
    assert ("drone1", "hold") in f.calls and not any(x[1] == "goto_location" for x in f.calls)
    assert "waiting for the pilot" in next(e for e in log(c) if e["command"] == "landing_zone_occupied")["message"]


def test_clear_pad_pauses_above_the_trees_then_lands(site, monkeypatch):
    f, c, a = site
    tick = a.state.landing_guard_tick
    pos(f, 1.0, 2.0, -27.0, arming_state="ARMED", nav_state="AUTO_LAND")
    tick()
    assert ("drone1", "hold") in f.calls and ("drone1", "land") not in f.calls
    assert a.state.lz_state["drone1"]["phase"] == "looking"
    f.states["drone1"]["nav_state"] = "AUTO_LOITER"
    tick()
    assert ("drone1", "land") not in f.calls                     # still looking
    a.state.lz_state["drone1"]["t"] -= 10
    tick()
    assert ("drone1", "land") in f.calls and a.state.lz_state["drone1"]["phase"] == "cleared"
    # a person walks onto the pad during the final descent: hold and divert anyway
    pos(f, 1.0, 2.0, -6.0, nav_state="AUTO_LAND")
    f.tracks["drone1"] = [{"id": 3, "label": "person", "ground": {"north": 2.0, "east": 2.0}}]
    n = len(f.calls)
    tick()
    assert ("drone1", "hold") in f.calls[n:] and any(x[1] == "goto_location" for x in f.calls[n:])
    goto = next(x for x in f.calls[n:] if x[1] == "goto_location")
    assert goto[2]["altitude"] == 25.0                           # climbs back to the floor to divert
    assert any(e["command"] == "landing_zone_check" for e in log(c))


def test_person_seen_during_the_look_diverts(site):
    f, c, a = site
    tick = a.state.landing_guard_tick
    pos(f, 1.0, 2.0, -27.0, arming_state="ARMED", **rtl_land_kw(0.0, 0.0))
    tick()
    f.states["drone1"]["nav_state"] = "AUTO_LOITER"
    f.tracks["drone1"] = [{"id": 4, "label": "person", "ground": {"north": 1.5, "east": 3.0}}]
    tick()
    assert a.state.lz_state["drone1"]["phase"] == "diverting" and ("drone1", "land") not in f.calls


def test_auto_rtl_climbing_or_outside_pad_not_aborted_into_trees(site):
    f, c, a = site
    tick = a.state.landing_guard_tick
    # Cruising at 26 m (above 25 m floor, below floor + 3 m = 28 m) 42 m from Home and >10 m from R1=(41, 2):
    # PX4 enters AUTO_RTL and climbs toward RTL_RETURN_ALT=30 m before flying to the pad.
    pos(f, 8.0, -42.0, -26.0, arming_state="ARMED", nav_state="AUTO_RTL", velocity_z=-1.2,
        target_valid=True, target_type="LOITER", target_lat=SITE[0], target_lon=SITE[1])
    tick()
    assert f.calls == [] and "drone1" not in a.state.lz_state
    # Still outside pad cylinder even with level vertical speed: must let AUTO_RTL transit to Home/R1.
    pos(f, 8.0, -42.0, -27.0, arming_state="ARMED", nav_state="AUTO_RTL", velocity_z=0.0,
        target_valid=True, target_type="POSITION", target_lat=_ll(41, 2)[0], target_lon=_ll(41, 2)[1])
    tick()
    assert f.calls == [] and "drone1" not in a.state.lz_state
    # RTL climb starting near Home/a rally pad (vz=0.0 or -0.1, target_type="LOITER"): never abort!
    pos(f, 1.0, 2.0, -26.5, arming_state="ARMED", nav_state="AUTO_RTL", velocity_z=0.0,
        target_valid=True, target_type="LOITER", target_lat=SITE[0], target_lon=SITE[1])
    tick()
    assert f.calls == [] and "drone1" not in a.state.lz_state
    # RTL cruise passing over R1=(41, 2) toward Home=(0, 0) (even with slight downward vz=0.3 settle): never abort!
    pos(f, 41.0, 2.0, -27.0, arming_state="ARMED", nav_state="AUTO_RTL", velocity_z=0.3,
        target_valid=True, target_type="POSITION", target_lat=SITE[0], target_lon=SITE[1])
    tick()
    assert f.calls == [] and "drone1" not in a.state.lz_state
    # Over R1=(41, 2) with target_type="LAND" aimed at Home=(0, 0) (different pad): never abort!
    pos(f, 41.0, 2.0, -27.0, arming_state="ARMED", nav_state="AUTO_RTL", velocity_z=0.7,
        target_valid=True, target_type="LAND", target_lat=SITE[0], target_lon=SITE[1])
    tick()
    assert f.calls == [] and "drone1" not in a.state.lz_state
    # Once AUTO_RTL arrives over R1=(41, 2) and really enters LAND at R1 below floor + 3 m, landing guard pauses to check R1.
    pos(f, 41.0, 2.0, -27.0, arming_state="ARMED", **rtl_land_kw(41.0, 2.0, vz=0.7))
    tick()
    assert ("drone1", "hold") in f.calls and a.state.lz_state["drone1"]["phase"] == "looking"
