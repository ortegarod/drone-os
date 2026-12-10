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


def test_landing_guard_stands_down_on_mode_or_target_change_and_operator_command(site):
    f, c, a = site
    tick = a.state.landing_guard_tick

    # 1. Mode change during look: guard drops lz_state, logs stand-down, and sends no land
    pos(f, 1.0, 2.0, -27.0, arming_state="ARMED", nav_state="AUTO_LAND")
    tick()
    assert a.state.lz_state["drone1"]["phase"] == "looking"
    f.states["drone1"]["nav_state"] = "POSCTL"
    a.state.lz_state["drone1"]["t"] -= 10
    n = len(f.calls)
    tick()
    assert "drone1" not in a.state.lz_state
    assert ("drone1", "land") not in f.calls[n:]
    assert any(e["message"] == "landing-zone guard stood down: pilot/PX4 took over" for e in log(c))

    # 2. Target change during divert: stale divert state is dropped and sends no land later when passing over R1
    pos(f, 1.2, 2.1, -27.5, arming_state="ARMED", **rtl_land_kw(0.0, 0.0))
    f.tracks["drone1"] = [{"id": 1, "label": "car", "ground": {"north": 2.0, "east": 5.0}}]
    tick()
    assert a.state.lz_state["drone1"]["phase"] == "diverting"
    other_lat, other_lon = geomod.to_latlon(SITE, 80.0, 2.0)
    pos(f, 20.0, 2.0, -27.5, nav_state="AUTO_LOITER", target_valid=True, target_type="LOITER",
        target_lat=other_lat, target_lon=other_lon)
    n = len(f.calls)
    tick()
    assert "drone1" not in a.state.lz_state
    f.tracks["drone1"] = []
    pos(f, 41.1, 2.0, -27.5, nav_state="AUTO_LOITER", target_valid=True, target_type="LOITER",
        target_lat=other_lat, target_lon=other_lon)
    tick()
    tick()
    assert ("drone1", "land") not in f.calls[n:]

    # 3. Any operator command reaching the drone through run_command clears lz_state
    pos(f, 1.2, 2.1, -27.5, arming_state="ARMED", **rtl_land_kw(0.0, 0.0))
    f.tracks["drone1"] = [{"id": 1, "label": "car", "ground": {"north": 2.0, "east": 5.0}}]
    tick()
    assert a.state.lz_state["drone1"]["phase"] == "diverting"
    assert c.post("/api/v1/drones/drone1/hold", json={}, headers=PILOT).status_code == 200
    assert "drone1" not in a.state.lz_state

    # 4. Invalidated Home during look fails closed (stands down instead of sending land)
    f.tracks["drone1"] = []
    pos(f, 1.0, 2.0, -27.0, arming_state="ARMED", nav_state="AUTO_LAND", home_position_valid=True)
    tick()
    assert a.state.lz_state["drone1"]["phase"] == "looking"
    f.states["drone1"]["home_position_valid"] = False
    a.state.lz_state["drone1"]["t"] -= 10
    n = len(f.calls)
    tick()
    assert "drone1" not in a.state.lz_state and ("drone1", "land") not in f.calls[n:]


def test_failsafe_auto_land_not_interrupted_and_logged_once_per_flight(site):
    f, c, a = site
    tick = a.state.landing_guard_tick
    f.tracks["drone1"] = [{"id": 1, "label": "person", "ground": {"north": 1.5, "east": 2.0}}]
    pos(f, 1.0, 2.0, -26.0, arming_state="ARMED", nav_state="AUTO_LAND", failsafe=True,
        failsafe_reasons=["battery_critical"])
    tick()
    pos(f, 1.0, 2.0, -15.0)
    tick()
    assert f.calls == [] and "drone1" not in a.state.lz_state
    notes = [e for e in log(c) if e.get("message") == "landing zone NOT checked: PX4 failsafe landing (battery_critical)"]
    assert len(notes) == 1 and notes[0]["ok"] is False

    # Next flight (including AUTO_DESCEND without valid local_z) logs once again
    f.states["drone1"]["arming_state"] = "DISARMED"
    tick()
    pos(f, 1.0, 2.0, None, arming_state="ARMED", nav_state="AUTO_DESCEND", failsafe=True,
        failsafe_reasons=["local_position_invalid"])
    tick()
    assert f.calls == []
    assert any(e.get("message") == "landing zone NOT checked: PX4 failsafe landing (local_position_invalid)"
               and e["ok"] is False for e in log(c))


def test_pilot_land_into_occupied_zone_stops_job_claims_control_and_force_lands_in_place(site):
    f, c, a = site
    pos(f, 1.0, 2.0, -26.0, arming_state="ARMED", nav_state="OFFBOARD")
    assert c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol", "args": {"altitude": 30}}, headers=ADMIN).status_code == 200
    assert c.get("/api/v1/drones/drone1", headers=ADMIN).json()["controller"] == "patrol"

    # Both Home and R1 occupied -> 409, but job is stopped and pilot holds control before hold/409
    f.tracks["drone1"] = [{"id": 1, "label": "person", "ground": {"north": 2.0, "east": 2.0}},
                          {"id": 2, "label": "car", "ground": {"north": 41.0, "east": 3.0}}]
    r = c.post("/api/v1/drones/drone1/land", json={}, headers=PILOT)
    assert r.status_code == 409
    assert c.get("/api/v1/drones/drone1/job", headers=ADMIN).json() is None
    ended = c.get("/api/v1/jobs?drone=drone1", headers=ADMIN).json()[0]
    assert ended["result"] == "stopped" and ended["reason"] == "pilot: land (landing zone occupied)"
    assert c.get("/api/v1/drones/drone1", headers=ADMIN).json()["controller"] == "bob"

    # Also when diverting to a clear backup spot with an active job: job stopped and pilot holds control
    c.delete("/api/v1/drones/drone1/control", headers=PILOT)
    assert c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol", "args": {"altitude": 30}}, headers=ADMIN).status_code == 200
    f.tracks["drone1"] = [{"id": 1, "label": "person", "ground": {"north": 2.0, "east": 2.0}}]
    r_div = c.post("/api/v1/drones/drone1/land", json={}, headers=PILOT)
    assert r_div.status_code == 200
    assert c.get("/api/v1/drones/drone1/job", headers=ADMIN).json() is None
    assert c.get("/api/v1/jobs?drone=drone1", headers=ADMIN).json()[0]["reason"] == "pilot: land (landing zone occupied)"
    assert c.get("/api/v1/drones/drone1", headers=ADMIN).json()["controller"] == "bob"

    # Non-boolean force values (e.g. string "false") are rejected instead of failing open
    assert c.post("/api/v1/drones/drone1/land", json={"force": "false"}, headers=PILOT).status_code == 422

    # Pilot force=true lands in place regardless of occupied zone, stays undisturbed by guard, and is logged
    f.tracks["drone1"] = [{"id": 1, "label": "person", "ground": {"north": 2.0, "east": 2.0}},
                          {"id": 2, "label": "car", "ground": {"north": 41.0, "east": 3.0}}]
    n = len(f.calls)
    r_force = c.post("/api/v1/drones/drone1/land", json={"force": True}, headers=PILOT)
    assert r_force.status_code == 200
    assert f.calls[n:] == [("drone1", "land")]
    pos(f, 1.0, 2.0, -20.0, nav_state="AUTO_LAND")
    a.state.landing_guard_tick()
    assert f.calls[n:] == [("drone1", "land")]
    assert any(e["command"] == "land" and e["ok"] is True
               and e["message"] == "pilot forced landing: zone check overridden" for e in log(c))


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


CAM_45 = {"pitch_deg": 45.0, "hfov_deg": 60.0, "width": 640, "height": 480}


def _rtl_loiter_down_kw(pad_n=0.0, pad_e=0.0, vz=0.7, target_type="LOITER"):
    tlat, tlon = geomod.to_latlon(SITE, pad_n, pad_e)
    return {
        "nav_state": "AUTO_RTL",
        "velocity_z": vz,
        "target_valid": True,
        "target_type": target_type,
        "target_lat": tlat,
        "target_lon": tlon,
        "next_valid": True,
        "next_lat": tlat,
        "next_lon": tlon,
    }


def test_rtl_loiter_down_descent_engages_at_cruise_floor_not_descend_alt(site):
    import math

    f, c, a = site
    tick = a.state.landing_guard_tick
    f.detections = lambda n: {"tracks": f.tracks.get(n, []), "camera": CAM_45}

    # MOVE_TO_LOITER transiting toward Home at 30 m: never engage during horizontal return
    pos(f, -25.0, 15.0, -30.0, arming_state="ARMED", nav_state="AUTO_RTL", velocity_z=0.0,
        target_valid=True, target_type="POSITION", target_lat=SITE[0], target_lon=SITE[1])
    tick()
    assert f.calls == [] and "drone1" not in a.state.lz_state

    # Beginning LOITER_DOWN at 30 m (> floor + 3 = 28 m) with a LOITER setpoint at Home: still above engage band
    pos(f, 0.4, -0.3, -30.0, **_rtl_loiter_down_kw(0.0, 0.0, vz=0.6))
    tick()
    assert f.calls == [] and "drone1" not in a.state.lz_state

    # Crossing <= floor + 3 m (~27.6 m) in LOITER_DOWN (non-LAND setpoint) engages immediately, never waiting for 10 m
    pos(f, 0.4, -0.3, -27.6, **_rtl_loiter_down_kw(0.0, 0.0, vz=0.7))
    tick()
    assert f.calls[0] == ("drone1", "hold")
    assert any(x[1] == "goto_location" for x in f.calls)
    assert a.state.lz_state["drone1"]["phase"] == "looking"
    chk = next(e for e in log(c) if e["command"] == "landing_zone_check")
    assert "28 m above the trees" in chk["message"]

    # Pilot AUTO_LAND initiated below the floor states the real AGL and omits "above the trees"
    f.states["drone1"]["arming_state"] = "DISARMED"
    tick()
    f.calls.clear()
    pos(f, 0.0, 0.0, -9.0, arming_state="ARMED", nav_state="AUTO_LAND", velocity_z=0.7)
    tick()
    low_chk = log(c)[0]
    assert low_chk["command"] == "landing_zone_check"
    assert "9 m" in low_chk["message"] and "above the trees" not in low_chk["message"]
    goto_low = next(x for x in f.calls if x[1] == "goto_location")
    assert goto_low[2]["altitude"] == 25.0
    assert math.hypot(goto_low[2]["north"], goto_low[2]["east"]) >= 24.0


def test_engage_flies_to_standoff_vantage_point_and_skips_blocked_bearing(tmp_path):
    import math

    f = FakeFleet()
    f.plugins = FakePlugins()
    for n in ("drone1", "drone2"):
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon, arming_state="DISARMED")
    f.publish_geofence = lambda n, m: None
    f.geofence_status = lambda n: None
    f.on_traffic_in = f.on_traffic_avoidance = None
    cam_40 = {"pitch_deg": 40.0, "hfov_deg": 65.0, "width": 640, "height": 480}
    f.detections = lambda n: {"tracks": [], "camera": cam_40}

    a = appmod.create_app(fleet=f, tokens={"tr": "alice", "ta": "bob"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "c.json", jobs_path=tmp_path / "j.json", admins="alice",
                          plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=tmp_path / "g.json")
    a.state.traffic.enabled = False
    c = TestClient(a)

    # Exclusion at N-45 E0 grows by ~32.7 m to N~-7.3 (clear of Home) and blocks the South standoff (~-32.2, 0)
    body = {
        "inclusion": _square(100),
        "exclusions": [_square(5, -45.0, 0.0)],
        "max_altitude_m": 50,
        "min_cruise_altitude_m": 25,
        "rtl_return_alt_m": 30,
        "rally_points": [{"name": "R1", "lat": _ll(45, 0)[0], "lon": _ll(45, 0)[1], "alt_m": 0.0}],
    }
    assert c.put("/api/v1/geofence", json=body, headers=ADMIN).status_code == 200
    tick = a.state.landing_guard_tick

    # Approach from South (-25, 0) at 30 m, then descend at Home (0, 0) through 27 m: South is blocked by exclusion!
    pos(f, -25.0, 0.0, -30.0, arming_state="ARMED", nav_state="AUTO_RTL", velocity_z=0.0,
        target_valid=True, target_type="POSITION", target_lat=SITE[0], target_lon=SITE[1])
    tick()
    pos(f, -0.5, 0.0, -27.0, **_rtl_loiter_down_kw(0.0, 0.0, vz=0.7))
    tick()

    assert f.calls[0] == ("drone1", "hold")
    assert f.calls[1][0:2] == ("drone1", "goto_location")
    g = f.calls[1][2]
    sn, se = g["north"], g["east"]
    expected_dist = 27.0 / math.tan(math.radians(40.0))
    assert abs(math.hypot(sn, se) - expected_dist) <= 1.0
    assert g["altitude"] == 27.0
    expected_hdg = math.degrees(math.atan2(0.0 - se, 0.0 - sn)) % 360.0
    diff_hdg = abs((g["heading_deg"] - expected_hdg + 180.0) % 360.0 - 180.0)
    assert diff_hdg <= 1.0
    # South exclusion [-50..-40, -5..5] with stopping margin was skipped; chosen point is valid inside the flight area
    exc_poly = [(-50.0, -5.0), (-50.0, 5.0), (-40.0, 5.0), (-40.0, -5.0)]
    assert not geomod.inside((sn, se), exc_poly)
    assert geomod.edge_distance((sn, se), exc_poly) >= geomod.MARGIN_M
    inc_poly = [(-100.0, -100.0), (-100.0, 100.0), (100.0, 100.0), (100.0, -100.0)]
    assert geomod.inside((sn, se), inc_poly) and geomod.edge_distance((sn, se), inc_poly) >= geomod.MARGIN_M

    # Unblocked approach from East (0, 30) picks the East vantage point (the side the drone came from)
    f.states["drone1"]["arming_state"] = "DISARMED"
    tick()
    f.calls.clear()
    pos(f, 0.0, 30.0, -30.0, arming_state="ARMED", nav_state="AUTO_RTL", velocity_z=0.0,
        target_valid=True, target_type="POSITION", target_lat=SITE[0], target_lon=SITE[1])
    tick()
    pos(f, 0.0, 0.5, -27.0, **_rtl_loiter_down_kw(0.0, 0.0, vz=0.7))
    tick()
    g_east = f.calls[1][2]
    assert abs(g_east["north"]) <= 1.0 and abs(g_east["east"] - expected_dist) <= 1.0
    assert abs((g_east["heading_deg"] - 270.0 + 180.0) % 360.0 - 180.0) <= 1.0


def test_footprint_gate_requires_spot_in_view_then_returns_over_spot_and_lands_once(site):
    import math

    f, c, a = site
    tick = a.state.landing_guard_tick
    cur_pose = {}
    f.detections = lambda n: {"tracks": f.tracks.get(n, []), "camera": CAM_45, "pose": dict(cur_pose)}

    # 1. Frames where the spot is outside the camera footprint (e.g. facing away / hovering overhead) never call "clear"
    cur_pose.update(north=0.0, east=0.0, alt=27.0, heading_deg=0.0)
    pos(f, 0.0, 0.0, -27.0, arming_state="ARMED", nav_state="AUTO_LAND", velocity_z=0.7)
    tick()
    g1 = next(x for x in f.calls if x[1] == "goto_location")[2]
    sn, se = g1["north"], g1["east"]
    # Arrive at standoff, but detector frames point away from the spot (heading + 180 deg)
    wrong_hdg = (g1["heading_deg"] + 180.0) % 360.0
    cur_pose.update(north=sn, east=se, alt=27.0, heading_deg=wrong_hdg)
    pos(f, sn, se, -27.0, compass_heading=wrong_hdg, compass_heading_valid=True)
    tick()
    a.state.lz_state["drone1"]["t"] -= 10
    tick()
    # Returns over the pad before landing (never lands 27 m out in the trees), and reports NOT checked (never clear)
    pos(f, 0.0, 0.0, -27.0)
    tick()
    assert not any("landing zone clear" in (e.get("message") or "") for e in log(c))
    not_chk = next(e for e in log(c) if e["command"] == "land")
    assert not_chk["ok"] is False and "NOT checked" in not_chk["message"]

    # 2. Next flight: one in-footprint frame with no occupant -> clear -> goto back over spot -> land, no re-trigger
    f.states["drone1"]["arming_state"] = "DISARMED"
    tick()
    f.calls.clear()
    cur_pose.update(north=-25.0, east=0.0, alt=30.0, heading_deg=0.0)
    pos(f, -25.0, 0.0, -30.0, arming_state="ARMED", nav_state="AUTO_RTL", velocity_z=0.0,
        target_valid=True, target_type="POSITION", target_lat=SITE[0], target_lon=SITE[1])
    tick()
    pos(f, 0.0, 0.0, -27.0, **_rtl_loiter_down_kw(0.0, 0.0, vz=0.7))
    tick()
    standoff_goto = next(x for x in f.calls if x[1] == "goto_location")[2]
    sn2, se2, hdg2 = standoff_goto["north"], standoff_goto["east"], standoff_goto["heading_deg"]

    # Arrive at standoff with one frame having Home (0, 0) inside the footprint, followed by an out-of-footprint frame
    cur_pose.update(north=sn2, east=se2, alt=27.0, heading_deg=hdg2)
    pos(f, sn2, se2, -27.0, compass_heading=hdg2, compass_heading_valid=True)
    tick()
    cur_pose.update(north=sn2, east=se2, alt=27.0, heading_deg=(hdg2 + 180.0) % 360.0)
    a.state.lz_state["drone1"]["t"] -= 10
    n_before_return = len(f.calls)
    tick()

    # Must fly back over the spot (0, 0) at the same altitude (27 m) BEFORE commanding land!
    assert ("drone1", "land") not in f.calls[n_before_return:]
    return_goto = next(x for x in f.calls[n_before_return:] if x[1] == "goto_location")[2]
    assert math.hypot(return_goto["north"], return_goto["east"]) <= 0.5
    assert return_goto["altitude"] == 27.0

    # Once back over the spot, commands land and logs clear
    pos(f, 0.2, -0.1, -27.0)
    n_before_land = len(f.calls)
    tick()
    assert ("drone1", "land") in f.calls[n_before_land:]
    clear_ev = next(e for e in log(c) if e["command"] == "land" and e["ok"] is True)
    assert clear_ev["args"]["landing_zone"] == "clear" and "landing zone clear" in clear_ev["message"]

    # Final descent from 27 m down through 26 m, 15 m, 3 m must NEVER re-trigger the guard
    n_after_land = len(f.calls)
    for z in (-26.5, -24.0, -15.0, -3.0):
        pos(f, 0.1, 0.0, z, nav_state="AUTO_LAND", velocity_z=0.7)
        tick()
    assert f.calls[n_after_land:] == []


def test_occupant_seen_during_approach_diverts_immediately_without_standoff_wait(site):
    import math

    f, c, a = site
    tick = a.state.landing_guard_tick
    cur_pose = {"north": -28.0, "east": 0.0, "alt": 30.0, "heading_deg": 0.0}
    f.detections = lambda n: {"tracks": f.tracks.get(n, []), "camera": CAM_45, "pose": dict(cur_pose)}

    # During approach at 30 m, camera confirms a person 2 m from Home
    f.tracks["drone1"] = [{"id": 12, "label": "person", "ground": {"north": 2.0, "east": 0.5}, "last_seen": 0.3}]
    pos(f, -28.0, 0.0, -30.0, arming_state="ARMED", nav_state="AUTO_RTL", velocity_z=0.0,
        target_valid=True, target_type="POSITION", target_lat=SITE[0], target_lon=SITE[1])
    tick()
    assert f.calls == []

    # 4 s later, drone is over Home descending in LOITER_DOWN and person is no longer in the downward-pitched FOV
    f.tracks["drone1"] = []
    cur_pose.update(north=0.0, east=0.0, alt=27.5, heading_deg=0.0)
    pos(f, 0.2, 0.1, -27.5, **_rtl_loiter_down_kw(0.0, 0.0, vz=0.7))
    tick()

    # Guard immediately treats Home as occupied and diverts to backup spot R1 (41, 2) without flying a Home standoff look
    assert a.state.lz_state["drone1"]["phase"] == "diverting"
    div_goto = next(x for x in f.calls if x[1] == "goto_location")[2]
    assert div_goto["north"] == pytest.approx(41.0, abs=0.5) and div_goto["east"] == pytest.approx(2.0, abs=0.5)
    occ = next(e for e in log(c) if e["command"] == "landing_zone_occupied")
    assert "person" in occ["message"] and "diverting to the backup spot" in occ["message"]

    # Arriving at backup spot R1 (41, 2) gives R1 the same standoff vantage-point look before landing
    n_div = len(f.calls)
    pos(f, 41.0, 2.0, -27.5)
    tick()
    assert a.state.lz_state["drone1"]["phase"] == "looking"
    r1_standoff = next(x for x in f.calls[n_div:] if x[1] == "goto_location")[2]
    assert abs(math.hypot(r1_standoff["north"] - 41.0, r1_standoff["east"] - 2.0) - 27.5) <= 1.0


def test_no_vantage_point_inside_fence_logs_not_checked_and_lands(tmp_path):
    f = FakeFleet()
    f.plugins = FakePlugins()
    for n in ("drone1", "drone2"):
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon, arming_state="DISARMED")
    f.publish_geofence = lambda n, m: None
    f.geofence_status = lambda n: None
    f.on_traffic_in = f.on_traffic_avoidance = None
    f.detections = lambda n: {"tracks": [], "camera": CAM_45}

    a = appmod.create_app(fleet=f, tokens={"tr": "alice", "ta": "bob"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "c.json", jobs_path=tmp_path / "j.json", admins="alice",
                          plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=tmp_path / "g.json")
    a.state.traffic.enabled = False
    c = TestClient(a)

    # 16 m flight-area half-width (48 m boundary - 32 m margin): at >= 25 m AGL with 45 deg pitch, standoff is >= 25 m -> outside
    tight = {"inclusion": _square(48), "max_altitude_m": 50, "min_cruise_altitude_m": 25, "rtl_return_alt_m": 30}
    assert c.put("/api/v1/geofence", json=tight, headers=ADMIN).status_code == 200
    tick = a.state.landing_guard_tick

    pos(f, 0.0, 0.0, -27.0, arming_state="ARMED", **_rtl_loiter_down_kw(0.0, 0.0, vz=0.7))
    tick()
    assert ("drone1", "land") in f.calls
    assert not any(x[1] == "goto_location" for x in f.calls)
    ev = next(e for e in log(c) if e["command"] == "land")
    assert ev["ok"] is False
    assert ev["message"] == "landing zone NOT checked: no vantage point inside the fence"


def test_pilot_command_or_px4_failsafe_during_standoff_look_stands_down(site):
    f, c, a = site
    tick = a.state.landing_guard_tick
    f.detections = lambda n: {"tracks": [], "camera": CAM_45}

    # 1. PX4 failsafe mid-standoff-look stands down without fighting PX4
    pos(f, -25.0, 0.0, -30.0, arming_state="ARMED", nav_state="AUTO_RTL", velocity_z=0.0,
        target_valid=True, target_type="POSITION", target_lat=SITE[0], target_lon=SITE[1])
    tick()
    pos(f, 0.0, 0.0, -27.0, **_rtl_loiter_down_kw(0.0, 0.0, vz=0.7))
    tick()
    standoff = next(x for x in f.calls if x[1] == "goto_location")[2]
    pos(f, standoff["north"], standoff["east"], -27.0)
    tick()
    assert a.state.lz_state["drone1"]["phase"] == "looking"

    n = len(f.calls)
    pos(f, standoff["north"], standoff["east"], -26.0, nav_state="AUTO_LAND", failsafe=True,
        failsafe_reasons=["battery_critical"])
    tick()
    assert "drone1" not in a.state.lz_state
    assert f.calls[n:] == []
    assert any(e["message"] == "landing-zone guard stood down: pilot/PX4 took over" for e in log(c))
    assert any(e["message"] == "landing zone NOT checked: PX4 failsafe landing (battery_critical)" for e in log(c))

    # 2. Pilot command during standoff look clears guard state and never sends land afterward
    f.states["drone1"].update(arming_state="DISARMED", failsafe=False, failsafe_reasons=[])
    tick()
    f.calls.clear()
    pos(f, 0.0, 0.0, -27.0, arming_state="ARMED", **_rtl_loiter_down_kw(0.0, 0.0, vz=0.7))
    tick()
    assert a.state.lz_state["drone1"]["phase"] == "looking"
    assert c.post("/api/v1/drones/drone1/goto", json={"north": 15, "east": 15, "altitude": 30}, headers=PILOT).status_code == 200
    assert "drone1" not in a.state.lz_state
    n2 = len(f.calls)
    tick()
    assert ("drone1", "land") not in f.calls[n2:]
