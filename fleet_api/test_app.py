import calendar
import json
import os
os.environ["FLEET_API_NO_AUTOSTART"] = "1"

import time

import pytest
from fastapi.testclient import TestClient

import app as appmod
import fleet as fleetmod
import geofence as geomod
import flights as flightsmod


def with_home(state):
    """A copy of a fake DroneState with drone_core's Home fields filled in.

    States that set no Home get one at the EKF origin (lat/lon = GPS minus the local offset), which is what
    these tests assumed before the fleet API took PX4's Home from drone_core. height_above_home follows
    local_z like drone_core's (home_z - local_z)."""
    st = dict(state)
    if "home_valid" not in st:
        try:
            lat, lon = float(st["latitude"]), float(st["longitude"])
            n, e = float(st.get("local_x") or 0.0), float(st.get("local_y") or 0.0)
            hlat, hlon = geomod.to_latlon((lat, lon), -n, -e)
        except (KeyError, TypeError, ValueError):
            hlat, hlon = None, None   # no GPS in this fake: Home has no lat/lon (no fence applies)
        st.update(home_valid=True, home_lat=hlat, home_lon=hlon, home_alt_amsl=100.0,
                  home_x=0.0, home_y=0.0, home_z=0.0, home_update_count=1)
    if st.get("home_valid") and "local_z" in st and st["local_z"] is not None and "height_above_home_fixed" not in st:
        st["height_above_home"] = round(float(st["home_z"]) - float(st["local_z"]), 3)
    elif not st.get("home_valid"):
        st["height_above_home"] = None
    return st


class FakeFleet:
    connected = True

    def __init__(self):
        self.calls = []
        self.states = {
            "drone1": {"arming_state": "DISARMED", "nav_state": "AUTO_LOITER", "landing_state": "LANDED",
                       "local_x": 1.0, "local_y": 2.0, "local_z": -0.1, "local_yaw": 0.5,
                       "battery_remaining": 0.9, "position_valid": True},
            "drone2": {"arming_state": "ARMED", "nav_state": "OFFBOARD", "landing_state": "AIRBORNE",
                       "local_x": 0.0, "local_y": 0.0, "local_z": -20.0, "local_yaw": 0.0,
                       "battery_remaining": 0.5},
        }
        self.online = {"drone1": True, "drone2": True}
        self.fail = set()
        self.fail_messages = {}
        self.trigger_messages = {}
        self.target_alt = {}

    def names(self):
        return sorted(self.states)

    def snapshot(self, name):
        if name not in self.states:
            return None
        st = with_home(self.states[name])
        return st, self.online[name], fleetmod.home_of_state(st)

    def trigger(self, name, service):
        if service in self.fail or service in self.fail_messages:
            raise fleetmod.CommandError(f"{service}: {self.fail_messages.get(service, 'rejected')}")
        self.calls.append((name, service))
        if service == "set_offboard":
            self.states[name]["nav_state"] = "OFFBOARD"
        elif service == "hold":
            st = self.states[name]
            st["nav_state"] = "AUTO_LOITER"
            if st.get("latitude") is not None and st.get("longitude") is not None:
                st.update(target_valid=True, target_type="LOITER", target_lat=st["latitude"], target_lon=st["longitude"])
        elif service == "land":
            self.states[name].update(nav_state="AUTO_LAND", target_type="LAND")
        elif service == "return_to_launch":
            self.states[name]["nav_state"] = "AUTO_RTL"
        return self.trigger_messages.get(service, "ok")

    def call(self, name, service, service_type, args=None):
        if service in self.fail:
            raise fleetmod.CommandError(f"{service}: rejected")
        self.calls.append((name, service, args))
        if service == "takeoff_to":  # simulate an instant takeoff
            home_z = with_home(self.states[name]).get("home_z") or 0.0   # PX4 takeoff: altitude above Home
            self.states[name].update(arming_state="ARMED", local_z=home_z - args["altitude"])
        elif service == "goto_location":
            st = self.states[name]
            st["nav_state"] = "AUTO_LOITER"
            # drone_core's local frame: north/east are from the EKF origin (GPS minus the local offset)
            try:
                origin = geomod.to_latlon((float(st["latitude"]), float(st["longitude"])),
                                          -float(st.get("local_x") or 0.0), -float(st.get("local_y") or 0.0))
            except (KeyError, TypeError, ValueError):
                origin = None
            if origin is not None:
                tlat, tlon = geomod.to_latlon(origin, args["north"], args["east"])
                st.update(target_valid=True, target_type="LOITER", target_lat=tlat, target_lon=tlon)
        return {"success": True, "message": "ok", "distance_m": 10.0, "speed_used": 3.0}

    def set_position(self, name, x, y, z, yaw):
        self.calls.append((name, "set_position", round(x, 2), round(y, 2), round(z, 2), round(yaw, 3)))
        self.states[name].update(arming_state="ARMED", local_z=z)  # simulate an instant climb
        return "ok"

    def upload_mission(self, name, items, cruise_speed=None):
        self.calls.append((name, "upload_mission", items))
        self.cruise_speed = cruise_speed
        return "ok"

    def mission_control(self, name, command):
        self.calls.append((name, "mission_control", command))
        return "ok"

    def mission_status(self, name):
        started = any(c[:3] == (name, "mission_control", "START") for c in self.calls if len(c) >= 3)
        return {"mission_valid": True, "mission_running": started, "current_item": 2, "total_items": 9, "mission_progress": 0.25,
                "mission_paused": getattr(self, "paused", False)}


class FakePlugins:
    """Stands in for plugin services: records calls, answers like a plugin would."""
    manifests = {"patrol": {"id": "patrol", "name": "Patrol", "operator": "patrol", "service_url": "http://fake"}}

    def __init__(self):
        self.calls = []
        self.reply = (200, "application/json", b'{"text": "2 points", "links": {"report": "r1"}}')

    def __call__(self, manifest, method, path, body=None, operator=None, caller=True, raw_body=None,
                 content_type="application/json", timeout=30):
        self.calls.append((manifest["id"], method, path, body if body is not None else raw_body, operator))
        return self.reply


@pytest.fixture
def env(tmp_path):
    f = FakeFleet()
    f.plugins = FakePlugins()
    a = appmod.create_app(fleet=f, tokens={"tr": "alice", "ta": "bob", "tp": "patrol"}, log_path=tmp_path / "log.jsonl",
                           control_path=tmp_path / "control.json", jobs_path=tmp_path / "jobs.json",
                           plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=tmp_path / "fence.json")
    return f, TestClient(a)


R = {"Authorization": "Bearer tr"}
A = {"Authorization": "Bearer ta"}
P = {"Authorization": "Bearer tp"}


def test_auth_required(env):
    f, c = env
    assert c.get("/api/v1/drones").status_code == 401
    assert c.get("/api/v1/drones", headers={"Authorization": "Bearer nope"}).status_code == 401
    assert c.get("/api/v1/health").status_code == 200


def test_list_and_summary(env):
    f, c = env
    drones = c.get("/api/v1/drones", headers=R).json()
    assert [d["name"] for d in drones] == ["drone1", "drone2"]
    d2 = drones[1]
    assert d2["armed"] and d2["position"]["altitude"] == 20.0 and d2["battery"]["percent"] == 50
    assert c.get("/api/v1/drones/nope", headers=R).status_code == 404


def test_takeoff_sequence(env):
    f, c = env
    r = c.post("/api/v1/drones/drone1/takeoff", json={"altitude": 15}, headers=R)
    assert r.status_code == 200, r.text
    assert f.calls == [("drone1", "takeoff_to", {"altitude": 15.0})]  # PX4 Takeoff mode


def test_goto_requires_flying_and_converts(env):
    f, c = env
    assert c.post("/api/v1/drones/drone1/goto", json={"north": 5, "east": 5}, headers=R).status_code == 422
    r = c.post("/api/v1/drones/drone2/goto", json={"north": 30, "east": -10, "heading": 90}, headers=R)
    assert r.status_code == 200, r.text
    name, svc, args = f.calls[-1]
    assert (name, svc) == ("drone2", "goto_location")  # PX4 reposition
    assert args["frame"] == 1 and args["north"] == 30.0 and args["east"] == -10.0
    assert args["altitude"] == 0.0 and args["heading_deg"] == 90.0 and args["speed"] == 0.0  # keep altitude


def test_one_pilot_per_drone(env):
    f, c = env
    assert c.post("/api/v1/drones/drone2/goto", json={"north": 1, "east": 1}, headers=R).status_code == 200
    # bob can't steer a drone alice holds...
    r = c.post("/api/v1/drones/drone2/goto", json={"north": 9, "east": 9}, headers=A)
    assert r.status_code == 409 and "alice" in r.json()["detail"]
    # ...but can always send safety commands, without taking control
    assert c.post("/api/v1/drones/drone2/return_home", headers=A).status_code == 200
    assert c.get("/api/v1/drones/drone2", headers=A).json()["controller"] == "alice"
    # take over requires force
    assert c.post("/api/v1/drones/drone2/control", json={}, headers=A).status_code == 409
    assert c.post("/api/v1/drones/drone2/control", json={"force": True}, headers=A).status_code == 200
    assert c.get("/api/v1/drones/drone2", headers=R).json()["controller"] == "bob"
    # release
    assert c.delete("/api/v1/drones/drone2/control", headers=R).status_code == 409
    assert c.delete("/api/v1/drones/drone2/control", headers=A).status_code == 200
    assert c.get("/api/v1/drones/drone2", headers=R).json()["controller"] is None


def test_offline_and_failures_logged(env):
    f, c = env
    f.online["drone1"] = False
    r = c.post("/api/v1/drones/drone1/arm", headers=R)
    assert r.status_code == 422 and "offline" in r.json()["detail"]
    f.online["drone1"] = True
    f.fail.add("arm")
    assert c.post("/api/v1/drones/drone1/arm", headers=R).status_code == 422
    log = c.get("/api/v1/log", headers=R).json()
    assert log[0]["command"] == "arm" and log[0]["ok"] is False and log[0]["operator"] == "alice"
    assert c.post("/api/v1/drones/drone1/fly_to_moon", headers=R).status_code == 404


def test_offline_drone_is_never_shown_with_its_last_values_as_current(env, monkeypatch):
    # the real fleet: drone_state stops (containers stopped) -> offline after STALE_AFTER, with its age
    rf = fleetmod.RosFleet("unused", 0)
    t = [1000.0]
    monkeypatch.setattr(fleetmod.time, "monotonic", lambda: t[0])
    rf._on_state("d", {**flying_at(3.0, 4.0, -0.1), "arming_state": "DISARMED", "gps_fix_type": "3D",
                       "global_position_valid": True, "can_arm": True, "battery_remaining": 0.8,
                       "critical_failures": [], "px4_data_problem": "", "px4_data_age_s": 0.2})
    state, online, _ = rf.snapshot("d")
    live = fleetmod.summarize("d", state, online, seen_age_s=rf.seen_age("d"))
    assert online and live["stale"] is False and live["stale_reason"] is None
    assert live["gps"]["fix"] == "3D" and live["health"]["can_arm"] is True and live["px4_data_age_s"] == 0.2
    t[0] += fleetmod.STALE_AFTER + 0.5
    state, online, _ = rf.snapshot("d")
    v = fleetmod.summarize("d", state, online, seen_age_s=rf.seen_age("d"))
    assert not online and v["stale"] is True and v["last_seen_s"] == 3.5
    assert v["stale_reason"] == "no status from d's onboard node for 4 s (last values are not current)"
    assert v["health"]["can_arm"] is None and v["health"]["failures"] == [v["stale_reason"]]
    assert v["gps"]["fix"] == "UNKNOWN" and v["gps"]["valid"] is False and v["gps"]["satellites"] is None
    assert v["mode"] == "UNKNOWN" and v["landed_state"] == "UNKNOWN"
    assert v["battery"]["percent"] is None and v["battery"]["warning"] == "UNKNOWN"
    assert v["position"]["valid"] is False
    assert v["gps"]["lat"] == state["latitude"]   # kept only as where it was last seen
    # through the API (REST and telemetry) and pre-flight
    f, c = env
    f.states["drone1"].update({"gps_fix_type": "3D", "can_arm": True})
    f.online["drone1"] = False
    d = c.get("/api/v1/drones/drone1", headers=R).json()
    assert d["stale"] is True and d["health"]["can_arm"] is None and d["gps"]["fix"] == "UNKNOWN"
    assert d["mode"] == "UNKNOWN"
    assert next(x for x in c.get("/api/v1/drones", headers=R).json() if x["name"] == "drone1")["stale"] is True
    with c.websocket_connect("/api/v1/telemetry?token=tr") as ws:
        tele = next(x for x in ws.receive_json()["drones"] if x["name"] == "drone1")
    assert tele["stale"] is True and tele["health"]["can_arm"] is None and tele["gps"]["fix"] == "UNKNOWN"


def test_px4_data_stale_on_a_running_drone_is_shown_with_drone_cores_reason():
    problem = "PX4 data stale: vehicle_status 2.4 s old (uXRCE-DDS link to PX4 down?)"
    v = fleetmod.summarize("d", {"nav_state": "UNKNOWN", "can_arm": False, "gps_fix_type": "NONE",
                                 "critical_failures": [problem], "px4_data_problem": problem,
                                 "px4_data_age_s": 2.43}, True, seen_age_s=0.1)
    assert v["online"] and v["stale"] is True and v["stale_reason"] == problem and v["px4_data_age_s"] == 2.4
    assert v["health"]["can_arm"] is False and problem in v["health"]["failures"]
    # an older drone_core without the field: no claim either way
    assert fleetmod.summarize("d", {"can_arm": True}, True)["stale"] is False


def test_validation(env):
    f, c = env
    assert c.post("/api/v1/drones/drone1/takeoff", json={"altitude": 500}, headers=R).status_code == 422
    assert c.post("/api/v1/drones/drone2/goto", json={"north": "x"}, headers=R).status_code == 422
    assert f.calls == []


def test_telemetry_ws(env):
    f, c = env
    with c.websocket_connect("/api/v1/telemetry?token=tr") as ws:
        msg = ws.receive_json()
        assert msg["type"] == "fleet" and msg["connected"] and len(msg["drones"]) == 2
        assert "raw" not in msg["drones"][0]
    with c.websocket_connect("/api/v1/telemetry?token=tr&raw=1") as ws:
        assert ws.receive_json()["drones"][1]["raw"]["nav_state"] == "OFFBOARD"


def test_websockets_take_the_authorization_header(env):
    from starlette.websockets import WebSocketDisconnect
    f, c = env
    with c.websocket_connect("/api/v1/telemetry", headers=R) as ws:
        assert ws.receive_json()["type"] == "fleet"
    with c.websocket_connect("/api/v1/traffic/stream", headers=R) as ws:
        assert ws.receive_json()["type"] == "traffic"
    with c.websocket_connect("/api/v1/events?drone=drone2", headers=R) as ws:
        c.post("/api/v1/drones/drone2/hold", headers=R)
        assert ws.receive_json()["command"] == "hold"
    for path in ("/api/v1/telemetry", "/api/v1/traffic/stream", "/api/v1/events"):
        for headers in ({"Authorization": "Bearer nope"}, {}):
            with pytest.raises(WebSocketDisconnect) as e:
                with c.websocket_connect(path, headers=headers) as ws:
                    ws.receive_json()
            assert e.value.code == 4401, (path, headers)
        # a bad header is refused even with a good ?token=
        with pytest.raises(WebSocketDisconnect) as e:
            with c.websocket_connect(path + "?token=tr", headers={"Authorization": "Bearer nope"}) as ws:
                ws.receive_json()
        assert e.value.code == 4401
        # the scheme is case-insensitive; another scheme (a proxy's Basic) leaves ?token= in charge
        with c.websocket_connect(path, headers={"Authorization": "bearer tr"}):
            pass
        with c.websocket_connect(path + "?token=tr", headers={"Authorization": "Basic dXNlcjpwdw=="}):
            pass


def test_websockets_still_take_the_token_query(env):
    f, c = env
    with c.websocket_connect("/api/v1/telemetry?token=tr") as ws:
        assert ws.receive_json()["type"] == "fleet"
    with c.websocket_connect("/api/v1/traffic/stream?token=tr") as ws:
        assert ws.receive_json()["type"] == "traffic"
    with c.websocket_connect("/api/v1/events?token=tr&drone=drone2") as ws:
        c.post("/api/v1/drones/drone2/hold", headers=R)
        assert ws.receive_json()["command"] == "hold"


def test_command_log_records_which_client_sent_it(env):
    f, c = env
    ui = {"X-DroneOS-Client": "command-center", "X-DroneOS-UI-Plugin": "patrol"}
    assert c.post("/api/v1/drones/drone2/hold", headers={**R, **ui}).status_code == 200
    assert c.get("/api/v1/log", headers=R).json()[0]["via"] == {"client": "command-center", "plugin": "patrol"}
    assert c.post("/api/v1/drones/drone2/hold", headers={**R, "X-DroneOS-Client": "sdk"}).status_code == 200
    assert c.get("/api/v1/log", headers=R).json()[0]["via"] == {"client": "sdk"}
    assert c.post("/api/v1/drones/drone2/hold", headers=R).status_code == 200
    assert "via" not in c.get("/api/v1/log", headers=R).json()[0]
    bad = {"X-DroneOS-Client": "<script>" + "x" * 100}
    assert c.post("/api/v1/drones/drone2/hold", headers={**R, **bad}).status_code == 200
    via = c.get("/api/v1/log", headers=R).json()[0]["via"]["client"]
    assert len(via) == 64 and via.startswith("_script_")


def test_via_headers_never_grant_anything(ops):
    f, c, _ = ops
    v = c.post("/api/v1/operators", json={"name": "vic", "role": "viewer"}, headers=_h("tr")).json()["token"]
    ui = {"X-DroneOS-Client": "command-center", "X-DroneOS-UI-Plugin": "patrol"}
    assert c.post("/api/v1/drones/drone2/hold", json={}, headers={**_h(v), **ui}).status_code == 403
    assert c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers={**_h(v), **ui}).status_code == 403
    assert c.post("/api/v1/drones/drone2/hold", json={}, headers=ui).status_code == 401


# PX4 Home 20 m north, 5 m west and 1.2 m below the EKF origin (the drone was carried after power-on, or
# re-armed at a rally point): every "from home" / "above Home" value must use it, never the origin.
ORIGIN = (47.3977, 8.5456)
HOME_LL = geomod.to_latlon(ORIGIN, 20.0, -5.0)
HOME = {"home_valid": True, "home_lat": HOME_LL[0], "home_lon": HOME_LL[1], "home_alt_amsl": 488.8,
        "home_x": 20.0, "home_y": -5.0, "home_z": -1.2, "home_update_count": 4}
NO_HOME = {**HOME, "home_valid": False, "height_above_home": None}


def flying_at(n, e, z, home=HOME, **kw):
    """A flying drone at local NED (n, e, z) with GPS to match the EKF origin, and the given Home."""
    lat, lon = geomod.to_latlon(ORIGIN, n, e)
    st = {"arming_state": "ARMED", "nav_state": "AUTO_LOITER", "landing_state": "AIRBORNE", "local_x": n,
          "local_y": e, "local_z": z, "latitude": lat, "longitude": lon, "position_valid": True, **home, **kw}
    if home.get("home_valid") and "height_above_home" not in kw:
        st["height_above_home"] = round(home["home_z"] - z, 3)
    return st


def test_snapshot_and_summary_use_drone_core_home():
    rf = fleetmod.RosFleet("unused", 0)
    rf._on_state("d", {"arming_state": "DISARMED", "local_z": -0.9, **HOME})
    rf._on_state("d", flying_at(30.0, 2.0, -16.2, height_above_home=15.0))
    state, online, home = rf.snapshot("d")
    assert online and home["x"] == 20.0 and home["y"] == -5.0 and home["z"] == -1.2
    v = fleetmod.summarize("d", state, online)
    assert v["position"]["altitude"] == 15.0          # drone_core's height_above_home, not -local_z or a disarmed z
    assert (v["position"]["north"], v["position"]["east"]) == (10.0, 7.0)   # local - Home
    assert v["home"] == {"lat": HOME_LL[0], "lon": HOME_LL[1], "alt_amsl": 488.8, "valid": True}
    assert geomod.home_of(state) == HOME_LL


def test_summary_without_home_is_null():
    for home in (NO_HOME, {}):
        v = fleetmod.summarize("d", flying_at(30.0, 2.0, -16.2, home=home, height_above_home=15.0), True)
        assert v["position"]["altitude"] is None and v["position"]["north"] is None and v["position"]["east"] is None
        assert v["home"] == {"lat": None, "lon": None, "alt_amsl": None, "valid": False}
        assert geomod.home_of(flying_at(1, 1, -5, home=home)) is None
    # Home valid but no local position: no N/E and no height (drone_core sends NaN -> null)
    v = fleetmod.summarize("d", {**HOME, "local_x": None, "local_y": None, "height_above_home": None}, True)
    assert v["position"]["north"] is None and v["position"]["altitude"] is None and v["home"]["valid"] is True


def test_commands_convert_from_home_to_px4_local(env):
    f, c = env
    f.states["drone2"] = flying_at(20.0, -5.0, -16.2)
    f.target_alt.clear()
    assert c.post("/api/v1/drones/drone2/goto", json={"north": 10, "east": 0, "altitude": 15}, headers=R).status_code == 200
    goto = [x for x in f.calls if x[1] == "goto_location"][-1][2]
    assert (goto["north"], goto["east"], goto["altitude"]) == (30.0, -5.0, 15.0)  # drone_core makes altitude AMSL itself
    assert c.post("/api/v1/drones/drone2/orbit", json={"north": -4, "east": 6, "radius": 10, "speed": 2},
                  headers=R).status_code == 200
    orbit = [x for x in f.calls if x[1] == "orbit"][-1][2]
    assert (orbit["north"], orbit["east"]) == (16.0, 1.0)
    r = c.post("/api/v1/drones/drone2/patrol", json={"route": [[10, 0], [10, 10]], "altitude": 15}, headers=R)
    assert r.status_code == 200, r.text
    items = [x for x in f.calls if x[1] == "upload_mission"][-1][2]
    assert [(i["latitude"], i["longitude"], i["altitude"]) for i in items[:2]] == [(30.0, -5.0, -16.2), (30.0, 5.0, -16.2)]


def test_patrol_from_the_ground_waits_for_height_above_home(env):
    f, c = env
    st = flying_at(20.0, -5.0, -1.2)
    st.update(arming_state="DISARMED", landing_state="ON_GROUND")
    f.states["drone1"] = st
    r = c.post("/api/v1/drones/drone1/patrol", json={"route": [[10, 0]], "altitude": 15}, headers=R)
    assert r.status_code == 200, r.text
    items = [x for x in f.calls if x[1] == "upload_mission"][-1][2]
    assert (items[0]["latitude"], items[0]["longitude"], items[0]["altitude"]) == (30.0, -5.0, -16.2)


def test_home_relative_commands_refused_without_home(env):
    f, c = env
    f.states["drone2"] = flying_at(20.0, -5.0, -16.2, home=NO_HOME)
    st = flying_at(0.0, 0.0, -0.1, home=NO_HOME)
    st.update(arming_state="DISARMED", landing_state="ON_GROUND")
    f.states["drone1"] = st
    for drone, cmd, body in (("drone2", "goto", {"north": 10, "east": 0}),
                             ("drone2", "goto", {"north": 10, "east": 0, "altitude": 15}),
                             ("drone2", "orbit", {"north": 10, "east": 0, "radius": 10, "speed": 2}),
                             ("drone2", "patrol", {"route": [[10, 0]], "altitude": 15}),
                             ("drone1", "takeoff", {"altitude": 15}),
                             ("drone1", "patrol", {"route": [[10, 0]], "altitude": 15})):
        n = len(f.calls)
        r = c.post(f"/api/v1/drones/{drone}/{cmd}", json=body, headers=R)
        assert r.status_code == 422 and "PX4 Home is not known" in r.json()["detail"], (cmd, r.text)
        assert not [x for x in f.calls[n:] if x[1] in ("goto_location", "orbit", "upload_mission", "takeoff_to")]
    v = c.get("/api/v1/drones/drone2", headers=R).json()
    assert v["position"]["altitude"] is None and v["position"]["north"] is None and v["home"]["valid"] is False
    # Not home-relative: still allowed
    assert c.post("/api/v1/drones/drone2/hold", json={}, headers=R).status_code == 200


def test_raw_view_has_no_home_z(env):
    f, c = env
    v = c.get("/api/v1/drones/drone1?raw=1", headers=R).json()
    assert "home_z" not in v and "raw" in v and v["home"]["valid"] is True


def test_detection_ground_spots_are_from_home():
    rf = fleetmod.RosFleet("unused", 0)
    rf._on_state("d", flying_at(30.0, 2.0, -21.2))   # 20 m above Home, 10 m N / 7 m E of it
    cam = {"pitch_deg": 90, "hfov_deg": 60, "width": 640, "height": 480}
    obj = {"label": "person", "score": 0.9, "box": [0.45, 0.45, 0.55, 0.5]}
    rf._on_detections("d", {"data": json.dumps({"objects": [obj], "camera": cam,
                                                "pose": {"north": 30.0, "east": 2.0, "heading_deg": 0.0}})})
    det = rf.detections("d")
    g = det["objects"][0]["ground"]
    assert abs(g["north"] - 10.0) < 0.5 and abs(g["east"] - 7.0) < 0.5
    assert det["pose"]["north"] == 10.0 and det["pose"]["east"] == 7.0
    rf._on_state("d", flying_at(30.0, 2.0, -21.2, home=NO_HOME))
    rf._on_detections("d", {"data": json.dumps({"objects": [obj], "camera": cam,
                                                "pose": {"north": 30.0, "east": 2.0, "heading_deg": 0.0}})})
    assert rf.detections("d")["objects"][0]["ground"] is None


def test_flight_log_rows_carry_height_above_home(tmp_path):
    rf = fleetmod.RosFleet("unused", 0, flight_store=flightsmod.FlightStore(str(tmp_path)))
    rf._record_flight_sample("d", flying_at(30.0, 2.0, -21.2))
    rf._record_flight_sample("d", flying_at(30.0, 2.0, -21.2, home=NO_HOME))
    rows = rf._flight_logs["d"]["rows"]
    assert rows[0]["height_above_home"] == 20.0 and "agl" not in rows[0]
    assert rows[1]["height_above_home"] is None


def test_home_change_in_flight_is_logged_once(env):
    f, c = env
    a = c.app
    st = flying_at(20.0, -5.0, -16.2)
    a.state.on_state("drone2", dict(st))
    st.update(home_update_count=5)            # PX4's own Home set at takeoff detection: not reported
    a.state.on_state("drone2", dict(st))
    time.sleep(0)
    log_ = lambda: [e for e in c.get("/api/v1/log?drone=drone2", headers=R).json() if e["command"] == "home_changed"]
    assert log_() == []
    import app as _a
    old = _a.HOME_SETTLE_S
    _a.HOME_SETTLE_S = 0.0
    try:
        st.update(home_update_count=1)        # Home source restarted: new count, same Home -> not a change
        a.state.on_state("drone2", dict(st))
        assert log_() == []
        st.update(home_update_count=6, home_lat=HOME_LL[0] + 1e-4, home_x=31.1)
        a.state.on_state("drone2", dict(st))
        a.state.on_state("drone2", dict(st))   # same count again: no second event
    finally:
        _a.HOME_SETTLE_S = old
    ev = log_()
    assert len(ev) == 1 and ev[0]["message"].startswith("PX4 Home changed in flight") and ev[0]["args"]["update_count"] == 6


def test_config_geofence_limits_come_from_manifest_pins(env, tmp_path, monkeypatch):
    import preflight as pf
    _, c = env
    cfg = c.get("/api/v1/config", headers=R).json()["geofence"]
    assert cfg == {"radius_m": None, "max_altitude_m": 50.0}     # bundled: GF_MAX_VER_DIST {max: 50}, no GF_MAX_HOR_DIST
    m = json.loads(pf.BUNDLED.read_text())
    m["px4_params"].update(GF_MAX_HOR_DIST=300, GF_MAX_VER_DIST={"min": 20, "max": 60})
    p = tmp_path / "m.json"
    p.write_text(json.dumps(m))
    monkeypatch.setattr(pf, "BUNDLED", p)
    assert c.get("/api/v1/config", headers=R).json()["geofence"] == {"radius_m": 300.0, "max_altitude_m": 60.0}
    del m["px4_params"]["GF_MAX_VER_DIST"]
    p.write_text(json.dumps(m))
    assert c.get("/api/v1/config", headers=R).json()["geofence"] == {"radius_m": 300.0, "max_altitude_m": None}


def test_goto_holds_commanded_altitude(env):
    f, c = env
    f.target_alt["drone2"] = 25.0          # commanded 25 m, currently reading 20 m
    c.post("/api/v1/drones/drone2/goto", json={"north": 5, "east": 5}, headers=R)
    assert f.calls[-1][2]["altitude"] == 25.0
    c.post("/api/v1/drones/drone2/land", headers=R)
    assert "drone2" not in f.target_alt


def test_patrol_takes_off_then_runs_onboard(env):
    f, c = env
    r = c.post("/api/v1/drones/drone1/patrol", json={"route": [[40, 0], [40, 30]], "altitude": 15, "loops": 2}, headers=R)
    assert r.status_code == 200, r.text
    assert [x[1] for x in f.calls] == ["takeoff_to", "upload_mission", "mission_control"]
    items = f.calls[1][2]
    assert len(items) == 5 and items[-1]["command"] == 20               # 2 points x 2 loops, then return home
    assert items[0]["latitude"] == 40 and items[0]["altitude"] == -15.0  # north; altitude above the ground
    assert f.calls[2][2] == "START"
    s = c.get("/api/v1/drones/drone1/patrol", headers=R).json()
    assert s["running"] and s["items"] == 9


def test_patrol_validation(env):
    f, c = env
    for body in [{}, {"route": []}, {"route": [[1]]}, {"route": [[0, 0]], "loops": 0}, {"route": [[0, 0]], "altitude": 1}]:
        assert c.post("/api/v1/drones/drone2/patrol", json=body, headers=R).status_code == 422, body
    assert f.calls == []


def test_control_survives_restart(tmp_path):
    f = FakeFleet()
    keys = {"tr": "alice", "ta": "bob"}
    c1 = TestClient(appmod.create_app(fleet=f, tokens=keys, log_path=tmp_path / "l", control_path=tmp_path / "c.json", jobs_path=tmp_path / "j.json", plugins={}))
    assert c1.post("/api/v1/drones/drone2/control", json={}, headers=R).status_code == 200
    c2 = TestClient(appmod.create_app(fleet=f, tokens=keys, log_path=tmp_path / "l", control_path=tmp_path / "c.json", jobs_path=tmp_path / "j.json", plugins={}))
    assert c2.get("/api/v1/drones/drone2", headers=A).json()["controller"] == "alice"
    assert c2.post("/api/v1/drones/drone2/goto", json={"north": 1, "east": 1}, headers=A).status_code == 409


def test_job_start_hands_control_to_the_plugin(env):
    f, c = env
    r = c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol", "args": {"altitude": 30}}, headers=R)
    assert r.status_code == 200, r.text
    job = r.json()
    assert job["plugin"] == "patrol" and job["operator"] == "alice" and job["links"] == {"report": "r1"}
    pid, method, path, body, _ = f.plugins.calls[0]
    assert (pid, method, path) == ("patrol", "POST", "/jobs") and body["job"]["id"] == job["id"]
    assert c.get("/api/v1/drones/drone1", headers=R).json()["controller"] == "patrol"
    # one job per drone
    assert c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol"}, headers=R).status_code == 409
    assert c.get("/api/v1/jobs/active", headers=R).json()["drone1"]["id"] == job["id"]
    # only the plugin ends it with a result; that frees the drone
    r = c.request("DELETE", "/api/v1/drones/drone1/job", json={"id": job["id"], "result": "completed", "reason": "4/4"}, headers=P)
    assert r.status_code == 200 and r.json()["result"] == "completed"
    assert c.get("/api/v1/drones/drone1/job", headers=R).json() is None
    assert c.get("/api/v1/drones/drone1", headers=R).json()["controller"] is None
    assert c.get("/api/v1/jobs?drone=drone1", headers=R).json()[0]["reason"] == "4/4"


def test_job_refused_by_plugin_frees_the_drone(env):
    f, c = env
    f.plugins.reply = (422, "application/json", b'{"detail": "drone1 has no route"}')
    r = c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol"}, headers=R)
    assert r.status_code == 422 and "no route" in r.json()["detail"]
    assert c.get("/api/v1/drones/drone1/job", headers=R).json() is None
    assert c.get("/api/v1/drones/drone1", headers=R).json()["controller"] is None
    assert c.get("/api/v1/jobs", headers=R).json()[0]["result"] == "failed"
    assert c.post("/api/v1/drones/drone1/job", json={"plugin": "nope"}, headers=R).status_code == 404


def test_operator_stepping_in_stops_the_job(env):
    f, c = env
    c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=R)
    # hold pauses (job stays), return home ends it, and the plugin is told
    assert c.post("/api/v1/drones/drone2/hold", headers=A).status_code == 200
    assert c.get("/api/v1/drones/drone2/job", headers=R).json() is not None
    assert c.post("/api/v1/drones/drone2/goto", json={"north": 1, "east": 1}, headers=A).status_code == 409  # plugin flies it
    assert c.post("/api/v1/drones/drone2/return_home", headers=A).status_code == 200
    assert c.get("/api/v1/drones/drone2/job", headers=R).json() is None
    h = c.get("/api/v1/jobs?drone=drone2", headers=R).json()[0]
    assert h["result"] == "stopped" and "bob" in h["reason"]
    assert f.plugins.calls[-1][1:3] == ("POST", f"/jobs/{h['id']}/stopped")
    assert c.get("/api/v1/drones/drone2", headers=R).json()["controller"] is None
    # taking control also stops a job
    c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=R)
    assert c.post("/api/v1/drones/drone2/control", json={"force": True}, headers=A).status_code == 200
    assert c.get("/api/v1/jobs?drone=drone2", headers=R).json()[0]["reason"] == "bob took control"


def test_px4_failsafe_ends_the_job_so_its_plugin_cannot_override_return(env):
    f, c = env
    c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=R)
    check = c.app.state.check_failsafe
    check({}, time.time())
    assert c.get("/api/v1/drones/drone2/job", headers=R).json() is not None       # no failsafe: job keeps going
    f.states["drone2"].update(failsafe=True, failsafe_reasons=["gcs_connection_lost"], nav_state="AUTO_RTL")
    check({}, time.time())
    assert c.get("/api/v1/drones/drone2/job", headers=R).json() is None
    h = c.get("/api/v1/jobs?drone=drone2", headers=R).json()[0]
    assert h["result"] == "stopped" and "gcs_connection_lost" in h["reason"]
    assert f.plugins.calls[-1][1:3] == ("POST", f"/jobs/{h['id']}/stopped")
    assert c.get("/api/v1/drones/drone2", headers=R).json()["controller"] is None
    assert not any(x[0] == "drone2" and x[1] == "hold" for x in f.calls)          # never cancels PX4's Return


def test_failsafe_or_return_refuses_plugin_goto_and_stops_job(env):
    f, c = env
    assert c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=R).status_code == 200
    f.states["drone2"].update(failsafe=True, failsafe_reasons=["gcs_connection_lost"], nav_state="AUTO_LOITER")
    n = len(f.calls)
    r = c.post("/api/v1/drones/drone2/goto", json={"north": 10, "east": 10}, headers=P)
    assert r.status_code == 409 and r.json()["detail"] == "PX4 failsafe/return active; job stopped"
    assert c.get("/api/v1/drones/drone2/job", headers=R).json() is None
    assert c.get("/api/v1/drones/drone2", headers=R).json()["controller"] is None
    assert f.calls[n:] == []
    # Even after the job was stopped, a racing plugin command during failsafe still cannot reclaim control
    r2 = c.post("/api/v1/drones/drone2/goto", json={"north": 10, "east": 10}, headers=P)
    assert r2.status_code == 409 and f.calls[n:] == []
    # Also refuses non-safety plugin commands when failsafe cleared but nav_state is AUTO_RTL/AUTO_LAND/AUTO_DESCEND
    for nav in ("AUTO_RTL", "AUTO_LAND", "AUTO_DESCEND"):
        f.states["drone2"].update(failsafe=False, failsafe_reasons=[], nav_state=nav)
        assert c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=R).status_code == 200
        n = len(f.calls)
        r_nav = c.post("/api/v1/drones/drone2/goto", json={"north": 5, "east": 5}, headers=P)
        assert r_nav.status_code == 409 and r_nav.json()["detail"] == "PX4 failsafe/return active; job stopped"
        assert c.get("/api/v1/drones/drone2/job", headers=R).json() is None
        assert f.calls[n:] == []
    # Pilot safety commands stay allowed
    assert c.post("/api/v1/drones/drone2/hold", headers=R).status_code == 200


def test_state_change_into_failsafe_stops_job_immediately(tmp_path):
    rf = fleetmod.RosFleet("unused", 0)
    rf._flight_store = fleetmod.flightsmod.FlightStore(tmp_path / "flights")
    plugins = FakePlugins()
    rf._on_state("drone1", {"arming_state": "ARMED", "nav_state": "OFFBOARD", "failsafe": False, "local_z": -20.0})
    a = appmod.create_app(fleet=rf, tokens={"tr": "alice", "tp": "patrol"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "control.json", jobs_path=tmp_path / "jobs.json",
                          plugins=FakePlugins.manifests, plugin_call=plugins, geofence_path=tmp_path / "fence.json")
    a.state.traffic.enabled = False
    c = TestClient(a)
    job = c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol"}, headers=R).json()
    assert c.get("/api/v1/drones/drone1/job", headers=R).json()["id"] == job["id"]
    rf._on_state("drone1", {"arming_state": "ARMED", "nav_state": "AUTO_RTL", "failsafe": True,
                            "failsafe_reasons": ["gcs_connection_lost"], "local_z": -20.0})
    assert c.get("/api/v1/drones/drone1/job", headers=R).json() is None
    assert c.get("/api/v1/drones/drone1", headers=R).json()["controller"] is None
    ended = c.get("/api/v1/jobs?drone=drone1", headers=R).json()[0]
    assert ended["result"] == "stopped" and "gcs_connection_lost" in ended["reason"]
    assert plugins.calls[-1][1:3] == ("POST", f"/jobs/{job['id']}/stopped")


def test_taking_over_a_flying_job_holds_the_drone_but_not_a_return(env):
    f, c = env
    c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=R)
    n = len(f.calls)
    assert c.post("/api/v1/drones/drone2/control", json={"force": True}, headers=A).status_code == 200
    assert ("drone2", "hold") in [x[:2] for x in f.calls[n:]]
    c.delete("/api/v1/drones/drone2/control?force=true", headers=A)
    c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=R)
    f.states["drone2"]["nav_state"] = "AUTO_RTL"
    n = len(f.calls)
    assert c.post("/api/v1/drones/drone2/control", json={"force": True}, headers=A).status_code == 200
    assert ("drone2", "hold") not in [x[:2] for x in f.calls[n:]]


def test_plugin_proxy(env):
    f, c = env
    f.plugins.reply = (200, "application/json", b'{"points": []}')
    r = c.get("/api/v1/plugins/patrol/drones/drone1/route?x=1", headers=R)
    assert r.status_code == 200 and r.json() == {"points": []}
    assert f.plugins.calls[-1] == ("patrol", "GET", "/drones/drone1/route?x=1", None, "alice")
    assert c.post("/api/v1/plugins/patrol/jobs", json={}, headers=R).status_code == 403
    assert c.get("/api/v1/plugins/patrol/routes").status_code == 401
    assert [p["id"] for p in c.get("/api/v1/plugins", headers=R).json()] == ["patrol"]


def test_event_stream(env):
    f, c = env
    with c.websocket_connect("/api/v1/events?token=tr&drone=drone2") as ws:
        c.post("/api/v1/drones/drone1/hold", headers=R)          # other drone: filtered out
        c.post("/api/v1/drones/drone2/hold", headers=R)
        e = ws.receive_json()
        assert e["drone"] == "drone2" and e["command"] == "hold" and e["operator"] == "alice"


def test_patrol_refuses_while_one_runs_and_clears_a_paused_one(env):
    f, c = env
    body = {"route": [[40, 0], [40, 30]], "altitude": 15}
    assert c.post("/api/v1/drones/drone2/patrol", json=body, headers=R).status_code == 200
    r = c.post("/api/v1/drones/drone2/patrol", json=body, headers=R)
    assert r.status_code == 422 and "already running" in r.json()["detail"]
    f.paused = True
    assert c.post("/api/v1/drones/drone2/patrol", json=body, headers=R).status_code == 200
    ctl = [x[2] for x in f.calls if x[1] == "mission_control"]
    assert ctl[-2:] == ["STOP", "START"]


def test_watchdog_ends_orphaned_jobs(env):
    f, c = env
    c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol"}, headers=R)   # drone1 is landed in the fake
    check, since = c.app.state.check_orphans, {}
    t0 = time.time() + 300                    # job is old enough
    check(since, t0)
    assert c.get("/api/v1/drones/drone1/job", headers=R).json() is not None     # just landed: wait
    check(since, t0 + appmod.JOB_ORPHAN_S + 1)
    assert c.get("/api/v1/drones/drone1/job", headers=R).json() is None
    assert c.get("/api/v1/jobs", headers=R).json()[0]["result"] == "failed"
    assert c.get("/api/v1/drones/drone1", headers=R).json()["controller"] is None


# -- plugins installed while running -----------------------------------------

def _h(t):
    return {"Authorization": " ".join(["Bea" + "rer", t])}


@pytest.fixture
def live(tmp_path):
    f = FakeFleet()
    f.plugins = FakePlugins()
    bundled = tmp_path / "plugins"
    bundled.mkdir()
    a = appmod.create_app(fleet=f, tokens={"tr": "alice", "ta": "bob"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "control.json", jobs_path=tmp_path / "jobs.json",
                          plugins=None, plugin_call=f.plugins, admins="alice",
                          installed_plugins_path=tmp_path / "installed.json")
    a_plugins_dir = bundled
    return f, TestClient(a), a_plugins_dir, tmp_path


@pytest.fixture(autouse=True)
def _bundled_env(monkeypatch, tmp_path):
    monkeypatch.setenv("FLEET_API_PLUGINS", str(tmp_path / "plugins"))
    monkeypatch.setenv("FLEET_API_OPERATORS", str(tmp_path / "operators.json"))       # never the real one
    monkeypatch.setenv("FLEET_API_INSTALLED_PLUGINS", str(tmp_path / "installed.json"))
    monkeypatch.setenv("FLEET_API_GEOFENCE", str(tmp_path / "geofence.json"))          # never the real one


SPOT = {"id": "spot", "name": "Spot", "version": "0.1", "service_url": "http://127.0.0.1:8199", "ui": "/ui/job.js"}


def test_install_plugin_live_and_its_token_works(live):
    f, c, _, tmp = live
    assert c.post("/api/v1/plugins", json=SPOT, headers=_h("ta")).status_code == 403   # bob isn't an admin
    r = c.post("/api/v1/plugins", json=SPOT, headers=_h("tr"))
    assert r.status_code == 200, r.text
    body = r.json()
    assert body["created"] and body["token"].startswith("dpl_") and body["plugin"]["source"] == "installed"
    assert body["token"] not in (tmp / "installed.json").read_text()                    # only the hash is kept
    assert [p["id"] for p in c.get("/api/v1/plugins", headers=_h("ta")).json()] == ["spot"]
    tok = body["token"]
    assert c.get("/api/v1/me", headers=_h(tok)).json()["operator"] == "spot"
    # a job runs through it like any plugin
    j = c.post("/api/v1/drones/drone1/job", json={"plugin": "spot", "args": {}}, headers=_h("ta"))
    assert j.status_code == 200, j.text
    assert c.delete("/api/v1/plugins/spot", headers=_h("tr")).status_code == 409        # job running
    assert c.request("DELETE", "/api/v1/drones/drone1/job", json={"result": "completed"}, headers=_h(tok)).json()["result"] == "completed"
    # update keeps the token, rotate gives a new one
    r2 = c.post("/api/v1/plugins", json={**SPOT, "version": "0.2"}, headers=_h("tr")).json()
    assert r2["created"] is False and r2["token"] is None
    assert c.get("/api/v1/me", headers=_h(tok)).status_code == 200
    r3 = c.post("/api/v1/plugins?rotate_token=true", json=SPOT, headers=_h("tr")).json()
    assert r3["token"] and c.get("/api/v1/me", headers=_h(tok)).status_code == 401
    # removal revokes it
    assert c.delete("/api/v1/plugins/spot", headers=_h("tr")).status_code == 200
    assert c.get("/api/v1/me", headers=_h(r3["token"])).status_code == 401
    assert c.get("/api/v1/plugins", headers=_h("ta")).json() == []
    kinds = [e["command"] for e in c.get("/api/v1/log", headers=_h("ta")).json()]
    assert "plugin_install" in kinds and "plugin_remove" in kinds


def test_installed_plugins_survive_a_restart(live, tmp_path):
    f, c, _, tmp = live
    tok = c.post("/api/v1/plugins", json=SPOT, headers=_h("tr")).json()["token"]
    a2 = appmod.create_app(fleet=f, tokens={"tr": "alice"}, log_path=tmp / "log.jsonl", control_path=tmp / "c2.json",
                           jobs_path=tmp / "j2.json", plugins=None, plugin_call=f.plugins, admins="alice",
                           installed_plugins_path=tmp / "installed.json")
    c2 = TestClient(a2)
    assert c2.get("/api/v1/me", headers=_h(tok)).json()["operator"] == "spot"
    assert [p["id"] for p in c2.get("/api/v1/plugins", headers=_h("tr")).json()] == ["spot"]


def test_bundled_folder_is_picked_up_without_restart(live):
    import json as _json
    f, c, bundled, _ = live
    assert c.get("/api/v1/plugins", headers=_h("tr")).json() == []
    (bundled / "hello").mkdir()
    (bundled / "hello" / "droneos-plugin.json").write_text(_json.dumps({"id": "hello", "service_url": "http://x:1"}))
    time.sleep(1.1)   # rescans at most once a second
    ps = c.get("/api/v1/plugins", headers=_h("tr")).json()
    assert [(p["id"], p["source"]) for p in ps] == [("hello", "bundled")]
    # can't install over it or remove it through the API
    assert c.post("/api/v1/plugins", json={"id": "hello", "service_url": "http://y:2"}, headers=_h("tr")).status_code == 422
    assert c.delete("/api/v1/plugins/hello", headers=_h("tr")).status_code == 409
    (bundled / "hello" / "droneos-plugin.json").unlink()
    time.sleep(1.1)
    assert c.get("/api/v1/plugins", headers=_h("tr")).json() == []


def test_install_rejects_bad_or_clashing_manifests(live):
    f, c, _, _ = live
    bad = [{"id": "Spot", "service_url": "http://a:1"},                 # id rules
           {"id": "spot"},                                              # no service_url
           {"id": "spot", "service_url": "file:///etc/passwd"},
           {"id": "spot", "service_url": "http://a:1", "operator": "alice"},   # a person's name
           {"id": "spot", "service_url": "http://a:1", "ui": "job.js"}]
    for m in bad:
        assert c.post("/api/v1/plugins", json=m, headers=_h("tr")).status_code == 422, m
    assert c.post("/api/v1/plugins", json={"id": "one", "service_url": "http://a:1", "operator": "bot"}, headers=_h("tr")).status_code == 200
    r = c.post("/api/v1/plugins", json={"id": "two", "service_url": "http://a:1", "operator": "bot"}, headers=_h("tr"))
    assert r.status_code == 422 and "one" in r.text



# -- plugin liveness: a job whose plugin stops answering --------------------

import jobs as jobsmod


class FlakyPlugins(FakePlugins):
    """Answers like a plugin, except GET /jobs/{id} (the liveness check) when told to be down."""
    def __init__(self):
        super().__init__()
        self.down = None   # None = fine; "503" = unreachable; "404" = lost the job

    def __call__(self, manifest, method, path, body=None, operator=None, caller=True, raw_body=None,
                 content_type="application/json", timeout=30):
        if method == "GET" and path.startswith("/jobs/"):
            self.calls.append((manifest["id"], method, path, None, operator))
            if self.down == "503":
                raise jobsmod.PluginError(503, "unreachable")
            if self.down == "404":
                return 404, "application/json", b'{"detail": "no job"}'
            return 200, "application/json", b'{"running": true}'
        if self.down == "503" and path.endswith("/stopped"):
            raise jobsmod.PluginError(503, "unreachable")
        return super().__call__(manifest, method, path, body, operator, caller, raw_body, content_type, timeout)


def _liveness_env(tmp_path, manifests):
    f = FakeFleet()
    f.plugins = FlakyPlugins()
    a = appmod.create_app(fleet=f, tokens={"tr": "alice", "tp": "patrol"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "control.json", jobs_path=tmp_path / "jobs.json",
                          plugins=manifests, plugin_call=f.plugins)
    return f, TestClient(a)


AL = _h("tr")


@pytest.mark.parametrize("how", ["503", "404"])
def test_job_whose_plugin_stops_answering_ends_and_drone_goes_home(tmp_path, how):
    f, c = _liveness_env(tmp_path, FakePlugins.manifests)
    assert c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=AL).status_code == 200   # drone2 flies
    check, lost = c.app.state.check_plugins, {}
    t = time.time()
    check(lost, t)
    assert not lost                                           # answering: nothing to do
    f.plugins.down = how
    check(lost, t + 5)
    check(lost, t + 5 + appmod.PLUGIN_LOST_S - 1)
    assert c.get("/api/v1/drones/drone2/job", headers=AL).json() is not None   # a blip: wait
    assert ("drone2", "return_to_launch") not in f.calls
    check(lost, t + 5 + appmod.PLUGIN_LOST_S + 1)
    assert c.get("/api/v1/drones/drone2/job", headers=AL).json() is None
    j = c.get("/api/v1/jobs", headers=AL).json()[0]
    assert j["result"] == "failed" and "stopped answering" in j["reason"] and "sent home" in j["reason"]
    assert ("drone2", "return_to_launch") in f.calls
    assert c.get("/api/v1/drones/drone2", headers=AL).json()["controller"] is None
    log = c.get("/api/v1/log", headers=AL).json()
    assert log[0]["command"] == "return_home" and log[0]["operator"] == "fleet-api"


def test_plugin_that_comes_back_keeps_its_job(tmp_path):
    f, c = _liveness_env(tmp_path, FakePlugins.manifests)
    c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=AL)
    check, lost, t = c.app.state.check_plugins, {}, time.time()
    f.plugins.down = "503"
    check(lost, t)
    f.plugins.down = None
    check(lost, t + 10)
    f.plugins.down = "503"
    check(lost, t + 20)                                        # down again: the clock restarts
    check(lost, t + 20 + appmod.PLUGIN_LOST_S - 1)
    assert c.get("/api/v1/drones/drone2/job", headers=AL).json() is not None
    assert ("drone2", "return_to_launch") not in f.calls


def test_onboard_part_keeps_flying_when_cloud_part_dies(tmp_path):
    m = {"patrol": {**FakePlugins.manifests["patrol"], "onboard_mode": "PATROL"}}
    f, c = _liveness_env(tmp_path, m)
    c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=AL)
    f.calls.append(("drone2", "mission_control", "START"))     # the fake now says the onboard mission runs
    check, lost, t = c.app.state.check_plugins, {}, time.time()
    f.plugins.down = "503"
    check(lost, t)
    check(lost, t + appmod.PLUGIN_LOST_S + 1)
    check(lost, t + appmod.PLUGIN_LOST_S + 10)
    assert c.get("/api/v1/drones/drone2/job", headers=AL).json() is not None   # the drone finishes on its own
    assert ("drone2", "return_to_launch") not in f.calls
    lost_logs = [e for e in c.get("/api/v1/log", headers=AL).json() if e["command"] == "plugin_lost"]
    assert len(lost_logs) == 1 and "onboard" in lost_logs[0]["message"]


def test_paused_onboard_mission_is_not_flying_on_its_own(tmp_path):
    m = {"patrol": {**FakePlugins.manifests["patrol"], "onboard_mode": "PATROL"}}
    f, c = _liveness_env(tmp_path, m)
    c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=AL)
    f.paused = True                                             # PX4 Hold: nothing onboard ends it
    check, lost, t = c.app.state.check_plugins, {}, time.time()
    f.plugins.down = "503"
    check(lost, t)
    check(lost, t + appmod.PLUGIN_LOST_S + 1)
    assert ("drone2", "return_to_launch") in f.calls


def test_landed_drone_job_just_fails_when_plugin_dies(tmp_path):
    f, c = _liveness_env(tmp_path, FakePlugins.manifests)
    c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol"}, headers=AL)    # drone1 is on the ground
    check, lost, t = c.app.state.check_plugins, {}, time.time()
    f.plugins.down = "503"
    check(lost, t)
    check(lost, t + appmod.PLUGIN_LOST_S + 1)
    j = c.get("/api/v1/jobs", headers=AL).json()[0]
    assert j["result"] == "failed" and "sent home" not in j["reason"]
    assert ("drone1", "return_to_launch") not in f.calls



def test_onboard_mode_by_name_counts_as_flying(tmp_path):
    m = {"patrol": {**FakePlugins.manifests["patrol"], "onboard_mode": "PATROL"}}
    f, c = _liveness_env(tmp_path, m)
    c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol"}, headers=AL)
    f.states["drone2"]["nav_state"] = "PATROL"                  # drone_core reports the external mode by name
    check, lost, t = c.app.state.check_plugins, {}, time.time()
    f.plugins.down = "503"
    check(lost, t)
    check(lost, t + appmod.PLUGIN_LOST_S + 1)
    assert c.get("/api/v1/drones/drone2/job", headers=AL).json() is not None
    assert ("drone2", "return_to_launch") not in f.calls



# -- operator accounts and roles --------------------------------------------

@pytest.fixture
def ops(tmp_path):
    f = FakeFleet()
    f.plugins = FakePlugins()
    a = appmod.create_app(fleet=f, tokens={"tr": "alice", "tp": "patrol"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "control.json", jobs_path=tmp_path / "jobs.json",
                          plugins=FakePlugins.manifests, plugin_call=f.plugins, admins="alice",
                          operators_path=tmp_path / "ops.json")
    return f, TestClient(a), tmp_path


def test_admin_adds_operators_with_roles(ops):
    f, c, tmp = ops
    assert c.get("/api/v1/me", headers=_h("tr")).json() == {"operator": "alice", "role": "admin"}
    assert c.get("/api/v1/me", headers=_h("tp")).json()["role"] == "pilot"          # file operators fly
    r = c.post("/api/v1/operators", json={"name": "bob", "role": "pilot"}, headers=_h("tr"))
    assert r.status_code == 200, r.text
    bob = r.json()["token"]
    assert bob.startswith("dop_") and bob not in (tmp / "ops.json").read_text()
    assert c.get("/api/v1/me", headers=_h(bob)).json() == {"operator": "bob", "role": "pilot"}
    assert c.post("/api/v1/drones/drone1/takeoff", json={"altitude": 10}, headers=_h(bob)).status_code == 200
    assert c.post("/api/v1/operators", json={"name": "eve"}, headers=_h(bob)).status_code == 403   # pilots don't manage
    v = c.post("/api/v1/operators", json={"name": "vic", "role": "viewer"}, headers=_h("tr")).json()["token"]
    assert c.get("/api/v1/drones", headers=_h(v)).status_code == 200                 # viewers watch
    assert c.get("/api/v1/log", headers=_h(v)).status_code == 200
    for method, path, body in [("POST", "/api/v1/drones/drone2/hold", {}), ("POST", "/api/v1/drones/drone2/control", {}),
                               ("POST", "/api/v1/drones/drone2/job", {"plugin": "patrol"}),
                               ("PUT", "/api/v1/plugins/patrol/drones/drone2/route", {"points": []})]:
        assert c.request(method, path, json=body, headers=_h(v)).status_code == 403, path
    assert c.get("/api/v1/plugins/patrol/routes", headers=_h(v)).status_code == 200  # reading plugin data is fine
    names = {o["name"]: o for o in c.get("/api/v1/operators", headers=_h("tr")).json()}
    assert names["bob"]["source"] == "account" and names["alice"]["source"] == "file" and names["alice"]["role"] == "admin"


def test_name_clashes_and_bad_roles_are_refused(ops):
    f, c, _ = ops
    for body in [{"name": "alice"}, {"name": "patrol"}, {"name": "px4"}, {"name": "Bob"}, {"name": "bob", "role": "god"}]:
        assert c.post("/api/v1/operators", json=body, headers=_h("tr")).status_code == 422, body
    c.post("/api/v1/operators", json={"name": "bob"}, headers=_h("tr"))
    assert c.post("/api/v1/operators", json={"name": "bob"}, headers=_h("tr")).status_code == 422


def test_role_change_token_reset_and_removal(ops):
    f, c, tmp = ops
    bob = c.post("/api/v1/operators", json={"name": "bob", "role": "pilot"}, headers=_h("tr")).json()["token"]
    c.post("/api/v1/drones/drone2/control", json={}, headers=_h(bob))
    assert c.get("/api/v1/drones/drone2", headers=_h("tr")).json()["controller"] == "bob"
    assert c.patch("/api/v1/operators/bob", json={"role": "viewer"}, headers=_h("tr")).status_code == 200
    assert c.get("/api/v1/drones/drone2", headers=_h("tr")).json()["controller"] is None   # a viewer holds nothing
    assert c.post("/api/v1/drones/drone2/hold", json={}, headers=_h(bob)).status_code == 403
    new = c.post("/api/v1/operators/bob/token", headers=_h("tr")).json()["token"]
    assert c.get("/api/v1/me", headers=_h(bob)).status_code == 401 and c.get("/api/v1/me", headers=_h(new)).status_code == 200
    # survives a restart
    a2 = appmod.create_app(fleet=f, tokens={"tr": "alice"}, log_path=tmp / "log.jsonl", control_path=tmp / "c2.json",
                           jobs_path=tmp / "j2.json", plugins={}, plugin_call=f.plugins, admins="alice",
                           operators_path=tmp / "ops.json")
    assert TestClient(a2).get("/api/v1/me", headers=_h(new)).json() == {"operator": "bob", "role": "viewer"}
    assert c.delete("/api/v1/operators/bob", headers=_h("tr")).status_code == 200
    assert c.get("/api/v1/me", headers=_h(new)).status_code == 401
    assert c.delete("/api/v1/operators/alice", headers=_h("tr")).status_code == 409   # yourself / file operator
    assert c.patch("/api/v1/operators/patrol", json={"role": "viewer"}, headers=_h("tr")).status_code == 404


def test_account_admin_can_manage_but_not_demote_itself(ops):
    f, c, _ = ops
    root = c.post("/api/v1/operators", json={"name": "root2", "role": "admin"}, headers=_h("tr")).json()["token"]
    assert c.post("/api/v1/operators", json={"name": "carl"}, headers=_h(root)).status_code == 200
    assert c.patch("/api/v1/operators/root2", json={"role": "pilot"}, headers=_h(root)).status_code == 409
    assert c.delete("/api/v1/operators/root2", headers=_h(root)).status_code == 409
    # and the events socket accepts account tokens
    with c.websocket_connect("/api/v1/events?token=" + root) as ws:
        c.post("/api/v1/drones/drone1/hold", json={}, headers=_h(root))
        assert ws.receive_json()["operator"] == "root2"



def test_detections_relay_cleans_and_expires():
    f = fleetmod.RosFleet("x", 1)
    f._on_detections("drone1", {"data": '{"stamp": 1, "model": "ssd", "fps": 7.5, "objects": ['
                                      '{"label": "person", "score": 0.81234, "box": [0.1, 0.2, 0.3, 1.4]},'
                                      '{"label": "car", "score": "x", "box": [0, 0, 1, 1]},'
                                      '{"label": "bad", "score": 0.5, "box": [0.1]}]}'})
    d = f.detections("drone1")
    assert d["objects"] == [{"label": "person", "score": 0.812, "box": [0.1, 0.2, 0.3, 1.0], "track": 1, "confirmed": False}]
    assert d["fps"] == 7.5 and d["tracks"] == []
    f._on_detections("drone1", {"data": "not json"})          # ignored, keeps the last good one
    assert f.detections("drone1")["objects"]
    f._dets["drone1"]["received"] -= 10
    assert f.detections("drone1") is None and f.detections("drone9") is None


def test_drone_view_has_detections(env):
    f, c = env
    f.detections = lambda n: {"objects": [{"label": "person", "score": 0.9, "box": [0, 0, 0.5, 0.5]}]} if n == "drone1" else None
    assert c.get("/api/v1/drones/drone1", headers=R).json()["detections"]["objects"][0]["label"] == "person"
    assert c.get("/api/v1/drones/drone2", headers=R).json()["detections"] is None



def test_ground_projection_geometry():
    cam = {"pitch_deg": 45, "hfov_deg": 60, "width": 640, "height": 480}
    pose = {"north": 0, "east": 0, "alt": 30, "heading_deg": 0}
    # centre of the image, camera 45 deg down, 30 m up: 30 m straight ahead (north)
    n, e = fleetmod.ground_point([0.49, 0.4, 0.51, 0.5], cam, pose)
    assert abs(n - 30) < 0.2 and abs(e) < 0.2
    # facing east: the point is east
    n, e = fleetmod.ground_point([0.49, 0.4, 0.51, 0.5], cam, {**pose, "heading_deg": 90})
    assert abs(n) < 0.2 and abs(e - 30) < 0.2
    # right half of the frame lands to the right (east when facing north)
    n, e = fleetmod.ground_point([0.7, 0.4, 0.8, 0.5], cam, pose)
    assert e > 5
    # lower in the frame = closer
    assert fleetmod.ground_point([0.49, 0.8, 0.51, 0.9], cam, pose)[0] < 30
    # looking level (pitch 0), the upper half is sky
    assert fleetmod.ground_point([0.4, 0.1, 0.6, 0.3], {**cam, "pitch_deg": 0}, pose) is None
    assert fleetmod.ground_point([0.4, 0.1, 0.6, 0.3], cam, {**pose, "alt": 0.2}) is None   # on the ground


def test_detections_get_ground_positions_from_telemetry():
    det = {"objects": [{"label": "person", "score": 0.9, "box": [0.49, 0.4, 0.51, 0.5]}],
           "camera": {"pitch_deg": 45, "hfov_deg": 60, "width": 640, "height": 480}}
    view = {"position": {"north": 10, "east": 5, "altitude": 30, "heading": 0}}
    g = fleetmod.place_detections(det, view)["objects"][0]["ground"]
    assert abs(g["north"] - 40) < 0.3 and abs(g["east"] - 5) < 0.3
    assert fleetmod.place_detections({"objects": [], "camera": None}, view)["camera"] is None



def _det(label, n, e, box=(0.4, 0.4, 0.45, 0.5), score=0.8):
    return {"label": label, "score": score, "box": list(box), "ground": {"north": n, "east": e} if n is not None else None}


def test_tracker_confirms_only_what_repeats_at_the_same_spot():
    tr = fleetmod.DetectionTracker()
    o = (0.0, 0.0)
    # a real person at N-33 E-15 every frame (jitter ~1 m); a tree "person" at a new spot each time
    for k in range(3):
        objs = [_det("person", -33 + 0.5 * (k % 2), -15), _det("person", -65 + 7 * k, -51)]
        tr.update(objs, 100 + 0.5 * k, o)
    assert objs[0]["confirmed"] and not objs[1]["confirmed"]
    ts = tr.tracks(101.0)
    assert len(ts) == 1 and ts[0]["label"] == "person" and abs(ts[0]["ground"]["north"] + 33) < 1
    # gone for longer than the TTL: dropped
    tr.update([], 101 + fleetmod.TRACK_TTL + 0.1, o)
    assert tr.tracks(101 + fleetmod.TRACK_TTL + 0.1) == []


def test_tracker_hits_must_fall_in_the_window_and_groups_vehicles():
    tr = fleetmod.DetectionTracker()
    o = (0.0, 0.0)
    for k, lab in enumerate(["car", "truck", "car"]):      # SUV flips between car and truck
        objs = [_det(lab, -34.6, -20)]
        tr.update(objs, 10 + 2.5 * k, o)                  # 3 hits over 5 s > CONFIRM_WINDOW: not yet
    assert not objs[0]["confirmed"]
    tr.update([_det("car", -34.6, -20)], 15.5, o)
    ts = tr.tracks(15.5)
    assert len(ts) == 1 and ts[0]["label"] == "car" and ts[0]["seen"] == 4
    # a person on the same spot is a different track
    p = [_det("person", -34.6, -20)]
    tr.update(p, 16, o)
    assert p[0]["track"] != ts[0]["id"]


def test_tracker_two_people_side_by_side_stay_two_tracks():
    tr = fleetmod.DetectionTracker()
    for k in range(3):
        objs = [_det("person", -33, -15), _det("person", -33.5, -16.5)]
        tr.update(objs, k * 0.5, (0.0, 0.0))
    assert objs[0]["track"] != objs[1]["track"] and len(tr.tracks(1.0)) == 2


def test_tracker_without_ground_uses_the_image():
    tr = fleetmod.DetectionTracker()
    for k in range(3):
        objs = [_det("person", None, None, box=(0.5, 0.5, 0.52 + 0.005 * k, 0.6))]
        tr.update(objs, k * 0.5)
    assert objs[0]["confirmed"] and tr.tracks(1.0)[0]["ground"] is None


def test_detections_message_is_placed_and_tracked_on_arrival():
    f = fleetmod.RosFleet("x", 1)
    f._states["drone1"] = {"local_x": 0.0, "local_y": 0.0, "local_z": -30.0, "compass_heading": 0.0}
    f._states["drone1"] = with_home(f._states["drone1"])   # PX4 Home at the EKF origin
    msg = {"data": '{"camera": {"pitch_deg": 45, "hfov_deg": 90, "width": 640, "height": 480},'
                   ' "objects": [{"label": "person", "score": 0.9, "box": [0.49, 0.4, 0.51, 0.5]}]}'}
    for _ in range(3):
        f._on_detections("drone1", msg)
    d = f.detections("drone1")
    o = d["objects"][0]
    assert o["ground"]["north"] > 20 and abs(o["ground"]["east"]) < 1 and o["confirmed"]
    assert len(d["tracks"]) == 1 and fleetmod.place_detections(d, {}) is d


def test_repeated_mode_completed_is_one_event():
    f = fleetmod.RosFleet("x", 1)
    got = []
    f.on_mode_completed = lambda n, m: got.append((n, m["mode"]))
    land = {"mode": "AUTO_LAND", "result": "SUCCESS"}
    for _ in range(40):
        f._on_mode_completed("drone1", dict(land))
    f._on_mode_completed("drone2", dict(land))                       # other drone: its own event
    f._on_mode_completed("drone1", {"mode": "AUTO_TAKEOFF", "result": "SUCCESS"})
    assert got == [("drone1", "AUTO_LAND"), ("drone2", "AUTO_LAND"), ("drone1", "AUTO_TAKEOFF")]
    f._last_completed["drone1"] = (("AUTO_LAND", "SUCCESS"), time.monotonic() - 10)
    f._on_mode_completed("drone1", dict(land))                       # a later landing counts again
    assert got[-1] == ("drone1", "AUTO_LAND")


def _confirm(tr, sg, label, n, e, t0, lat=29.0, lon=-95.0):
    """Feed one object 3 frames in a row; returns the new sightings."""
    fresh = []
    for k in range(3):
        objs = [_det(label, n, e)]
        new = tr.update(objs, t0 + 0.5 * k, (0.0, 0.0))
        fresh += sg.update(tr, new, t0 + 0.5 * k, lat, lon, 0.0, 0.0, objs)
    return fresh


def test_sightings_one_per_object_and_spot():
    tr, sg = fleetmod.DetectionTracker(), fleetmod.Sightings("drone1")
    first = _confirm(tr, sg, "person", -33, -15, 100)
    assert len(first) == 1 and first[0]["id"] == "drone1-1" and first[0]["label"] == "person"
    assert abs(first[0]["lat"] - (29.0 - 33 / fleetmod.M_PER_DEG)) < 1e-6 and first[0]["lon"] < -95.0
    # the person drops out (track expires), comes back 2 m off: the same sighting, no new event
    assert _confirm(tr, sg, "person", -31, -15, 110) == []
    # a car on the same spot, and a person 20 m away: two new sightings
    assert [s["label"] for s in _confirm(tr, sg, "car", -33, -15, 120)] == ["car"]
    assert [s["id"] for s in _confirm(tr, sg, "person", -13, -15, 130)] == ["drone1-3"]
    assert len(sg.list()) == 3 and [s["id"] for s in sg.list(since=129)] == ["drone1-3"]
    # long after: forgotten, so the first spot is new again
    assert len(_confirm(tr, sg, "person", -33, -15, 130 + fleetmod.SIGHTING_MEMORY + 60)) == 1


def test_detections_raise_one_sighting_event():
    f = fleetmod.RosFleet("x", 1)
    f._states["drone1"] = {"local_x": 0.0, "local_y": 0.0, "local_z": -30.0, "compass_heading": 0.0,
                           "latitude": 37.41, "longitude": -121.99}
    f._states["drone1"] = with_home(f._states["drone1"])   # PX4 Home at the EKF origin
    got = []
    f.on_sighting = lambda n, s: got.append((n, s))
    msg = {"data": '{"camera": {"pitch_deg": 45, "hfov_deg": 90, "width": 640, "height": 480},'
                   ' "objects": [{"label": "person", "score": 0.9, "box": [0.49, 0.4, 0.51, 0.5]}]}'}
    for _ in range(6):
        f._on_detections("drone1", msg)
    assert len(got) == 1 and got[0][0] == "drone1" and got[0][1]["north"] > 20
    assert got[0][1]["box"] == [0.49, 0.4, 0.51, 0.5]
    assert f.sightings("drone1")[0]["frames"] >= 6 and f.sightings("drone9") == []


def test_sighting_events_and_endpoint(env):
    f, c = env
    tok = R["Authorization"].split()[1]
    s = {"id": "drone2-1", "drone": "drone2", "label": "person", "group": "person", "score": 0.87,
         "north": -33.0, "east": -15.0, "lat": None, "lon": None, "box": [], "first_seen": 1.0, "last_seen": 1.0, "frames": 3}
    f.sightings = lambda name, since=0.0: [s] if name == "drone2" else []
    with c.websocket_connect(f"/api/v1/events?token={tok}&drone=drone2") as ws:
        c.app.state.on_sighting("drone1", {**s, "drone": "drone1"})   # other drone: filtered out
        c.app.state.on_sighting("drone2", s)
        e = ws.receive_json()
    assert e["command"] == "detected" and e["operator"] == "detector" and e["sighting"]["id"] == "drone2-1"
    assert "person at N-33 E-15" in e["message"]
    assert c.get("/api/v1/drones/drone2/sightings", headers=R).json()[0]["label"] == "person"
    assert c.get("/api/v1/drones/drone1/sightings", headers=R).json() == []
    assert not any(x["command"] == "detected" for x in c.get("/api/v1/log", headers=R).json())   # not a command


def test_ground_point_corrects_for_tilt():
    cam = {"pitch_deg": 45, "hfov_deg": 90, "width": 640, "height": 480}
    pose = {"north": 0, "east": 0, "alt": 30, "heading_deg": 0}
    box = [0.49, 0.4, 0.51, 0.5]                       # bottom-centre = image centre: 45 deg down
    n, e = fleetmod.ground_point(box, cam, pose)
    assert abs(n - 30) < 0.5 and abs(e) < 0.5
    # nose down 5 deg (flying forward): the camera looks 50 deg down, the spot is closer (30/tan50 = 25.2)
    n, e = fleetmod.ground_point(box, cam, {**pose, "pitch_deg": -5})
    assert abs(n - 25.2) < 0.3 and abs(e) < 0.3
    # nose up 5 deg (braking): further (30/tan40 = 35.8)
    assert abs(fleetmod.ground_point(box, cam, {**pose, "pitch_deg": 5})[0] - 35.8) < 0.3
    # right side down: the camera rolls with the drone, so its centre looks left of the nose
    n, e = fleetmod.ground_point(box, cam, {**pose, "roll_deg": 5})
    assert e < -1 and abs(n - 30) < 1.5
    # the same tilt at heading 90 rotates with the drone
    n, e = fleetmod.ground_point(box, cam, {**pose, "heading_deg": 90, "pitch_deg": -5})
    assert abs(e - 25.2) < 0.3 and abs(n) < 0.3


def test_in_footprint_matches_ground_point_geometry():
    cam = {"pitch_deg": 45, "hfov_deg": 60, "width": 640, "height": 480}
    pose = {"north": 0.0, "east": 0.0, "alt": 27.0, "heading_deg": 0.0}
    # Directly under the drone is outside a 45-deg pitched camera's footprint
    assert fleetmod.in_footprint((0.0, 0.0), cam, pose) is False
    # Standoff distance alt / tan(45) = 27 m straight ahead is dead-centre in the footprint
    assert fleetmod.in_footprint((27.0, 0.0), cam, pose) is True
    # Facing away (180 deg) puts (27, 0) behind the camera
    assert fleetmod.in_footprint((27.0, 0.0), cam, {**pose, "heading_deg": 180.0}) is False
    # Facing east (90 deg) puts (0, 27) in the footprint and (27, 0) outside
    assert fleetmod.in_footprint((0.0, 27.0), cam, {**pose, "heading_deg": 90.0}) is True
    assert fleetmod.in_footprint((27.0, 0.0), cam, {**pose, "heading_deg": 90.0}) is False
    # Interior image samples projected via ground_point lie inside in_footprint (including tilt)
    tilted = {"north": -12.0, "east": 5.0, "alt": 28.0, "heading_deg": 35.0, "roll_deg": 4.0, "pitch_deg": -3.0}
    for u in (0.15, 0.5, 0.85):
        for v in (0.15, 0.5, 0.85):
            pt = fleetmod.ground_point([u - 0.01, v - 0.02, u + 0.01, v], cam, tilted)
            assert pt is not None and fleetmod.in_footprint(pt, cam, tilted) is True


# -- geofence (made-up site; never a real address in tests) ---------------------------------
import math  # noqa: E402

import geofence as geomod  # noqa: E402

SITE = (47.0, 8.0)


def _ll(n, e):
    return list(geomod.to_latlon(SITE, n, e))


def _square(half, cn=0.0, ce=0.0):
    return [_ll(cn - half, ce - half), _ll(cn - half, ce + half), _ll(cn + half, ce + half), _ll(cn + half, ce - half)]


def test_geofence_checks_points_paths_and_height(tmp_path):
    g = geomod.Geofence(tmp_path / "f.json")
    # 130 m half-width boundary -> 98 m flight area; exclusion at N=42 grows by ~32.7 m to N~4.3..79.7 (clear of Home and N=88)
    g.set({"inclusion": _square(130), "exclusions": [_square(5, 42, 0)], "max_altitude_m": 48}, "alice")
    assert (tmp_path / "f.json").stat().st_mode & 0o777 == 0o600
    home = SITE
    g.check(home, [(0, 45)], [((0, 0), (0, 45))], 30)                         # fine
    for pts, legs, alt, why in [
            ([(110, 0)], [], None, "outside the flight area"),
            ([(96.5, 0)], [], None, "edge"),
            ([(42, 0)], [], None, "no-fly"),
            ([(88, 0)], [((0, 0), (88, 0))], None, "no-fly area of the geofence (on the way"),
            ([], [], 45, "above the flight area"),
    ]:
        try:
            g.check(home, pts, legs, alt)
            raise AssertionError(why)
        except geomod.FenceError as e:
            assert why in str(e), (why, str(e))
    # a drone elsewhere (another site) isn't bound by it
    g.check((48.0, 9.0), [(110, 0)], [], 100)
    assert g.applies(SITE) and not g.applies((48.0, 9.0))
    # survives a restart
    assert geomod.Geofence(tmp_path / "f.json").get()["max_altitude_m"] == 48


def test_geofence_validation():
    for bad, why in [({"inclusion": [[47, 8], [47.001, 8]]}, "at least 3"),
                     ({"inclusion": _square(50), "max_altitude_m": 500}, "5-120"),
                     ({"inclusion": _square(50) + [[48, 8]]}, "2 km")]:
        try:
            geomod.validate(bad)
            raise AssertionError(why)
        except geomod.FenceError as e:
            assert why in str(e)


def test_home_of_and_command_shape():
    lat, lon = geomod.to_latlon(SITE, 10, -5)
    st = {"latitude": lat, "longitude": lon, "local_x": 10, "local_y": -5}
    assert geomod.home_of(st) is None                  # no PX4 Home from drone_core: no Home (not GPS - local)
    assert geomod.home_of({**st, **HOME}) == HOME_LL
    assert geomod.home_of({"latitude": None}) is None
    pts, legs, alt = geomod.command_shape("orbit", {"north": 0, "east": 0, "radius": 10, "altitude": 30}, (0, 0))
    assert len(pts) == 24 and alt == 30 and all(abs(math.hypot(*q) - 10) < 1e-6 for q in pts)
    pts, legs, alt = geomod.command_shape("patrol", {"route": [[10, 0], [10, 10]]}, (0, 0))
    assert legs[-1] == ((10.0, 10.0), (0.0, 0.0))     # home at the end


def test_api_geofence_refuses_commands_outside(env):
    f, c = env
    for n in ("drone1", "drone2"):
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon)
    pushed = []
    f.publish_geofence = lambda n, m: pushed.append((n, m))
    f.geofence_status = lambda n: None
    body = {"inclusion": _square(80), "max_altitude_m": 48}
    assert c.put("/api/v1/geofence", json=body, headers=R).status_code == 403     # pilots can't
    # alice is a pilot in this fixture; the rest runs on an app where she's an admin
    import app as appmod2
    a = appmod2.create_app(fleet=f, tokens={"tr": "alice"}, log_path=c.app.state.log.path, admins="alice",
                           control_path=c.app.state.log.path.parent / "c2.json", jobs_path=c.app.state.log.path.parent / "j2.json",
                           plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=c.app.state.log.path.parent / "fence2.json")
    c = TestClient(a)
    f.states["drone2"]["arming_state"] = "DISARMED"   # fences change on the ground only
    r = c.put("/api/v1/geofence", json=body, headers=R)
    f.states["drone2"]["arming_state"] = "ARMED"
    assert r.status_code == 200, r.text
    assert r.json()["drones"]["drone2"]["applies"] and pushed and pushed[-1][1]["fence"]["max_altitude_m"] == 40
    assert c.put("/api/v1/geofence", json={"inclusion": [[1, 2]]}, headers=R).status_code == 422
    # drone2 is flying at home: inside is fine, outside / too high / takeoff too high are refused
    assert c.post("/api/v1/drones/drone2/goto", json={"north": 20, "east": 10}, headers=R).status_code == 200
    r = c.post("/api/v1/drones/drone2/goto", json={"north": 80, "east": 0}, headers=R)
    assert r.status_code == 422 and "outside the flight area" in r.json()["detail"]
    assert "above" in c.post("/api/v1/drones/drone2/goto", json={"north": 1, "east": 1, "altitude": 60}, headers=R).json()["detail"]
    assert c.post("/api/v1/drones/drone1/takeoff", json={"altitude": 60}, headers=R).status_code == 422
    assert c.post("/api/v1/drones/drone2/orbit", json={"north": 40, "east": 0, "radius": 20}, headers=R).status_code == 422
    log = c.get("/api/v1/log", headers=R).json()
    assert any(e["command"] == "goto" and not e["ok"] and "refused" in e["message"] for e in log)
    assert any(e["command"] == "geofence_set" for e in log)
    # removed: back to the cylinder only
    assert c.delete("/api/v1/geofence", headers=R).json()["fence"] is None
    assert c.post("/api/v1/drones/drone2/goto", json={"north": 80, "east": 0}, headers=R).status_code == 200
    assert pushed[-1][1]["fence"] is None


def test_ros_fleet_reuses_single_client_while_offline_and_stops_old_factory_on_reconnect(monkeypatch):
    created = []

    class FakeObserver:
        def __init__(self):
            self.stopped = False

        def stop(self):
            self.stopped = True

    class FakeConnector:
        def __init__(self):
            self.disconnected = False

        def disconnect(self):
            self.disconnected = True

    class FakeFactory:
        def __init__(self):
            self.maxDelay = 3600
            self.noisy = True
            self.stopped_trying = False
            self.listeners_cleared = False
            self.connector = FakeConnector()
            self._proto = None
            self._manager = type("Mgr", (), {"_log_observer": FakeObserver()})()

        def stopTrying(self):
            self.stopped_trying = True

        def remove_all_listeners(self):
            self.listeners_cleared = True

    class FakeRos:
        def __init__(self, host, port):
            self.host, self.port = host, port
            self.is_connected = False
            self.factory = FakeFactory()
            created.append(self)

        def on(self, *_args):
            pass

        def run(self, timeout=10):
            raise fleetmod.roslibpy.core.RosTimeoutError("Failed to connect to ROS")

    monkeypatch.setattr(fleetmod.roslibpy, "Ros", FakeRos)
    rf = fleetmod.RosFleet("127.0.0.1", 9090)

    # 20 offline discovery ticks: only ONE Ros client is created and kept retrying in the background
    for _ in range(20):
        assert rf._ensure_connected() is False
    assert len(created) == 1
    first = created[0]
    assert first.factory.maxDelay == fleetmod.DISCOVERY_INTERVAL
    assert first.factory.noisy is False
    assert not first.factory.stopped_trying

    # Once that background client connects, _ensure_connected sees it without creating a second client
    first.is_connected = True
    assert rf._ensure_connected() is True
    assert len(created) == 1

    # Forced _reconnect stops background retries, disconnects socket, and detaches Twisted log observer
    rf._reconnect("rosapi calls keep failing")
    assert rf._ros is None
    assert first.factory.stopped_trying is True
    assert first.factory.connector.disconnected is True
    assert first.factory.listeners_cleared is True
    assert first.factory._manager._log_observer.stopped is True

    # Next tick builds cleanly on a fresh client, and stop() cleans it up too
    assert rf._ensure_connected() is False
    assert len(created) == 2
    rf.stop()
    assert created[1].factory.stopped_trying is True
    assert created[1].factory._manager._log_observer.stopped is True


def test_get_geofence_reports_onboard_hash_and_vertex_count(env):
    f, c = env
    for n in ("drone1", "drone2"):
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon)
    pushed = {}
    f.publish_geofence = lambda n, m: pushed.__setitem__(n, m)
    f.geofence_status = lambda n: (
        {"hash": pushed[n]["hash"], "points": 4, "rally_points": 0, "error": None}
        if n in pushed
        else None
    )
    import app as appmod2
    a = appmod2.create_app(
        fleet=f,
        tokens={"tr": "alice"},
        log_path=c.app.state.log.path,
        admins="alice",
        control_path=c.app.state.log.path.parent / "c3.json",
        jobs_path=c.app.state.log.path.parent / "j3.json",
        plugins=FakePlugins.manifests,
        plugin_call=f.plugins,
        geofence_path=c.app.state.log.path.parent / "fence3.json",
    )
    c2 = TestClient(a)
    f.states["drone2"]["arming_state"] = "DISARMED"   # fences change on the ground only
    r = c2.put("/api/v1/geofence", json={"inclusion": _square(50), "max_altitude_m": 60}, headers=R)
    f.states["drone2"]["arming_state"] = "ARMED"
    assert r.status_code == 200
    d1 = r.json()["drones"]["drone1"]
    assert d1["applies"] is True
    assert d1["onboard"] is True
    assert d1["hash"] == d1["configured_hash"]
    assert d1["points"] == 4
    assert d1["rally_points"] == 0
    assert d1["onboard_error"] is None


def test_get_drone_reports_full_sensor_gps_health(env):
    f, c = env
    f.states["drone1"].update(
        global_position_valid=True,
        gps_fix_type="3D",
        gps_satellites_used=10,
        gps_hdop=0.704,
        gps_vdop=1.098,
        gps_accuracy_horizontal=0.901,
        gps_accuracy_vertical=1.781,
        gps_jamming_detected=False,
        gps_spoofing_detected=False,
    )
    r = c.get("/api/v1/drones/drone1", headers=R)
    assert r.status_code == 200
    g = r.json()["gps"]
    assert g["valid"] is True
    assert g["fix"] == "3D" and g["fix_type"] == "3D"
    assert g["satellites"] == 10 and g["satellites_used"] == 10
    assert g["hdop"] == 0.7
    assert g["vdop"] == 1.1
    assert g["eph"] == 0.9
    assert g["epv"] == 1.78
    assert g["jamming_detected"] is False
    assert g["spoofing_detected"] is False


def test_geofence_rally_points_and_cruise_floor_validation(tmp_path):
    r_ok = _ll(-20.0, 40.0)
    f = geomod.validate(
        {
            "inclusion": _square(100),
            "exclusions": [_square(6, 42, 0)],
            "max_altitude_m": 50,
            "min_cruise_altitude_m": 25,
            "rally_points": [{"name": "R1", "lat": r_ok[0], "lon": r_ok[1], "alt_m": 0.0}],
        }
    )
    assert f["min_cruise_altitude_m"] == 25.0
    assert f["rtl_return_alt_m"] == 30.0  # defaults to max(30, min_cruise_altitude_m) <= flight-area ceiling - 5
    assert len(f["rally_points"]) == 1
    assert f["rally_points"][0]["name"] == "R1"

    # When min_cruise_altitude_m > 30, default rtl_return_alt_m rises to match it
    f_high = geomod.validate({"inclusion": _square(100), "max_altitude_m": 50, "min_cruise_altitude_m": 35})
    assert f_high["rtl_return_alt_m"] == 35.0

    # Legacy saved fence JSON without min_cruise_altitude_m / rally_points loads normalized defaults
    legacy_path = tmp_path / "legacy_fence.json"
    import json as _json
    legacy_path.write_text(_json.dumps({"inclusion": _square(100), "exclusions": [], "max_altitude_m": 60, "by": "alice"}))
    gf = geomod.Geofence(legacy_path)
    loaded = gf.get()
    assert loaded["min_cruise_altitude_m"] == 0.0
    assert loaded["rtl_return_alt_m"] == 30.0
    assert loaded["rally_points"] == []
    assert loaded["by"] == "alice"

    r_out = _ll(80.0, 0.0)
    r_edge = _ll(-66.5, 0.0)     # ~1.5 m from -68 m flight-area edge (< MARGIN_M = 3 m)
    r_in_exc = _ll(42.0, 0.0)    # inside exclusion centered at (42, 0)
    r_near_exc = _ll(2.0, 0.0)   # ~1.3 m from grown exclusion South edge at N~3.3 (< MARGIN_M = 3 m)

    for bad, why in [
        ({"inclusion": _square(100), "max_altitude_m": 50, "min_cruise_altitude_m": -5}, ">= 0"),
        ({"inclusion": _square(100), "max_altitude_m": 50, "min_cruise_altitude_m": 50}, "below max_altitude_m"),
        ({"inclusion": _square(100), "max_altitude_m": 50, "min_cruise_altitude_m": 25, "rtl_return_alt_m": 20}, ">= min_cruise_altitude_m"),
        ({"inclusion": _square(100), "max_altitude_m": 50, "rtl_return_alt_m": 55}, "max_altitude_m"),
        (
            {"inclusion": _square(100), "exclusions": [_square(6, 42, 0)], "rally_points": [{"name": "Out", "lat": r_out[0], "lon": r_out[1]}]},
            "outside the flight area",
        ),
        (
            {"inclusion": _square(100), "exclusions": [_square(6, 42, 0)], "rally_points": [{"name": "Edge", "lat": r_edge[0], "lon": r_edge[1]}]},
            "3 m of the flight area edge",
        ),
        (
            {"inclusion": _square(100), "exclusions": [_square(6, 42, 0)], "rally_points": [{"name": "House", "lat": r_in_exc[0], "lon": r_in_exc[1]}]},
            "inside exclusion 1",
        ),
        (
            {"inclusion": _square(100), "exclusions": [_square(6, 42, 0)], "rally_points": [{"name": "Porch", "lat": r_near_exc[0], "lon": r_near_exc[1]}]},
            "3 m of exclusion 1",
        ),
        (
            {
                "inclusion": _square(100),
                "rally_points": [
                    {"name": "R1", "lat": r_ok[0], "lon": r_ok[1]},
                    {"name": "R1", "lat": _ll(-20.0, -40.0)[0], "lon": _ll(-20.0, -40.0)[1]},
                ],
            },
            "duplicate rally point name",
        ),
    ]:
        with pytest.raises(geomod.FenceError) as exc_info:
            geomod.validate(bad)
        assert why in str(exc_info.value), (why, str(exc_info.value))


def test_geofence_validate_requires_rtl_climb_margin_below_ceiling():
    r_spot = _ll(30.0, 0.0)
    r_low = _ll(-30.0, 0.0)

    with pytest.raises(geomod.FenceError) as exc_direct:
        geomod.validate({"inclusion": _square(90), "max_altitude_m": 58, "rtl_return_alt_m": 48})
    msg_direct = str(exc_direct.value)
    assert "48" in msg_direct and "50" in msg_direct and ("45" in msg_direct or "5" in msg_direct)

    with pytest.raises(geomod.FenceError) as exc_rally:
        geomod.validate({
            "inclusion": _square(90),
            "max_altitude_m": 58,
            "rtl_return_alt_m": 40,
            "rally_points": [{"name": "HighSpot", "lat": r_spot[0], "lon": r_spot[1], "alt_m": 8.0}],
        })
    msg_rally = str(exc_rally.value)
    assert "40" in msg_rally and "8" in msg_rally and "50" in msg_rally

    accepted = geomod.validate({
        "inclusion": _square(90),
        "max_altitude_m": 58,
        "rtl_return_alt_m": 40,
        "rally_points": [
            {"name": "LevelSpot", "lat": r_spot[0], "lon": r_spot[1], "alt_m": 0.0},
            {"name": "LowerSpot", "lat": r_low[0], "lon": r_low[1], "alt_m": -6.0},
        ],
    })
    assert accepted["rtl_return_alt_m"] == 40.0
    assert accepted["max_altitude_m"] == 58.0
    assert accepted["flight_area"]["max_altitude_m"] == 50.0


def test_api_geofence_publishes_rally_points_enforces_cruise_floor_and_tracks_onboard_hash(env):
    f, c = env
    for n in ("drone1", "drone2"):
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon)

    pushed = {}
    status_by_drone = {}

    def _pub(n, m):
        pushed[n] = m
        fence_body = m["fence"]
        if fence_body is not None:
            pts = len(fence_body["inclusion"]) + sum(len(x) for x in fence_body["exclusions"])
            status_by_drone[n] = {
                "hash": m["hash"],
                "points": pts,
                "rally_points": len(fence_body["rally_points"]),
                "rtl_return_alt_m": fence_body["rtl_return_alt_m"],
                "error": None,
            }
        else:
            status_by_drone[n] = {"hash": m["hash"], "points": 0, "rally_points": 0, "rtl_return_alt_m": None, "error": None}

    f.publish_geofence = _pub
    f.geofence_status = lambda n: status_by_drone.get(n)

    import app as appmod2
    a = appmod2.create_app(
        fleet=f,
        tokens={"tr": "alice"},
        log_path=c.app.state.log.path,
        admins="alice",
        control_path=c.app.state.log.path.parent / "c_dos25.json",
        jobs_path=c.app.state.log.path.parent / "j_dos25.json",
        plugins=FakePlugins.manifests,
        plugin_call=f.plugins,
        geofence_path=c.app.state.log.path.parent / "fence_dos25.json",
    )
    c2 = TestClient(a)

    r1_ll = _ll(-15.0, -30.0)
    body = {
        "inclusion": _square(120),
        "exclusions": [_square(5, 42, 35)],
        "max_altitude_m": 50,
        "min_cruise_altitude_m": 25,
        "rtl_return_alt_m": 30,
        "rally_points": [{"name": "R1", "lat": r1_ll[0], "lon": r1_ll[1], "alt_m": 0.0}],
    }
    f.states["drone2"]["arming_state"] = "DISARMED"   # fences change on the ground only
    r = c2.put("/api/v1/geofence", json=body, headers=R)
    f.states["drone2"]["arming_state"] = "ARMED"
    assert r.status_code == 200, r.text
    out = r.json()
    assert out["fence"]["min_cruise_altitude_m"] == 25.0
    assert out["fence"]["rtl_return_alt_m"] == 30.0
    assert len(out["fence"]["rally_points"]) == 1
    expected_pts = len(out["fence"]["flight_area"]["inclusion"]) + sum(len(x) for x in out["fence"]["flight_area"]["exclusions"])
    for n in ("drone1", "drone2"):
        assert pushed[n]["fence"]["rally_points"][0]["name"] == "R1"
        assert pushed[n]["fence"]["rtl_return_alt_m"] == 30.0
        assert pushed[n]["fence"]["min_cruise_altitude_m"] == 25.0
        d_st = out["drones"][n]
        assert d_st["applies"] is True
        assert d_st["onboard"] is True
        assert d_st["hash"] == d_st["configured_hash"]
        assert d_st["points"] == expected_pts
        assert d_st["rally_points"] == 1
        assert d_st["rtl_return_alt_m"] == 30.0

    # Hash mismatch flips onboard to False until drone loader echoes matching hash
    status_by_drone["drone1"] = {**status_by_drone["drone1"], "hash": "000000000000"}
    assert c2.get("/api/v1/geofence", headers=R).json()["drones"]["drone1"]["onboard"] is False
    sync_res = c2.post("/api/v1/geofence/sync", headers=R)
    assert sync_res.status_code == 200
    assert sync_res.json()["drones"]["drone1"]["onboard"] is True

    # Vertical takeoff at Home pad below 25 m floor is allowed; horizontal goto outside pad below 25 m is refused
    assert c2.post("/api/v1/drones/drone1/takeoff", json={"altitude": 10}, headers=R).status_code == 200
    # drone2 is hovering at 20 m above Home at Home (0, 0): short adjustment inside 10 m Home pad is allowed
    assert c2.post("/api/v1/drones/drone2/goto", json={"north": 4, "east": -3, "altitude": 18}, headers=R).status_code == 200
    # Horizontal goto outside pad at 20 m (< 25 m floor) is refused (both explicit and implicit current_alt)
    r_low = c2.post("/api/v1/drones/drone2/goto", json={"north": -20, "east": 0, "altitude": 20}, headers=R)
    assert r_low.status_code == 422 and "minimum safe cruise floor" in r_low.json()["detail"]
    f.states["drone2"]["local_z"] = -18.0
    r_implicit = c2.post("/api/v1/drones/drone2/goto", json={"north": -20, "east": 0}, headers=R)
    assert r_implicit.status_code == 422 and "minimum safe cruise floor" in r_implicit.json()["detail"]
    # Climbing to >= 25 m cruise floor succeeds
    assert c2.post("/api/v1/drones/drone2/goto", json={"north": -20, "east": 0, "altitude": 28}, headers=R).status_code == 200




def test_geofence_change_refused_while_flying_or_home_in_no_fly(env):
    f, c = env
    for n in ("drone1", "drone2"):
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon)
    f.publish_geofence = lambda n, m: None
    f.geofence_status = lambda n: None
    import app as appmod2
    a = appmod2.create_app(fleet=f, tokens={"tr": "alice"}, log_path=c.app.state.log.path, admins="alice",
                           control_path=c.app.state.log.path.parent / "c9.json", jobs_path=c.app.state.log.path.parent / "j9.json",
                           plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=c.app.state.log.path.parent / "fence9.json")
    c2 = TestClient(a)
    body = {"inclusion": _square(90), "max_altitude_m": 40}
    r = c2.put("/api/v1/geofence", json=body, headers=R)           # drone2 is ARMED in the fixture
    assert r.status_code == 409 and "drone2 is flying" in r.json()["detail"]
    f.states["drone2"]["arming_state"] = "DISARMED"
    r = c2.put("/api/v1/geofence", json={**body, "exclusions": [_square(5, 0, 0)]}, headers=R)
    assert r.status_code == 422 and "inside a no-fly area" in r.json()["detail"]
    assert c2.put("/api/v1/geofence", json=body, headers=R).status_code == 200


def test_geofence_outside_bvlos_release_refused_in_bvlos_mode(env):
    f, c = env
    f.publish_geofence = lambda n, m: None
    f.geofence_status = lambda n: None
    import app as appmod2
    a = appmod2.create_app(fleet=f, tokens={"tr": "alice"}, log_path=c.app.state.log.path, admins="alice",
                           control_path=c.app.state.log.path.parent / "c10.json", jobs_path=c.app.state.log.path.parent / "j10.json",
                           plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=c.app.state.log.path.parent / "fence10.json")
    c = TestClient(a)
    for n in f.states:
        f.states[n]["arming_state"] = "DISARMED"
    body = {"inclusion": _square(50), "max_altitude_m": 60, "rtl_return_alt_m": 30}
    c.app.state.gate.set_enabled(True, "alice")
    try:
        r = c.put("/api/v1/geofence", json=body, headers=R)
        assert r.status_code == 422 and "GF_MAX_VER_DIST" in r.json()["detail"]
        r = c.put("/api/v1/geofence", json={**body, "max_altitude_m": 50, "rtl_return_alt_m": 20}, headers=R)
        assert r.status_code == 422 and "RTL_RETURN_ALT" in r.json()["detail"]
        r = c.put("/api/v1/geofence", json={**body, "max_altitude_m": 50}, headers=R)
        assert r.status_code == 200, r.text
    finally:
        c.app.state.gate.set_enabled(False, "alice")
    assert c.put("/api/v1/geofence", json=body, headers=R).status_code == 200      # BVLOS Mode off: dev fences allowed


def test_fence_not_pushed_to_a_drone_without_valid_home(env):
    f, c = env
    for n in f.states:
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon, arming_state="DISARMED", home_position_valid=True)
    f.states["drone1"]["home_position_valid"] = False        # GPS lost: lat/lon is a stale last fix
    sent = []
    f.publish_geofence = lambda n, m: sent.append(n)
    f.geofence_status = lambda n: None
    import app as appmod2
    a = appmod2.create_app(fleet=f, tokens={"tr": "alice"}, log_path=c.app.state.log.path, admins="alice",
                           control_path=c.app.state.log.path.parent / "c11.json", jobs_path=c.app.state.log.path.parent / "j11.json",
                           plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=c.app.state.log.path.parent / "fence11.json")
    c = TestClient(a)
    assert c.put("/api/v1/geofence", json={"inclusion": _square(50), "max_altitude_m": 40}, headers=R).status_code == 200
    assert "drone1" not in sent and "drone2" in sent
    sent.clear()
    assert c.delete("/api/v1/geofence", headers=R).status_code == 200     # a clear doesn't reach it either
    assert "drone1" not in sent and "drone2" in sent
    f.states["drone1"]["home_position_valid"] = True
    sent.clear()
    assert c.post("/api/v1/geofence/sync", headers=R).status_code == 200
    assert "drone1" in sent


def test_fence_resend_backs_off_and_skips_fences_the_loader_holds(env):
    """The loader answers a deferred (armed) or refused fence with pending_hash / rejected_hash and re-checks it
    itself; fleet_api used to re-send it every 5 s, and each re-send restarted the loader's upload."""
    f, c = env
    for n in f.states:
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon, arming_state="DISARMED", home_position_valid=True)
    sent, status = [], {}
    f.publish_geofence = lambda n, m: sent.append((n, m["hash"]))
    f.geofence_status = lambda n: status.get(n)
    import app as appmod2
    a = appmod2.create_app(fleet=f, tokens={"tr": "alice"}, log_path=c.app.state.log.path, admins="alice",
                           control_path=c.app.state.log.path.parent / "c12.json", jobs_path=c.app.state.log.path.parent / "j12.json",
                           plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=c.app.state.log.path.parent / "fence12.json")
    c = TestClient(a)
    push = a.state.push_fences
    assert c.put("/api/v1/geofence", json={"inclusion": _square(50), "max_altitude_m": 40}, headers=R).status_code == 200
    h = dict(sent)["drone1"]
    others = [n for n in f.states if n != "drone1"]
    for n in others:
        status[n] = {"hash": h, "error": None}                     # loaded on the other drones
    import time as _time
    t0 = _time.time()

    def sends(t):
        sent.clear()
        push(now=t)
        return [n for n, _ in sent]

    status["drone1"] = {"hash": "oldfence", "error": "vehicle armed: fence upload deferred until disarmed",
                        "pending_hash": h, "rejected_hash": None}
    for k in range(1, 30):                                         # the PUT sent it; no re-send while the loader holds it as pending
        assert sends(t0 + 5 * k) == []
    status["drone1"] = {"hash": "oldfence", "error": "PX4 would reject the fence (inclusion polygon does not contain Home)",
                        "pending_hash": None, "rejected_hash": h}
    assert sends(t0 + 200) == []                                   # nor while it's refused
    status["drone1"] = {"hash": None, "error": None, "pending_hash": None, "rejected_hash": None}   # loader restarted
    got, t = [], t0 + 200
    for k in range(1, 61):                                         # 5 min of 5 s ticks: backoff 5, 10, 20, 40, 60, 60...
        t += 5
        got += [t - t0 - 200 for n in sends(t) if n == "drone1"]
    assert got == [5, 15, 35, 75, 135, 195, 255]
    status["drone1"] = {"hash": h, "error": None}                  # confirmed: quiet
    assert sends(t + 500) == []
    assert c.post("/api/v1/geofence/sync", headers=R).status_code == 200   # an explicit sync still sends to every drone
    assert {n for n, _ in sent} == set(f.states)
    sent.clear()
    assert c.put("/api/v1/geofence", json={"inclusion": _square(60), "max_altitude_m": 40}, headers=R).status_code == 200
    put_at = _time.time()
    h2 = dict(sent)["drone1"]
    assert h2 != h
    status["drone1"] = {"hash": h, "error": None, "pending_hash": None, "rejected_hash": h}   # stale status names the old fence
    assert sends(put_at + 1) == []                                 # the PUT just sent h2; backoff applies, not a 5 s loop
    assert "drone1" in sends(put_at + 6)                           # (the others haven't confirmed h2 either)


def test_flight_events_cover_the_whole_flight_not_just_the_last_200_entries(tmp_path):
    f = FakeFleet()
    f.plugins = FakePlugins()
    f._events_fn = None
    appmod.create_app(fleet=f, tokens={"tr": "alice"}, log_path=tmp_path / "log.jsonl",
                      control_path=tmp_path / "c.json", jobs_path=tmp_path / "j.json",
                      plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=tmp_path / "g.json")
    lines = [json.dumps({"time": "2026-12-01T00:00:%02dZ" % (i % 60), "drone": "drone1", "command": "c%d" % i})
             for i in range(300)]
    (tmp_path / "log.jsonl").write_text("\n".join(lines) + "\n")
    t0 = calendar.timegm(time.strptime("2026-12-01T00:00:00Z", "%Y-%m-%dT%H:%M:%SZ"))
    assert len(f._events_fn("drone1", t0, t0 + 59)) == 300


def test_invalid_stored_fence_at_startup_fails_closed(tmp_path, caplog):
    import logging

    f = FakeFleet()
    f.plugins = FakePlugins()
    f.states["drone3"] = {"arming_state": "ARMED", "nav_state": "AUTO_LOITER", "landing_state": "AIRBORNE",
                          "local_x": 0.0, "local_y": 0.0, "local_z": -20.0, "battery_remaining": 0.8, "can_arm": True}
    f.online["drone3"] = True
    for n in ("drone1", "drone2"):
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon, home_position_valid=True, can_arm=True)
    # drone3 is at a different site outside _square(50)
    f.states["drone3"].update(latitude=48.0, longitude=9.0, home_position_valid=True)

    pushed = []
    f.publish_geofence = lambda n, m: pushed.append((n, m))
    f.geofence_status = lambda n: None

    # 1) Stored fence that fails validate() (max_altitude_m=500)
    bad_val_path = tmp_path / "bad_val_fence.json"
    bad_raw = {"inclusion": _square(50), "max_altitude_m": 500}
    bad_val_path.write_text(json.dumps(bad_raw), encoding="utf-8")
    with caplog.at_level(logging.ERROR):
        a1 = appmod.create_app(fleet=f, tokens={"tr": "alice", "ta": "bob"}, log_path=tmp_path / "log1.jsonl",
                               control_path=tmp_path / "c1.json", jobs_path=tmp_path / "j1.json", admins="alice",
                               plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=bad_val_path)
    a1.state.traffic.enabled = False
    assert any(r.levelno >= logging.ERROR and "5-120" in r.message for r in caplog.records)
    c1 = TestClient(a1)
    a1.state.push_fences(force=True)
    c1.post("/api/v1/geofence/sync", headers=R)
    assert pushed == []

    # Movement commands refused with "stored fence invalid: <reason>" for drones at this site
    r_to = c1.post("/api/v1/drones/drone1/takeoff", json={"altitude": 20}, headers=R)
    assert r_to.status_code == 422 and "stored fence invalid:" in r_to.json()["detail"] and "5-120" in r_to.json()["detail"]
    r_go = c1.post("/api/v1/drones/drone2/goto", json={"north": 10, "east": 10, "altitude": 20}, headers=R)
    assert r_go.status_code == 422 and "stored fence invalid:" in r_go.json()["detail"] and "5-120" in r_go.json()["detail"]
    r_orb = c1.post("/api/v1/drones/drone2/orbit", json={"north": 10, "east": 10, "radius": 10, "altitude": 20}, headers=R)
    assert r_orb.status_code == 422 and "stored fence invalid:" in r_orb.json()["detail"]

    # Drone at another site is not affected when raw inclusion polygon is valid and doesn't contain its Home
    assert c1.post("/api/v1/drones/drone3/goto", json={"north": 10, "east": 10, "altitude": 20}, headers=R).status_code == 200

    # Safety commands still work on affected drones
    for scmd in ("hold", "return_home", "land", "kill"):
        assert c1.post(f"/api/v1/drones/drone2/{scmd}", json={}, headers=R).status_code == 200, scmd

    # Gate geofence check fails with that reason
    pf1 = c1.get("/api/v1/drones/drone1/preflight", headers=R).json()
    gf_chk1 = next(x for x in pf1["checks"] if x["id"] == "geofence")
    assert gf_chk1["ok"] is False and "stored fence invalid:" in gf_chk1["detail"] and "5-120" in gf_chk1["detail"]

    # 2) Unparseable stored fence JSON at startup also fails closed (no null push, goto/takeoff refused, land works, gate fails)
    corrupt_path = tmp_path / "corrupt_fence.json"
    corrupt_path.write_text("{not-json", encoding="utf-8")
    caplog.clear()
    with caplog.at_level(logging.ERROR):
        a2 = appmod.create_app(fleet=f, tokens={"tr": "alice"}, log_path=tmp_path / "log2.jsonl",
                               control_path=tmp_path / "c2.json", jobs_path=tmp_path / "j2.json", admins="alice",
                               plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=corrupt_path)
    a2.state.traffic.enabled = False
    assert any(r.levelno >= logging.ERROR for r in caplog.records)
    c2 = TestClient(a2)
    a2.state.push_fences(force=True)
    assert pushed == []
    assert "stored fence invalid:" in c2.post("/api/v1/drones/drone1/takeoff", json={"altitude": 20}, headers=R).json()["detail"]
    assert "stored fence invalid:" in c2.post("/api/v1/drones/drone2/goto", json={"north": 5, "east": 5}, headers=R).json()["detail"]
    assert c2.post("/api/v1/drones/drone2/land", json={}, headers=R).status_code == 200
    gf_chk2 = next(x for x in c2.get("/api/v1/drones/drone1/preflight", headers=R).json()["checks"] if x["id"] == "geofence")
    assert gf_chk2["ok"] is False and "stored fence invalid:" in gf_chk2["detail"]


def test_on_state_failsafe_returns_under_100ms_when_plugin_stopped_hangs(tmp_path):
    import threading

    rf = fleetmod.RosFleet("unused", 0)
    rf._flight_store = fleetmod.flightsmod.FlightStore(tmp_path / "flights")
    hang_entered = threading.Event()
    hang_release = threading.Event()

    class HangingPlugins(FakePlugins):
        def __call__(self, manifest, method, path, body=None, operator=None, caller=True, raw_body=None,
                     content_type="application/json", timeout=30):
            self.calls.append((manifest["id"], method, path, body if body is not None else raw_body, operator))
            if path.endswith("/stopped"):
                hang_entered.set()
                hang_release.wait(3.0)
            return self.reply

    plugins = HangingPlugins()
    rf._on_state("drone1", {"arming_state": "ARMED", "nav_state": "OFFBOARD", "failsafe": False, "local_z": -20.0})
    a = appmod.create_app(fleet=rf, tokens={"tr": "alice", "tp": "patrol"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "control.json", jobs_path=tmp_path / "jobs.json",
                          plugins=FakePlugins.manifests, plugin_call=plugins, geofence_path=tmp_path / "fence.json")
    a.state.traffic.enabled = False
    c = TestClient(a)
    job = c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol"}, headers=R).json()
    assert c.get("/api/v1/drones/drone1/job", headers=R).json()["id"] == job["id"]

    try:
        t0 = time.monotonic()
        rf._on_state("drone1", {"arming_state": "ARMED", "nav_state": "AUTO_RTL", "failsafe": True,
                                "failsafe_reasons": ["gcs_connection_lost"], "local_z": -20.0})
        elapsed = time.monotonic() - t0
        assert elapsed < 0.1, f"_on_state blocked for {elapsed:.3f}s"

        # Background worker stops the job promptly without waiting for the 5 s watchdog or /stopped return
        assert hang_entered.wait(0.5), "background failsafe worker did not run promptly"

        # Repeated state messages during a hung /stopped call never block or grow threads unboundedly
        t_burst = time.monotonic()
        for _ in range(20):
            rf._on_state("drone1", {"arming_state": "ARMED", "nav_state": "AUTO_RTL", "failsafe": True,
                                    "failsafe_reasons": ["gcs_connection_lost"], "local_z": -20.0})
        assert time.monotonic() - t_burst < 0.1
        workers = [t for t in threading.enumerate() if t.name.startswith("failsafe-stop-")]
        assert len(workers) <= 1

        assert c.get("/api/v1/drones/drone1/job", headers=R).json() is None
        assert c.get("/api/v1/drones/drone1", headers=R).json()["controller"] is None
        ended = c.get("/api/v1/jobs?drone=drone1", headers=R).json()[0]
        assert ended["result"] == "stopped" and "gcs_connection_lost" in ended["reason"]
    finally:
        hang_release.set()


SITE_HOME = {"home_valid": True, "home_lat": SITE[0], "home_lon": SITE[1], "home_alt_amsl": 400.0,
             "home_x": 0.0, "home_y": 0.0, "home_z": 0.0, "home_update_count": 1}


def test_live_flight_snapshots_takeoff_manifest_and_rally_points_into_bundle(tmp_path, monkeypatch):
    import io
    import zipfile

    monkeypatch.setenv("DRONEOS_GIT_SHA", "abc1234def56")
    rf = fleetmod.RosFleet("unused", 0)
    rf._caps = {
        "drone1": {
            "modes": [],
            "px4_firmware_version": "1.18.0",
            "px4_git_sha": "99c40407ff",
            "drone_core_git_sha": "3e9825784c02",
            "px4_params": {
                "NAV_DLL_ACT": 2, "COM_DL_LOSS_T": 10, "COM_FAIL_ACT_T": 5.0,
                "COM_OBL_RC_ACT": 3, "COM_LOW_BAT_ACT": 3, "GF_ACTION": 3,
                "GF_MAX_VER_DIST": 50.0, "RTL_TYPE": 0, "RTL_RETURN_ALT": 30.0,
                "RTL_MIN_DIST": 10.0, "RTL_CONE_ANG": 45,
                "EKF2_HGT_REF": 1, "EKF2_BARO_CTRL": 1, "EKF2_BARO_NOISE": 3.5,
                "EKF2_NOAID_TOUT": 5000000, "COM_ARM_WO_GPS": 0, "COM_DLL_EXCEPT": 0,
                "COM_POS_FS_EPH": 5.0, "MPC_LAND_SPEED": 0.7,
                "MPC_XY_VEL_MAX": 8.0, "MPC_ACC_HOR": 3.0, "MPC_JERK_AUTO": 4.0,
                "MPC_Z_VEL_MAX_UP": 3.0, "MPC_ACC_DOWN_MAX": 3.0,
                "NAV_TRAFF_AVOID": 1, "NAV_TRAFF_A_HOR": 610, "NAV_TRAFF_A_VER": 76,
                "NAV_TRAFF_COLL_T": 45, "SENS_BARO_QNH": 1013.25,
                "UXRCE_DDS_PTCFG": 1, "CBRK_USB_CHK": 0,
                "RTL_DESCEND_ALT": 25.0, "RTL_LAND_DELAY": 30.0,
            },
            "onboard_logger_ok": True,
            "remote_id": {"status_ok": True, "error": "", "com_arm_odid": 2},
        }
    }
    rf._on_state("drone1", {**SITE_HOME,
        "arming_state": "DISARMED", "nav_state": "AUTO_LOITER", "landing_state": "ON_GROUND",
        "local_x": 0.0, "local_y": 0.0, "local_z": 0.0,
        "latitude": SITE[0], "longitude": SITE[1], "altitude": 400.0,
        "global_position_valid": True, "position_valid": True, "home_position_valid": True,
        "gps_fix_type": "3D", "gps_satellites_used": 12, "gps_hdop": 0.7,
        "battery_remaining": 0.9, "can_arm": True,
    })
    a = appmod.create_app(
        fleet=rf,
        tokens={"tr": "alice"},
        admins="alice",
        log_path=tmp_path / "log.jsonl",
        control_path=tmp_path / "control.json",
        jobs_path=tmp_path / "jobs.json",
        plugins={},
        geofence_path=tmp_path / "fence.json",
    )
    a.state.traffic.enabled = False
    a.state.traffic.last_ok = time.time() + 3600
    c = TestClient(a)

    rp_lat, rp_lon = _ll(30, 0)
    fence_body = {
        "inclusion": _square(80),
        "max_altitude_m": 50,
        "min_cruise_altitude_m": 25,
        "rtl_return_alt_m": 30,
        "rally_points": [{"name": "R1", "lat": rp_lat, "lon": rp_lon, "alt_m": 0.0}],
    }
    assert c.put("/api/v1/geofence", json=fence_body, headers=R).status_code == 200
    msg_hash = c.get("/api/v1/geofence", headers=R).json()["drones"]["drone1"]["configured_hash"]
    rf._fence_status["drone1"] = {"hash": msg_hash, "points": 4, "rally_points": 1, "error": None}
    assert c.post("/api/v1/bvlos/freeze", headers=R).status_code == 200
    assert c.post("/api/v1/bvlos", json={"enabled": True}, headers=R).status_code == 200

    # Arm -> fly -> RTL land at R1 -> disarm
    rf._on_state("drone1", {**SITE_HOME,
        "arming_state": "ARMED", "nav_state": "AUTO_TAKEOFF", "landing_state": "TAKING_OFF",
        "local_x": 0.0, "local_y": 0.0, "local_z": -1.0,
        "latitude": SITE[0], "longitude": SITE[1], "altitude": 401.0,
        "global_position_valid": True, "position_valid": True, "gps_fix_type": "3D",
    })
    rf._on_state("drone1", {**SITE_HOME,
        "arming_state": "ARMED", "nav_state": "AUTO_RTL", "landing_state": "AIRBORNE",
        "local_x": 30.0, "local_y": 0.0, "local_z": -30.0,
        "latitude": rp_lat, "longitude": rp_lon, "altitude": 430.0,
        "global_position_valid": True, "position_valid": True, "gps_fix_type": "3D",
    })
    rf._on_state("drone1", {**SITE_HOME,
        "arming_state": "DISARMED", "nav_state": "AUTO_RTL", "landing_state": "LANDED",
        "local_x": 30.0, "local_y": 0.0, "local_z": 0.0,
        "latitude": rp_lat, "longitude": rp_lon, "altitude": 396.0,
        "global_position_valid": True, "position_valid": True, "gps_fix_type": "3D",
    })

    # Unfreeze manifest AFTER landing; bundle must still carry the frozen manifest from flight time
    assert c.delete("/api/v1/bvlos/freeze", headers=R).status_code == 200
    flights_list = c.get("/api/v1/flights", headers=R).json()
    assert len(flights_list) == 1
    fid = flights_list[0]["id"]
    rep = c.get(f"/api/v1/flights/{fid}", headers=R).json()
    assert rep["version"]["manifest"]["release"] == "frozen-abc1234"
    assert rep["version"]["rally_points"][0]["name"] == "R1"
    assert rep["altitude"]["amsl_drift_m"] is None

    b_resp = c.get(f"/api/v1/flights/{fid}/bundle.zip", headers=R)
    assert b_resp.status_code == 200
    z = zipfile.ZipFile(io.BytesIO(b_resp.content))
    bundled_man = json.loads(z.read(f"{fid}/bvlos_release.json").decode())
    assert bundled_man["release"] == "frozen-abc1234"


def test_summarize_heading_unavailable_when_compass_heading_invalid():
    invalid_zero = fleetmod.summarize("drone1", {"compass_heading": 0.0, "compass_heading_valid": False}, True)
    assert invalid_zero["position"]["heading"] is None
    nan_hdg = fleetmod.summarize("drone1", {"compass_heading": float("nan"), "compass_heading_valid": True}, True)
    assert nan_hdg["position"]["heading"] is None
    valid_north = fleetmod.summarize("drone1", {"compass_heading": 0.0, "compass_heading_valid": True}, True)
    assert valid_north["position"]["heading"] == 0.0


def test_kill_calls_force_disarm_service(env):
    f, c = env
    f.target_alt["drone1"] = 15.0
    r = c.post("/api/v1/drones/drone1/kill", headers=R)
    assert r.status_code == 200, r.text
    assert f.calls == [("drone1", "kill")]
    assert "drone1" not in f.target_alt
    f.online["drone1"] = False
    assert c.post("/api/v1/drones/drone1/kill", headers=R).status_code == 422
    with pytest.raises(fleetmod.CommandError, match="unknown drone"):
        fleetmod.cmd_kill(f, "nope", {})


def test_kill_failure_passes_px4_reason_and_keeps_active_job(env):
    f, c = env
    job = c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol"}, headers=R).json()
    msg = "Emergency stop NOT confirmed: PX4 TEMPORARILY_REJECTED VEHICLE_CMD_COMPONENT_ARM_DISARM"
    f.fail_messages["kill"] = msg
    r = c.post("/api/v1/drones/drone1/kill", headers=A)
    assert r.status_code == 422
    assert r.json()["detail"] == f"kill: {msg}"
    entry = c.get("/api/v1/log?drone=drone1", headers=R).json()[0]
    assert entry["command"] == "kill" and entry["ok"] is False and entry["message"] == f"kill: {msg}"
    assert c.get("/api/v1/drones/drone1/job", headers=R).json()["id"] == job["id"]
    assert c.get("/api/v1/drones/drone1", headers=R).json()["controller"] == "patrol"
    assert not any(path.endswith("/stopped") for _, _, path, *_ in f.plugins.calls)


def test_kill_success_returns_confirmed_message_and_ends_active_job(env):
    f, c = env
    job = c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol"}, headers=R).json()
    msg = "Motors stopped: PX4 disarmed drone1 (ACCEPTED)"
    f.trigger_messages["kill"] = msg
    r = c.post("/api/v1/drones/drone1/kill", headers=A)
    assert r.status_code == 200
    body = r.json()
    assert body["ok"] is True and body["message"] == msg
    kill_entry = next(e for e in c.get("/api/v1/log?drone=drone1", headers=R).json() if e["command"] == "kill")
    assert kill_entry["ok"] is True and kill_entry["message"] == msg
    assert c.get("/api/v1/drones/drone1/job", headers=R).json() is None
    ended = c.get("/api/v1/jobs?drone=drone1", headers=R).json()[0]
    assert ended["id"] == job["id"] and ended["result"] == "stopped"


def test_config_reports_manifest_max_speed(env):
    _, c = env
    cfg = c.get("/api/v1/config", headers=R)
    assert cfg.status_code == 200
    assert cfg.json()["max_speed_mps"] == 8


def test_commands_enforce_manifest_max_speed(env):
    f, c = env
    expected_reason = "speed 9 m/s is above the 8 m/s limit the fence margin is built for (MPC_XY_VEL_MAX)"
    for cmd, body in (
        ("goto", {"north": 10, "east": 5, "speed": 9}),
        ("orbit", {"north": 10, "east": 5, "radius": 20, "speed": 9}),
        ("patrol", {"route": [[10, 0], [10, 10]], "altitude": 15, "speed": 9}),
    ):
        r_bad = c.post(f"/api/v1/drones/drone2/{cmd}", json=body, headers=R)
        assert r_bad.status_code == 422, (cmd, r_bad.status_code, r_bad.text)
        assert r_bad.json()["detail"] == expected_reason
    r_eps = c.post("/api/v1/drones/drone2/goto", json={"north": 10, "east": 5, "speed": 8.0000004}, headers=R)
    assert r_eps.status_code == 422
    assert r_eps.json()["detail"] == "speed 8.0000004 m/s is above the 8 m/s limit the fence margin is built for (MPC_XY_VEL_MAX)"
    assert f.calls == []

    # Lower bounds stay unchanged
    assert c.post("/api/v1/drones/drone2/goto", json={"north": 10, "east": 5, "speed": 0.5}, headers=R).status_code == 422
    assert c.post("/api/v1/drones/drone2/orbit", json={"north": 10, "east": 5, "radius": 20, "speed": 0.4}, headers=R).status_code == 422
    assert c.post("/api/v1/drones/drone2/orbit", json={"north": 10, "east": 5, "radius": 20, "speed": 0.5}, headers=R).status_code == 200
    assert c.post("/api/v1/drones/drone2/patrol", json={"route": [[10, 0], [10, 10]], "altitude": 15, "speed": 0.5}, headers=R).status_code == 422

    # Speed 8 m/s is accepted for goto, orbit and patrol
    assert c.post("/api/v1/drones/drone2/goto", json={"north": 10, "east": 5, "speed": 8}, headers=R).status_code == 200
    assert c.post("/api/v1/drones/drone2/orbit", json={"north": 10, "east": 5, "radius": 20, "speed": 8}, headers=R).status_code == 200
    assert c.post("/api/v1/drones/drone2/patrol", json={"route": [[10, 0], [10, 10]], "altitude": 15, "speed": 8}, headers=R).status_code == 200


def test_access_log_never_keeps_query_string_tokens(caplog):
    """A plugin or browser that passes ?token= must not leave it in the fleet API's access log."""
    import logging as _logging

    with caplog.at_level(_logging.INFO):
        _logging.getLogger("uvicorn.error").info('%s - "WebSocket %s" [accepted]', "127.0.0.1:1",
                                                  "/api/v1/events?token=s3cret-plugin-token&drone=drone1")
        _logging.getLogger("uvicorn.access").info('%s - "%s %s HTTP/%s" %d', "127.0.0.1:1", "GET",
                                                   "/api/v1/plugins?rotate_token=true&access_token=s3cret2", "1.1", 200)
    text = caplog.text
    assert "s3cret" not in text
    assert "/api/v1/events?token=<redacted>&drone=drone1" in text
    assert "rotate_token=true&access_token=<redacted>" in text
