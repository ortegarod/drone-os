"""BVLOS Mode pre-flight gate - every pass/fail condition, 409 refusal, signed receipt in the report."""

import json
import os
import time

os.environ["FLEET_API_NO_AUTOSTART"] = "1"

import pytest
from fastapi.testclient import TestClient

import app as appmod
import flights
import geofence as geomod
import preflight
from test_app import FakeFleet, FakePlugins, SITE, _square, _ll

ADMIN = {"Authorization": "Bearer tr"}
PILOT = {"Authorization": "Bearer ta"}
PARAMS = {"NAV_DLL_ACT": 2, "COM_DL_LOSS_T": 10, "COM_FAIL_ACT_T": 5.0, "COM_OBL_RC_ACT": 3, "COM_LOW_BAT_ACT": 3,
          "GF_ACTION": 3, "GF_MAX_VER_DIST": 50.0, "RTL_TYPE": 0, "RTL_RETURN_ALT": 30.0, "EKF2_HGT_REF": 1,
          "EKF2_BARO_CTRL": 1, "EKF2_BARO_NOISE": 15.0, "EKF2_NOAID_TOUT": 5000000, "COM_ARM_WO_GPS": 0,
          "COM_POSCTL_NAVL": 1, "COM_POS_FS_EPH": 5.0, "COM_POS_FS_DELAY": 1, "MPC_LAND_SPEED": 0.7, "NAV_TRAFF_AVOID": 2}


@pytest.fixture
def g(tmp_path, monkeypatch):
    monkeypatch.setenv("DRONEOS_GIT_SHA", "abc1234def56")
    f = FakeFleet()
    f.plugins = FakePlugins()
    for n in ("drone1", "drone2"):
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon, altitude=400.0, global_position_valid=True, gps_fix_type="3D",
                           gps_satellites_used=12, gps_hdop=0.7, battery_remaining=0.9)
    f.states["drone1"]["battery_remaining"] = 0.9
    caps = {"px4_firmware_version": "1.15.4", "px4_git_sha": "99c40407ff", "drone_core_git_sha": "3e9825784c02",
            "px4_params": dict(PARAMS), "onboard_logger_ok": True,
            "remote_id": {"status_ok": True, "error": "", "com_arm_odid": 2}}
    f.caps = {"drone1": json.loads(json.dumps(caps)), "drone2": json.loads(json.dumps(caps))}
    f.capabilities = lambda n: f.caps.get(n)
    pushed = {}
    f.publish_geofence = lambda n, m: pushed.__setitem__(n, m)
    f.fence_onboard = True
    f.geofence_status = lambda n: ({"hash": pushed[n]["hash"], "points": 4,
                                    "rally_points": len((pushed[n]["fence"] or {}).get("rally_points") or []), "error": None}
                                   if f.fence_onboard and n in pushed else None)
    f.on_traffic_in = f.on_traffic_avoidance = None
    a = appmod.create_app(fleet=f, tokens={"tr": "alice", "ta": "bob"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "c.json", jobs_path=tmp_path / "j.json", admins="alice",
                          plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=tmp_path / "g.json")
    a.state.traffic.enabled = False
    a.state.traffic.last_ok = time.time() + 3600        # healthy feed for the test's lifetime
    c = TestClient(a)
    body = {"inclusion": _square(80), "max_altitude_m": 50, "min_cruise_altitude_m": 25, "rtl_return_alt_m": 30,
            "rally_points": [{"name": "R1", "lat": _ll(30, 0)[0], "lon": _ll(30, 0)[1], "alt_m": 0.0}]}
    armed2 = f.states["drone2"]["arming_state"]
    f.states["drone2"]["arming_state"] = "DISARMED"          # fences change on the ground only
    assert c.put("/api/v1/geofence", json=body, headers=ADMIN).status_code == 200
    f.states["drone2"]["arming_state"] = armed2
    assert c.post("/api/v1/bvlos/freeze", headers=ADMIN).status_code == 200
    return f, c, a


def pf(c, n="drone1"):
    r = c.get(f"/api/v1/drones/{n}/preflight", headers=PILOT)
    assert r.status_code == 200
    return r.json()


def test_all_green_when_everything_matches(g):
    f, c, a = g
    r = pf(c)
    assert r["ready"] is True, r["checks"]
    assert [x["id"] for x in r["checks"]] == list(preflight.CHECK_IDS)


@pytest.mark.parametrize("break_it, failing", [
    (lambda f, a: f.caps["drone1"].update(drone_core_git_sha="deadbeef0000"), "software"),
    (lambda f, a: f.caps["drone1"].update(px4_firmware_version="1.14.0"), "software"),
    (lambda f, a: f.caps["drone1"].update(px4_firmware_version=None), "software"),
    (lambda f, a: f.caps["drone1"]["px4_params"].update(NAV_DLL_ACT=0), "px4_params"),
    (lambda f, a: f.caps["drone1"]["px4_params"].update(GF_MAX_VER_DIST=120.0), "px4_params"),
    (lambda f, a: setattr(f, "fence_onboard", False), "geofence"),
    (lambda f, a: f.states["drone1"].update(gps_hdop=3.5), "gps"),
    (lambda f, a: f.states["drone1"].update(gps_satellites_used=6), "gps"),
    (lambda f, a: f.states["drone1"].update(gps_fix_type="2D"), "gps"),
    (lambda f, a: f.states["drone1"].update(gps_jamming_detected=True), "gps"),
    (lambda f, a: f.states["drone1"].update(gps_spoofing_detected=True), "gps"),
    (lambda f, a: f.states["drone1"].update(battery_remaining=0.4), "battery"),
    (lambda f, a: setattr(a.state.traffic, "last_ok", time.time() - 60), "airspace"),
    (lambda f, a: f.caps["drone1"].update(onboard_logger_ok=False), "logger"),
    (lambda f, a: f.caps["drone1"].update(remote_id={"status_ok": False, "error": "Open Drone ID system missing", "com_arm_odid": 0}), "remote_id"),
])
def test_each_failure_blocks_takeoff_with_reason(g, break_it, failing):
    f, c, a = g
    assert c.post("/api/v1/bvlos", json={"enabled": True}, headers=ADMIN).status_code == 200
    break_it(f, a)
    r = pf(c)
    assert r["ready"] is False and r["failing"] == [failing], r["checks"]
    t = c.post("/api/v1/drones/drone1/takeoff", json={"altitude": 30}, headers=PILOT)
    assert t.status_code == 409
    assert t.json()["detail"]["failing"] == [failing] and "BLOCKED" in t.json()["detail"]["message"]
    assert not any(x[1] == "takeoff_to" for x in f.calls if len(x) > 1)


def test_traffic_conflict_blocks_and_mode_off_does_not(g):
    f, c, a = g
    c.post("/api/v1/bvlos", json={"enabled": True}, headers=ADMIN)
    r = c.post("/api/v1/traffic/inject", json={"drone": "drone1", "north_m": 2000, "rel_alt_m": 30, "heading_deg": 180,
                                               "speed_mps": 60}, headers=ADMIN)
    assert r.status_code == 200
    assert pf(c)["failing"] == ["airspace"]
    assert c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol", "args": {}}, headers=PILOT).status_code == 409
    c.post("/api/v1/bvlos", json={"enabled": False}, headers=ADMIN)
    assert c.post("/api/v1/drones/drone1/takeoff", json={"altitude": 30}, headers=PILOT).status_code == 200


def test_remote_id_attestation_and_unpinned_release(g):
    f, c, a = g
    f.caps["drone1"]["remote_id"] = {"status_ok": False, "error": "Open Drone ID system missing", "com_arm_odid": 0}
    assert c.post("/api/v1/bvlos/remote_id/drone1", json={"module": "Dronetag BS"}, headers=ADMIN).status_code == 422
    assert c.post("/api/v1/bvlos/remote_id/drone1", json={"module": "Dronetag BS", "serial": "SIM-0001"}, headers=PILOT).status_code == 403
    assert c.post("/api/v1/bvlos/remote_id/drone1", json={"module": "Dronetag BS", "serial": "SIM-0001"}, headers=ADMIN).status_code == 200
    assert pf(c)["ready"] is True
    c.delete("/api/v1/bvlos/freeze", headers=ADMIN)
    r = pf(c)
    assert r["failing"] == ["software"] and "not pinned" in next(x for x in r["checks"] if x["id"] == "software")["detail"]


def test_freeze_needs_one_drone_core_version(g):
    f, c, a = g
    f.caps["drone2"]["drone_core_git_sha"] = "ffffffffffff"
    assert c.post("/api/v1/bvlos/freeze", headers=ADMIN).status_code == 409
    assert c.post("/api/v1/bvlos/freeze", headers=PILOT).status_code == 403


def test_pass_logs_signed_receipt_and_flight_report_stamps_it(g):
    f, c, a = g
    c.post("/api/v1/bvlos", json={"enabled": True}, headers=ADMIN)
    assert c.post("/api/v1/drones/drone1/takeoff", json={"altitude": 30}, headers=PILOT).status_code == 200
    log = c.get("/api/v1/log", headers=ADMIN).json()
    rec = next(e for e in log if e["command"] == "preflight_receipt")
    receipt = rec["args"]
    assert receipt["drone"] == "drone1" and all(receipt["checks"].values()) and len(receipt["signature"]) == 64
    assert a.state.gate.verify(receipt)
    tampered = dict(receipt, checks={**receipt["checks"], "remote_id": True, "battery": True, "gps": True})
    tampered["operator"] = "mallory"
    assert not a.state.gate.verify(tampered)
    samples = [{"t": 100.0, "agl": 0.0, "landing_state": "ON_GROUND"}, {"t": 110.0, "agl": 30.0, "landing_state": "IN_AIR"},
               {"t": 140.0, "agl": 0.0, "landing_state": "LANDED", "arming_state": "DISARMED"}]
    rep = flights.build_report("x_drone1", "drone1", 100.0, 140.0, 0.0, samples, [rec])
    assert rep["preflight_receipt"]["signature"] == receipt["signature"]


def test_preflight_fails_closed_when_release_manifest_missing_or_invalid(g, tmp_path, monkeypatch):
    f, c, a = g
    missing = tmp_path / "no_such_bvlos_release.json"
    monkeypatch.setattr(preflight, "BUNDLED", missing)

    # Even with a previously frozen runtime manifest on disk, missing bundled release manifest MUST fail closed!
    assert a.state.gate.frozen_path.exists()
    r = pf(c)
    assert r["ready"] is False
    assert "software" in r["failing"]
    sw = next(x for x in r["checks"] if x["id"] == "software")
    assert sw["ok"] is False and "release manifest missing/unreadable" in sw["detail"]

    # Also without frozen_path (fresh install with missing config/bvlos_release.json):
    c.delete("/api/v1/bvlos/freeze", headers=ADMIN)
    r2 = pf(c)
    assert r2["ready"] is False
    assert all(not x["ok"] for x in r2["checks"] if x["id"] in ("software", "px4_params", "geofence", "gps", "battery", "airspace", "remote_id"))
    assert "release manifest missing/unreadable" in next(x for x in r2["checks"] if x["id"] == "software")["detail"]

    # Freeze is refused when bundled manifest is missing, and takeoff is blocked in BVLOS Mode:
    assert c.post("/api/v1/bvlos/freeze", headers=ADMIN).status_code == 503
    c.post("/api/v1/bvlos", json={"enabled": True}, headers=ADMIN)
    t = c.post("/api/v1/drones/drone1/takeoff", json={"altitude": 30}, headers=PILOT)
    assert t.status_code == 409 and "release manifest missing/unreadable" in t.json()["detail"]["message"]

    # Corrupt JSON and invalid empty {} manifest also fail closed with clear reason:
    bad_json = tmp_path / "corrupt_release.json"
    bad_json.write_text("{not valid json")
    monkeypatch.setattr(preflight, "BUNDLED", bad_json)
    r3 = pf(c)
    assert r3["ready"] is False
    assert "release manifest missing/unreadable" in next(x for x in r3["checks"] if x["id"] == "software")["detail"]

    empty_json = tmp_path / "empty_release.json"
    empty_json.write_text("{}")
    monkeypatch.setattr(preflight, "BUNDLED", empty_json)
    r4 = pf(c)
    assert r4["ready"] is False
    assert "release manifest missing/unreadable" in next(x for x in r4["checks"] if x["id"] == "software")["detail"]


def test_sha_ok_rejects_unknown_and_non_commit_ids():
    assert preflight._sha_ok("unknown", "unknown") is False          # unstamped builds never match a freeze
    assert preflight._sha_ok("bvlos-dev", "bvlos-dev") is False
    assert preflight._sha_ok("abc1234", "ABC1234def56") is True
    assert preflight._sha_ok("abc1234", "abc1235") is False



def _set_manifest(a, **kw):
    p = a.state.gate.frozen_path
    m = json.loads(p.read_text())
    m.update(kw)
    p.write_text(json.dumps(m))


def test_rally_point_near_home_does_not_count(g):
    """PX4 RTL ignores rally points < 10 m from Home, so the gate must not count one as a backup spot."""
    f, c, a = g
    f.states["drone2"]["arming_state"] = "DISARMED"
    body = {"inclusion": _square(80), "max_altitude_m": 50, "min_cruise_altitude_m": 25, "rtl_return_alt_m": 30,
            "rally_points": [{"name": "R1", "lat": _ll(6, 0)[0], "lon": _ll(6, 0)[1], "alt_m": 0.0}]}
    assert c.put("/api/v1/geofence", json=body, headers=ADMIN).status_code == 200
    r = pf(c)
    assert r["failing"] == ["geofence"], r["checks"]
    detail = next(x for x in r["checks"] if x["id"] == "geofence")["detail"]
    assert "0 usable backup landing spot(s)" in detail and "closer than 10 m to Home" in detail
    body["rally_points"][0].update(lat=_ll(30, 0)[0], lon=_ll(30, 0)[1])
    assert c.put("/api/v1/geofence", json=body, headers=ADMIN).status_code == 200
    assert pf(c)["ready"] is True


def test_operating_band_comes_from_release_config(g):
    f, c, a = g
    assert pf(c)["ready"] is True                       # bundled config: no band set, nothing site-specific
    _set_manifest(a, min_cruise_floor_m=30)
    r = pf(c)
    assert r["failing"] == ["geofence"] and "below the release's 30 m" in next(
        x for x in r["checks"] if x["id"] == "geofence")["detail"]
    _set_manifest(a, min_cruise_floor_m=25, max_ceiling_m=45)
    r = pf(c)
    assert r["failing"] == ["geofence"] and "above the release's 45 m" in next(
        x for x in r["checks"] if x["id"] == "geofence")["detail"]
    _set_manifest(a, max_ceiling_m=50)
    assert pf(c)["ready"] is True
    _set_manifest(a, max_ceiling_m="45")
    assert "invalid max_ceiling_m" in next(x for x in pf(c)["checks"] if x["id"] == "software")["detail"]


def test_remote_id_attestation_expires(g):
    f, c, a = g
    f.caps["drone1"]["remote_id"] = {"status_ok": False, "error": "Open Drone ID system missing", "com_arm_odid": 0}
    assert c.post("/api/v1/bvlos/remote_id/drone1", json={"module": "Dronetag BS", "serial": "SIM-0001"},
                  headers=ADMIN).status_code == 200
    assert pf(c)["ready"] is True
    st = json.loads(a.state.gate.mode_path.read_text())
    st["attestations"]["drone1"]["time"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(time.time() - 13 * 3600))
    a.state.gate.mode_path.write_text(json.dumps(st))
    r = pf(c)
    assert r["failing"] == ["remote_id"] and "older than 12 h" in next(
        x for x in r["checks"] if x["id"] == "remote_id")["detail"]
    _set_manifest(a, remote_id_attestation_max_age_h=24)
    assert pf(c)["ready"] is True



def _log(c, cmd):
    return [e for e in c.get("/api/v1/log?limit=200", headers=PILOT).json() if e["command"] == cmd]


WARN = {"icao": "abc123", "callsign": "N123", "tier": "warning", "range_m": 420.0, "rel_alt_m": 15.0, "ttc_s": 25.0,
        "cpa_m": 30.0, "closing_mps": 60.0}


@pytest.mark.parametrize("mode", ["AUTO_LOITER", "ORBIT", "OFFBOARD", "PATROL"])
def test_traffic_warning_ends_job_and_sends_drone_home_in_any_job_mode(g, mode):
    f, c, a = g
    assert c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol", "args": {}}, headers=PILOT).status_code == 200
    f.states["drone1"].update(arming_state="ARMED", nav_state=mode)
    a.state.traffic.alert_fn("drone1", dict(WARN))
    assert ("drone1", "return_to_launch") in f.calls
    assert c.get("/api/v1/drones/drone1/job", headers=PILOT).json() is None
    av = _log(c, "traffic_avoidance_triggered")
    assert len(av) == 1 and av[0]["args"]["prev_mode"] == mode and av[0]["args"]["by"] == "fleet_api"
    f.on_traffic_avoidance("drone1", {"icao": "abc123", "prev_mode": mode, "action": "AUTO_RTL"})   # drone_core too
    assert len(_log(c, "traffic_avoidance_triggered")) == 1                                           # one avoidance


def test_traffic_warning_does_not_take_over_pilot_or_rtl_and_caution_only_alerts(g):
    f, c, a = g
    f.states["drone1"].update(arming_state="ARMED", nav_state="POSCTL")
    a.state.traffic.alert_fn("drone1", dict(WARN))
    f.states["drone1"].update(nav_state="AUTO_LOITER")
    a.state.traffic.alert_fn("drone1", {**WARN, "tier": "caution"})
    assert ("drone1", "return_to_launch") not in f.calls and not _log(c, "traffic_avoidance_triggered")
    assert len(_log(c, "traffic_alert")) == 2


def test_gps_degradation_alerts_the_pilot_and_recovery_is_announced(g):
    f, c, a = g
    f.states["drone1"].update(arming_state="ARMED", nav_state="AUTO_LOITER")
    a.state.gps_alert_tick()
    assert not _log(c, "gps_alert")
    f.states["drone1"].update(gps_fix_type="NONE", failsafe_reasons=["global_position_invalid"], nav_state="AUTO_DESCEND")
    a.state.gps_alert_tick()
    a.state.gps_alert_tick()                                     # no repeat while nothing changes
    al = _log(c, "gps_alert")
    assert len(al) == 1 and al[0]["ok"] is False and "AUTO_DESCEND" in al[0]["message"] and "GPS fix NONE" in al[0]["message"]
    f.states["drone1"].update(gps_fix_type="3D", failsafe_reasons=[], nav_state="AUTO_LOITER")
    a.state.gps_alert_tick()
    assert len(_log(c, "gps_recovered")) == 1
    f.states["drone1"].update(gps_jamming_detected=True)
    a.state.gps_alert_tick()
    assert "GPS jamming" in _log(c, "gps_alert")[0]["message"]
