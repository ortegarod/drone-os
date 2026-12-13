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
          "COM_DLL_EXCEPT": 0,
          "GF_ACTION": 3, "GF_MAX_VER_DIST": 50.0, "RTL_TYPE": 0, "RTL_RETURN_ALT": 30.0,
          "RTL_MIN_DIST": 10.0, "RTL_CONE_ANG": 45, "EKF2_HGT_REF": 1,
          "EKF2_BARO_CTRL": 1, "EKF2_BARO_NOISE": 3.5, "EKF2_NOAID_TOUT": 5000000, "COM_ARM_WO_GPS": 0,
          "COM_POS_FS_EPH": 5.0, "MPC_LAND_SPEED": 0.7,
          "MPC_XY_VEL_MAX": 8.0, "MPC_ACC_HOR": 3.0, "MPC_JERK_AUTO": 4.0,
          "MPC_Z_VEL_MAX_UP": 3.0, "MPC_ACC_DOWN_MAX": 3.0,
          "NAV_TRAFF_AVOID": 1, "NAV_TRAFF_A_HOR": 610, "NAV_TRAFF_A_VER": 76,
          "NAV_TRAFF_COLL_T": 45, "SENS_BARO_QNH": 1013.25,
          "UXRCE_DDS_PTCFG": 1, "CBRK_USB_CHK": 0, "RTL_DESCEND_ALT": 25.0, "RTL_LAND_DELAY": 30.0}


@pytest.fixture
def g(tmp_path, monkeypatch):
    monkeypatch.setenv("DRONEOS_GIT_SHA", "abc1234def56")
    f = FakeFleet()
    f.plugins = FakePlugins()
    for n in ("drone1", "drone2"):
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(latitude=lat, longitude=lon, altitude=400.0, altitude_ellipsoid=370.0,
                           global_position_valid=True, gps_fix_type="3D",
                           gps_satellites_used=12, gps_hdop=0.7, battery_remaining=0.9, can_arm=True,
                           battery_time_remaining=1080.0)   # PX4: 90% of 5000 mAh at BAT_AVRG_CURRENT 15 A
    f.states["drone1"]["battery_remaining"] = 0.9
    caps = {"px4_firmware_version": "1.18.0", "px4_git_sha": "99c40407ff", "drone_core_git_sha": "3e9825784c02",
            "px4_params": dict(PARAMS), "onboard_logger_ok": True,
            "remote_id": {"status_ok": True, "error": "", "com_arm_odid": 2},
            "modes": [{"name": "PATROL", "nav_state": 23, "registered": True, "heartbeat_fresh": True, "version": None,
                       "daa_check_registered": True, "problem": ""}]}
    f.caps = {"drone1": json.loads(json.dumps(caps)), "drone2": json.loads(json.dumps(caps))}
    f.capabilities = lambda n: f.caps.get(n)
    f.lz = {n: {"registered": True, "registration_problem": "", "daa_check_registered": True, "daa_check_problem": "",
                "state": "IDLE", "event_seq": 0, "message": "", "pads_valid": True, "detector_ok": True}
            for n in ("drone1", "drone2")}
    f.lz_status = lambda n: f.lz.get(n)
    pushed = {}
    f.publish_geofence = lambda n, m: pushed.__setitem__(n, m)
    f.fence_onboard = True
    f.geofence_status = lambda n: ({"hash": pushed[n]["hash"], "points": 4,
                                    "rally_points": len((pushed[n]["fence"] or {}).get("rally_points") or []), "error": None}
                                   if f.fence_onboard and n in pushed else None)
    f.on_traffic_onboard = f.on_traffic_status = f.on_traffic_avoidance = f.on_caps = None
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


def test_preflight_baro_noise_default_passes(g):
    from pathlib import Path

    f, c, a = g
    bundled = json.loads((Path(preflight.BUNDLED)).read_text(encoding="utf-8"))
    assert bundled["px4_params"]["EKF2_BARO_NOISE"] == 3.5          # PX4 v1.18 default (ekf2/params_barometer.yaml:33)
    f.caps["drone1"]["px4_params"]["EKF2_BARO_NOISE"] = 3.5
    assert pf(c)["ready"] is True
    f.caps["drone1"]["px4_params"]["EKF2_BARO_NOISE"] = 15.0
    r = pf(c)
    assert r["failing"] == ["px4_params"] and "EKF2_BARO_NOISE" in r["checks"][1]["detail"]
    sim = (Path(preflight.BUNDLED).parent / "sim" / "px4_params.txt").read_text(encoding="utf-8")
    set_lines = [ln.split()[0] for ln in sim.splitlines() if ln.strip() and not ln.lstrip().startswith("#")]
    assert "EKF2_BARO_NOISE" not in set_lines and "NAV_RCL_ACT" not in set_lines



def test_battery_check_is_labelled_droneos_launch_minimum(g):
    f, c, a = g
    f.states["drone1"]["battery_remaining"] = 0.5
    chk = next(x for x in pf(c)["checks"] if x["id"] == "battery")
    assert chk["ok"] is False and chk["detail"] == "50.0% (DroneOS launch minimum 60%)"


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
    (lambda f, a: f.states["drone1"].update(battery_remaining=0.4), ("battery", "battery_reserve")),
    (lambda f, a: setattr(a.state.traffic, "last_ok", time.time() - 60), "airspace"),
    (lambda f, a: f.caps["drone1"].update(onboard_logger_ok=False), "logger"),
    (lambda f, a: f.caps["drone1"].update(remote_id={"status_ok": False, "error": "Open Drone ID system missing", "com_arm_odid": 0}), "remote_id"),
])
def test_each_failure_blocks_takeoff_with_reason(g, break_it, failing):
    f, c, a = g
    assert c.post("/api/v1/bvlos", json={"enabled": True}, headers=ADMIN).status_code == 200
    break_it(f, a)
    r = pf(c)
    failing = list(failing) if isinstance(failing, tuple) else [failing]
    assert r["ready"] is False and r["failing"] == failing, r["checks"]
    t = c.post("/api/v1/drones/drone1/takeoff", json={"altitude": 30}, headers=PILOT)
    assert t.status_code == 409
    assert t.json()["detail"]["failing"] == failing and "BLOCKED" in t.json()["detail"]["message"]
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
    samples = [{"t": 100.0, "agl": 0.0, "landing_state": "ON_GROUND"}, {"t": 110.0, "agl": 30.0, "landing_state": "AIRBORNE"},
               {"t": 140.0, "agl": 0.0, "landing_state": "LANDED", "arming_state": "DISARMED"}]
    rep = flights.build_report("x_drone1", "drone1", 100.0, 140.0, samples, [rec])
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


def test_dirty_sha_rejected_with_uncommitted_reason(g):
    f, c, a = g
    assert preflight._sha_ok("3e9825784c02", "3e9825784c02-dirty") is False
    assert preflight._sha_ok("3e9825784c02-dirty", "3e9825784c02-dirty") is False
    f.caps["drone1"]["drone_core_git_sha"] = "3e9825784c02-dirty"
    r = pf(c)
    assert r["ready"] is False and r["failing"] == ["software"]
    sw = next(x for x in r["checks"] if x["id"] == "software")
    assert sw["ok"] is False and "uncommitted" in sw["detail"].lower() and "3e9825784c02-dirty" in sw["detail"]


def test_prod_compose_requires_and_propagates_drone_core_git_sha():
    from pathlib import Path
    import yaml

    repo = Path(__file__).resolve().parent.parent
    compose = yaml.safe_load((repo / "docker" / "prod" / "docker-compose.yml").read_text(encoding="utf-8"))
    services = compose.get("services") or {}
    dc_services = [
        name for name, svc in services.items()
        if isinstance(svc.get("build"), dict) and svc["build"].get("dockerfile") == "docker/prod/drone_core.Dockerfile"
    ]
    assert set(dc_services) == {"drone_core", "patrol", "landing", "lz_assessor", "mavlink_router", "geofence_loader",
                                "flight_spooler", "traffic_bridge", "home_publisher"}
    for name in dc_services:
        args = services[name]["build"].get("args") or {}
        val = args.get("DRONE_CORE_GIT_SHA", "")
        assert val.startswith("${DRONE_CORE_GIT_SHA:?"), (name, args)
    dockerfile = (repo / "docker" / "prod" / "drone_core.Dockerfile").read_text(encoding="utf-8")
    assert "DRONE_CORE_GIT_SHA" in dockerfile and 'DRONE_CORE_GIT_SHA" = "unknown"' in dockerfile or '!= "unknown"' in dockerfile or '"unknown")' in dockerfile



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


WARN = {"icao": "abc123", "callsign": "N123", "tier": "warning", "alt_datum": "pressure", "range_m": 420.0,
        "rel_alt_m": 15.0, "time_to_loss_of_wc_s": 25.0, "ttc_s": 25.0, "t_cpa_s": 7.0, "hmd_m": 30.0,
        "cpa_m": 30.0, "closing_mps": 60.0}


@pytest.mark.parametrize("mode", ["AUTO_LOITER", "ORBIT", "OFFBOARD", "PATROL"])
def test_traffic_warning_alerts_only_and_onboard_avoidance_ends_job(g, mode):
    f, c, a = g
    assert c.post("/api/v1/drones/drone1/job", json={"plugin": "patrol", "args": {}}, headers=PILOT).status_code == 200
    f.states["drone1"].update(arming_state="ARMED", nav_state=mode)
    a.state.traffic.alert_fn("drone1", dict(WARN))
    # Fleet API never commands return_to_launch or land on traffic warnings; job stops on onboard TrafficAvoidance.
    assert ("drone1", "return_to_launch") not in f.calls
    assert ("drone1", "land") not in f.calls
    assert not _log(c, "traffic_avoidance_triggered")
    f.on_traffic_avoidance("drone1", {"icao_address": 0xABC123, "callsign": "N123", "phase": 0, "action": 2,
                                      "result": 0, "alt_datum": 1, "prev_nav_state": mode, "range_m": 420.0,
                                      "rel_alt_m": 15.0, "target_alt_amsl_m": 125.0})
    assert c.get("/api/v1/drones/drone1/job", headers=PILOT).json() is None
    av = _log(c, "traffic_avoidance_triggered")
    assert len(av) == 1 and av[0]["args"]["prev_mode"] == mode and av[0]["args"]["by"] == "drone_core"
    assert av[0]["args"]["action"] == "DESCEND_HOLD" and av[0]["args"]["alt_datum"] == "pressure"


def test_traffic_warning_does_not_take_over_pilot_or_rtl_and_caution_only_alerts(g):
    f, c, a = g
    f.states["drone1"].update(arming_state="ARMED", nav_state="POSCTL")
    a.state.traffic.alert_fn("drone1", dict(WARN))
    f.states["drone1"].update(nav_state="AUTO_LOITER")
    a.state.traffic.alert_fn("drone1", {**WARN, "tier": "caution"})
    assert ("drone1", "return_to_launch") not in f.calls and not _log(c, "traffic_avoidance_triggered")
    assert len(_log(c, "traffic_alert")) == 2


def test_preflight_enforces_traffic_pins_and_onboard_daa_health(g):
    f, c, a = g
    for bad_avoid in (0, 2):
        f.caps["drone1"]["px4_params"]["NAV_TRAFF_AVOID"] = bad_avoid
        r = pf(c)
        assert r["ready"] is False and "px4_params" in r["failing"]
        assert "NAV_TRAFF_AVOID" in next(x for x in r["checks"] if x["id"] == "px4_params")["detail"]
    f.caps["drone1"]["px4_params"]["NAV_TRAFF_AVOID"] = 1
    assert pf(c)["ready"] is True

    # Unhealthy onboard TrafficStatus blocks airspace check in preflight
    a.state.traffic.on_traffic_status("drone1", {
        "surveillance_ok": False,
        "surveillance_problem": "own pressure and HAE altitudes unavailable",
        "px4_feed_ok": True,
        "own_pressure_valid": False,
        "own_hae_valid": False,
        "conflicts": [],
    })
    r_daa = pf(c)
    assert r_daa["ready"] is False and r_daa["failing"] == ["airspace"]
    assert "onboard DAA: own pressure and HAE altitudes unavailable" in next(
        x for x in r_daa["checks"] if x["id"] == "airspace"
    )["detail"]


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


def test_onboard_checks_fail_until_px4_has_the_registrations_again(g):
    import fleet as fleetmod

    # PX4 v1.18 drops a registration silently when its node stops answering; the nodes report it until they have
    # registered again (on the ground). The pre-flight check fails for exactly that time.
    f, c, a = g
    assert pf(c)["ready"] is True
    patrol = f.caps["drone1"]["modes"][0]
    patrol.update(daa_check_registered=False, problem="PX4 dropped the DAA arming check (no reply to 9 requests)")
    r = pf(c)
    assert r["ready"] is False and r["failing"] == ["onboard_checks"], r["checks"]
    assert next(x for x in r["checks"] if x["id"] == "onboard_checks")["detail"] == \
        "PX4 dropped the DAA arming check (no reply to 9 requests)"
    patrol.update(daa_check_registered=True, problem="")
    assert pf(c)["ready"] is True

    patrol.update(registered=False, nav_state=None, daa_check_registered=False, problem="")
    assert "PATROL mode and DAA arming check not in force in PX4" in next(x for x in pf(c)["checks"] if x["id"] == "onboard_checks")["detail"]
    patrol.update(registered=True, nav_state=23, daa_check_registered=True, heartbeat_fresh=False)
    assert "drone_patrol heartbeat stale" in next(x for x in pf(c)["checks"] if x["id"] == "onboard_checks")["detail"]
    patrol.update(heartbeat_fresh=True)
    f.caps["drone1"]["modes"] = []
    assert "drone_patrol not reporting" in next(x for x in pf(c)["checks"] if x["id"] == "onboard_checks")["detail"]
    f.caps["drone1"]["modes"] = [patrol]

    # drone_landing stalled: drone_core says so within its 1 s, while the lz_status the fleet API last received is
    # still inside LZ_STATUS_STALE_S and still says both registrations are in force.
    f.caps["drone1"]["landing"] = {"heartbeat_fresh": False}
    r = pf(c)
    assert r["failing"] == ["onboard_checks"], r["checks"]
    assert next(x for x in r["checks"] if x["id"] == "onboard_checks")["detail"] == \
        "drone_landing heartbeat stale: onboard landing-spot check and DAA_LANDING arming check unknown"
    f.caps["drone1"]["landing"] = {"heartbeat_fresh": True}
    assert pf(c)["ready"] is True
    rf = fleetmod.RosFleet("127.0.0.1", 9090)                         # the real RosFleet keeps the field
    rf._on_caps("drone1", {"data": json.dumps({"modes": [], "landing": {"heartbeat_fresh": False}})})
    assert rf.capabilities("drone1")["landing"] == {"heartbeat_fresh": False}


    f.lz["drone1"].update(registered=False, registration_problem="PX4 dropped the LZ_CHECK mode (unregistered or unresponsive)")
    r = pf(c)
    assert r["failing"] == ["onboard_checks"] and "LZ_CHECK" in next(x for x in r["checks"] if x["id"] == "onboard_checks")["detail"]
    f.lz["drone1"] = None
    assert "drone_landing not reporting" in next(x for x in pf(c)["checks"] if x["id"] == "onboard_checks")["detail"]
    f.lz["drone1"] = {"registered": True, "registration_problem": "", "daa_check_registered": True,
                      "daa_check_problem": "", "pads_valid": True, "detector_ok": True}
    assert pf(c)["ready"] is True


def test_onboard_checks_fail_while_the_second_daa_check_is_lost(g):
    # drone_landing's DAA_LANDING is the second DAA arming check (drone_patrol's DAA_PATROL the first). Losing either
    # one fails pre-flight with the node's own reason, like PATROL and LZ_CHECK.
    f, c, a = g
    f.lz["drone1"].update(daa_check_registered=False,
                          daa_check_problem="PX4 dropped the DAA_LANDING DAA arming check; registering it again")
    r = pf(c)
    assert r["ready"] is False and r["failing"] == ["onboard_checks"], r["checks"]
    assert next(x for x in r["checks"] if x["id"] == "onboard_checks")["detail"] == \
        "PX4 dropped the DAA_LANDING DAA arming check; registering it again"
    f.lz["drone1"].update(daa_check_problem="")
    assert next(x for x in pf(c)["checks"] if x["id"] == "onboard_checks")["detail"] == \
        "DAA_LANDING DAA arming check not in force in PX4"
    del f.lz["drone1"]["daa_check_registered"]                     # not reported: unknown, fails closed
    assert pf(c)["failing"] == ["onboard_checks"]
    f.lz["drone1"].update(daa_check_registered=True)
    assert pf(c)["ready"] is True
    # Both DAA checks lost: both reasons.
    f.caps["drone1"]["modes"][0].update(daa_check_registered=False, problem="PX4 dropped the DAA_PATROL DAA arming check")
    f.lz["drone1"].update(daa_check_registered=False, daa_check_problem="PX4 dropped the DAA_LANDING DAA arming check")
    assert next(x for x in pf(c)["checks"] if x["id"] == "onboard_checks")["detail"] == \
        "PX4 dropped the DAA_PATROL DAA arming check; PX4 dropped the DAA_LANDING DAA arming check"


def test_onboard_registration_dropped_in_flight_alerts_the_pilot(g):
    f, c, a = g
    f.states["drone1"].update(arming_state="ARMED", nav_state="AUTO_LOITER")
    a.state.onboard_check_tick()
    assert not _log(c, "onboard_check_lost")
    patrol = f.caps["drone1"]["modes"][0]
    patrol.update(daa_check_registered=False, problem="PX4 dropped the DAA arming check (no reply to 9 requests)")
    a.state.onboard_check_tick()
    a.state.onboard_check_tick()                                  # no repeat while nothing changes
    al = _log(c, "onboard_check_lost")
    assert len(al) == 1 and al[0]["ok"] is False and al[0]["message"] == patrol["problem"]
    f.lz["drone1"].update(registered=False, registration_problem="PX4 dropped the LZ_CHECK mode (unregistered or unresponsive)")
    a.state.onboard_check_tick()
    assert "LZ_CHECK" in _log(c, "onboard_check_lost")[0]["message"]
    f.lz["drone1"].update(daa_check_registered=False, daa_check_problem="PX4 dropped the DAA_LANDING DAA arming check")
    a.state.onboard_check_tick()
    assert "DAA_LANDING" in _log(c, "onboard_check_lost")[0]["message"]
    # Landed and disarmed: the nodes register again; the episode just ends (pre-flight shows it meanwhile).
    f.states["drone1"].update(arming_state="DISARMED")
    a.state.onboard_check_tick()
    assert not _log(c, "onboard_check_restored")
    assert len(_log(c, "onboard_check_lost")) == 3


def test_preflight_never_waits_for_a_slow_adsb_fetch(g):
    """GET /preflight serves the cached feed with its age and refreshes it behind; the takeoff gate still waits."""
    import threading

    f, c, a = g
    tr = a.state.traffic
    released, calls = threading.Event(), []

    def slow_fetch(lat, lon, radius_nm):
        calls.append(time.monotonic())
        released.wait(3.0)                     # adsb.lol TLS handshake hanging until the 4 s deadline
        return {"ac": []}

    tr.enabled, tr.fetch_fn, tr.require = True, slow_fetch, None
    tr.last_ok, tr.last_poll = time.time() - 40.0, None    # on the ground nothing polls: 40 s old
    times = []
    for _ in range(5):
        t0 = time.monotonic()
        r = pf(c)
        times.append(time.monotonic() - t0)
    assert max(times) < 0.5, times
    air = next(x for x in r["checks"] if x["id"] == "airspace")
    if a.state.gate.manifest().get("require_adsb_feed"):
        assert air["ok"] is False and "s old" in air["detail"], air
    assert len(calls) == 1                     # one background refresh, not one per request
    released.set()
    deadline = time.time() + 3.0
    while time.time() < deadline and not (tr.last_ok and time.time() - tr.last_ok < 5.0):
        time.sleep(0.05)
    air = next(x for x in pf(c)["checks"] if x["id"] == "airspace")
    assert air["ok"] is True and "feed 0." in air["detail"] or "feed 1." in air["detail"], air


def test_landing_check_needs_pads_and_only_warns_without_the_detector(g):
    f, c, a = g
    chk = next(x for x in pf(c)["checks"] if x["id"] == "landing_check")
    assert chk["ok"] is True and not chk.get("warn")
    f.lz["drone1"]["detector_ok"] = False
    r = pf(c)
    chk = next(x for x in r["checks"] if x["id"] == "landing_check")
    assert r["ready"] is True and chk["ok"] is True and chk["warn"] is True
    assert "not checked" in chk["detail"] and "designed fallback" in chk["detail"]
    f.lz["drone1"]["pads_valid"] = False
    r = pf(c)
    chk = next(x for x in r["checks"] if x["id"] == "landing_check")
    assert r["failing"] == ["landing_check"] and "no landing pads" in chk["detail"] and not chk.get("warn")
    f.lz["drone1"] = None
    assert "landing_check" in pf(c)["failing"]


def test_battery_reserve_covers_two_landing_pauses_at_px4s_draw(g):
    f, c, a = g
    chk = next(x for x in pf(c)["checks"] if x["id"] == "battery_reserve")
    # 90% / 1080 s = 0.0833 %/s; 2 x 30 s = 5% on top of the 60% launch minimum
    assert chk["ok"] is True and "needs 65.0%" in chk["detail"] and "= 5.0%" in chk["detail"], chk
    # 64%: meets the launch minimum, not the reserve (PX4 learnt a higher in-flight current: 64% lasts 640 s)
    f.states["drone1"].update(battery_remaining=0.64, battery_time_remaining=640.0)
    r = pf(c)
    assert r["failing"] == ["battery_reserve"], r["checks"]
    assert "needs 66.0%" in next(x for x in r["checks"] if x["id"] == "battery_reserve")["detail"]
    f.states["drone1"].update(battery_remaining=0.9, battery_time_remaining=float("nan"))   # no BAT1_CAPACITY
    r = pf(c)
    assert r["failing"] == ["battery_reserve"]
    detail = next(x for x in r["checks"] if x["id"] == "battery_reserve")["detail"]
    # names exactly what to set, and in which unit (the X500 params file leaves both to the hardware checklist)
    assert "BAT1_CAPACITY (the pack's capacity in mAh" in detail and "BAT_AVRG_CURRENT (hover current in A" in detail
    f.states["drone1"].update(battery_time_remaining=1080.0)
    del f.caps["drone1"]["px4_params"]["RTL_LAND_DELAY"]
    r = pf(c)
    assert "battery_reserve" in r["failing"]
    assert preflight.battery_reserve({"battery": {"percent": 90, "time_remaining_s": 1080}},
                                     {"px4_params": {"RTL_LAND_DELAY": -1}}, 60)[0] is False


def test_onboard_node_dying_in_flight_alerts_the_pilot_on_the_capabilities_message(g):
    """drone_patrol killed in flight: drone_core reports it in its capabilities 2 s later; the alert goes out on that
    message, not on the next 1 Hz tick."""
    import fleet as fleetmod

    f, c, a = g
    f.states["drone1"].update(arming_state="ARMED", nav_state="AUTO_LOITER")
    lost = "drone_patrol not reporting for 2.0 s: onboard DAA arming check and PATROL gone"
    f.caps["drone1"]["modes"][0]["heartbeat_fresh"] = False   # its last word was "registered"
    f.caps["drone1"]["onboard_nodes_lost"] = [lost]
    f.on_caps("drone1")
    al = _log(c, "onboard_check_lost")
    assert len(al) == 1 and al[0]["ok"] is False and al[0]["message"] == lost
    f.on_caps("drone1")
    assert len(_log(c, "onboard_check_lost")) == 1                # no repeat
    f.caps["drone1"]["onboard_nodes_lost"] = []
    f.caps["drone1"]["modes"][0]["heartbeat_fresh"] = True
    f.on_caps("drone1")
    assert len(_log(c, "onboard_check_restored")) == 1

    # The real RosFleet keeps the field and calls the hook on every message.
    rf = fleetmod.RosFleet("127.0.0.1", 9090)
    seen = []
    rf.on_caps = seen.append
    rf._on_caps("drone1", {"data": json.dumps({"modes": [], "onboard_nodes_lost": [lost]})})
    assert seen == ["drone1"] and rf.capabilities("drone1")["onboard_nodes_lost"] == [lost]


def test_bvlos_mode_corrupt_file_fails_closed_and_concurrent_attests_persist(tmp_path, monkeypatch, caplog):
    import logging
    import threading

    gate = preflight.Gate(tmp_path / "state")
    monkeypatch.setenv("FLEET_API_BVLOS_MODE", "off")
    st_missing_off = gate.state()
    assert st_missing_off["enabled"] is False and "error" not in st_missing_off

    monkeypatch.setenv("FLEET_API_BVLOS_MODE", "on")
    assert gate.state()["enabled"] is True

    monkeypatch.setenv("FLEET_API_BVLOS_MODE", "off")
    gate.mode_path.write_text("{corrupt json", encoding="utf-8")
    with caplog.at_level(logging.ERROR):
        st_corrupt = gate.state()
    assert st_corrupt["enabled"] is True
    assert st_corrupt.get("error", "").startswith("BVLOS mode file unreadable:")
    assert any("BVLOS mode file unreadable:" in r.message and r.levelno >= logging.ERROR for r in caplog.records)

    # Unreadable (OSError: directory at mode_path) also fails closed with enabled=True + error
    gate2 = preflight.Gate(tmp_path / "state_dir_err")
    gate2.mode_path.mkdir()
    with caplog.at_level(logging.ERROR):
        st_unreadable = gate2.state()
    assert st_unreadable["enabled"] is True
    assert st_unreadable.get("error", "").startswith("BVLOS mode file unreadable:")

    # Malformed attestation entry inside mode file also fails closed instead of crashing preflight
    gate.mode_path.write_text('{"enabled": false, "attestations": {"drone1": "bad"}}', encoding="utf-8")
    st_bad_att = gate.state()
    assert st_bad_att["enabled"] is True
    assert st_bad_att.get("error", "").startswith("BVLOS mode file unreadable:")

    # Two concurrent attests both persist with no lost update
    gate_conc = preflight.Gate(tmp_path / "state_conc")
    for i in range(10):
        d_a, d_b = f"drone_a_{i}", f"drone_b_{i}"
        barrier = threading.Barrier(2)

        def _do_attest(d, sn):
            barrier.wait(timeout=5)
            gate_conc.attest(d, {"module": "Dronetag BS", "serial": sn}, "alice")

        t1 = threading.Thread(target=_do_attest, args=(d_a, f"SN-A-{i}"))
        t2 = threading.Thread(target=_do_attest, args=(d_b, f"SN-B-{i}"))
        t1.start()
        t2.start()
        t1.join(5)
        t2.join(5)
        atts = gate_conc.state()["attestations"]
        assert atts.get(d_a, {}).get("serial") == f"SN-A-{i}"
        assert atts.get(d_b, {}).get("serial") == f"SN-B-{i}"
    assert not list((tmp_path / "state_conc").glob("*.tmp"))


def test_unverified_onboard_fence_reports_not_onboard_and_blocks_gate(g, monkeypatch, tmp_path):
    import sys
    from pathlib import Path

    loader_dir = str(Path(__file__).resolve().parent.parent / "src" / "geofence_loader")
    if loader_dir not in sys.path:
        sys.path.insert(0, loader_dir)
    import geofence_loader as gl

    monkeypatch.setenv("DRONEOS_STATE_DIR", str(tmp_path / "loader_state"))
    f, c, a = g
    c.post("/api/v1/bvlos", json={"enabled": True}, headers=ADMIN)

    class _Link:
        def __init__(self):
            import threading
            self.lock = threading.Lock()
            self.stored, self.stored_rally, self.params = [], [], {}
            self.fail_download = False

        def connect(self):
            pass

        def armed(self, timeout=3.0):
            return False

        def home_position(self, timeout=3.0):
            return SITE

        def boot_ms(self, timeout=2.0):
            return 1000

        def upload(self, items):
            self.stored = list(items)

        def download(self):
            if self.fail_download:
                raise gl.FenceError("fence read-back timed out (no MISSION_COUNT)")
            return list(self.stored)

        def clear(self):
            self.stored = []

        def upload_rally(self, items):
            self.stored_rally = list(items)

        def download_rally(self):
            return list(self.stored_rally)

        def clear_rally(self):
            self.stored_rally = []

        def set_param(self, name, value, is_int=False):
            self.params[name] = value

    link = _Link()
    eng = gl.FenceEngine("drone1", link)
    gf_view = c.get("/api/v1/geofence", headers=PILOT).json()
    wire_fence = {k: gf_view["fence"][k] for k in ("inclusion", "exclusions", "max_altitude_m",
                                                    "min_cruise_altitude_m", "rtl_return_alt_m", "rally_points")}
    conf_hash = gf_view["drones"]["drone1"]["configured_hash"]
    assert eng.ingest_fence_json(json.dumps({"fence": wire_fence, "hash": conf_hash})) is True
    st_ok = eng.sync_now()
    assert st_ok["hash"] == conf_hash and st_ok["error"] is None and st_ok.get("verified_at")

    orig_status = f.geofence_status
    f.geofence_status = lambda n: eng.get_status() if n == "drone1" else orig_status(n)
    assert c.get("/api/v1/geofence", headers=PILOT).json()["drones"]["drone1"]["onboard"] is True

    link.fail_download = True
    st_bad = eng._reconcile_once(eng.want, dirty=False, force_verify=True)
    assert st_bad["hash"] == conf_hash and st_bad["points"] == 4
    assert (st_bad["error"] or "").startswith("unverified: ")
    assert st_bad.get("verified_at") == st_ok["verified_at"]

    d1_bad = c.get("/api/v1/geofence", headers=PILOT).json()["drones"]["drone1"]
    assert d1_bad["onboard"] is False
    r_bad = pf(c)
    assert r_bad["ready"] is False and "geofence" in r_bad["failing"]

    link.fail_download = False
    st_recovered = eng._reconcile_once(eng.want, dirty=False, force_verify=True)
    assert st_recovered["error"] is None and st_recovered.get("verified_at")
    assert c.get("/api/v1/geofence", headers=PILOT).json()["drones"]["drone1"]["onboard"] is True
    assert pf(c)["ready"] is True


def test_gate_checks_px4_can_arm_and_failsafe_reasons(g, tmp_path, monkeypatch):
    f, c, a = g
    c.post("/api/v1/bvlos", json={"enabled": True}, headers=ADMIN)

    # Missing can_arm counts as false with a named reason
    f.states["drone1"].pop("can_arm", None)
    r_missing = pf(c)
    assert r_missing["ready"] is False and "can_arm" in r_missing["failing"]
    d_missing = next(x for x in r_missing["checks"] if x["id"] == "can_arm")
    assert d_missing["ok"] is False and "can_arm" in d_missing["detail"]

    # Explicit can_arm=False fails with named reason (including PX4 failure names when present)
    f.states["drone1"].update(can_arm=False, critical_failures=["compass_uncalibrated"])
    r_false = pf(c)
    assert r_false["ready"] is False and "can_arm" in r_false["failing"]
    d_false = next(x for x in r_false["checks"] if x["id"] == "can_arm")
    assert d_false["ok"] is False and "compass_uncalibrated" in d_false["detail"]
    assert c.post("/api/v1/drones/drone1/takeoff", json={"altitude": 30}, headers=PILOT).status_code == 409

    # Clean can_arm=True passes can_arm, then active failsafe_reasons (e.g. GCS link loss) fails failsafe check
    f.states["drone1"].update(can_arm=True, critical_failures=[], failsafe_reasons=["gcs_connection_lost"])
    r_fs = pf(c)
    assert r_fs["ready"] is False and r_fs["failing"] == ["failsafe"]
    d_fs = next(x for x in r_fs["checks"] if x["id"] == "failsafe")
    assert d_fs["ok"] is False and "gcs_connection_lost" in d_fs["detail"]
    assert c.post("/api/v1/drones/drone1/takeoff", json={"altitude": 30}, headers=PILOT).status_code == 409

    # Both clean -> ready
    f.states["drone1"].update(failsafe=False, failsafe_reasons=[])
    r_ok = pf(c)
    assert r_ok["ready"] is True, r_ok["checks"]

    # Manifest-error path also includes both new check ids failing with manifest error
    monkeypatch.setattr(preflight, "BUNDLED", tmp_path / "missing_manifest.json")
    r_merr = pf(c)
    by_id = {x["id"]: x for x in r_merr["checks"]}
    assert "can_arm" in preflight.CHECK_IDS and "failsafe" in preflight.CHECK_IDS
    assert by_id["can_arm"]["ok"] is False and "release manifest missing/unreadable" in by_id["can_arm"]["detail"]
    assert by_id["failsafe"]["ok"] is False and "release manifest missing/unreadable" in by_id["failsafe"]["detail"]


def test_preflight_refuses_rtl_return_alt_within_ceiling_margin_or_mismatched_from_fence(g):
    f, c, a = g
    # Keep live params aligned with a 48 m return altitude under a 50 m vertical fence -> must fail ceiling margin
    f.caps["drone1"]["px4_params"].update(RTL_RETURN_ALT=48.0, GF_MAX_VER_DIST=50.0)
    r = pf(c)
    assert r["ready"] is False
    assert "px4_params" in r["failing"] or "geofence" in r["failing"]
    details = " | ".join(x["detail"] for x in r["checks"] if not x["ok"])
    assert "RTL_RETURN_ALT" in details and "GF_MAX_VER_DIST" in details and "48" in details and "50" in details

    # Fence rtl_return_alt_m is 30 m; live RTL_RETURN_ALT=35 m fits below 50 - 5 = 45 m but differs from fence -> must fail
    f.caps["drone1"]["px4_params"].update(RTL_RETURN_ALT=35.0, GF_MAX_VER_DIST=50.0)
    r_mismatch = pf(c)
    assert r_mismatch["ready"] is False
    mismatch_details = " | ".join(x["detail"] for x in r_mismatch["checks"] if not x["ok"])
    assert "RTL_RETURN_ALT" in mismatch_details and "30" in mismatch_details and "35" in mismatch_details


def test_preflight_pins_near_pad_rtl_params_and_sim_baseline_and_probe_include_both(g):
    from pathlib import Path

    f, c, a = g
    repo = Path(__file__).resolve().parent.parent
    bundled = json.loads((repo / "config" / "bvlos_release.json").read_text(encoding="utf-8"))
    assert bundled["px4_params"].get("RTL_MIN_DIST") == 10
    assert bundled["px4_params"].get("RTL_CONE_ANG") == 45

    f.caps["drone1"]["px4_params"].update(RTL_MIN_DIST=50.0, RTL_CONE_ANG=45)
    r_dist = pf(c)
    assert r_dist["ready"] is False and "px4_params" in r_dist["failing"]
    assert "RTL_MIN_DIST" in next(x for x in r_dist["checks"] if x["id"] == "px4_params")["detail"]

    f.caps["drone1"]["px4_params"].update(RTL_MIN_DIST=10.0, RTL_CONE_ANG=25)
    r_cone = pf(c)
    assert r_cone["ready"] is False and "px4_params" in r_cone["failing"]
    assert "RTL_CONE_ANG" in next(x for x in r_cone["checks"] if x["id"] == "px4_params")["detail"]

    sim_params = (repo / "config" / "sim" / "px4_params.txt").read_text(encoding="utf-8")
    probe = (repo / "src" / "flight_spooler" / "px4_companion_probe.py").read_text(encoding="utf-8")
    for content in (sim_params, probe):
        assert "RTL_MIN_DIST" in content and "RTL_CONE_ANG" in content
    # Live params reach fleet_api only through the companion probe, in SITL as on hardware: no sim-only snapshot.
    for script in ("sim_up.sh", "respawn_drone.sh"):
        text = (repo / "config" / "sim" / "scripts" / script).read_text(encoding="utf-8")
        assert "px4_params_drone" not in text, script
    assert "0 disabled, 1 warn only, 2 RTL, 3 land, 4 hold" in sim_params


def test_preflight_rejects_live_mpc_xy_vel_max_above_pin(g):
    import flights as flightsmod
    from pathlib import Path

    f, c, a = g
    f.caps["drone1"]["px4_params"]["MPC_XY_VEL_MAX"] = 12.0
    r = pf(c)
    assert r["ready"] is False and r["failing"] == ["px4_params", "geofence"], r["checks"]
    detail = next(x for x in r["checks"] if x["id"] == "px4_params")["detail"]
    assert "MPC_XY_VEL_MAX" in detail

    # Speeds are "max" pins (lower values pass); accelerations and jerk are exact pins.
    f.caps["drone1"]["px4_params"].update(MPC_XY_VEL_MAX=6.0, MPC_Z_VEL_MAX_UP=2.0)
    assert pf(c)["ready"] is True

    for key, bad_val in (
        ("MPC_ACC_HOR", 5.0),
        ("MPC_JERK_AUTO", 8.0),
        ("MPC_Z_VEL_MAX_UP", 4.0),
        ("MPC_ACC_DOWN_MAX", 2.0),
        ("COM_DLL_EXCEPT", 4),
    ):
        saved = f.caps["drone1"]["px4_params"][key]
        try:
            f.caps["drone1"]["px4_params"][key] = bad_val
            rk = pf(c)
            assert rk["ready"] is False and "px4_params" in rk["failing"], (key, rk["checks"])
            assert key in next(x for x in rk["checks"] if x["id"] == "px4_params")["detail"]
        finally:
            f.caps["drone1"]["px4_params"][key] = saved

    repo = Path(__file__).resolve().parent.parent
    sim_kv, _ = flightsmod.load_px4_params(repo / "config" / "sim" / "px4_params.txt")
    assert sim_kv.get("MPC_XY_VEL_MAX") == 8
    assert sim_kv.get("MPC_XY_CRUISE") == 8
    assert sim_kv.get("MPC_ACC_HOR") == 3
    assert sim_kv.get("MPC_JERK_AUTO") == 4
    assert sim_kv.get("MPC_Z_VEL_MAX_UP") == 3
    assert sim_kv.get("MPC_ACC_DOWN_MAX") == 3
    assert sim_kv.get("COM_DLL_EXCEPT") == 0
    # PX4 v1.18 removed these params; "param set-default" on them would fail and a pin could never pass.
    for removed in ("GF_PREDICT", "COM_POS_FS_DELAY", "COM_POSCTL_NAVL", "COM_FLTT_LOW_ACT"):
        assert removed not in sim_kv, removed


def test_max_speed_mps_reads_manifest_pin_and_warns_once_on_fallback(tmp_path, monkeypatch, caplog):
    import logging

    with caplog.at_level(logging.WARNING, logger="preflight"):
        assert preflight.max_speed_mps() == 8.0
    assert not [r for r in caplog.records if r.levelno >= logging.WARNING]

    exact_file = tmp_path / "exact_release.json"
    exact_file.write_text(json.dumps({"px4_params": {"MPC_XY_VEL_MAX": 7.5}}), encoding="utf-8")
    monkeypatch.setattr(preflight, "BUNDLED", exact_file)
    assert preflight.max_speed_mps() == 7.5

    missing_file = tmp_path / "missing_release.json"
    monkeypatch.setattr(preflight, "BUNDLED", missing_file)
    caplog.clear()
    with caplog.at_level(logging.WARNING, logger="preflight"):
        assert preflight.max_speed_mps() == 12.0
        assert preflight.max_speed_mps() == 12.0
    warns = [r for r in caplog.records if r.levelno >= logging.WARNING]
    assert len(warns) == 1

    no_pin_file = tmp_path / "no_pin_release.json"
    no_pin_file.write_text(json.dumps({"px4_params": {"NAV_DLL_ACT": 2}}), encoding="utf-8")
    monkeypatch.setattr(preflight, "BUNDLED", no_pin_file)
    caplog.clear()
    with caplog.at_level(logging.WARNING, logger="preflight"):
        assert preflight.max_speed_mps() == 12.0
        assert preflight.max_speed_mps() == 12.0
        no_pin_file.write_text("{corrupt", encoding="utf-8")
        assert preflight.max_speed_mps() == 12.0
    warns2 = [r for r in caplog.records if r.levelno >= logging.WARNING]
    assert len(warns2) == 1


def test_software_fails_on_mavlink_age_over_5s(g):
    f, c, a = g
    # Fresh companion MAVLink link (<= 5 s) -> software passes
    f.caps["drone1"]["mavlink_rx_age_s"] = 1.2
    assert pf(c)["ready"] is True

    # Stale companion MAVLink link (> 5 s) -> software fails with PX4 MAVLink link stale
    f.caps["drone1"]["mavlink_rx_age_s"] = 5.4
    r = pf(c)
    assert r["ready"] is False and r["failing"] == ["software"]
    detail = next(x for x in r["checks"] if x["id"] == "software")["detail"]
    assert "PX4 MAVLink link stale (5.4 s)" in detail

    # Explicit null mavlink_rx_age_s (probe running, zero packets ever received) also fails software
    f.caps["drone1"]["mavlink_rx_age_s"] = None
    r_none = pf(c)
    assert r_none["ready"] is False and r_none["failing"] == ["software"]
    assert "PX4 MAVLink link stale" in next(x for x in r_none["checks"] if x["id"] == "software")["detail"]

    # RosFleet merges mavlink_rx_age_s from /<drone>/px4_companion_status into capabilities()
    import fleet as fleetmod

    rf = fleetmod.RosFleet("127.0.0.1", 9090)
    rf._on_caps("drone1", {"data": json.dumps({"px4_firmware_version": "1.18.0", "px4_link_ok": True})})
    rf._on_companion_status("drone1", {"data": json.dumps({"mavlink_rx_age_s": 0.6})})
    assert rf.capabilities("drone1")["mavlink_rx_age_s"] == 0.6
    # If px4_companion_status stops arriving for 4.6 s (e.g. spooler/probe stopped), age advances past 5 s
    rf._comp_rx["drone1"] = (time.monotonic() - 4.6, 0.6)
    assert rf.capabilities("drone1")["mavlink_rx_age_s"] >= 5.2
    rf._on_companion_status("drone1", {"data": json.dumps({"mavlink_rx_age_s": 6.2})})
    assert rf.capabilities("drone1")["mavlink_rx_age_s"] == 6.2


def test_uxrce_dds_ptcfg_and_cbrk_usb_chk_pins_enforced(g):
    from pathlib import Path

    f, c, a = g
    repo = Path(__file__).resolve().parent.parent
    bundled = json.loads((repo / "config" / "bvlos_release.json").read_text(encoding="utf-8"))
    assert bundled["px4_params"].get("UXRCE_DDS_PTCFG") == 1
    assert bundled["px4_params"].get("CBRK_USB_CHK") == 0

    f.caps["drone1"]["px4_params"]["UXRCE_DDS_PTCFG"] = 0
    r_ptcfg = pf(c)
    assert r_ptcfg["ready"] is False and "px4_params" in r_ptcfg["failing"]
    assert "UXRCE_DDS_PTCFG" in next(x for x in r_ptcfg["checks"] if x["id"] == "px4_params")["detail"]

    f.caps["drone1"]["px4_params"].update(UXRCE_DDS_PTCFG=1, CBRK_USB_CHK=197848)
    r_usb = pf(c)
    assert r_usb["ready"] is False and "px4_params" in r_usb["failing"]
    assert "CBRK_USB_CHK" in next(x for x in r_usb["checks"] if x["id"] == "px4_params")["detail"]

    f.caps["drone1"]["px4_params"]["CBRK_USB_CHK"] = 0
    assert pf(c)["ready"] is True

    sim_params = (repo / "config" / "sim" / "px4_params.txt").read_text(encoding="utf-8")
    scripts = repo / "config" / "sim" / "scripts"
    assert "UXRCE_DDS_PTCFG" in sim_params and "CBRK_USB_CHK" in sim_params
    # One code path: the px4 unit applies the baseline on every start (sim_up, respawn, a bare restart) and restarts
    # uxrce_dds_client after it, because the client reads UXRCE_DDS_PTCFG only when it opens a session.
    unit = (repo / "config" / "sim" / "systemd" / "droneos-px4@.service").read_text(encoding="utf-8")
    assert "ExecStartPost=-@SIM_DIR@/scripts/run.sh px4-baseline %i" in unit
    run_sh = (scripts / "run.sh").read_text(encoding="utf-8")
    baseline = run_sh[run_sh.index("  px4-baseline)"):]
    baseline = baseline[:baseline.index(";;\n")]
    assert "px4_params.txt" in baseline and "set-default" in baseline
    # UXRCE_DDS_PTCFG is read at session setup, so the client restarts; PX4 v1.18's navigator re-reads NAV_TRAFF_* on
    # every parameter update and is not restarted.
    assert "restart_module uxrce_dds_client" in baseline and "restart_module navigator" not in baseline
    for script in ("sim_up.sh", "respawn_drone.sh"):
        assert "set-default" not in (scripts / script).read_text(encoding="utf-8"), script


def test_preflight_pins_the_landing_check_pause_and_checks_it_against_the_cruise_floor(g):
    from pathlib import Path

    f, c, a = g
    repo = Path(__file__).resolve().parent.parent
    bundled = json.loads((repo / "config" / "bvlos_release.json").read_text(encoding="utf-8"))
    assert bundled["px4_params"]["RTL_LAND_DELAY"] == 30
    assert bundled["px4_params"]["RTL_DESCEND_ALT"] == {"min": 10, "max": 45}
    sim = dict(ln.split()[:2] for ln in (repo / "config" / "sim" / "px4_params.txt").read_text(encoding="utf-8").splitlines()
               if ln.strip() and not ln.lstrip().startswith("#"))
    assert sim["RTL_LAND_DELAY"] == "30.0"
    assert float(sim["RTL_DESCEND_ALT"]) >= 25.0          # the sim sites' cruise floor
    assert pf(c)["ready"] is True

    f.caps["drone1"]["px4_params"]["RTL_LAND_DELAY"] = 0.0                # PX4 default: no pause, no check
    r = pf(c)
    assert r["failing"] == ["px4_params"] and "RTL_LAND_DELAY" in r["checks"][1]["detail"]

    f.caps["drone1"]["px4_params"].update(RTL_LAND_DELAY=30.0, RTL_DESCEND_ALT=20.0)   # in range, below the 25 m floor
    r = pf(c)
    assert r["failing"] == ["px4_params"]
    assert "RTL_DESCEND_ALT=20 m is below the cruise floor 25 m" in r["checks"][1]["detail"]

    f.caps["drone1"]["px4_params"].update(RTL_DESCEND_ALT=35.0)          # above RTL_RETURN_ALT 30
    r = pf(c)
    assert r["failing"] == ["px4_params"] and "above RTL_RETURN_ALT=30 m" in r["checks"][1]["detail"]

    f.caps["drone1"]["px4_params"].pop("RTL_DESCEND_ALT")                 # not reported: the pin fails closed
    r = pf(c)
    assert r["failing"] == ["px4_params"] and "RTL_DESCEND_ALT" in r["checks"][1]["detail"]
