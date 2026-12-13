"""ADS-B parsing, datum preservation, golden vectors, idle guard, 429 backoff, staleness, ICAO merge,
typed ROS topics, alert-only ground behaviour, injector API, and pilot traffic_override."""

import json
import math
import os
import urllib.error
from pathlib import Path

os.environ["FLEET_API_NO_AUTOSTART"] = "1"

import pytest
from fastapi.testclient import TestClient

import app as appmod
import traffic as tr
from test_app import FakeFleet, FakePlugins

LAT, LON = 46.9995, 8.0005          # synthetic test site (not a real property)
LIM = {"NAV_TRAFF_A_HOR": 610.0, "NAV_TRAFF_A_VER": 76.0, "NAV_TRAFF_COLL_T": 45.0}


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


def drone(**kw):
    base = {
        "lat": LAT,
        "lon": LON,
        "own_pressure_valid": True,
        "own_alt_pressure_m": 300.0,
        "own_hae_valid": True,
        "own_alt_hae_m": 270.0,
        "vn": 0.0,
        "ve": 0.0,
        "vd": 0.0,
        "limits": LIM,
    }
    base.update(kw)
    return base


def feed_row(hexid="a1b2c3", n=5000.0, e=0.0, baro_ft=1300, geom_ft=1200, track=180.0, gs_kt=120.0, **kw):
    lat, lon = tr._offset(LAT, LON, n, e)
    row = {
        "hex": hexid,
        "flight": "N123AB  ",
        "lat": lat,
        "lon": lon,
        "alt_baro": baro_ft,
        "alt_geom": geom_ft,
        "gs": gs_kt,
        "track": track,
        "baro_rate": -320,
        "geom_rate": -300,
        "squawk": "1200",
        "category": "A1",
        "seen": 0.4,
    }
    row.update(kw)
    return row


def test_parse_feed_keeps_both_altitudes():
    data = {
        "ac": [
            feed_row(baro_ft=1500, geom_ft=1600, baro_rate=-400, geom_rate=-350),
            {"hex": "dead01", "alt_baro": "ground", "lat": LAT, "lon": LON},
            {"hex": "dead02", "alt_baro": 1000},
        ]
    }
    acs = tr.parse_feed(data)
    assert [a["icao"] for a in acs] == ["a1b2c3"]
    a = acs[0]
    assert "alt_m" not in a and "alt_type" not in a
    assert a["callsign"] == "N123AB"
    assert a["alt_pressure_m"] == pytest.approx(1500 * tr.FT, abs=0.1)
    assert a["alt_hae_m"] == pytest.approx(1600 * tr.FT, abs=0.1)
    assert a["baro_rate_mps"] == pytest.approx(-400 * tr.FPM, abs=0.01)
    assert a["geom_rate_mps"] == pytest.approx(-350 * tr.FPM, abs=0.01)
    assert a["vertical_rate_mps"] == a["baro_rate_mps"]
    assert a["course_deg"] == 180.0
    assert a["ground_speed_mps"] == pytest.approx(61.73, abs=0.01)
    assert a["squawk"] == 1200 and a["age_s"] == 0.4

    readsb = tr.parse_feed({"now": 1.0, "aircraft": [feed_row(hexid="ABCDEF", geom_ft=None, baro_rate=None)]}, "readsb")
    r0 = readsb[0]
    assert r0["icao"] == "abcdef" and r0["source"] == "readsb"
    assert r0["alt_pressure_m"] == pytest.approx(1300 * tr.FT, abs=0.1)
    assert r0["alt_hae_m"] is None
    assert r0["vertical_rate_mps"] == pytest.approx(-300 * tr.FPM, abs=0.01)


def test_golden_vectors_match_shared_daa_geometry():
    vec_path = Path(__file__).resolve().parent.parent / "src" / "traffic_bridge" / "test" / "daa_vectors.json"
    doc = json.loads(vec_path.read_text(encoding="utf-8"))
    limits = doc["thresholds"]

    for p_case in doc["pressure_conversions"]:
        got_p = tr.dg.pressure_alt_from_baro_alt(p_case["baro_alt_m"], p_case["qnh_hpa"])
        assert got_p == pytest.approx(p_case["expected_pressure_alt_m"], abs=p_case["tol_m"]), p_case["id"]

    for v in doc["vectors"]:
        own = dict(v["own"])
        ac_in = dict(v["aircraft"])
        lat, lon = tr._offset(own["lat"], own["lon"], ac_in.pop("north_m"), ac_in.pop("east_m"))
        ac = {
            **ac_in,
            "icao": ac_in.get("icao") or "abc123",
            "callsign": v["id"],
            "lat": lat,
            "lon": lon,
        }
        res = tr.geometry(own, ac, limits)
        exp = v["expected"]
        assert res["tier"] == exp["tier"], v["id"]
        assert res["alt_datum"] == exp["alt_datum"], v["id"]
        assert res["kinematics_assumed"] is exp["kinematics_assumed"], v["id"]
        if exp["rel_alt_m"] is None:
            assert res["rel_alt_m"] is None, v["id"]
        else:
            assert res["rel_alt_m"] == pytest.approx(exp["rel_alt_m"], abs=exp.get("rel_alt_tol_m", 0.1)), v["id"]
        if "time_to_loss_of_wc_s" in exp:
            if exp["time_to_loss_of_wc_s"] is None:
                assert res["time_to_loss_of_wc_s"] is None, v["id"]
            else:
                assert res["time_to_loss_of_wc_s"] == pytest.approx(
                    exp["time_to_loss_of_wc_s"], abs=exp.get("time_tol_s", 0.2)
                ), v["id"]


def test_amsl_never_used_for_relative_altitude():
    # Feed distinct AMSL (9999 m), HAE (400 m), and pressure (350 m) values: AMSL is ignored completely.
    d_both = {
        "lat": LAT,
        "lon": LON,
        "altitude": 9999.0,
        "alt_m": 9999.0,
        "own_pressure_valid": True,
        "own_alt_pressure_m": 350.0,
        "own_hae_valid": True,
        "own_alt_hae_m": 400.0,
    }
    lat1, lon1 = tr._offset(LAT, LON, 1500.0, 0.0)
    ac = {
        "icao": "a1b2c3",
        "lat": lat1,
        "lon": lon1,
        "alt_pressure_m": 410.0,
        "alt_hae_m": 457.2,
        "course_deg": 180.0,
        "ground_speed_mps": 60.0,
    }
    r_p = tr.geometry(d_both, ac)
    assert r_p["alt_datum"] == "pressure" and r_p["rel_alt_m"] == pytest.approx(60.0, abs=0.1)

    d_hae_only = {**d_both, "own_pressure_valid": False, "own_alt_pressure_m": None}
    r_h = tr.geometry(d_hae_only, ac)
    assert r_h["alt_datum"] == "hae" and r_h["rel_alt_m"] == pytest.approx(57.2, abs=0.1)

    d_neither = {**d_hae_only, "own_hae_valid": False, "own_alt_hae_m": None}
    r_u = tr.geometry(d_neither, ac)
    assert r_u["alt_datum"] == "unknown" and r_u["rel_alt_m"] is None and r_u["tier"] == "warning"


def test_idle_fleet_never_polls():
    calls = []
    svc = tr.TrafficService(lambda: {}, fetch_fn=lambda *a: calls.append(a) or {"ac": []}, base_url="https://api.adsb.lol",
                            clock=Clock())
    for _ in range(5):
        svc.tick()
    assert calls == [] and svc.polls == 0
    assert svc.snapshot()["feed"]["polling"] is False


def test_polls_while_armed_and_backs_off_on_429():
    clk = Clock()
    calls, mode = [], {"fail": False}

    def fetch(lat, lon, r):
        calls.append(r)
        if mode["fail"]:
            raise urllib.error.HTTPError("u", 429, "Too Many Requests", {"Retry-After": "60"}, None)
        return {"ac": [feed_row()]}

    svc = tr.TrafficService(lambda: {"drone1": drone()}, fetch_fn=fetch, base_url="https://api.adsb.lol", clock=clk)
    svc.tick()
    clk.t += 1.0
    svc.tick()                                   # < POLL_S: no second request
    assert len(calls) == 1 and calls[0] == pytest.approx(15.0, abs=0.01)
    mode["fail"] = True
    clk.t += 10.0
    svc.tick()
    assert len(calls) == 2 and "429" in svc.last_error
    for _ in range(5):                           # Retry-After 60 s honoured
        clk.t += 10.0
        svc.tick()
    assert len(calls) == 2
    mode["fail"] = False
    clk.t += 15.0
    svc.tick()
    assert len(calls) == 3 and svc.last_error is None


def test_stale_feed_detected():
    clk = Clock()
    svc = tr.TrafficService(lambda: {"drone1": drone()}, fetch_fn=lambda *a: {"ac": []},
                            base_url="https://api.adsb.lol", clock=clk)
    svc.tick()
    assert svc.feed_ok()
    svc.fetch_fn = lambda *a: (_ for _ in ()).throw(OSError("down"))
    clk.t += tr.STALE_S + 1
    svc.tick()
    assert not svc.feed_ok() and svc.snapshot()["feed"]["ok"] is False


def test_icao_dedup_prefers_fresher_onboard_receiver():
    clk = Clock()
    svc = tr.TrafficService(lambda: {"drone1": drone()}, fetch_fn=lambda *a: {"ac": [feed_row(seen=3.0)]},
                            base_url="https://api.adsb.lol", clock=clk)
    svc.tick()
    lat, lon = tr._offset(LAT, LON, 4990.0, 0.0)
    svc.on_traffic_onboard("drone1", {
        "source": "onboard",
        "feed_ok": True,
        "aircraft": [{
            "icao_address": 0xA1B2C3,
            "lat": lat,
            "lon": lon,
            "alt_pressure_m": 396.0,
            "course_deg": 180.0,
            "ground_speed_mps": 61.7,
            "position_age_s": 0.2,
        }],
    })
    acs = svc.aircraft()
    assert len(acs) == 1 and acs[0]["source"] == "onboard" and acs[0]["icao"] == "a1b2c3"


def test_tier_transitions_head_on_and_receding_never_warns():
    rows = {
        d: tr.geometry(
            drone(),
            {
                "icao": "x",
                "lat": tr._offset(LAT, LON, d, 0)[0],
                "lon": LON,
                "alt_pressure_m": 330.0,
                "course_deg": 180.0,
                "ground_speed_mps": 60.0,
                "vertical_rate_mps": 0.0,
            },
        )
        for d in (20000.0, 4500.0, 2500.0)
    }
    assert rows[20000.0]["tier"] == "advisory"
    assert rows[4500.0]["tier"] == "caution"
    assert rows[2500.0]["tier"] == "warning"
    assert "px4_acts" not in rows[2500.0]
    assert rows[2500.0]["hmd_m"] < 1.0 and rows[2500.0]["closing_mps"] == pytest.approx(60.0, abs=0.1)

    # Receding aircraft (800 m N, course 0, 40 m/s): advisory only, never caution or warning
    away = tr.geometry(
        drone(),
        {
            "icao": "x",
            "lat": tr._offset(LAT, LON, 800.0, 0)[0],
            "lon": LON,
            "alt_pressure_m": 300.0,
            "course_deg": 0.0,
            "ground_speed_mps": 40.0,
        },
    )
    assert away["tier"] == "advisory"

    # Airliner +400 m above (2200 m N, course 180, 70 m/s): advisory only
    airliner = tr.geometry(
        drone(),
        {
            "icao": "x",
            "lat": tr._offset(LAT, LON, 2200.0, 0)[0],
            "lon": LON,
            "alt_pressure_m": 700.0,
            "course_deg": 180.0,
            "ground_speed_mps": 70.0,
        },
    )
    assert airliner["tier"] == "advisory"


def test_alerts_fire_once_per_escalation_and_typed_feed_published():
    clk = Clock()
    alerts, pubs = [], []
    svc = tr.TrafficService(lambda: {"drone1": drone()}, publish_fn=lambda n, m: pubs.append((n, m)),
                            alert_fn=lambda n, c: alerts.append((n, c["tier"])), base_url="off", clock=clk)
    svc.inject({"drone": "drone1", "north_m": 7000, "east_m": 0, "rel_alt_m": 30, "course_deg": 180,
                "speed_mps": 60}, {"drone1": drone()})
    tiers = []
    for _ in range(80):
        svc.tick()
        tiers.append(svc.snapshot()["conflicts"]["drone1"][0]["tier"])
        clk.t += 1.0
    assert tiers[0] == "advisory" and "caution" in tiers and tiers[-1] == "warning"
    assert alerts == [("drone1", "caution"), ("drone1", "warning")]
    name, msg = pubs[-1]
    assert name == "drone1" and msg["source"] == "inject" and msg["feed_ok"] is True
    rep0 = msg["aircraft"][0]
    assert set(rep0) >= {
        "header", "icao_address", "callsign", "source", "feed_name", "lat", "lon",
        "alt_pressure_m", "alt_hae_m", "course_deg", "ground_speed_mps", "vertical_rate_mps",
        "baro_rate_mps", "geom_rate_mps", "position_age_s", "extrapolated", "emitter_type",
        "squawk", "squawk_valid",
    }
    assert isinstance(rep0["emitter_type"], int) and rep0["alt_pressure_m"] == pytest.approx(330.0, abs=0.1)
    assert rep0["alt_hae_m"] == pytest.approx(300.0, abs=0.1)


def test_inject_latlon_without_alt_rejected():
    svc = tr.TrafficService(lambda: {"drone1": drone()}, base_url="off", clock=Clock())
    with pytest.raises(ValueError, match="alt_pressure_m and/or alt_hae_m"):
        svc.inject({"lat": LAT, "lon": LON, "course_deg": 180, "speed_mps": 50}, {"drone1": drone()})
    with pytest.raises(ValueError, match="alt_m"):
        svc.inject({"lat": LAT, "lon": LON, "alt_m": 300.0}, {"drone1": drone()})

    ok_p = svc.inject({"lat": LAT, "lon": LON, "alt_pressure_m": 350.0, "course_deg": 90, "speed_mps": 45}, {"drone1": drone()})
    assert ok_p["alt_pressure_m"] == 350.0 and ok_p["alt_hae_m"] is None and "alt_m" not in ok_p


def test_logs_never_contain_positions(caplog):
    clk = Clock()
    svc = tr.TrafficService(lambda: {"drone1": drone()}, fetch_fn=lambda *a: {"ac": [feed_row()]},
                            base_url="https://api.adsb.lol", clock=clk)
    with caplog.at_level("DEBUG", logger="fleet_api.traffic"):
        svc.tick()
        svc.inject({"drone": "drone1", "north_m": 100, "rel_alt_m": 10}, {"drone1": drone()})
        svc.fetch_fn = lambda *a: (_ for _ in ()).throw(urllib.error.HTTPError("https://api.adsb.lol/v2/point/46.9995/8.0005/15", 500, "x", {}, None))
        clk.t += 10
        svc.tick()
    text = caplog.text + json.dumps(svc.snapshot()["feed"])
    assert "46.99" not in text and "8.000" not in text


@pytest.fixture
def api(tmp_path):
    f = FakeFleet()
    f.plugins = FakePlugins()
    f.states["drone2"].update(
        latitude=LAT,
        longitude=LON,
        altitude=300.0,
        altitude_ellipsoid=270.0,
        global_position_valid=True,
    )
    pubs = []
    f.publish_traffic = lambda n, m: pubs.append((n, m))
    f.on_traffic_onboard = f.on_traffic_status = f.on_traffic_avoidance = None
    a = appmod.create_app(fleet=f, tokens={"tr": "alice", "ta": "bob", "tp": "patrol"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "c.json", jobs_path=tmp_path / "j.json", admins="alice",
                          plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=tmp_path / "g.json")
    a.state.traffic.enabled = False
    return f, TestClient(a), pubs


def test_api_inject_get_alert_and_clear(api):
    f, c, pubs = api
    # Feed onboard TrafficStatus with own_alt_pressure_m=310 so inject sets both pressure (340) and HAE (300)
    f.on_traffic_status("drone2", {
        "surveillance_ok": True,
        "surveillance_problem": "",
        "px4_feed_ok": True,
        "own_pressure_valid": True,
        "own_alt_pressure_m": 310.0,
        "own_hae_valid": True,
        "own_alt_hae_m": 270.0,
        "conflicts": [],
    })
    body = {"drone": "drone2", "north_m": 2500, "east_m": 0, "rel_alt_m": 30, "course_deg": 180, "speed_mps": 60,
            "callsign": "DRILL1"}
    assert c.post("/api/v1/traffic/inject", json=body, headers={"Authorization": "Bearer ta"}).status_code == 403
    # lat/lon without altitude is rejected with 422
    assert c.post("/api/v1/traffic/inject", json={"lat": LAT, "lon": LON}, headers={"Authorization": "Bearer tr"}).status_code == 422
    r = c.post("/api/v1/traffic/inject", json=body, headers={"Authorization": "Bearer tr"})
    assert r.status_code == 200 and r.json()["injected"] and "lat" not in r.json()
    assert r.json()["alt_pressure_m"] == 340.0 and r.json()["alt_hae_m"] == 300.0
    assert c.post("/api/v1/traffic/inject", json={"drone": "drone1"}, headers={"Authorization": "Bearer tr"}).status_code == 422

    # With fresh onboard TrafficStatus empty, local warning is capped at caution until onboard status confirms warning
    t_caut = c.get("/api/v1/traffic", headers={"Authorization": "Bearer ta"}).json()
    assert t_caut["conflicts"]["drone2"][0]["tier"] == "caution"

    # Once onboard TrafficStatus reports TIER_WARNING, warning is shown and alerted
    f.on_traffic_status("drone2", {
        "surveillance_ok": True,
        "surveillance_problem": "",
        "px4_feed_ok": True,
        "own_pressure_valid": True,
        "own_alt_pressure_m": 310.0,
        "own_hae_valid": True,
        "own_alt_hae_m": 270.0,
        "conflicts": [{
            "icao_address": 0xF00001,
            "callsign": "DRILL1",
            "tier": 3,
            "alt_datum": 1,
            "range_m": 2500.0,
            "bearing_deg": 0.0,
            "rel_alt_m": 30.0,
            "vertical_rate_mps": 0.0,
            "range_rate_mps": -60.0,
            "time_to_loss_of_wc_s": 31.5,
            "t_cpa_s": 41.7,
            "hmd_m": 0.0,
            "vmd_m": 30.0,
            "position_age_s": 0.0,
            "kinematics_assumed": False,
        }],
    })
    c.app.state.traffic.tick()
    t = c.get("/api/v1/traffic", headers={"Authorization": "Bearer ta"}).json()
    assert t["aircraft"][0]["callsign"] == "DRILL1" and t["conflicts"]["drone2"][0]["tier"] == "warning"
    assert t["conflicts"]["drone2"][0]["alt_datum"] == "pressure"
    assert "drone1" not in t["conflicts"]
    assert pubs and pubs[-1][0] == "drone2" and pubs[-1][1]["aircraft"][0]["callsign"] == "DRILL1"
    log = c.get("/api/v1/log", headers={"Authorization": "Bearer tr"}).json()
    alert = next(e for e in log if e["command"] == "traffic_alert" and e["args"]["tier"] == "warning")
    assert alert["drone"] == "drone2" and alert["args"]["alt_datum"] == "pressure" and alert["ok"] is False
    assert c.delete("/api/v1/traffic/inject", headers={"Authorization": "Bearer tr"}).json() == {"removed": 1}
    assert c.get("/api/v1/traffic", headers={"Authorization": "Bearer ta"}).json()["aircraft"] == []


def test_no_ground_commanding_on_warning(api):
    f, c, _ = api
    hdr = {"Authorization": "Bearer tr"}
    assert c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol", "args": {}}, headers=hdr).status_code == 200
    f.states["drone2"].update(arming_state="ARMED", nav_state="OFFBOARD")
    f.calls.clear()

    c.app.state.traffic.alert_fn("drone2", {
        "icao": "a1b2c3",
        "callsign": "N1",
        "tier": "warning",
        "alt_datum": "pressure",
        "range_m": 400.0,
        "rel_alt_m": 10.0,
        "time_to_loss_of_wc_s": 0.0,
        "t_cpa_s": 6.7,
        "hmd_m": 0.0,
        "closing_mps": 60.0,
    })
    # Fleet API must NOT send return_to_launch, land, hold, or stop the job on its own alert:
    assert f.calls == []
    assert c.get("/api/v1/drones/drone2/job", headers=hdr).json() is not None
    log = c.get("/api/v1/log", headers=hdr).json()
    assert not [e for e in log if e["command"] == "traffic_avoidance_triggered"]
    alerts = [e for e in log if e["command"] == "traffic_alert"]
    assert len(alerts) == 1 and alerts[0]["args"]["alt_datum"] == "pressure"


def test_traffic_avoidance_typed_phases_and_job_stop(api):
    f, c, _ = api
    hdr = {"Authorization": "Bearer tr"}
    assert c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol", "args": {}}, headers=hdr).status_code == 200

    # PHASE_START (0), ACTION_DESCEND_HOLD (2), RESULT_ACCEPTED (0), DATUM_PRESSURE (1)
    f.on_traffic_avoidance("drone2", {
        "icao_address": 0xA1B2C3,
        "callsign": "N1",
        "phase": 0,
        "action": 2,
        "result": 0,
        "alt_datum": 1,
        "prev_nav_state": "PATROL",
        "target_alt_amsl_m": 120.0,
        "range_m": 420.0,
        "rel_alt_m": 35.0,
        "reason": "descend and hold at site floor (aircraft above/co-altitude)",
    })
    assert c.get("/api/v1/drones/drone2/job", headers=hdr).json() is None
    log = c.get("/api/v1/log", headers=hdr).json()
    end = next(e for e in log if e["command"] == "job_end")
    assert "traffic avoidance" in end["message"]
    trig = next(e for e in log if e["command"] == "traffic_avoidance_triggered")
    assert trig["ok"] is True and trig["operator"] == "drone_core"
    assert trig["args"]["action"] == "DESCEND_HOLD" and trig["args"]["alt_datum"] == "pressure"

    # PHASE_CLEARED (2), ACTION_RTL (4), RESULT_ACCEPTED (0)
    f.on_traffic_avoidance("drone2", {
        "icao_address": 0xA1B2C3,
        "callsign": "N1",
        "phase": 2,
        "action": 4,
        "result": 0,
        "alt_datum": 1,
        "prev_nav_state": "AUTO_LOITER",
        "reason": "clear for 20 s",
    })
    log2 = c.get("/api/v1/log", headers=hdr).json()
    clr = next(e for e in log2 if e["command"] == "traffic_avoidance_cleared")
    assert clr["ok"] is True and clr["args"]["action"] == "RTL"


def test_traffic_override_pilot_allowed_and_plugin_refused(api):
    f, c, _ = api
    pilot_hdr = {"Authorization": "Bearer ta"}
    plug_hdr = {"Authorization": "Bearer tp"}

    r_plug = c.post("/api/v1/drones/drone2/traffic_override", json={}, headers=plug_hdr)
    assert r_plug.status_code == 403 and "plugins cannot override traffic avoidance" in r_plug.text
    assert ("drone2", "traffic_override") not in f.calls

    r_pilot = c.post("/api/v1/drones/drone2/traffic_override", json={}, headers=pilot_hdr)
    assert r_pilot.status_code == 200
    assert ("drone2", "traffic_override") in f.calls


def test_ground_fleet_polls_only_on_demand_and_quota_reset_is_honoured():
    clk = Clock()
    calls, mode = [], {"quota": False}

    class H(dict):
        pass

    def fetch(*a):
        calls.append(1)
        if mode["quota"]:
            h = H({"x-ratelimit-remaining": "0", "x-ratelimit-reset": "3600"})
            raise urllib.error.HTTPError("u", 429, "Too Many Requests", h, None)
        return {"ac": []}

    ground = {"drone1": drone(armed=False)}
    svc = tr.TrafficService(lambda: ground, fetch_fn=fetch, base_url="https://api.adsb.lol", clock=clk)
    for _ in range(20):
        svc.tick()
        clk.t += 5.0
    assert calls == []
    assert svc.ensure_fresh(60) and len(calls) == 1 and svc.feed_ok()
    assert not svc.ensure_fresh(60) and len(calls) == 1
    clk.t += 100
    assert svc.feed_ok()
    ground["drone1"]["armed"] = True
    assert not svc.feed_ok()
    mode["quota"] = True
    svc.tick()
    assert len(calls) == 2 and svc.backoff_until - clk.t == pytest.approx(3600)
    for _ in range(10):
        clk.t += 10
        svc.tick()
    assert len(calls) == 2


def test_armed_feed_older_than_15_s_counts_as_no_feed():
    clk = Clock()
    svc = tr.TrafficService(lambda: {"drone1": drone()}, fetch_fn=lambda *a: {"ac": []},
                            base_url="https://api.adsb.lol", clock=clk)
    svc.tick()
    svc.fetch_fn = lambda *a: (_ for _ in ()).throw(OSError("down"))
    clk.t += 16
    svc.tick()
    assert not svc.feed_ok()


def test_dead_reckoning_escalates_tier_and_typed_feed_roundtrips_into_bridge():
    clk = Clock(1000.0)
    drones = {"drone1": drone(own_alt_pressure_m=300.0, armed=True)}
    row = feed_row(
        hexid="a1b2c3",
        n=3550.0,
        e=0.0,
        baro_ft=300.0 / tr.FT,
        geom_ft=270.0 / tr.FT,
        track=180.0,
        gs_kt=60.0 / tr.KT,
        baro_rate=0,
        geom_rate=0,
        seen_pos=5.0,
    )
    raw_ac = tr.parse_feed({"ac": [row]})[0]
    raw_geom = tr.geometry(drones["drone1"], raw_ac)
    assert raw_geom["range_m"] == pytest.approx(3550.0, abs=2.0)
    assert raw_geom["tier"] == "caution"

    pubs, alerts = [], []
    svc = tr.TrafficService(
        lambda: drones,
        publish_fn=lambda n, m: pubs.append((n, m)),
        alert_fn=lambda n, c: alerts.append((n, c["tier"])),
        fetch_fn=lambda *a: {"ac": [row]},
        base_url="https://api.adsb.lol",
        clock=clk,
    )
    svc.tick()
    snap = svc.snapshot()
    c0 = snap["conflicts"]["drone1"][0]
    assert raw_geom["range_m"] - c0["range_m"] == pytest.approx(300.0, abs=5.0)
    assert c0["tier"] == "warning"
    assert alerts == [("drone1", "warning")]
    assert snap["aircraft"][0]["age_s"] == pytest.approx(5.0)
    assert snap["aircraft"][0]["stale"] is False

    # Typed TrafficFeed published to traffic_bridge sends extrapolated lat/lon, pressure datum, and honest tslc
    import traffic_bridge as tb

    bridge = tb.TrafficBridge("drone1")
    bridge.on_own_state({"lat": LAT, "lon": LON, "valid": True, "own_hae_valid": True, "own_alt_hae_m": 270.0}, now=100.0)
    bridge.on_px4_pressure(tb.dg.pressure_from_pressure_alt(300.0), now=100.0)  # SCALED_PRESSURE.press_abs (hPa)
    assert bridge.on_feed_msg(pubs[-1][1], now=100.0) is True
    sent = bridge.adsb_to_send(now=100.0)
    assert len(sent) == 1
    dn, _ = tr._ne(LAT, LON, sent[0]["lat"] * 1e-7, sent[0]["lon"] * 1e-7)
    assert dn == pytest.approx(3250.0, abs=5.0)
    assert sent[0]["tslc"] == 5
    assert sent[0]["altitude_type"] == tb.ADSB_ALTITUDE_TYPE_PRESSURE_QNH

    st = bridge.evaluate_status(now=100.0)
    assert st["surveillance_ok"] is True
    assert st["conflicts"][0]["tier"] == "warning" and st["conflicts"][0]["alt_datum"] == "pressure"

    # Position > 15 s old while armed keeps extrapolated tier and is flagged stale in ground snapshot
    svc.fetch_fn = lambda *a: (_ for _ in ()).throw(OSError("offline"))
    clk.t += 11.0
    svc.tick()
    snap_stale = svc.snapshot()
    assert snap_stale["aircraft"][0]["age_s"] == pytest.approx(16.0)
    assert snap_stale["aircraft"][0]["stale"] is True
    assert snap_stale["conflicts"]["drone1"][0]["tier"] == "warning"
    assert snap_stale["conflicts"]["drone1"][0]["stale"] is True


def test_onboard_aircraft_kept_in_other_drones_feed():
    clk = Clock(1000.0)
    drones = {"drone1": drone(), "drone2": drone(lat=LAT + 0.01)}
    pubs = {}
    svc = tr.TrafficService(
        lambda: drones,
        publish_fn=lambda n, m: pubs.__setitem__(n, m),
        fetch_fn=lambda *a: {"ac": [feed_row(hexid="a1b2c3", n=2500.0, seen_pos=3.0)]},
        base_url="https://api.adsb.lol",
        clock=clk,
    )
    lat_onb, lon_onb = tr._offset(LAT, LON, 2490.0, 0.0)
    svc.on_traffic_onboard(
        "drone1",
        {
            "source": "onboard",
            "feed_ok": True,
            "aircraft": [{
                "icao_address": 0xA1B2C3,
                "lat": lat_onb,
                "lon": lon_onb,
                "alt_pressure_m": 330.0,
                "course_deg": 180.0,
                "ground_speed_mps": 60.0,
                "position_age_s": 0.2,
            }],
        },
        now=clk.t,
    )
    svc.tick()
    assert pubs["drone1"]["aircraft"] == []
    assert [a["icao_address"] for a in pubs["drone2"]["aircraft"]] == [0xA1B2C3]
    assert pubs["drone2"]["aircraft"][0]["feed_name"] == "adsb.lol"


def test_concurrent_ticks_serialize_polls_and_alert_once():
    import threading
    import time

    clk = Clock(1000.0)
    polls, alerts, errors = [], [], []
    lock = threading.Lock()

    def slow_fetch(*_a):
        with lock:
            polls.append(1)
        time.sleep(0.02)
        return {"ac": [feed_row(hexid="a1b2c3", n=2000.0, baro_ft=300.0 / tr.FT, track=180.0, gs_kt=60.0 / tr.KT, seen_pos=0.0)]}

    def on_alert(name, c):
        time.sleep(0.02)
        with lock:
            alerts.append((name, c["icao"], c["tier"]))

    drones = {"drone1": drone(), "drone2": drone()}
    svc = tr.TrafficService(lambda: (time.sleep(0.005), drones)[1], alert_fn=on_alert, fetch_fn=slow_fetch,
                            base_url="https://api.adsb.lol", clock=clk)
    svc.inject({"drone": "drone1", "north_m": 1800, "course_deg": 180, "speed_mps": 60, "icao": "~f00099"}, drones)
    barrier = threading.Barrier(8)

    def worker(i):
        try:
            barrier.wait(timeout=5)
            if i in (0, 1):
                svc.ensure_fresh(60.0)
            svc.tick()
        except BaseException as exc:
            with lock:
                errors.append(exc)

    threads = [threading.Thread(target=worker, args=(i,)) for i in range(8)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(5)

    assert errors == []
    assert len(polls) == 1
    assert alerts.count(("drone1", "~f00099", "warning")) == 1
    assert alerts.count(("drone2", "~f00099", "warning")) == 1
    assert alerts.count(("drone1", "a1b2c3", "warning")) == 1
    assert alerts.count(("drone2", "a1b2c3", "warning")) == 1


def test_missing_kinematics_fail_closed_and_unknown_altitude_coaltitude():
    d_high = drone(own_alt_pressure_m=1500.0, own_alt_hae_m=1470.0)
    lat150, lon150 = tr._offset(LAT, LON, 150.0, 0.0)
    r_close = tr.geometry(d_high, {"icao": "unk001", "lat": lat150, "lon": lon150, "alt_pressure_m": 1500.0,
                                   "course_deg": None, "ground_speed_mps": None})
    assert r_close["tier"] == "warning" and r_close["kinematics_assumed"] is True

    # 2000 m away, missing course, gs 60 m/s -> (2000 - 610) / 60 = 23.17 s <= 45 s -> warning (V10)
    lat2000, lon2000 = tr._offset(LAT, LON, 2000.0, 0.0)
    r_v10 = tr.geometry(d_high, {"icao": "unk002", "lat": lat2000, "lon": lon2000, "alt_pressure_m": 1500.0,
                                 "course_deg": None, "ground_speed_mps": 60.0})
    assert r_v10["tier"] == "warning" and r_v10["kinematics_assumed"] is True

    # Unknown altitude (both None) -> DATUM_UNKNOWN, co-altitude, rel_alt_m is None
    r_no_alt = tr.geometry(d_high, {"icao": "unk003", "lat": lat150, "lon": lon150,
                                    "alt_pressure_m": None, "alt_hae_m": None,
                                    "course_deg": 180.0, "ground_speed_mps": 50.0})
    assert r_no_alt["alt_datum"] == "unknown" and r_no_alt["rel_alt_m"] is None and r_no_alt["tier"] == "warning"

    # Hovering helicopter (gs=0.0) inside 1x separation volume -> warning
    r_hover = tr.geometry(d_high, {"icao": "hov001", "lat": lat150, "lon": lon150, "alt_pressure_m": 1500.0,
                                   "course_deg": 90.0, "ground_speed_mps": 0.0})
    assert r_hover["tier"] == "warning"


def test_clear_and_reinject_same_icao_realerts_and_nan_rejected():
    clk = Clock(1000.0)
    alerts = []
    drones = {"drone1": drone()}
    svc = tr.TrafficService(lambda: drones, alert_fn=lambda n, c: alerts.append((n, c["icao"], c["tier"])),
                            base_url="off", clock=clk)
    svc.inject({"drone": "drone1", "north_m": 200.0, "course_deg": 180.0, "speed_mps": 50.0, "icao": "~f00007"}, drones)
    svc.tick()
    assert alerts == [("drone1", "~f00007", "warning")]
    assert svc.clear_inject("~f00007") == 1
    svc.inject({"drone": "drone1", "north_m": 200.0, "course_deg": 180.0, "speed_mps": 50.0, "icao": "~f00007"}, drones)
    svc.tick()
    assert len(alerts) == 2

    with pytest.raises(ValueError):
        svc.inject({"drone": "drone1", "north_m": float("nan")}, drones)


def test_escalation_and_terminal_failed_avoidance_in_report(api):
    import flights

    f, c, _ = api
    hdr = {"Authorization": "Bearer tr"}

    # Non-terminal refusal (DESCEND_HOLD rejected while escalating to HOLD) logs escalating, NOT failed
    f.on_traffic_avoidance("drone2", {
        "icao_address": 0xFEED00,
        "callsign": "N2",
        "phase": 0,
        "action": 2,
        "result": 1,
        "alt_datum": 1,
        "prev_nav_state": "PATROL",
        "range_m": 410.0,
        "reason": "geofence altitude limit",
    })
    log_esc = c.get("/api/v1/log", headers=hdr).json()
    assert any(e["command"] == "traffic_avoidance_escalating" for e in log_esc)
    assert not any(e["command"] == "traffic_avoidance_failed" for e in log_esc)

    # Terminal failure (LAND rejected -> all manoeuvres exhausted) logs triggered(ok=False) + failed(ok=False)
    f.on_traffic_avoidance("drone2", {
        "icao_address": 0xFEED01,
        "callsign": "N3",
        "phase": 1,
        "action": 3,
        "result": 1,
        "alt_datum": 1,
        "prev_nav_state": "PATROL",
        "range_m": 380.0,
        "rel_alt_m": 12.0,
        "reason": "DESCEND_HOLD: denied; HOLD: denied; LAND: denied",
    })
    log3 = c.get("/api/v1/log", headers=hdr).json()
    av_dc = next(e for e in log3 if e["command"] == "traffic_avoidance_triggered" and e["args"].get("icao") == "feed01")
    assert av_dc["ok"] is False and "LAND: denied" in av_dc["message"]
    assert any(e["command"] == "traffic_avoidance_failed" and e["ok"] is False and e["drone"] == "drone2" for e in log3)

    samples = [
        {"t": 100.0, "agl": 0.0, "altitude": 300.0, "nav_state": "AUTO_TAKEOFF", "landing_state": "ON_GROUND", "arming_state": "ARMED"},
        {"t": 110.0, "agl": 30.0, "altitude": 330.0, "nav_state": "PATROL", "landing_state": "AIRBORNE", "arming_state": "ARMED"},
        {"t": 140.0, "agl": 30.0, "altitude": 330.0, "nav_state": "PATROL", "landing_state": "AIRBORNE", "arming_state": "ARMED"},
    ]
    warn_alert = {"time": "2026-11-23T04:46:00Z", "t": 115.0, "operator": "traffic", "drone": "drone2",
                  "command": "traffic_alert", "ok": False, "args": {"icao": "feed01", "tier": "warning", "range_m": 380.0}}
    rep = flights.build_report("fail_daa_drone2", "drone2", 100.0, 140.0, samples, [warn_alert, {**av_dc, "t": 115.5}])
    assert rep["daa"]["avoidance_triggered"] == 0
    assert rep["daa"]["unanswered_warnings"] == 1
    assert rep["daa"]["recovered"] is False
    assert rep["verdict"] == "ANOMALY"


def test_daa_check_july_dst_utc_and_hover_who_triggered(monkeypatch, capsys):
    import calendar
    import sys
    import time
    import daa_check

    prev_tz = os.environ.get("TZ")
    os.environ["TZ"] = "America/Chicago"
    time.tzset()
    try:
        t_july = float(calendar.timegm(time.strptime("2026-07-15T18:00:00Z", "%Y-%m-%dT%H:%M:%SZ")))
        fake_now = [t_july]
        monkeypatch.setattr(daa_check.time, "time", lambda: fake_now[0])
        monkeypatch.setattr(daa_check.time, "sleep", lambda s: fake_now.__setitem__(0, fake_now[0] + min(float(s), 0.1)))

        def run_scenario(scenario):
            fake_now[0] = t_july
            step = [0]

            class FakeClient:
                def request(self, method, path, body=None):
                    if path == "/api/v1/drones/drone1":
                        step[0] += 1
                        if step[0] == 1:
                            return {"online": True, "armed": False, "mode": "AUTO_LOITER", "landed_state": "LANDED",
                                    "position": {"north": 0.0, "east": 0.0, "altitude": 0.0}}
                        if step[0] == 2:
                            mode = "AUTO_LOITER" if scenario == "hover" else "PATROL"
                            return {"online": True, "armed": True, "mode": mode, "landed_state": "AIRBORNE",
                                    "position": {"north": 0.0, "east": 0.0, "altitude": 30.0}}
                        if step[0] == 3:
                            return {"online": True, "armed": True, "mode": "AUTO_RTL", "landed_state": "AIRBORNE",
                                    "position": {"north": 0.0, "east": 0.0, "altitude": 30.0}}
                        return {"online": True, "armed": False, "mode": "AUTO_RTL", "landed_state": "LANDED",
                                "position": {"north": 0.0, "east": 0.0, "altitude": 0.0}}
                    if path.startswith("/api/v1/log"):
                        return [
                            {"time": "2026-07-15T18:00:03Z", "command": "job_end", "operator": "drone_core",
                             "ok": True, "args": {}, "message": "patrol job stopped: traffic avoidance"},
                            {"time": "2026-07-15T18:00:02Z", "command": "traffic_avoidance_triggered",
                             "operator": "drone_core", "ok": True,
                             "args": {"icao": "~f00001", "action": "DESCEND_HOLD", "by": "drone_core"},
                             "message": "drone left AUTO_LOITER for DESCEND_HOLD"},
                        ]
                    if path == "/api/v1/traffic/inject" and method == "POST":
                        return {"icao": "~f00001"}
                    if path == "/api/v1/flights?drone=drone1&limit=5":
                        return [{"id": "20260715-180000_drone1"}]
                    if path == "/api/v1/flights/20260715-180000_drone1":
                        return {"id": "20260715-180000_drone1", "verdict": "NOMINAL",
                                "recording": {"px4_ulog_sha256": "aa" * 32},
                                "daa": {"caution_alerts": 0, "warning_alerts": 1, "avoidance_triggered": 1,
                                        "landing_zone_occupied": 0, "closest_range_m": 2500.0},
                                "findings": []}
                    return {"message": "ok", "job": {"id": "j1"}}

            monkeypatch.setattr(daa_check, "Client", FakeClient)
            monkeypatch.setattr(sys, "argv", ["daa_check.py", scenario, "--drone", "drone1"])
            with pytest.raises(SystemExit) as exc:
                daa_check.main()
            return exc.value.code, capsys.readouterr().out

        code_patrol, out_patrol = run_scenario("patrol")
        assert code_patrol == 0, out_patrol
        assert '"avoidance_events": 1' in out_patrol

        code_hover, out_hover = run_scenario("hover")
        assert code_hover == 0, out_hover
        assert "drone_core" in out_hover

        # Verify ground scenario: stays disarmed, mode unchanged, arms and disarms cleanly afterwards
        fake_now[0] = t_july
        armed_state = [False]

        class GroundClient:
            def request(self, method, path, body=None):
                if path == "/api/v1/drones/drone1":
                    return {
                        "online": True,
                        "armed": armed_state[0],
                        "mode": "AUTO_LOITER",
                        "landed_state": "ON_GROUND" if armed_state[0] else "LANDED",
                        "position": {"north": 0.0, "east": 0.0, "altitude": 0.0},
                    }
                if path == "/api/v1/drones/drone1/arm" and method == "POST":
                    armed_state[0] = True
                    return {"ok": True}
                if path == "/api/v1/drones/drone1/disarm" and method == "POST":
                    armed_state[0] = False
                    return {"ok": True}
                if path.startswith("/api/v1/log"):
                    return [{"time": "2026-07-15T18:00:01Z", "command": "traffic_avoidance_alert", "operator": "drone_core",
                             "ok": True, "args": {"phase": "ALERT_ONLY", "reason": "on the ground"}}]
                if path == "/api/v1/traffic/inject" and method == "POST":
                    return {"icao": "~f00001"}
                return {"ok": True}

        monkeypatch.setattr(daa_check, "Client", GroundClient)
        monkeypatch.setattr(sys, "argv", ["daa_check.py", "ground", "--drone", "drone1", "--observe-s", "0.2"])
        with pytest.raises(SystemExit) as exc_g:
            daa_check.main()
        assert exc_g.value.code == 0
        assert '"armed_afterwards": true' in capsys.readouterr().out
    finally:
        if prev_tz is None:
            os.environ.pop("TZ", None)
        else:
            os.environ["TZ"] = prev_tz
        time.tzset()


def test_server_backoff_epoch_and_ten_day_cap_logged(caplog):
    clk = Clock(1_795_000_000.0)
    headers_box = [{}]

    class H(dict):
        pass

    def fetch(*_a):
        raise urllib.error.HTTPError("u", 429, "Too Many Requests", H(headers_box[0]), None)

    svc = tr.TrafficService(lambda: {"drone1": drone()}, fetch_fn=fetch, base_url="https://api.adsb.lol", clock=clk)

    headers_box[0] = {"x-ratelimit-remaining": "0", "x-ratelimit-reset": str(int(clk.t) + 7200)}
    with caplog.at_level("WARNING", logger="fleet_api.traffic"):
        svc.tick()
    assert svc.backoff_until - clk.t == pytest.approx(7200.0)
    assert "retry in 7200 s" in caplog.text

    caplog.clear()
    clk.t = svc.backoff_until + 1.0
    headers_box[0] = {"x-ratelimit-remaining": "0", "x-ratelimit-reset": str(10 * 86400)}
    with caplog.at_level("WARNING", logger="fleet_api.traffic"):
        svc.tick()
    assert svc.backoff_until - clk.t == pytest.approx(86400.0)
    assert "retry in 86400 s" in caplog.text


class FakeEventLockedRos:
    """Models roslibpy EventEmitterMixin + reactor lock behavior."""

    def __init__(self):
        import threading

        self.is_connected = True
        self._id = 0
        self._event_lock = threading.RLock()
        self._listeners = {}
        self.sent = []
        self.services = []
        self.on_ros_call = None
        self.on_emit_enter = None

    @property
    def id_counter(self):
        self._id += 1
        return self._id

    def _enter_ros(self, op):
        hook = self.on_ros_call
        if hook:
            hook(op)

    def on(self, event, callback):
        self._enter_ros(("on", event))
        with self._event_lock:
            self._listeners.setdefault(event, []).append(callback)
        return callback

    def off(self, event, callback=None):
        with self._event_lock:
            if callback is None:
                self._listeners.pop(event, None)
            elif event in self._listeners:
                self._listeners[event] = [f for f in self._listeners[event] if f != callback]

    def send_on_ready(self, message):
        op = message.get("op") if isinstance(message, dict) else None
        if op == "advertise":
            self._enter_ros(("advertise", message.get("topic")))
            with self._event_lock:
                self.sent.append(dict(message))
        else:
            self.sent.append(dict(message))

    def call_sync_service(self, message, timeout=None):
        self._enter_ros(("service", message.get("service")))
        with self._event_lock:
            self.services.append(dict(message))
            return {"result": {"success": True, "message": "ok"}}

    def emit(self, event, *args):
        with self._event_lock:
            hook = self.on_emit_enter
            if hook:
                hook(event)
            for fn in list(self._listeners.get(event, ())):
                fn(*args)


def test_tick_publish_and_traffic_onboard_do_not_deadlock_on_ros_event_lock():
    import threading
    import fleet as fleetmod

    clk = Clock(1000.0)
    ros = FakeEventLockedRos()
    rf = fleetmod.RosFleet("unused", 0)
    rf._ros = ros
    rf._subscribe_traffic("drone1")

    drones = {"drone1": drone()}
    svc = tr.TrafficService(lambda: drones, publish_fn=rf.publish_traffic, base_url="off", clock=clk)
    rf.on_traffic_onboard = svc.on_traffic_onboard
    rf.on_traffic_status = svc.on_traffic_status
    svc.inject({"drone": "drone1", "north_m": 4000.0, "course_deg": 180.0, "speed_mps": 40.0, "icao": "~f00011"}, drones)

    emit_holding = threading.Event()
    ros_entered = threading.Event()
    ros.on_emit_enter = lambda _ev: (emit_holding.set(), ros_entered.wait(0.3))
    ros.on_ros_call = lambda _op: (ros_entered.set(), emit_holding.wait(0.3))

    lat_in, lon_in = tr._offset(LAT, LON, 3000.0, 200.0)
    inbound = {
        "source": "onboard",
        "feed_ok": True,
        "aircraft": [{
            "icao_address": 0xA1B2C3,
            "lat": lat_in,
            "lon": lon_in,
            "alt_pressure_m": 320.0,
            "course_deg": 180.0,
            "ground_speed_mps": 50.0,
            "position_age_s": 0.1,
        }],
    }
    errs = []

    def run_tick():
        try:
            svc.tick()
        except BaseException as exc:
            errs.append(exc)

    def run_emit():
        try:
            ros.emit("/drone1/traffic/onboard", inbound)
        except BaseException as exc:
            errs.append(exc)

    t_tick = threading.Thread(target=run_tick, daemon=True)
    t_emit = threading.Thread(target=run_emit, daemon=True)
    t_tick.start()
    t_emit.start()
    t_tick.join(2.0)
    t_emit.join(2.0)

    assert not t_tick.is_alive() and not t_emit.is_alive(), "tick vs traffic/onboard deadlocked"
    assert errs == []
    assert any(m.get("op") == "publish" and m.get("topic") == "/drone1/traffic/feed" for m in ros.sent)
    assert any(a["icao"] == "a1b2c3" for a in svc.aircraft())

    ros2 = FakeEventLockedRos()
    rf2 = fleetmod.RosFleet("unused", 0)
    rf2._ros = ros2
    rf2._subscribe("drone1")
    rf2._subscribe_traffic("drone1")
    assert any(m.get("op") == "advertise" and m.get("topic") == "/drone1/traffic/feed" for m in ros2.sent)
    assert any(m.get("op") == "advertise" and m.get("topic") == "/drone1/bvlos_mode" for m in ros2.sent)
    ros2.sent.clear()
    rf2.publish_traffic("drone1", {"source": "inject", "feed_ok": True, "aircraft": []})
    assert [m.get("op") for m in ros2.sent] == ["publish"]


def test_api_inject_and_avoidance_callback_never_deadlock_ros_event_lock(tmp_path):
    import threading
    import time
    import fleet as fleetmod

    ros = FakeEventLockedRos()
    rf = fleetmod.RosFleet("unused", 0)
    rf._flight_store = fleetmod.flightsmod.FlightStore(tmp_path / "flights")
    rf._ros = ros
    rf._on_state("drone2", {
        "arming_state": "ARMED",
        "nav_state": "PATROL",
        "latitude": LAT,
        "longitude": LON,
        "altitude": 300.0,
        "altitude_ellipsoid": 270.0,
        "global_position_valid": True,
        "local_z": -20.0,
    })
    rf._subscribe_traffic("drone2")

    stop_entered = threading.Event()
    stop_release = threading.Event()

    class SlowStopPlugins(FakePlugins):
        def __call__(self, manifest, method, path, body=None, operator=None, caller=True, raw_body=None,
                     content_type="application/json", timeout=30):
            self.calls.append((manifest["id"], method, path, body if body is not None else raw_body, operator))
            if path.endswith("/stopped"):
                stop_entered.set()
                stop_release.wait(2.5)
            return self.reply

    plugins = SlowStopPlugins()
    a = appmod.create_app(fleet=rf, tokens={"tr": "alice", "tp": "patrol"}, admins="alice",
                          log_path=tmp_path / "log.jsonl", control_path=tmp_path / "c.json",
                          jobs_path=tmp_path / "j.json", plugins=FakePlugins.manifests,
                          plugin_call=plugins, geofence_path=tmp_path / "g.json")
    a.state.traffic.enabled = False
    c = TestClient(a)
    hdr = {"Authorization": "Bearer tr"}

    emit_holding = threading.Event()
    ros_entered = threading.Event()
    ros.on_emit_enter = lambda ev: (emit_holding.set(), ros_entered.wait(0.3)) if ev == "/drone2/traffic/onboard" else None
    ros.on_ros_call = lambda _op: (ros_entered.set(), emit_holding.wait(0.3))

    lat_in, lon_in = tr._offset(LAT, LON, 4000.0, 0.0)
    inbound = {
        "source": "onboard",
        "feed_ok": True,
        "aircraft": [{
            "icao_address": 0xC3D4E5,
            "lat": lat_in,
            "lon": lon_in,
            "alt_pressure_m": 320.0,
            "course_deg": 180.0,
            "ground_speed_mps": 40.0,
            "position_age_s": 0.1,
        }],
    }
    resp_box, errs = [], []

    def run_inject():
        try:
            resp_box.append(c.post("/api/v1/traffic/inject",
                                   json={"drone": "drone2", "north_m": 2000.0, "course_deg": 180.0, "speed_mps": 50.0},
                                   headers=hdr))
        except BaseException as exc:
            errs.append(exc)

    def run_emit():
        try:
            ros.emit("/drone2/traffic/onboard", inbound)
        except BaseException as exc:
            errs.append(exc)

    t_inj = threading.Thread(target=run_inject, daemon=True)
    t_em = threading.Thread(target=run_emit, daemon=True)
    t_inj.start()
    t_em.start()
    t_inj.join(2.0)
    t_em.join(2.0)
    ros.on_emit_enter = None
    ros.on_ros_call = None

    assert not t_inj.is_alive() and not t_em.is_alive(), "inject endpoint deadlocked against traffic/onboard callback"
    assert errs == [] and resp_box and resp_box[0].status_code == 200

    assert c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol", "args": {}}, headers=hdr).status_code == 200
    try:
        t0 = time.monotonic()
        ros.emit("/drone2/traffic/avoidance", {
            "icao_address": 0xD4E5F6,
            "callsign": "N9",
            "phase": 0,
            "action": 2,
            "result": 0,
            "alt_datum": 1,
            "prev_nav_state": "PATROL",
            "range_m": 410.0,
            "target_alt_amsl_m": 120.0,
        })
        elapsed = time.monotonic() - t0
        assert elapsed < 0.2, f"traffic/avoidance blocked reactor thread for {elapsed:.3f}s"
        assert stop_entered.wait(0.5)
        assert c.get("/api/v1/drones/drone2/job", headers=hdr).json() is None
    finally:
        stop_release.set()


def test_slow_adsb_fetch_never_holds_up_the_drone_feed():
    """A hanging ADS-B fetch (DNS, timeout) must not stop the 1 Hz /<drone>/traffic/feed: traffic_bridge calls
    surveillance lost after 5 s without a message."""
    import threading
    import time as _time

    release, started = threading.Event(), threading.Event()

    def slow_fetch(*a):
        started.set()
        release.wait(10.0)
        raise OSError("URLError")

    pubs = []
    clk = Clock()
    svc = tr.TrafficService(lambda: {"drone1": drone(armed=True)}, publish_fn=lambda n, m: pubs.append(m),
                            fetch_fn=slow_fetch, base_url="https://api.adsb.lol", clock=clk)
    try:
        t0 = _time.monotonic()
        for _ in range(3):
            svc.run_once()
            clk.t += 1.0
        assert started.wait(2.0)
        assert _time.monotonic() - t0 < 1.0
        assert len(pubs) == 3
        # the pre-flight check's own fetch holds the same lock: the loop still publishes
        assert svc.poll_in_background() is False
        svc.run_once()
        assert len(pubs) == 4
    finally:
        release.set()
    deadline = _time.monotonic() + 5.0
    while svc._poll_lock.locked() and _time.monotonic() < deadline:
        _time.sleep(0.01)
    assert not svc._poll_lock.locked()
    assert svc.snapshot()["feed"]["error"].startswith("OSError")


def _run_polls(svc, clk, outcomes, horizon):
    """Drive the poll schedule (poll_loop's timing) on a fake clock. outcomes[k] is (duration_s, ok) of the k-th
    fetch; the fetch advances the clock by its duration, so feed_ok is also sampled at its end (before the result
    lands). Returns [(t, feed_ok)] sampled every 0.1 s and at each fetch end."""
    samples, it = [], iter(outcomes)

    def fetch(*a):
        dur, ok = next(it)
        clk.t += dur
        samples.append((clk.t, svc.feed_ok()))
        if not ok:
            raise TimeoutError("no answer")
        return {"ac": []}

    svc.fetch_fn = fetch
    drones = svc.drones_fn()
    svc.poll(drones, clk.t)                      # the last good fetch before the window
    samples.clear()
    end = clk.t + horizon
    while clk.t < end:
        wait = svc.next_poll_in()
        stop = min(end, clk.t + wait)
        while clk.t + 0.1 <= stop:
            clk.t += 0.1
            samples.append((clk.t, svc.feed_ok()))
        clk.t = stop
        if clk.t < end:
            svc.poll(drones, clk.t)
    return samples


def test_poll_cadence_margins():
    # one failed fetch + the retry (both to the deadline) end before STALE_S; two failures always cross it
    assert tr.POLL_S + 2 * tr.FETCH_TIMEOUT_S < tr.STALE_S
    assert 2 * tr.POLL_S + tr.server_backoff_s(None, None, 0.0, 2) > tr.STALE_S
    assert tr.STALE_S == 15.0                    # safety threshold unchanged


def test_one_failed_fetch_never_makes_the_feed_stale():
    clk = Clock()
    svc = tr.TrafficService(lambda: {"drone1": drone(armed=True)}, base_url="https://api.adsb.lol", clock=clk)
    t0 = clk.t
    # good, then a fetch that times out at the deadline, then a retry that answers only at the deadline
    samples = _run_polls(svc, clk, [(0.0, True), (tr.FETCH_TIMEOUT_S, False), (tr.FETCH_TIMEOUT_S, True),
                                    (0.5, True), (0.5, True)], horizon=22.0)
    assert len(samples) > 100 and all(ok for _, ok in samples), [t - t0 for t, ok in samples if not ok][:3]
    assert svc.backoff_until <= t0 + tr.POLL_S + tr.FETCH_TIMEOUT_S   # no extra wait after one failure


def test_two_consecutive_failed_fetches_lose_surveillance_within_the_limit():
    clk = Clock()
    svc = tr.TrafficService(lambda: {"drone1": drone(armed=True)}, base_url="https://api.adsb.lol", clock=clk)
    t0 = clk.t
    samples = _run_polls(svc, clk, [(0.0, True), (tr.FETCH_TIMEOUT_S, False), (tr.FETCH_TIMEOUT_S, False),
                                    (0.5, True)], horizon=tr.STALE_S + 1.0)
    lost = [t - t0 for t, ok in samples if not ok]
    assert lost and min(lost) <= tr.STALE_S + 0.1   # stale as soon as the limit passes
    assert all(ok for t, ok in samples if t - t0 <= tr.STALE_S)


def test_fetch_deadline_bounds_a_hanging_request(monkeypatch):
    import threading
    import time as _time

    monkeypatch.setattr(tr, "FETCH_TIMEOUT_S", 0.2)
    release = threading.Event()
    clk = Clock()
    svc = tr.TrafficService(lambda: {"drone1": drone(armed=True)}, fetch_fn=lambda *a: release.wait(5.0),
                            base_url="https://api.adsb.lol", clock=clk)
    try:
        t = _time.monotonic()
        assert svc.poll(svc.drones_fn(), clk.t) is False
        assert _time.monotonic() - t < 1.0
        assert svc.last_error.startswith("TimeoutError") and not svc._poll_lock.locked()
    finally:
        release.set()


def test_api_key_sent_in_documented_header(monkeypatch):
    seen = {}

    class Resp:
        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

        def read(self):
            return b'{"ac": []}'

    def urlopen(req, timeout):
        seen.update({k.lower(): v for k, v in req.header_items()}, timeout=timeout)
        return Resp()

    monkeypatch.setattr(tr.urllib.request, "urlopen", urlopen)
    svc = tr.TrafficService(lambda: {}, base_url="https://api.adsb.lol", api_key="k1")
    assert svc._http_fetch(LAT, LON, 15) == {"ac": []}
    assert seen["x-api-key"] == "k1" and seen["timeout"] == tr.FETCH_TIMEOUT_S
