"""ADS-B parsing, idle guard, 429 backoff, staleness, ICAO merge, conflict tiers, injector API."""

import json
import os
import urllib.error

os.environ["FLEET_API_NO_AUTOSTART"] = "1"

import pytest
from fastapi.testclient import TestClient

import app as appmod
import traffic as tr
from test_app import FakeFleet, FakePlugins

LAT, LON = 46.9995, 8.0005          # synthetic test site (not a real property)
LIM = {"NAV_TRAFF_A_HOR": 500.0, "NAV_TRAFF_A_VER": 500.0, "NAV_TRAFF_COLL_T": 60.0}


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


def drone(**kw):
    return {"lat": LAT, "lon": LON, "alt_m": 300.0, "vn": 0.0, "ve": 0.0, "vd": 0.0, "limits": LIM, **kw}


def feed_row(hexid="a1b2c3", n=5000.0, e=0.0, alt_ft=1300, track=180.0, gs_kt=120.0, **kw):
    lat, lon = tr._offset(LAT, LON, n, e)
    return {"hex": hexid, "flight": "N123AB  ", "lat": lat, "lon": lon, "alt_baro": alt_ft, "alt_geom": alt_ft,
            "gs": gs_kt, "track": track, "baro_rate": -320, "squawk": "1200", "category": "A1", "seen": 0.4, **kw}


def test_parse_adsb_lol_and_readsb_units_and_skips():
    data = {"ac": [feed_row(), {"hex": "dead01", "alt_baro": "ground", "lat": LAT, "lon": LON},
                   {"hex": "dead02", "alt_baro": 1000}]}
    acs = tr.parse_feed(data)
    assert [a["icao"] for a in acs] == ["a1b2c3"]
    a = acs[0]
    assert a["callsign"] == "N123AB" and a["alt_type"] == "geometric"
    assert a["alt_m"] == pytest.approx(1300 * 0.3048, abs=0.1)
    assert a["ground_speed_mps"] == pytest.approx(61.73, abs=0.01)
    assert a["vertical_rate_mps"] == pytest.approx(-1.63, abs=0.01)
    assert a["squawk"] == 1200 and a["age_s"] == 0.4
    readsb = tr.parse_feed({"now": 1.0, "aircraft": [feed_row(hexid="ABCDEF", alt_geom=None)]}, "readsb")
    assert readsb[0]["icao"] == "abcdef" and readsb[0]["alt_type"] == "baro" and readsb[0]["source"] == "readsb"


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
    svc.on_traffic_in("drone1", {"aircraft": [{"icao": "A1B2C3", "lat": lat, "lon": lon, "alt_m": 396.0,
                                               "heading_deg": 180.0, "ground_speed_mps": 61.7, "age_s": 0.2}]})
    acs = svc.aircraft()
    assert len(acs) == 1 and acs[0]["source"] == "onboard" and acs[0]["icao"] == "a1b2c3"


def test_tier_transitions_head_on_and_diverging():
    # aircraft due north, flying south straight at a hovering drone, 30 m above it
    rows = {d: tr.geometry(drone(), {"icao": "x", "lat": tr._offset(LAT, LON, d, 0)[0], "lon": LON, "alt_m": 330.0,
                                    "heading_deg": 180.0, "ground_speed_mps": 50.0, "vertical_rate_mps": 0.0})
            for d in (20000.0, 5000.0, 2500.0)}
    assert rows[20000.0]["tier"] == "advisory"                # 20 km, 400 s to collision
    assert rows[5000.0]["tier"] == "caution"                  # 100 s: inside 2 x NAV_TRAFF_COLL_T
    assert rows[2500.0]["tier"] == "warning"                  # 50 s: PX4 would act now
    assert rows[2500.0]["cpa_m"] < 1.0 and rows[2500.0]["closing_mps"] == pytest.approx(50.0, abs=0.1)
    away = tr.geometry(drone(), {"icao": "x", "lat": tr._offset(LAT, LON, 2500, 0)[0], "lon": LON, "alt_m": 330.0,
                                 "heading_deg": 0.0, "ground_speed_mps": 50.0})
    assert away["tier"] == "advisory"                          # flying away: no conflict
    high = tr.geometry(drone(), {"icao": "x", "lat": tr._offset(LAT, LON, 2500, 0)[0], "lon": LON, "alt_m": 1400.0,
                                 "heading_deg": 180.0, "ground_speed_mps": 50.0})
    assert high["tier"] == "advisory"                          # 1100 m above: outside 2 x NAV_TRAFF_A_VER
    abeam = tr.geometry(drone(), {"icao": "x", "lat": tr._offset(LAT, LON, 2500, 1200)[0],
                                  "lon": tr._offset(LAT, LON, 2500, 1200)[1], "alt_m": 330.0,
                                  "heading_deg": 180.0, "ground_speed_mps": 50.0})
    assert abeam["tier"] == "advisory"                         # passes 1.2 km to the side


def test_alerts_fire_once_per_escalation_and_feed_published():
    clk = Clock()
    alerts, pubs = [], []
    svc = tr.TrafficService(lambda: {"drone1": drone()}, publish_fn=lambda n, m: pubs.append((n, m)),
                            alert_fn=lambda n, c: alerts.append((n, c["tier"])), base_url="off", clock=clk)
    svc.inject({"drone": "drone1", "north_m": 6000, "east_m": 0, "rel_alt_m": 30, "heading_deg": 180,
                "speed_mps": 50}, {"drone1": drone()})
    tiers = []
    for _ in range(80):
        svc.tick()
        tiers.append(svc.snapshot()["conflicts"]["drone1"][0]["tier"])
        clk.t += 1.0
    assert tiers[0] == "advisory" and "caution" in tiers and tiers[-1] == "warning"
    assert alerts == [("drone1", "caution"), ("drone1", "warning")]
    name, msg = pubs[-1]
    assert name == "drone1" and msg["source"] == "inject" and msg["aircraft"][0]["tier"] == "warning"
    assert set(msg["aircraft"][0]) >= {"icao", "callsign", "lat", "lon", "alt_m", "alt_type", "heading_deg",
                                       "ground_speed_mps", "vertical_rate_mps", "squawk", "emitter_type", "age_s", "tier"}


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
    f.states["drone2"].update(latitude=LAT, longitude=LON, altitude=300.0, global_position_valid=True)
    pubs = []
    f.publish_traffic = lambda n, m: pubs.append((n, m))
    f.on_traffic_in = f.on_traffic_avoidance = None   # the app binds its handlers here, like RosFleet
    a = appmod.create_app(fleet=f, tokens={"tr": "alice", "ta": "bob"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "c.json", jobs_path=tmp_path / "j.json", admins="alice",
                          plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=tmp_path / "g.json")
    a.state.traffic.enabled = False            # no internet in tests
    return f, TestClient(a), pubs


def test_api_inject_get_alert_and_clear(api):
    f, c, pubs = api
    body = {"drone": "drone2", "north_m": 2500, "east_m": 0, "rel_alt_m": 30, "heading_deg": 180, "speed_mps": 50,
            "callsign": "DRILL1"}
    assert c.post("/api/v1/traffic/inject", json=body, headers={"Authorization": "Bearer ta"}).status_code == 403
    r = c.post("/api/v1/traffic/inject", json=body, headers={"Authorization": "Bearer tr"})
    assert r.status_code == 200 and r.json()["injected"] and "lat" not in r.json()
    assert c.post("/api/v1/traffic/inject", json={"drone": "drone1"}, headers={"Authorization": "Bearer tr"}).status_code == 422
    t = c.get("/api/v1/traffic", headers={"Authorization": "Bearer ta"}).json()
    assert t["aircraft"][0]["callsign"] == "DRILL1" and t["conflicts"]["drone2"][0]["tier"] == "warning"
    assert "drone1" not in t["conflicts"]                       # no GPS fix: not checked
    assert pubs and pubs[-1][0] == "drone2" and pubs[-1][1]["aircraft"][0]["tier"] == "warning"
    log = c.get("/api/v1/log", headers={"Authorization": "Bearer tr"}).json()
    alert = next(e for e in log if e["command"] == "traffic_alert")
    assert alert["drone"] == "drone2" and alert["args"]["tier"] == "warning" and alert["ok"] is False
    assert c.delete("/api/v1/traffic/inject", headers={"Authorization": "Bearer tr"}).json() == {"removed": 1}
    assert c.get("/api/v1/traffic", headers={"Authorization": "Bearer ta"}).json()["aircraft"] == []


def test_traffic_avoidance_event_logged(api):
    f, c, _ = api
    f.on_traffic_avoidance("drone2", {"event": "traffic_avoidance_triggered", "icao": "a1b2c3", "callsign": "N1",
                                      "range_m": 420.0, "rel_alt_m": 35.0, "prev_mode": "PATROL", "action": "AUTO_RTL"})
    log = c.get("/api/v1/log", headers={"Authorization": "Bearer tr"}).json()
    e = next(e for e in log if e["command"] == "traffic_avoidance_triggered")
    assert e["drone"] == "drone2" and e["args"]["prev_mode"] == "PATROL"


def test_traffic_avoidance_stops_the_running_job(api):
    f, c, _ = api
    r = c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol", "args": {}}, headers={"Authorization": "Bearer tr"})
    assert r.status_code == 200, r.text
    f.on_traffic_avoidance("drone2", {"icao": "a1b2c3", "callsign": "N1", "range_m": 420.0, "prev_mode": "PATROL", "action": "AUTO_RTL"})
    log = c.get("/api/v1/log", headers={"Authorization": "Bearer tr"}).json()
    end = next(e for e in log if e["command"] == "job_end")
    assert "traffic avoidance" in end["message"]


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
    for _ in range(20):                      # 100 s on the ground: no periodic polling
        svc.tick()
        clk.t += 5.0
    assert calls == []
    assert svc.ensure_fresh(60) and len(calls) == 1 and svc.feed_ok()     # pre-flight refresh
    assert not svc.ensure_fresh(60) and len(calls) == 1                   # still fresh
    clk.t += 100
    assert svc.feed_ok()                     # 100 s old is fine on the ground
    ground["drone1"]["armed"] = True
    assert not svc.feed_ok()                 # but not once a drone is flying
    mode["quota"] = True
    svc.tick()
    assert len(calls) == 2 and svc.backoff_until - clk.t == pytest.approx(3600)
    for _ in range(10):
        clk.t += 10
        svc.tick()
    assert len(calls) == 2                   # waits for the quota window


def test_armed_feed_older_than_15_s_counts_as_no_feed():
    clk = Clock()
    svc = tr.TrafficService(lambda: {"drone1": drone()}, fetch_fn=lambda *a: {"ac": []},
                            base_url="https://api.adsb.lol", clock=clk)
    svc.tick()
    svc.fetch_fn = lambda *a: (_ for _ in ()).throw(OSError("down"))
    clk.t += 16
    svc.tick()
    assert not svc.feed_ok()
