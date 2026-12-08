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
    assert away["px4_acts"] is True and away["tier"] == "warning"  # receding within COLL_T: PX4 v1.15.4 acts
    away_far = tr.geometry(drone(), {"icao": "x", "lat": tr._offset(LAT, LON, 5000, 0)[0], "lon": LON, "alt_m": 330.0,
                                     "heading_deg": 0.0, "ground_speed_mps": 50.0})
    assert away_far["px4_acts"] is False and away_far["tier"] == "advisory"  # receding beyond COLL_T: advisory only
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


def test_dead_reckoning_escalates_tier_and_flags_stale_when_armed():
    clk = Clock(1000.0)
    drones = {"drone1": drone(alt_m=300.0, armed=True)}
    row = feed_row(
        hexid="a1b2c3",
        n=3750.0,
        e=0.0,
        alt_ft=300.0 / tr.FT,
        track=180.0,
        gs_kt=60.0 / tr.KT,
        baro_rate=0,
        seen_pos=5.0,
    )
    raw_ac = tr.parse_feed({"ac": [row]})[0]
    raw_geom = tr.geometry(drones["drone1"], raw_ac)
    assert raw_geom["range_m"] == pytest.approx(3750.0, abs=2.0)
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

    # Feed published to traffic_bridge sends extrapolated lat/lon and honest tslc
    import sys
    from pathlib import Path

    tb_dir = str(Path(__file__).resolve().parent.parent / "src" / "traffic_bridge")
    if tb_dir not in sys.path:
        sys.path.insert(0, tb_dir)
    import traffic_bridge as tb

    bridge = tb.TrafficBridge("drone1")
    bridge.on_feed(json.dumps(pubs[-1][1]), now=100.0)
    sent = bridge.adsb_to_send(now=100.0)
    assert len(sent) == 1
    dn, _ = tr._ne(LAT, LON, sent[0]["lat"] * 1e-7, sent[0]["lon"] * 1e-7)
    assert dn == pytest.approx(3450.0, abs=5.0)
    assert sent[0]["tslc"] == 5

    # Position > 15 s old while armed keeps extrapolated tier and is flagged stale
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
    svc.on_traffic_in(
        "drone1",
        {"aircraft": [{"icao": "a1b2c3", "lat": lat_onb, "lon": lon_onb, "alt_m": 330.0,
                       "heading_deg": 180.0, "ground_speed_mps": 60.0, "age_s": 0.2}]},
        now=clk.t,
    )
    svc.tick()
    assert [a["icao"] for a in pubs["drone1"]["aircraft"]] == []
    assert [a["icao"] for a in pubs["drone2"]["aircraft"]] == ["a1b2c3"]
    assert pubs["drone2"]["aircraft"][0]["source"] == "adsb.lol"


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
        return {"ac": [feed_row(hexid="a1b2c3", n=2000.0, track=180.0, gs_kt=60.0 / tr.KT, seen_pos=0.0)]}

    def on_alert(name, c):
        time.sleep(0.02)
        with lock:
            alerts.append((name, c["icao"], c["tier"]))

    drones = {"drone1": drone(), "drone2": drone()}
    svc = tr.TrafficService(lambda: (time.sleep(0.005), drones)[1], alert_fn=on_alert, fetch_fn=slow_fetch,
                            base_url="https://api.adsb.lol", clock=clk)
    svc.inject({"drone": "drone1", "north_m": 1800, "heading_deg": 180, "speed_mps": 60, "icao": "~f00099"}, drones)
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


def test_px4_parity_receding_corridor_and_a_ver_gt_a_hor():
    # 1. Receding aircraft 2000 m north, 120 m east, flying due NORTH (away, heading 0 deg) at 50 m/s:
    # PX4 v1.15.4 turns heading by 180 deg -> south, end is ~(1000 m south, 120 m east) of drone,
    # past_end=False, |crosstrack|=120 < 500, |d_vert|=30 < 500 (A_HOR), ttc=~40.1 s < 60 -> px4_acts=True, tier="warning".
    rlat, rlon = tr._offset(LAT, LON, 2000.0, 120.0)
    receding = tr.geometry(
        drone(),
        {"icao": "rec001", "lat": rlat, "lon": rlon, "alt_m": 330.0, "heading_deg": 0.0,
         "ground_speed_mps": 50.0, "vertical_rate_mps": 0.0},
    )
    assert receding["px4_acts"] is True
    assert receding["tier"] == "warning"

    # 2. A_VER (600 m) > A_HOR (300 m) with |d_vert| = 450 m:
    # PX4 uses crosstrack_separation (A_HOR = 300 m) for the vertical gate (450 < 300 is False -> px4_acts=False),
    # while DroneOS's own test uses A_VER = 600 m (450 < 600 is True -> tier="warning").
    lim_ver_gt_hor = {"NAV_TRAFF_A_HOR": 300.0, "NAV_TRAFF_A_VER": 600.0, "NAV_TRAFF_COLL_T": 60.0}
    hlat, hlon = tr._offset(LAT, LON, 1500.0, 0.0)
    ac_mid_alt = {"icao": "ver001", "lat": hlat, "lon": hlon, "alt_m": 750.0, "heading_deg": 180.0,
                  "ground_speed_mps": 50.0, "vertical_rate_mps": 0.0}
    r_vh = tr.geometry(drone(limits=lim_ver_gt_hor), ac_mid_alt, lim_ver_gt_hor)
    assert r_vh["px4_acts"] is False
    assert r_vh["tier"] == "warning"

    # 3. A_HOR (600 m) > A_VER (300 m) with |d_vert| = 450 m:
    # PX4 acts (450 < 600 -> px4_acts=True), raising DroneOS tier to "warning".
    lim_hor_gt_ver = {"NAV_TRAFF_A_HOR": 600.0, "NAV_TRAFF_A_VER": 300.0, "NAV_TRAFF_COLL_T": 60.0}
    r_hv = tr.geometry(drone(limits=lim_hor_gt_ver), ac_mid_alt, lim_hor_gt_ver)
    assert r_hv["px4_acts"] is True
    assert r_hv["tier"] == "warning"


def test_missing_kinematics_fail_closed_and_unknown_altitude_coaltitude():
    d_high = drone(alt_m=1500.0)
    lat150, lon150 = tr._offset(LAT, LON, 150.0, 0.0)
    # 150 m away, same altitude, missing heading & speed -> warning
    r_close = tr.geometry(d_high, {"icao": "unk001", "lat": lat150, "lon": lon150, "alt_m": 1500.0,
                                   "heading_deg": None, "ground_speed_mps": None})
    assert r_close["tier"] == "warning"
    assert r_close["px4_acts"] is False

    # 750 m away (between 1x and 2x A_HOR), missing heading -> caution
    lat750, lon750 = tr._offset(LAT, LON, 750.0, 0.0)
    r_mid = tr.geometry(d_high, {"icao": "unk002", "lat": lat750, "lon": lon750, "alt_m": 1500.0,
                                 "heading_deg": None, "ground_speed_mps": 40.0})
    assert r_mid["tier"] == "caution"

    # Unknown altitude (None) at drone alt 1500 m MSL -> treated as co-altitude (0.0 rel_alt_m, never 0 m MSL)
    r_no_alt = tr.geometry(d_high, {"icao": "unk003", "lat": lat150, "lon": lon150, "alt_m": None,
                                    "heading_deg": 180.0, "ground_speed_mps": 50.0})
    assert r_no_alt["rel_alt_m"] == 0.0
    assert r_no_alt["tier"] == "warning"

    # Hovering helicopter (gs=0.0) inside 1x separation volume -> warning, outside 2x -> advisory
    r_hover = tr.geometry(d_high, {"icao": "hov001", "lat": lat150, "lon": lon150, "alt_m": 1500.0,
                                   "heading_deg": 90.0, "ground_speed_mps": 0.0})
    assert r_hover["tier"] == "warning"


def test_clear_and_reinject_same_icao_realerts_and_nan_rejected():
    clk = Clock(1000.0)
    alerts = []
    drones = {"drone1": drone()}
    svc = tr.TrafficService(lambda: drones, alert_fn=lambda n, c: alerts.append((n, c["icao"], c["tier"])),
                            base_url="off", clock=clk)
    svc.inject({"drone": "drone1", "north_m": 200.0, "heading_deg": 180.0, "speed_mps": 50.0, "icao": "~f00007"}, drones)
    svc.tick()
    assert alerts == [("drone1", "~f00007", "warning")]
    # Clear and immediately re-inject the same ICAO without an intermediate tick: must still alert on the new track
    assert svc.clear_inject("~f00007") == 1
    svc.inject({"drone": "drone1", "north_m": 200.0, "heading_deg": 180.0, "speed_mps": 50.0, "icao": "~f00007"}, drones)
    svc.tick()
    assert len(alerts) == 2

    with pytest.raises(ValueError):
        svc.inject({"drone": "drone1", "north_m": float("nan")}, drones)


def test_failed_avoidance_ok_false_unanswered_and_abort_tries_land(api, tmp_path):
    import flights

    f, c, _ = api
    hdr = {"Authorization": "Bearer tr"}

    # 1. return_home refused -> traffic_abort tries land and logs LAND ok=True
    f.states["drone2"].update(arming_state="ARMED", nav_state="OFFBOARD")
    f.fail.add("return_to_launch")
    c.app.state.traffic.alert_fn("drone2", {"icao": "a1b2c3", "callsign": "N1", "tier": "warning",
                                            "range_m": 400.0, "rel_alt_m": 10.0, "ttc_s": 20.0})
    assert ("drone2", "land") in f.calls
    log1 = c.get("/api/v1/log", headers=hdr).json()
    av_land = next(e for e in log1 if e["command"] == "traffic_avoidance_triggered" and e["args"].get("icao") == "a1b2c3")
    assert av_land["ok"] is True and av_land["args"]["action"] == "LAND"

    # Both return_home and land refused -> ok=False
    f.states["drone2"].update(nav_state="OFFBOARD")
    f.fail.add("land")
    c.app.state.traffic.alert_fn("drone2", {"icao": "b2c3d4", "callsign": "N2", "tier": "warning",
                                            "range_m": 350.0, "rel_alt_m": 5.0, "ttc_s": 15.0})
    log2 = c.get("/api/v1/log", headers=hdr).json()
    av_both_fail = next(e for e in log2 if e["command"] == "traffic_avoidance_triggered" and e["args"].get("icao") == "b2c3d4")
    assert av_both_fail["ok"] is False

    # 2. drone_core NONE/failed event -> ok=False with reason in fleet_api + pilot alert, and unanswered in flight report
    fail_ev = {"icao": "feed01", "callsign": "N3", "range_m": 380.0, "rel_alt_m": 12.0,
               "prev_mode": "PATROL", "action": "NONE", "result": "failed", "reason": "RTL: denied; LAND: denied"}
    f.on_traffic_avoidance("drone2", fail_ev)
    log3 = c.get("/api/v1/log", headers=hdr).json()
    av_dc = next(e for e in log3 if e["command"] == "traffic_avoidance_triggered" and e["args"].get("icao") == "feed01")
    assert av_dc["ok"] is False
    assert "RTL: denied" in av_dc["message"]
    assert any(e["command"] == "traffic_avoidance_failed" and e["ok"] is False and e["drone"] == "drone2" for e in log3)

    samples = [
        {"t": 100.0, "agl": 0.0, "altitude": 300.0, "nav_state": "AUTO_TAKEOFF", "landing_state": "ON_GROUND", "arming_state": "ARMED"},
        {"t": 110.0, "agl": 30.0, "altitude": 330.0, "nav_state": "PATROL", "landing_state": "IN_AIR", "arming_state": "ARMED"},
        {"t": 140.0, "agl": 30.0, "altitude": 330.0, "nav_state": "PATROL", "landing_state": "IN_AIR", "arming_state": "ARMED"},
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
                            return {"online": True, "armed": True, "mode": mode, "landed_state": "IN_AIR",
                                    "position": {"north": 0.0, "east": 0.0, "altitude": 30.0}}
                        if step[0] == 3:
                            return {"online": True, "armed": True, "mode": "AUTO_RTL", "landed_state": "IN_AIR",
                                    "position": {"north": 0.0, "east": 0.0, "altitude": 30.0}}
                        return {"online": True, "armed": False, "mode": "AUTO_RTL", "landed_state": "LANDED",
                                "position": {"north": 0.0, "east": 0.0, "altitude": 0.0}}
                    if path.startswith("/api/v1/log"):
                        return [
                            {"time": "2026-07-15T18:00:03Z", "command": "job_end", "operator": "traffic",
                             "ok": True, "args": {}, "message": "patrol job stopped: traffic conflict"},
                            {"time": "2026-07-15T18:00:02Z", "command": "traffic_avoidance_triggered",
                             "operator": "traffic", "ok": True,
                             "args": {"icao": "~f00001", "action": "AUTO_RTL", "by": "fleet_api"},
                             "message": "drone left AUTO_LOITER for AUTO_RTL"},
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
        assert "fleet_api" in out_hover and "PX4 switched" not in out_hover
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

    # 1. x-ratelimit-reset as Unix epoch (> 1e9): subtract now -> 7200 s
    headers_box[0] = {"x-ratelimit-remaining": "0", "x-ratelimit-reset": str(int(clk.t) + 7200)}
    with caplog.at_level("WARNING", logger="fleet_api.traffic"):
        svc.tick()
    assert svc.backoff_until - clk.t == pytest.approx(7200.0)
    assert "retry in 7200 s" in caplog.text

    # 2. x-ratelimit-reset as 10 days (864000 s): capped at 24 h (86400 s) and logged
    caplog.clear()
    clk.t = svc.backoff_until + 1.0
    headers_box[0] = {"x-ratelimit-remaining": "0", "x-ratelimit-reset": str(10 * 86400)}
    with caplog.at_level("WARNING", logger="fleet_api.traffic"):
        svc.tick()
    assert svc.backoff_until - clk.t == pytest.approx(86400.0)
    assert "retry in 86400 s" in caplog.text


class FakeEventLockedRos:
    """Models roslibpy EventEmitterMixin + reactor lock behavior:
    emit() holds _event_lock while invoking handlers, and on()/advertise/service calls
    acquire the same lock."""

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


def test_tick_publish_and_traffic_in_do_not_deadlock_on_ros_event_lock():
    import threading
    import fleet as fleetmod

    clk = Clock(1000.0)
    ros = FakeEventLockedRos()
    rf = fleetmod.RosFleet("unused", 0)
    rf._ros = ros
    rf._subscribe_traffic("drone1")

    drones = {"drone1": drone()}
    svc = tr.TrafficService(lambda: drones, publish_fn=rf.publish_traffic, base_url="off", clock=clk)
    rf.on_traffic_in = svc.on_traffic_in
    svc.inject({"drone": "drone1", "north_m": 4000.0, "heading_deg": 180.0, "speed_mps": 40.0, "icao": "~f00011"}, drones)

    emit_holding = threading.Event()
    ros_entered = threading.Event()
    ros.on_emit_enter = lambda _ev: (emit_holding.set(), ros_entered.wait(0.3))
    ros.on_ros_call = lambda _op: (ros_entered.set(), emit_holding.wait(0.3))

    lat_in, lon_in = tr._offset(LAT, LON, 3000.0, 200.0)
    inbound = {"data": json.dumps({"aircraft": [{"icao": "a1b2c3", "lat": lat_in, "lon": lon_in, "alt_m": 320.0,
                                                 "heading_deg": 180.0, "ground_speed_mps": 50.0, "age_s": 0.1}]})}
    errs = []

    def run_tick():
        try:
            svc.tick()
        except BaseException as exc:
            errs.append(exc)

    def run_emit():
        try:
            ros.emit("/drone1/traffic_in", inbound)
        except BaseException as exc:
            errs.append(exc)

    t_tick = threading.Thread(target=run_tick, daemon=True)
    t_emit = threading.Thread(target=run_emit, daemon=True)
    t_tick.start()
    t_emit.start()
    t_tick.join(2.0)
    t_emit.join(2.0)

    assert not t_tick.is_alive() and not t_emit.is_alive(), "tick vs traffic_in deadlocked on _lock / _event_lock"
    assert errs == []
    assert any(m.get("op") == "publish" and m.get("topic") == "/drone1/traffic_feed" for m in ros.sent)
    assert any(a["icao"] == "a1b2c3" for a in svc.aircraft())

    # Up-front advertise at subscribe/discovery time means publish_traffic never needs advertise later
    ros2 = FakeEventLockedRos()
    rf2 = fleetmod.RosFleet("unused", 0)
    rf2._ros = ros2
    rf2._subscribe("drone1")
    rf2._subscribe_traffic("drone1")
    assert any(m.get("op") == "advertise" and m.get("topic") == "/drone1/traffic_feed" for m in ros2.sent)
    ros2.sent.clear()
    rf2.publish_traffic("drone1", {"t": 1000.0, "source": "inject", "feed_ok": True, "aircraft": []})
    assert [m.get("op") for m in ros2.sent] == ["publish"]


def test_tick_alert_fn_runs_outside_lock_without_deadlocking_traffic_in():
    import threading
    import fleet as fleetmod

    clk = Clock(1000.0)
    ros = FakeEventLockedRos()
    rf = fleetmod.RosFleet("unused", 0)
    rf._ros = ros
    rf._on_state("drone1", {"arming_state": "ARMED", "nav_state": "OFFBOARD", "latitude": LAT, "longitude": LON,
                            "altitude": 300.0, "global_position_valid": True, "local_z": -20.0})
    rf._subscribe_traffic("drone1")

    drones = {"drone1": drone()}
    alerts = []

    def on_alert(name, conflict):
        alerts.append((name, conflict["tier"]))
        fleetmod.COMMANDS["return_home"](rf, name, {})

    svc = tr.TrafficService(lambda: drones, publish_fn=None, alert_fn=on_alert, base_url="off", clock=clk)
    rf.on_traffic_in = svc.on_traffic_in
    svc.inject({"drone": "drone1", "north_m": 2000.0, "heading_deg": 180.0, "speed_mps": 50.0, "icao": "~f00012"}, drones)

    emit_holding = threading.Event()
    svc_entered = threading.Event()
    ros.on_emit_enter = lambda _ev: (emit_holding.set(), svc_entered.wait(0.3))
    ros.on_ros_call = lambda op: (svc_entered.set(), emit_holding.wait(0.3)) if op[0] == "service" else None

    lat_in, lon_in = tr._offset(LAT, LON, 3500.0, 100.0)
    inbound = {"data": json.dumps({"aircraft": [{"icao": "b2c3d4", "lat": lat_in, "lon": lon_in, "alt_m": 320.0,
                                                 "heading_deg": 180.0, "ground_speed_mps": 45.0, "age_s": 0.2}]})}
    errs = []

    def run_tick():
        try:
            svc.tick()
        except BaseException as exc:
            errs.append(exc)

    def run_emit():
        try:
            ros.emit("/drone1/traffic_in", inbound)
        except BaseException as exc:
            errs.append(exc)

    t_tick = threading.Thread(target=run_tick, daemon=True)
    t_emit = threading.Thread(target=run_emit, daemon=True)
    t_tick.start()
    t_emit.start()
    t_tick.join(2.0)
    t_emit.join(2.0)

    assert not t_tick.is_alive() and not t_emit.is_alive(), "tick alert_fn vs traffic_in deadlocked on _lock / _event_lock"
    assert errs == []
    assert alerts == [("drone1", "warning")]
    assert any(s.get("service") == "/drone1/return_to_launch" for s in ros.services)
    assert any(a["icao"] == "b2c3d4" for a in svc.aircraft())


def test_api_inject_and_avoidance_callback_never_deadlock_ros_event_lock(tmp_path):
    import threading
    import time
    import fleet as fleetmod

    ros = FakeEventLockedRos()
    rf = fleetmod.RosFleet("unused", 0)
    rf._flight_store = fleetmod.flightsmod.FlightStore(tmp_path / "flights")
    rf._ros = ros
    rf._on_state("drone2", {"arming_state": "ARMED", "nav_state": "PATROL", "latitude": LAT, "longitude": LON,
                            "altitude": 300.0, "global_position_valid": True, "local_z": -20.0})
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

    # 1. POST /api/v1/traffic/inject while traffic_in arrives under _event_lock
    emit_holding = threading.Event()
    ros_entered = threading.Event()
    ros.on_emit_enter = lambda ev: (emit_holding.set(), ros_entered.wait(0.3)) if ev == "/drone2/traffic_in" else None
    ros.on_ros_call = lambda _op: (ros_entered.set(), emit_holding.wait(0.3))

    lat_in, lon_in = tr._offset(LAT, LON, 4000.0, 0.0)
    inbound = {"data": json.dumps({"aircraft": [{"icao": "c3d4e5", "lat": lat_in, "lon": lon_in, "alt_m": 320.0,
                                                 "heading_deg": 180.0, "ground_speed_mps": 40.0, "age_s": 0.1}]})}
    resp_box, errs = [], []

    def run_inject():
        try:
            resp_box.append(c.post("/api/v1/traffic/inject",
                                   json={"drone": "drone2", "north_m": 2000.0, "heading_deg": 180.0, "speed_mps": 50.0},
                                   headers=hdr))
        except BaseException as exc:
            errs.append(exc)

    def run_emit():
        try:
            ros.emit("/drone2/traffic_in", inbound)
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

    assert not t_inj.is_alive() and not t_em.is_alive(), "inject endpoint deadlocked against traffic_in callback"
    assert errs == [] and resp_box and resp_box[0].status_code == 200

    # 2. /drone2/traffic_avoidance callback must not stall the reactor thread on plugin /stopped HTTP call
    assert c.post("/api/v1/drones/drone2/job", json={"plugin": "patrol", "args": {}}, headers=hdr).status_code == 200
    try:
        t0 = time.monotonic()
        ros.emit("/drone2/traffic_avoidance",
                 {"data": json.dumps({"icao": "d4e5f6", "callsign": "N9", "range_m": 410.0,
                                      "prev_mode": "PATROL", "action": "AUTO_RTL"})})
        elapsed = time.monotonic() - t0
        assert elapsed < 0.2, f"traffic_avoidance blocked reactor thread for {elapsed:.3f}s"
        assert stop_entered.wait(0.5)
        assert c.get("/api/v1/drones/drone2/job", headers=hdr).json() is None
    finally:
        stop_release.set()
