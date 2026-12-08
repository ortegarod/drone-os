import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import traffic_bridge as tb

# Synthetic ocean coordinates only (privacy red line).
OWN = {"lat": 0.0, "lon": 0.0, "alt_m": 30.0, "vn": 0.0, "ve": 0.0, "vd": 0.0}
M_PER_DEG = math.radians(1.0) * tb.EARTH_R


def ac_at(north_m, east_m, heading_deg, alt_m=30.0, gs=45.0, icao="a1b2c3", age=0.8, **kw):
    a = {"icao": icao, "callsign": "N123AB", "lat": north_m / M_PER_DEG, "lon": east_m / M_PER_DEG,
         "alt_m": alt_m, "alt_type": "geometric", "heading_deg": heading_deg, "ground_speed_mps": gs,
         "vertical_rate_mps": 0.0, "squawk": 1200, "emitter_type": 1, "age_s": age, "tier": "warning"}
    a.update(kw)
    return a


def test_icao_parsing():
    assert tb.icao_to_int("a1b2c3") == 0xA1B2C3
    assert tb.icao_to_int("~00f001") == 0x00F001
    assert tb.icao_to_int("1a1b2c3d") == 0x1B2C3D  # low 24 bits
    assert tb.icao_to_int("~") is None


def test_aircraft_to_adsb_units_match_px4_receiver():
    # mavlink_receiver.cpp:2508-2515: lat/lon 1e7, altitude mm, heading cdeg, velocities cm/s
    kw = tb.aircraft_to_adsb(ac_at(1000.0, 0.0, 270.0, alt_m=152.4, vertical_rate_mps=-1.5))
    assert kw["ICAO_address"] == 0xA1B2C3
    assert kw["lat"] == int(round(1000.0 / M_PER_DEG * 1e7)) and kw["lon"] == 0
    assert kw["altitude"] == 152400
    assert kw["heading"] == 27000
    assert kw["hor_velocity"] == 4500 and kw["ver_velocity"] == -150
    assert kw["altitude_type"] == tb.ADSB_ALTITUDE_TYPE_GEOMETRIC
    assert kw["callsign"] == b"N123AB\0\0\0" and kw["squawk"] == 1200 and kw["tslc"] == 1
    assert kw["flags"] == tb.REQUIRED_FLAGS | tb.ADSB_FLAGS_VALID_CALLSIGN | tb.ADSB_FLAGS_VALID_SQUAWK
    baro = tb.aircraft_to_adsb(ac_at(0, 0, 0, alt_type="baro", squawk=None, callsign=""))
    assert baro["altitude_type"] == tb.ADSB_ALTITUDE_TYPE_PRESSURE_QNH
    assert baro["flags"] == tb.REQUIRED_FLAGS


def test_stale_or_incomplete_aircraft_not_sent():
    assert tb.aircraft_to_adsb(ac_at(0, 0, 0, age=10.5)) is None
    assert tb.aircraft_to_adsb(ac_at(0, 0, None)) is None
    assert tb.aircraft_to_adsb(ac_at(0, 0, 0, icao="")) is None


def test_onboard_adsb_roundtrip():
    kw = tb.aircraft_to_adsb(ac_at(500.0, -200.0, 90.0, alt_m=120.0))
    back = tb.adsb_msg_to_aircraft(kw)
    assert back["icao"] == "a1b2c3" and back["callsign"] == "N123AB"
    assert abs(back["alt_m"] - 120.0) < 1e-6 and back["heading_deg"] == 90.0 and back["ground_speed_mps"] == 45.0
    assert tb.adsb_msg_to_aircraft({"flags": 0}) is None


def test_head_on_conflict_inside_params():
    params = {"NAV_TRAFF_A_HOR": 500.0, "NAV_TRAFF_A_VER": 100.0, "NAV_TRAFF_COLL_T": 60}
    a = tb.assess_conflict(OWN, ac_at(2000.0, 0.0, 180.0), params)  # 2 km north, flying south at us
    assert a["conflict"] and a["range_m"] == 2000.0 and a["crosstrack_m"] < 1.0
    assert 44.0 < a["ttc_s"] < 45.0


def test_no_conflict_cases():
    params = {"NAV_TRAFF_A_HOR": 500.0, "NAV_TRAFF_A_VER": 100.0, "NAV_TRAFF_COLL_T": 60}
    assert not tb.assess_conflict(OWN, ac_at(2000.0, 0.0, 0.0), params)["conflict"]         # flying away
    assert not tb.assess_conflict(OWN, ac_at(2000.0, 0.0, 180.0, alt_m=250.0), params)["conflict"]  # 220 m above
    assert not tb.assess_conflict(OWN, ac_at(2000.0, 900.0, 180.0), params)["conflict"]     # 900 m crosstrack
    assert not tb.assess_conflict(OWN, ac_at(5000.0, 0.0, 180.0), params)["conflict"]       # ttc 111 s > 60


def test_bridge_new_event_once_per_episode_and_feed_staleness():
    b = tb.TrafficBridge("drone1")
    b.on_capabilities({"px4_params": {"NAV_TRAFF_A_HOR": 500.0, "NAV_TRAFF_A_VER": 100.0, "NAV_TRAFF_COLL_T": 60}})
    b.on_own_state(OWN)
    feed = {"t": 1.0, "source": "inject", "feed_ok": True, "aircraft": [ac_at(2000.0, 0.0, 180.0, icao="~00f001")]}
    assert b.on_feed(json.dumps(feed), now=100.0)
    ev = b.evaluate(now=100.5)
    assert len(ev) == 1 and ev[0]["icao"] == "00f001" and ev[0]["source"] == "feed"
    assert b.evaluate(now=101.0) == []                 # still in conflict: no duplicate
    assert len(b.adsb_to_send(now=101.0)) == 1
    assert b.adsb_to_send(now=106.0) == []             # feed stale after 5 s
    assert b.evaluate(now=106.0) == []                 # conflict cleared
    b.on_feed(json.dumps(feed), now=107.0)
    assert len(b.evaluate(now=107.1)) == 1             # new episode


def test_empty_cloud_feed_does_not_wipe_injected_track():
    b = tb.TrafficBridge("drone1")
    b.on_feed(json.dumps({"t": 1.0, "source": "inject", "aircraft": [ac_at(2000.0, 0.0, 180.0, icao="~00f001")]}), now=10.0)
    b.on_feed(json.dumps({"t": 1.0, "source": "adsb.lol", "feed_ok": False, "aircraft": []}), now=10.5)
    assert [a["icao"] for a in b.feed_aircraft(now=11.0)] == ["~00f001"]
    b.on_feed(json.dumps({"t": 2.0, "source": "inject", "aircraft": []}), now=12.0)
    assert b.feed_aircraft(now=12.1) == []


def test_px4_echo_of_sent_traffic_is_not_onboard():
    b = tb.TrafficBridge("drone1")
    b.on_feed(json.dumps({"t": 1.0, "source": "inject", "aircraft": [ac_at(2000.0, 0.0, 180.0, icao="~00f022")]}), now=10.0)
    sent = b.adsb_to_send(now=10.2)
    assert len(sent) == 1
    assert b.on_onboard_adsb(sent[0], now=10.3) is None          # PX4 retranslation of our own message
    assert b.traffic_in_payload(wall=5.0, now=10.4)["aircraft"] == []
    assert b.on_onboard_adsb(sent[0], now=20.0) is not None      # same ICAO long after we stopped sending = real


def test_traffic_in_from_onboard_receiver():
    b = tb.TrafficBridge("drone1")
    kw = tb.aircraft_to_adsb(ac_at(800.0, 0.0, 180.0, icao="abcdef"))
    b.on_onboard_adsb(kw, now=10.0)
    p = b.traffic_in_payload(wall=5.0, now=11.0)
    assert p["source"] == "onboard" and len(p["aircraft"]) == 1 and p["aircraft"][0]["icao"] == "abcdef"
    assert b.traffic_in_payload(wall=5.0, now=30.0)["aircraft"] == []


def test_bridge_sends_extrapolated_lat_lon_with_honest_tslc():
    import pytest

    b = tb.TrafficBridge("drone1")
    assert not hasattr(b, "drone")
    raw_ac = ac_at(3000.0, 0.0, 180.0, gs=60.0, age=5.0, icao="a1b2c3", source="adsb.lol")
    b.on_feed(json.dumps({"t": 1000.0, "source": "adsb.lol", "feed_ok": True, "aircraft": [raw_ac]}), now=100.0)
    assert "feed_ok" not in b.feeds["adsb.lol"]
    sent0 = b.adsb_to_send(now=100.0)
    assert len(sent0) == 1
    assert (sent0[0]["lat"] * 1e-7) * M_PER_DEG == pytest.approx(2700.0, abs=5.0)
    assert sent0[0]["tslc"] == 5

    sent1 = b.adsb_to_send(now=101.0)
    assert len(sent1) == 1
    assert (sent1[0]["lat"] * 1e-7) * M_PER_DEG == pytest.approx(2640.0, abs=5.0)
    assert sent1[0]["tslc"] == 6


def test_bridge_missing_kinematics_and_unknown_altitude_fail_closed():
    params = {"NAV_TRAFF_A_HOR": 500.0, "NAV_TRAFF_A_VER": 100.0, "NAV_TRAFF_COLL_T": 60}
    own_high = {**OWN, "alt_m": 1500.0}
    # Missing heading/speed within 1x limits -> conflict
    c_close = tb.assess_conflict(own_high, ac_at(150.0, 0.0, None, alt_m=1500.0, gs=None), params)
    assert c_close["conflict"] is True
    # Missing heading/speed outside 1x A_HOR -> no action-level conflict
    c_far = tb.assess_conflict(own_high, ac_at(700.0, 0.0, None, alt_m=1500.0, gs=None), params)
    assert c_far["conflict"] is False
    # Unknown altitude -> treated co-altitude (0.0 rel_alt_m, never 0 m MSL)
    c_no_alt = tb.assess_conflict(own_high, ac_at(150.0, 0.0, 180.0, alt_m=None, gs=45.0), params)
    assert c_no_alt["rel_alt_m"] == 0.0 and c_no_alt["conflict"] is True
    # Hovering aircraft (gs=0.0) within 1x limits -> conflict
    c_hov = tb.assess_conflict(own_high, ac_at(150.0, 0.0, 90.0, alt_m=1500.0, gs=0.0), params)
    assert c_hov["conflict"] is True
