import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import daa_geometry as dg
import traffic_bridge as tb

STD_100M_HPA = dg.pressure_from_pressure_alt(100.0)  # SCALED_PRESSURE.press_abs at 100 m standard pressure altitude

# Synthetic ocean coordinates only (privacy red line).
OWN = {
    "lat": 0.0,
    "lon": 0.0,
    "valid": True,
    "own_hae_valid": True,
    "own_alt_hae_m": 100.0,
    "vn": 0.0,
    "ve": 0.0,
    "vd": 0.0,
}
M_PER_DEG = math.radians(1.0) * tb.EARTH_R


def ac_at(
    north_m,
    east_m,
    course_deg,
    alt_pressure_m=100.0,
    alt_hae_m=None,
    gs=60.0,
    icao="a1b2c3",
    age=0.8,
    source=tb.SOURCE_NETWORK_FEED,
    feed_name="adsb.lol",
    **kw,
):
    a = {
        "icao_address": tb.icao_to_int(icao) if icao else None,
        "icao": icao,
        "callsign": "N123AB",
        "source": source,
        "feed_name": feed_name,
        "lat": north_m / M_PER_DEG,
        "lon": east_m / M_PER_DEG,
        "alt_pressure_m": alt_pressure_m,
        "alt_hae_m": alt_hae_m,
        "course_deg": course_deg,
        "ground_speed_mps": gs,
        "vertical_rate_mps": 0.0,
        "baro_rate_mps": 0.0 if alt_pressure_m is not None else float("nan"),
        "geom_rate_mps": 0.0 if alt_hae_m is not None else float("nan"),
        "position_age_s": age,
        "extrapolated": False,
        "emitter_type": 1,
        "squawk": 1200,
        "squawk_valid": True,
    }
    a.update(kw)
    return a


def test_icao_parsing():
    assert tb.icao_to_int("a1b2c3") == 0xA1B2C3
    assert tb.icao_to_int("~00f001") == 0x00F001
    assert tb.icao_to_int("1a1b2c3d") == 0x1B2C3D  # low 24 bits
    assert tb.icao_to_int("~") is None
    assert tb.icao_to_int(True) is None


def test_aircraft_to_adsb_units_and_datums():
    # Barometric (pressure) target sends ADSB_ALTITUDE_TYPE_PRESSURE_QNH and true course in cdeg
    kw_baro = tb.aircraft_to_adsb(
        ac_at(1000.0, 0.0, 270.0, alt_pressure_m=152.4, alt_hae_m=180.0, baro_rate_mps=-1.5)
    )
    assert kw_baro["ICAO_address"] == 0xA1B2C3
    assert kw_baro["lat"] == int(round(1000.0 / M_PER_DEG * 1e7)) and kw_baro["lon"] == 0
    assert kw_baro["altitude"] == 152400
    assert kw_baro["altitude_type"] == tb.ADSB_ALTITUDE_TYPE_PRESSURE_QNH
    assert kw_baro["heading"] == 27000
    assert kw_baro["hor_velocity"] == 6000 and kw_baro["ver_velocity"] == -150
    assert kw_baro["callsign"] == b"N123AB\0\0\0" and kw_baro["squawk"] == 1200 and kw_baro["tslc"] == 1
    assert kw_baro["flags"] == tb.REQUIRED_FLAGS | tb.ADSB_FLAGS_VALID_CALLSIGN | tb.ADSB_FLAGS_VALID_SQUAWK

    # Geometric-only target sends ADSB_ALTITUDE_TYPE_GEOMETRIC with HAE
    kw_geom = tb.aircraft_to_adsb(
        ac_at(0.0, 0.0, 0.0, alt_pressure_m=None, alt_hae_m=210.5, squawk_valid=False, squawk=None, callsign="")
    )
    assert kw_geom["altitude_type"] == tb.ADSB_ALTITUDE_TYPE_GEOMETRIC
    assert kw_geom["altitude"] == 210500
    assert kw_geom["flags"] == tb.REQUIRED_FLAGS


def test_stale_or_incomplete_aircraft_not_sent():
    assert tb.aircraft_to_adsb(ac_at(0, 0, 0, age=10.5)) is None
    assert tb.aircraft_to_adsb(ac_at(0, 0, None)) is None
    assert tb.aircraft_to_adsb(ac_at(0, 0, 0, icao="", icao_address=None)) is None
    assert tb.aircraft_to_adsb(ac_at(0, 0, 0, alt_pressure_m=None, alt_hae_m=None)) is None


def test_onboard_adsb_roundtrip_and_typed_report_fields():
    kw_p = tb.aircraft_to_adsb(ac_at(500.0, -200.0, 90.0, alt_pressure_m=120.0, alt_hae_m=None))
    back_p = tb.adsb_msg_to_aircraft(kw_p)
    assert back_p["icao"] == "a1b2c3" and back_p["callsign"] == "N123AB"
    assert back_p["alt_pressure_m"] == pytest.approx(120.0) and back_p["alt_hae_m"] is None
    assert back_p["course_deg"] == 90.0 and back_p["ground_speed_mps"] == 60.0
    assert "alt_m" not in back_p and "alt_type" not in back_p

    fields = tb.dict_to_report_fields(back_p)
    assert fields["source"] == tb.SOURCE_ONBOARD_RECEIVER
    assert fields["alt_pressure_m"] == pytest.approx(120.0) and fields["alt_pressure_valid"] is True
    assert fields["alt_hae_m"] == 0.0 and fields["alt_hae_valid"] is False
    roundtrip = tb.report_msg_to_dict(SimpleNamespace(**fields))
    assert roundtrip["alt_pressure_m"] == pytest.approx(120.0) and roundtrip["alt_hae_m"] is None
    assert tb.adsb_msg_to_aircraft({"flags": 0}) is None


def test_report_fields_for_unknown_values_are_finite_flags_and_stay_unknown():
    """rosbridge's JSON parser rejects NaN (and then drops the rest of the connection): unknown is 0 + flag false."""
    ac = ac_at(0.0, 0.0, None, alt_pressure_m=None, alt_hae_m=None, gs=None, vertical_rate_mps=None,
               baro_rate_mps=float("nan"), geom_rate_mps=float("inf"))
    fields = tb.dict_to_report_fields(ac)
    json.dumps(fields, allow_nan=False)
    for key, flag in tb.REPORT_FLAGGED_FIELDS:
        assert fields[key] == 0.0 and fields[flag] is False, key
    back = tb.report_msg_to_dict(SimpleNamespace(**fields))
    for key, _ in tb.REPORT_FLAGGED_FIELDS:
        assert back[key] is None, key  # unknown, never 0
    # A known 0 stays 0.
    known = tb.report_msg_to_dict(SimpleNamespace(**tb.dict_to_report_fields(ac_at(0.0, 0.0, 0.0, vertical_rate_mps=0.0))))
    assert known["course_deg"] == 0.0 and known["vertical_rate_mps"] == 0.0
    # A dict without flags (older sender): NaN is still unknown.
    legacy = tb.report_msg_to_dict(ac_at(0.0, 0.0, float("nan"), alt_hae_m=float("nan")))
    assert legacy["course_deg"] is None and legacy["alt_hae_m"] is None and legacy["alt_pressure_m"] == 100.0


def test_feed_age_unknown_is_flagged_not_nan():
    b = tb.TrafficBridge()
    snap = b.onboard_feed_snapshot(now=10.0)
    assert snap["feed_age_s"] is None
    assert tb.value_and_flag(snap["feed_age_s"]) == (0.0, False)
    assert b.on_feed_msg({"source": "adsb.lol", "feed_ok": True, "feed_age_s": 0.0, "feed_age_valid": False,
                          "aircraft": []}, now=10.0)
    assert b.feeds["adsb.lol"]["feed_age_s"] is None
    assert b.on_feed_msg({"source": "adsb.lol", "feed_ok": True, "feed_age_s": 0.0, "feed_age_valid": True,
                          "aircraft": []}, now=10.0)
    assert b.feeds["adsb.lol"]["feed_age_s"] == 0.0


def test_drone_state_to_own_reads_ellipsoid_never_amsl():
    msg = SimpleNamespace(
        latitude=0.0,
        longitude=0.0,
        altitude=9999.0,           # AMSL must never be read
        altitude_ellipsoid=412.5,
        global_position_valid=True,
        velocity_x=1.0,
        velocity_y=-2.0,
        velocity_z=0.5,
    )
    own = tb.drone_state_to_own(msg)
    assert "alt_m" not in own and "altitude" not in own
    assert own["own_hae_valid"] is True and own["own_alt_hae_m"] == pytest.approx(412.5)


def test_scaled_pressure_conversion_and_surveillance_fallback():
    b = tb.TrafficBridge("drone1")
    # SENS_BARO_QNH no longer enters: own pressure altitude comes from the raw static pressure (SCALED_PRESSURE),
    # which PX4 v1.18's baro auto-calibration (SENS_BAR_AUTOCAL) does not shift.
    b.on_capabilities({"px4_params": {"SENS_BARO_QNH": 1030.0, "NAV_TRAFF_A_HOR": 610.0,
                                      "NAV_TRAFF_A_VER": 76.0, "NAV_TRAFF_COLL_T": 45.0}})
    b.on_own_state(OWN, now=100.0)
    # 100 m above a 1030 hPa sea level = 1018.03 hPa static = -38.2 m standard pressure altitude
    b.on_px4_pressure(1030.0 * (1.0 - 2.25577e-5 * 100.0) ** 5.25588, now=100.0)
    b.on_feed_msg(
        {
            "source": "adsb.lol",
            "feed_ok": True,
            "feed_age_s": 1.2,
            "aircraft": [ac_at(1500.0, 0.0, 180.0, alt_pressure_m=21.8, alt_hae_m=500.0)],
        },
        now=100.0,
    )
    st = b.evaluate_status(now=100.2)
    assert st["surveillance_ok"] is True and st["surveillance_problem"] == ""
    assert st["own_pressure_valid"] is True
    assert st["own_alt_pressure_m"] == pytest.approx(-38.2, abs=0.1)
    assert len(st["conflicts"]) == 1
    assert st["conflicts"][0]["alt_datum"] == "pressure"
    assert st["conflicts"][0]["rel_alt_m"] == pytest.approx(60.0, abs=0.2)
    assert st["conflicts"][0]["tier"] == "warning"

    # After > 3 s without MAVLink SCALED_PRESSURE, own pressure becomes invalid, surveillance_problem notes it,
    # and detection falls back to HAE cleanly while keeping surveillance_ok=True.
    st_fresh = b.evaluate_status(now=102.9)
    assert st_fresh["own_pressure_valid"] is True  # 1 Hz stream: one lost sample is tolerated
    b.on_own_state(OWN, now=103.5)
    b.on_feed_msg(
        {
            "source": "adsb.lol",
            "feed_ok": True,
            "feed_age_s": 1.0,
            "aircraft": [ac_at(1500.0, 0.0, 180.0, alt_pressure_m=21.8, alt_hae_m=157.2)],
        },
        now=103.5,
    )
    st_fallback = b.evaluate_status(now=103.6)
    assert st_fallback["own_pressure_valid"] is False
    assert st_fallback["own_hae_valid"] is True
    assert st_fallback["surveillance_ok"] is True
    assert "own pressure altitude unavailable" in st_fallback["surveillance_problem"]
    assert st_fallback["conflicts"][0]["alt_datum"] == "hae"
    assert st_fallback["conflicts"][0]["rel_alt_m"] == pytest.approx(57.2, abs=0.1)


def test_surveillance_health_failure_reasons():
    b = tb.TrafficBridge("drone1")
    # 1. No own state yet
    st0 = b.evaluate_status(now=10.0)
    assert st0["surveillance_ok"] is False and "own global position" in st0["surveillance_problem"]

    # 2. Position valid, both altitudes missing
    b.on_own_state({**OWN, "own_hae_valid": False, "own_alt_hae_m": None}, now=10.0)
    st1 = b.evaluate_status(now=10.1)
    assert st1["surveillance_ok"] is False and "altitudes unavailable" in st1["surveillance_problem"]

    # 3. Own HAE valid, no feed received yet
    b.on_own_state(OWN, now=10.2)
    b.on_px4_pressure(STD_100M_HPA, now=10.2)
    st2 = b.evaluate_status(now=10.3)
    assert st2["surveillance_ok"] is False and st2["surveillance_problem"] == "no traffic feed received"

    # 4. Feed rx > 5 s old -> reports "traffic feed 7.2 s old"
    b.on_feed_msg({"source": "adsb.lol", "feed_ok": True, "aircraft": []}, now=10.0)
    b.on_own_state(OWN, now=17.0)
    b.on_px4_pressure(STD_100M_HPA, now=17.0)
    st3 = b.evaluate_status(now=17.2)
    assert st3["surveillance_ok"] is False and st3["surveillance_problem"] == "traffic feed 7.2 s old"


def test_empty_cloud_feed_does_not_wipe_injected_track_and_echo_suppressed():
    b = tb.TrafficBridge("drone1")
    b.on_own_state(OWN, now=10.0)
    b.on_px4_pressure(STD_100M_HPA, now=10.0)
    b.on_feed_msg(
        {"source": "inject", "feed_ok": False, "aircraft": [ac_at(2000.0, 0.0, 180.0, icao="~00f022", source=tb.SOURCE_INJECTED, feed_name="inject")]},
        now=10.0,
    )
    b.on_feed_msg({"source": "adsb.lol", "feed_ok": False, "aircraft": []}, now=10.5)
    assert [a["icao"] for a in b.feed_aircraft(now=11.0)] == ["00f022"]

    sent = b.adsb_to_send(now=11.0)
    assert len(sent) == 1
    assert b.on_onboard_adsb(sent[0], now=11.2) is None           # PX4 echo suppressed
    assert b.onboard_feed_snapshot(now=11.3)["aircraft"] == []
    assert b.on_onboard_adsb(sent[0], now=20.0) is not None       # accepted after echo window


def test_bridge_sends_extrapolated_lat_lon_with_honest_tslc():
    b = tb.TrafficBridge("drone1")
    raw_ac = ac_at(3000.0, 0.0, 180.0, gs=60.0, age=5.0, icao="a1b2c3", extrapolated=False)
    b.on_feed_msg({"source": "adsb.lol", "feed_ok": True, "aircraft": [raw_ac]}, now=100.0)
    sent0 = b.adsb_to_send(now=100.0)
    assert len(sent0) == 1
    assert (sent0[0]["lat"] * 1e-7) * M_PER_DEG == pytest.approx(2700.0, abs=5.0)
    assert sent0[0]["tslc"] == 5

    sent1 = b.adsb_to_send(now=101.0)
    assert len(sent1) == 1
    assert (sent1[0]["lat"] * 1e-7) * M_PER_DEG == pytest.approx(2640.0, abs=5.0)
    assert sent1[0]["tslc"] == 6


def test_px4_feed_ok_false_after_3s_silence():
    b = tb.TrafficBridge("drone1")
    assert b.onboard_feed_snapshot(now=10.0)["px4_feed_ok"] is False

    b.on_px4_rx(now=10.0)
    assert b.onboard_feed_snapshot(now=12.9)["px4_feed_ok"] is True
    assert b.onboard_feed_snapshot(now=13.1)["px4_feed_ok"] is False

    b.on_px4_pressure(STD_100M_HPA, now=15.0)
    assert b.onboard_feed_snapshot(now=17.5)["px4_feed_ok"] is True
    assert b.onboard_feed_snapshot(now=18.2)["px4_feed_ok"] is False


def test_golden_vectors_through_traffic_bridge():
    """Run shared golden vectors through `TrafficBridge.evaluate_status`."""
    import json

    spec = json.loads((Path(__file__).resolve().parent / "test" / "daa_vectors.json").read_text(encoding="utf-8"))
    for vec in spec["vectors"]:
        b = tb.TrafficBridge("drone1")
        b.on_capabilities({"px4_params": spec["thresholds"]})
        own_in = dict(vec["own"])
        own_state = {
            "lat": own_in["lat"],
            "lon": own_in["lon"],
            "valid": True,
            "own_hae_valid": own_in.get("own_hae_valid", True),
            "own_alt_hae_m": own_in.get("own_alt_hae_m"),
            "vn": own_in.get("vn", 0.0),
            "ve": own_in.get("ve", 0.0),
            "vd": own_in.get("vd", 0.0),
        }
        b.on_own_state(own_state, now=50.0)
        if own_in.get("own_pressure_valid", True) and own_in.get("own_alt_pressure_m") is not None:
            b.on_px4_pressure(dg.pressure_from_pressure_alt(own_in["own_alt_pressure_m"]), now=50.0)

        ac_in = dict(vec["aircraft"])
        lat, lon = dg.latlon_offset(own_in["lat"], own_in["lon"], ac_in.pop("north_m"), ac_in.pop("east_m"))
        rep = ac_at(
            0.0,
            0.0,
            ac_in.get("course_deg"),
            alt_pressure_m=ac_in.get("alt_pressure_m"),
            alt_hae_m=ac_in.get("alt_hae_m"),
            gs=ac_in.get("ground_speed_mps"),
            icao=ac_in["icao"],
            age=0.0,
            lat=lat,
            lon=lon,
        )
        b.on_feed_msg({"source": "inject", "feed_ok": True, "aircraft": [rep]}, now=50.0)
        st = b.evaluate_status(now=50.0)
        assert len(st["conflicts"]) == 1, vec["id"]
        got = st["conflicts"][0]
        exp = vec["expected"]
        assert got["tier"] == exp["tier"], f"{vec['id']}: {got}"
        assert got["alt_datum"] == exp["alt_datum"], f"{vec['id']}: {got}"
        assert got["kinematics_assumed"] is exp["kinematics_assumed"], f"{vec['id']}: {got}"
