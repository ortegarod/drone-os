"""Unit tests for shared DAA geometry and golden vectors."""

import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import daa_geometry as dg


VECTORS_PATH = Path(__file__).resolve().parent / "test" / "daa_vectors.json"


def test_golden_vectors():
    spec = json.loads(VECTORS_PATH.read_text(encoding="utf-8"))
    limits = spec["thresholds"]

    for pc in spec["pressure_conversions"]:
        got = dg.pressure_alt_from_baro_alt(pc["baro_alt_m"], pc["qnh_hpa"])
        assert got == pytest.approx(pc["expected_pressure_alt_m"], abs=pc["tol_m"]), pc["id"]
        # Same answer from the static pressure a QNH-referenced baro altitude stands for (the SCALED_PRESSURE path).
        static_hpa = pc["qnh_hpa"] * (1.0 - 2.25577e-5 * pc["baro_alt_m"]) ** 5.25588
        assert dg.pressure_alt_from_pressure(static_hpa) == pytest.approx(pc["expected_pressure_alt_m"], abs=pc["tol_m"])

    for vec in spec["vectors"]:
        own = dict(vec["own"])
        ac_in = dict(vec["aircraft"])
        lat, lon = dg.latlon_offset(own["lat"], own["lon"], ac_in.pop("north_m"), ac_in.pop("east_m"))
        ac_in["lat"] = lat
        ac_in["lon"] = lon
        res = dg.evaluate_aircraft(own, ac_in, limits)
        assert res is not None, vec["id"]
        exp = vec["expected"]
        assert res["tier"] == exp["tier"], f"{vec['id']}: got {res}"
        assert res["alt_datum"] == exp["alt_datum"], f"{vec['id']}: got {res}"
        assert res["kinematics_assumed"] is exp["kinematics_assumed"], f"{vec['id']}: got {res}"
        if exp["rel_alt_m"] is None:
            assert res["rel_alt_m"] is None, vec["id"]
        else:
            assert res["rel_alt_m"] == pytest.approx(exp["rel_alt_m"], abs=exp.get("rel_alt_tol_m", 0.1)), vec["id"]
        if "time_to_loss_of_wc_s" in exp:
            if exp["time_to_loss_of_wc_s"] is None:
                assert res["time_to_loss_of_wc_s"] is None, vec["id"]
            else:
                assert res["time_to_loss_of_wc_s"] == pytest.approx(
                    exp["time_to_loss_of_wc_s"], abs=exp.get("time_tol_s", 0.2)
                ), vec["id"]
        if "hmd_m" in exp:
            assert res["hmd_m"] == pytest.approx(exp["hmd_m"], abs=0.5), vec["id"]
        if "t_cpa_s" in exp:
            assert res["t_cpa_s"] == pytest.approx(exp["t_cpa_s"], abs=0.2), vec["id"]


def test_never_uses_amsl_altitude_field():
    # Feed distinct AMSL (altitude / alt_m = 9999 m), HAE (400 m), and pressure (120 m) on ownship:
    # pressure wins when aircraft has pressure; HAE wins when only HAE is present; AMSL is never read.
    own = {
        "lat": 0.0,
        "lon": 0.0,
        "altitude": 9999.0,
        "alt_m": 9999.0,
        "own_alt_pressure_m": 120.0,
        "own_pressure_valid": True,
        "own_alt_hae_m": 400.0,
        "own_hae_valid": True,
    }
    lat, lon = dg.latlon_offset(0.0, 0.0, 500.0, 0.0)
    r_p = dg.evaluate_aircraft(own, {"icao": "p1", "lat": lat, "lon": lon, "alt_pressure_m": 150.0, "alt_hae_m": 600.0,
                                     "course_deg": 180.0, "ground_speed_mps": 50.0})
    assert r_p["alt_datum"] == "pressure" and r_p["rel_alt_m"] == pytest.approx(30.0, abs=0.1)

    r_h = dg.evaluate_aircraft(own, {"icao": "h1", "lat": lat, "lon": lon, "alt_pressure_m": None, "alt_hae_m": 445.0,
                                     "course_deg": 180.0, "ground_speed_mps": 50.0})
    assert r_h["alt_datum"] == "hae" and r_h["rel_alt_m"] == pytest.approx(45.0, abs=0.1)

    own_neither = {**own, "own_pressure_valid": False, "own_hae_valid": False}
    r_u = dg.evaluate_aircraft(own_neither, {"icao": "u1", "lat": lat, "lon": lon, "alt_pressure_m": 150.0,
                                             "alt_hae_m": 445.0, "course_deg": 180.0, "ground_speed_mps": 50.0})
    assert r_u["alt_datum"] == "unknown" and r_u["rel_alt_m"] is None and r_u["tier"] == "warning"


def test_pressure_alt_from_pressure_round_trip():
    assert dg.pressure_alt_from_pressure(dg.STD_PRESSURE_HPA) == pytest.approx(0.0, abs=1e-6)
    for h in (-300.0, 0.0, 120.0, 3000.0):
        assert dg.pressure_alt_from_pressure(dg.pressure_from_pressure_alt(h)) == pytest.approx(h, abs=1e-3)
    assert dg.pressure_alt_from_pressure(None) is None
    assert dg.pressure_alt_from_pressure(0.0) is None
    assert dg.pressure_alt_from_pressure(float("nan")) is None
