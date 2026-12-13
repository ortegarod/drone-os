"""SORA 2.5 contingency-volume geofence margin, flight-area geometry, wire payload, command checks, and pre-flight rules."""

import json
import math
import os
import time
from pathlib import Path

os.environ["FLEET_API_NO_AUTOSTART"] = "1"

import pytest
from fastapi.testclient import TestClient

import app as appmod
import geofence as geomod
import preflight as preflightmod
from test_app import SITE, FakeFleet, FakePlugins, _ll, _square
from test_preflight import PARAMS

ADMIN = {"Authorization": "Bearer tr"}
PILOT = {"Authorization": "Bearer ta"}

RELEASE_PINS = {
    "MPC_XY_VEL_MAX": {"max": 8},
    "MPC_ACC_HOR": 3,
    "MPC_JERK_AUTO": 4,
    "MPC_Z_VEL_MAX_UP": {"max": 3},
    "MPC_ACC_DOWN_MAX": 3,
}

ZERO_OVERSPEED_MARGIN = {
    "reaction_time_s": 1.0,
    "gnss_error_m": 3.0,
    "position_hold_error_m": 3.0,
    "map_error_m": 1.0,
    "altitude_error_m": 1.0,
    "overspeed_mps": 0.0,
    "climb_overspeed_mps": 0.0,
}


def _make_site_app(tmp_path, *, drone_names=("drone1", "drone2"), live_params=None):
    f = FakeFleet()
    f.plugins = FakePlugins()
    f.states = {k: v for k, v in f.states.items() if k in drone_names}
    f.online = {k: True for k in drone_names}
    if "drone3" in drone_names and "drone3" not in f.states:
        f.states["drone3"] = {
            "arming_state": "DISARMED",
            "nav_state": "AUTO_LOITER",
            "landing_state": "ON_GROUND",
            "local_x": -2.0,
            "local_y": 3.0,
            "local_z": 0.0,
            "battery_remaining": 0.9,
            "can_arm": True,
        }
    for n in drone_names:
        lat, lon = geomod.to_latlon(SITE, f.states[n]["local_x"], f.states[n]["local_y"])
        f.states[n].update(
            latitude=lat,
            longitude=lon,
            altitude=400.0,
            arming_state="DISARMED",
            global_position_valid=True,
            home_position_valid=True,
            gps_fix_type="3D",
            gps_satellites_used=12,
            gps_hdop=0.7,
            battery_remaining=0.9,
            battery_time_remaining=1080.0,
            can_arm=True,
        )
    f.caps = {}
    for n in drone_names:
        p = dict(PARAMS)
        if live_params and n in live_params:
            p.update(live_params[n])
        elif live_params and not any(k in live_params for k in drone_names):
            p.update(live_params)
        f.caps[n] = {
            "px4_firmware_version": "1.18.0",
            "px4_git_sha": "99c40407ff",
            "drone_core_git_sha": "3e9825784c02",
            "px4_params": p,
            "onboard_logger_ok": True,
            "remote_id": {"status_ok": True, "error": "", "com_arm_odid": 2},
            "modes": [{"name": "PATROL", "nav_state": 23, "registered": True, "heartbeat_fresh": True,
                       "version": None, "daa_check_registered": True, "problem": ""}],
        }
    f.capabilities = lambda n: f.caps.get(n)
    f.lz_status = lambda n: {"registered": True, "registration_problem": "", "daa_check_registered": True,
                             "daa_check_problem": "", "pads_valid": True, "detector_ok": True}
    pushed = {}
    f.pushed_history = []

    def _pub(n, m):
        pushed[n] = m
        f.pushed_history.append((n, json.loads(json.dumps(m))))

    f.publish_geofence = _pub
    f.pushed = pushed
    f.geofence_status = lambda n: (
        {
            "hash": pushed[n]["hash"],
            "points": len((pushed[n]["fence"] or {}).get("inclusion") or [])
            + sum(len(x) for x in ((pushed[n]["fence"] or {}).get("exclusions") or [])),
            "rally_points": len((pushed[n]["fence"] or {}).get("rally_points") or []),
            "rtl_return_alt_m": (pushed[n]["fence"] or {}).get("rtl_return_alt_m"),
            "error": None,
        }
        if n in pushed
        else None
    )
    a = appmod.create_app(
        fleet=f,
        tokens={"tr": "alice", "ta": "bob"},
        log_path=tmp_path / "log.jsonl",
        control_path=tmp_path / "c.json",
        jobs_path=tmp_path / "j.json",
        admins="alice",
        plugins=FakePlugins.manifests,
        plugin_call=f.plugins,
        geofence_path=tmp_path / "fence.json",
    )
    a.state.traffic.enabled = False
    a.state.traffic.last_ok = time.time() + 3600
    return f, TestClient(a), a


def test_contingency_margins_sora_terms_zero_overspeed_and_release_manifest():
    # 1) Release pins + zero overspeed -> 31 m horizontal, 7 m vertical, every term and basis key reported
    m0 = geomod.contingency_margins(RELEASE_PINS, ZERO_OVERSPEED_MARGIN)
    assert m0["horizontal_m"] == 31
    assert m0["vertical_m"] == 7
    assert set(m0["terms"].keys()) == {
        "gnss_m",
        "position_hold_m",
        "map_m",
        "reaction_m",
        "stop_m",
        "altitude_error_m",
        "climb_m",
        "energy_m",
    }
    assert m0["terms"]["gnss_m"] == 3
    assert m0["terms"]["position_hold_m"] == 3
    assert m0["terms"]["map_m"] == 1
    assert m0["terms"]["reaction_m"] == pytest.approx(8.0)
    assert m0["terms"]["stop_m"] == pytest.approx(64.0 / 6.0 + 8.0 * 0.6, rel=1e-3)
    assert m0["terms"]["altitude_error_m"] == 1
    assert m0["terms"]["climb_m"] == pytest.approx(3.0 + 9.0 / 6.0 + 9.0 / 8.0, rel=1e-3)
    assert m0["terms"]["energy_m"] == pytest.approx(64.0 / (2.0 * geomod.G), rel=1e-3)
    assert m0["basis"] == {
        "v0_mps": 8,
        "MPC_XY_VEL_MAX": 8,
        "MPC_ACC_HOR": 3,
        "MPC_JERK_AUTO": 4,
        "w_mps": 3,
        "MPC_Z_VEL_MAX_UP": 3,
        "MPC_ACC_DOWN_MAX": 3,
        "reaction_time_s": 1,
        "gnss_error_m": 3,
        "position_hold_error_m": 3,
        "map_error_m": 1,
        "altitude_error_m": 1,
        "overspeed_mps": 0,
        "climb_overspeed_mps": 0,
    }

    # 2) Bundled release manifest -> 32 m horizontal, 8 m vertical (V0=8.2, w=3.5)
    repo = Path(__file__).resolve().parent.parent
    bundled = json.loads((repo / "config" / "bvlos_release.json").read_text(encoding="utf-8"))
    assert preflightmod.manifest_error(bundled) == ""
    mr = geomod.contingency_margins(bundled["px4_params"], bundled["fence_margin"])
    assert mr["horizontal_m"] == 32
    assert mr["vertical_m"] == 8
    assert mr["basis"]["v0_mps"] == pytest.approx(8.2)
    assert mr["basis"]["w_mps"] == pytest.approx(3.5)
    assert mr["terms"]["climb_m"] == pytest.approx(6.854, abs=1e-3)

    # 3) Trajectory jerk delay branch a/(2j) > HOLD_STOP_DELAY_S (0.6 s) and energy_m > climb_m branch
    m_jerk = geomod.contingency_margins(
        {"MPC_XY_VEL_MAX": 14, "MPC_ACC_HOR": 4, "MPC_JERK_AUTO": 2, "MPC_Z_VEL_MAX_UP": 1, "MPC_ACC_DOWN_MAX": 3},
        ZERO_OVERSPEED_MARGIN,
    )
    # a/(2j) = 4/4 = 1.0 > 0.6 -> stop_m = 196/8 + 14*1.0 = 38.5; h = 7 + 14 + 38.5 = 59.5 -> 60
    assert m_jerk["horizontal_m"] == 60
    # energy_m = 196 / (2*9.80665) = 9.993 > climb_m = 1 + 1/6 + 3/4 = 1.917 -> vertical = 1 + 9.993 -> 11
    assert m_jerk["vertical_m"] == 11

    # 4) Exact integer sum has no floating-point surprise upward
    m_exact = geomod.contingency_margins(
        {"MPC_XY_VEL_MAX": 6, "MPC_ACC_HOR": 3, "MPC_JERK_AUTO": 3, "MPC_Z_VEL_MAX_UP": 2, "MPC_ACC_DOWN_MAX": 2},
        {
            "reaction_time_s": 1.0,
            "gnss_error_m": 3.0,
            "position_hold_error_m": 3.0,
            "map_error_m": 0.4,
            "altitude_error_m": 1.0,
            "overspeed_mps": 0.0,
            "climb_overspeed_mps": 0.0,
        },
    )
    # h = 3 + 3 + 0.4 + 6 + (36/6 + 6*0.6) = 6.4 + 6 + 9.6 = 22.0 exact
    assert m_exact["horizontal_m"] == 22

    # 5) Missing or non-positive pin raises FenceError naming the parameter
    for param in ("MPC_XY_VEL_MAX", "MPC_ACC_HOR", "MPC_JERK_AUTO", "MPC_Z_VEL_MAX_UP", "MPC_ACC_DOWN_MAX"):
        missing_pins = {k: v for k, v in RELEASE_PINS.items() if k != param}
        with pytest.raises(geomod.FenceError, match=f"release manifest does not pin {param}: cannot size the fence margin"):
            geomod.contingency_margins(missing_pins, ZERO_OVERSPEED_MARGIN)
        zero_pins = {**RELEASE_PINS, param: 0}
        with pytest.raises(geomod.FenceError, match=f"release manifest does not pin {param}: cannot size the fence margin"):
            geomod.contingency_margins(zero_pins, ZERO_OVERSPEED_MARGIN)

    # 6) Extra non-numeric or negative key in fence_margin also rejected by contingency_margins
    with pytest.raises(geomod.FenceError, match="invalid fence_margin.extra"):
        geomod.contingency_margins(RELEASE_PINS, {**ZERO_OVERSPEED_MARGIN, "extra": -1})


def test_manifest_error_rejects_missing_or_invalid_fence_margin():
    repo = Path(__file__).resolve().parent.parent
    base = json.loads((repo / "config" / "bvlos_release.json").read_text(encoding="utf-8"))
    assert preflightmod.manifest_error(base) == ""

    no_fm = {k: v for k, v in base.items() if k != "fence_margin"}
    assert "fence_margin" in preflightmod.manifest_error(no_fm)

    assert preflightmod.manifest_error({**base, "fence_margin": None}) == "release manifest missing/unreadable: invalid fence_margin"

    for key in (
        "reaction_time_s",
        "gnss_error_m",
        "position_hold_error_m",
        "map_error_m",
        "altitude_error_m",
        "overspeed_mps",
        "climb_overspeed_mps",
    ):
        missing_k = {**base, "fence_margin": {k: v for k, v in base["fence_margin"].items() if k != key}}
        assert preflightmod.manifest_error(missing_k) == f"release manifest missing/unreadable: invalid fence_margin.{key}"

        neg_k = {**base, "fence_margin": {**base["fence_margin"], key: -0.1}}
        assert preflightmod.manifest_error(neg_k) == f"release manifest missing/unreadable: invalid fence_margin.{key}"

        bool_k = {**base, "fence_margin": {**base["fence_margin"], key: True}}
        assert preflightmod.manifest_error(bool_k) == f"release manifest missing/unreadable: invalid fence_margin.{key}"

    # reaction_time_s must be strictly > 0; zero overspeed is valid
    zero_rt = {**base, "fence_margin": {**base["fence_margin"], "reaction_time_s": 0.0}}
    assert preflightmod.manifest_error(zero_rt) == "release manifest missing/unreadable: invalid fence_margin.reaction_time_s"
    zero_os = {**base, "fence_margin": {**base["fence_margin"], "overspeed_mps": 0.0, "climb_overspeed_mps": 0.0}}
    assert preflightmod.manifest_error(zero_os) == ""


def test_flight_area_geometry_120m_240m_l_shape_exclusion_and_put_refusals(tmp_path):
    from shapely.geometry import Polygon

    _, c, _ = _make_site_app(tmp_path)

    # 1) 120 m and 240 m squares -> every vertex and every edge >= horizontal_m (32 m) inside boundary
    for half_m, expected_span in ((60, 56.0), (120, 176.0)):
        sq = _square(half_m)
        r = c.put("/api/v1/geofence", json={"inclusion": sq, "max_altitude_m": 50}, headers=ADMIN)
        assert r.status_code == 200, r.text
        f_sq = r.json()["fence"]
        h_m = f_sq["margin"]["horizontal_m"]
        assert h_m == 32
        b_ne = [geomod.to_ne(SITE, a, b) for a, b in sq]
        fa_ne = [geomod.to_ne(SITE, a, b) for a, b in f_sq["flight_area"]["inclusion"]]
        assert len(fa_ne) == 4
        n_span = max(v[0] for v in fa_ne) - min(v[0] for v in fa_ne)
        e_span = max(v[1] for v in fa_ne) - min(v[1] for v in fa_ne)
        assert abs(n_span - expected_span) < 0.5 and abs(e_span - expected_span) < 0.5
        assert Polygon(b_ne).contains(Polygon(fa_ne))
        assert Polygon(b_ne).exterior.distance(Polygon(fa_ne)) >= h_m
        for v in fa_ne:
            assert geomod.inside(v, b_ne)
            assert geomod.edge_distance(v, b_ne) >= h_m

    # 2) Non-convex L-shaped boundary -> every vertex and every edge >= horizontal_m inside boundary
    l_pts_ne = [(-100, -100), (100, -100), (100, 45), (45, 45), (45, 100), (-100, 100)]
    l_ll = [_ll(n, e) for n, e in l_pts_ne]
    r_l = c.put("/api/v1/geofence", json={"inclusion": l_ll, "max_altitude_m": 50}, headers=ADMIN)
    assert r_l.status_code == 200, r_l.text
    f_l = r_l.json()["fence"]
    h_m = f_l["margin"]["horizontal_m"]
    l_b_ne = [geomod.to_ne(SITE, a, b) for a, b in l_ll]
    l_fa_ne = [geomod.to_ne(SITE, a, b) for a, b in f_l["flight_area"]["inclusion"]]
    assert len(l_fa_ne) == 6
    assert Polygon(l_b_ne).contains(Polygon(l_fa_ne))
    assert Polygon(l_b_ne).exterior.distance(Polygon(l_fa_ne)) >= h_m

    # 3) Exclusion grows by >= horizontal_m (chord-safe, <= 8 segments per corner)
    raw_exc = _square(5, 50, 0)   # N=45..55, E=-5..5; grown by ~32.7 m -> N~12.3..87.7 (clear of Home)
    r_exc = c.put(
        "/api/v1/geofence",
        json={"inclusion": _square(130), "exclusions": [raw_exc], "max_altitude_m": 50},
        headers=ADMIN,
    )
    assert r_exc.status_code == 200, r_exc.text
    fa_exc_list = r_exc.json()["fence"]["flight_area"]["exclusions"]
    assert len(fa_exc_list) == 1
    assert 4 < len(fa_exc_list[0]) <= 36
    raw_exc_ne = [geomod.to_ne(SITE, a, b) for a, b in raw_exc]
    fa_exc_ne = [geomod.to_ne(SITE, a, b) for a, b in fa_exc_list[0]]
    assert Polygon(fa_exc_ne).exterior.distance(Polygon(raw_exc_ne)) >= h_m
    assert geomod.inside((20.0, 0.0), fa_exc_ne)  # 25 m outside raw exclusion is inside grown exclusion

    # 4) PUT refusals (422 with plain reasons):
    # - Property too small (50 m square < 2 * 32 m)
    r_small = c.put("/api/v1/geofence", json={"inclusion": _square(25), "max_altitude_m": 50}, headers=ADMIN)
    assert r_small.status_code == 422 and "too small" in r_small.json()["detail"].lower()

    # - Pinched property splitting into multiple polygons
    dumbbell = [_ll(n, e) for n, e in [
        (-100, -100), (-15, -100), (-15, -10), (15, -10), (15, -100), (100, -100),
        (100, 100), (15, 100), (15, 10), (-15, 10), (-15, 100), (-100, 100),
    ]]
    r_multi = c.put("/api/v1/geofence", json={"inclusion": dumbbell, "max_altitude_m": 50}, headers=ADMIN)
    assert r_multi.status_code == 422 and "polygon" in r_multi.json()["detail"].lower()

    # - Flight-area ceiling < 2 m or <= min_cruise_altitude_m
    r_low_ceil = c.put("/api/v1/geofence", json={"inclusion": _square(80), "max_altitude_m": 9}, headers=ADMIN)
    assert r_low_ceil.status_code == 422 and "2 m" in r_low_ceil.json()["detail"]
    r_floor_ceil = c.put(
        "/api/v1/geofence",
        json={"inclusion": _square(80), "max_altitude_m": 33, "min_cruise_altitude_m": 25},
        headers=ADMIN,
    )
    assert r_floor_ceil.status_code == 422 and "25" in r_floor_ceil.json()["detail"]

    # - Home inside boundary (12 m from South edge for drone2 at 0,0 / 13 m for drone1 at 1,2) -> 422 with REQ-05 text
    near_home = [_ll(n, e) for n, e in [(-12, -100), (120, -100), (120, 100), (-12, 100)]]
    r_home = c.put("/api/v1/geofence", json={"inclusion": near_home, "max_altitude_m": 50}, headers=ADMIN)
    assert r_home.status_code == 422
    assert "Home is" in r_home.json()["detail"]
    assert "from the property boundary; it must be at least 32 m inside (PX4 rejects a fence without Home)" in r_home.json()["detail"]

    # - Home outside raw exclusion but inside grown exclusion (raw exclusion at N=25..35 -> 24 m from drone1 Home at N=1)
    r_home_exc = c.put(
        "/api/v1/geofence",
        json={"inclusion": _square(120), "exclusions": [_square(5, 30, 2)], "max_altitude_m": 50},
        headers=ADMIN,
    )
    assert r_home_exc.status_code == 422 and "Home" in r_home_exc.json()["detail"] and "32 m" in r_home_exc.json()["detail"]

    # - Rally point inside boundary (70 m N in 80 m half-width square) but outside 48 m flight area -> 422
    rp_margin = _ll(70.0, 0.0)
    r_rp = c.put(
        "/api/v1/geofence",
        json={
            "inclusion": _square(80),
            "max_altitude_m": 50,
            "rally_points": [{"name": "EdgeSpot", "lat": rp_margin[0], "lon": rp_margin[1]}],
        },
        headers=ADMIN,
    )
    assert r_rp.status_code == 422 and "flight area" in r_rp.json()["detail"].lower()

    # - Exceeds 64 total PX4 fence vertices after growing exclusions
    four_excs = [_square(3, 48, -48), _square(3, 48, 48), _square(3, -48, 48), _square(3, -48, -48)]
    r_64 = c.put(
        "/api/v1/geofence",
        json={"inclusion": _square(140), "exclusions": four_excs, "max_altitude_m": 50},
        headers=ADMIN,
    )
    assert r_64.status_code == 422 and "64" in r_64.json()["detail"]


def test_fence_message_carries_flight_area_and_recomputes_when_manifest_basis_changes(tmp_path, monkeypatch):
    monkeypatch.setenv("DRONEOS_GIT_SHA", "abc1234def56")
    f, c, a = _make_site_app(tmp_path)
    rp = _ll(-20.0, 25.0)
    boundary = _square(90)
    r1 = c.put(
        "/api/v1/geofence",
        json={
            "inclusion": boundary,
            "max_altitude_m": 50,
            "min_cruise_altitude_m": 25,
            "rtl_return_alt_m": 30,
            "rally_points": [{"name": "R1", "lat": rp[0], "lon": rp[1], "alt_m": 0.0}],
        },
        headers=ADMIN,
    )
    assert r1.status_code == 200, r1.text
    gf1 = r1.json()
    assert gf1["fence"]["inclusion"] == [[round(lat, 7), round(lon, 7)] for lat, lon in boundary]
    assert gf1["fence"]["max_altitude_m"] == 50.0

    wire1 = f.pushed["drone1"]
    assert wire1["fence"]["inclusion"] == gf1["fence"]["flight_area"]["inclusion"]
    assert wire1["fence"]["inclusion"] != gf1["fence"]["inclusion"]
    assert wire1["fence"]["max_altitude_m"] == 42.0
    assert wire1["fence"]["min_cruise_altitude_m"] == 25.0
    assert wire1["fence"]["rtl_return_alt_m"] == 30.0
    assert wire1["fence"]["rally_points"][0]["name"] == "R1"
    h1 = wire1["hash"]

    # Stored file keeps boundary + audit margin, never trusted on reload
    disk = json.loads((tmp_path / "fence.json").read_text(encoding="utf-8"))
    assert disk["inclusion"] == gf1["fence"]["inclusion"]
    assert disk["margin"]["horizontal_m"] == 32
    assert "flight_area" not in disk

    # Freeze and update active manifest basis (MPC_XY_VEL_MAX 8 -> 10) WITHOUT re-PUTting the fence:
    # GET and push_fences recompute flight_area and emit a new hash.
    assert c.post("/api/v1/bvlos/freeze", headers=ADMIN).status_code == 200
    frozen = json.loads(a.state.gate.frozen_path.read_text(encoding="utf-8"))
    frozen["px4_params"]["MPC_XY_VEL_MAX"] = {"max": 10}
    a.state.gate.frozen_path.write_text(json.dumps(frozen), encoding="utf-8")

    gf2 = c.get("/api/v1/geofence", headers=PILOT).json()
    assert gf2["fence"]["margin"]["horizontal_m"] > 32
    assert gf2["drones"]["drone1"]["configured_hash"] != h1
    a.state.push_fences()
    assert f.pushed["drone1"]["hash"] == gf2["drones"]["drone1"]["configured_hash"]
    assert f.pushed["drone1"]["fence"]["inclusion"] == gf2["fence"]["flight_area"]["inclusion"]

    # If the active manifest lacks a motion-limit pin, the stored fence becomes invalid (fail closed).
    del frozen["px4_params"]["MPC_ACC_HOR"]
    a.state.gate.frozen_path.write_text(json.dumps(frozen), encoding="utf-8")
    gf_bad = c.get("/api/v1/geofence", headers=PILOT).json()
    assert gf_bad["fence"] is None
    assert "MPC_ACC_HOR" in gf_bad["error"]
    pf_bad = c.get("/api/v1/drones/drone1/preflight", headers=PILOT).json()
    gf_chk = next(x for x in pf_bad["checks"] if x["id"] == "geofence")
    assert gf_chk["ok"] is False and "MPC_ACC_HOR" in gf_chk["detail"]


def test_px4_block_from_release_manifest_pins():
    bundled = preflightmod._load_manifest_file(preflightmod.BUNDLED, "config/bvlos_release.json")
    assert geomod.px4_block(bundled) == {"GF_ACTION": 3, "RTL_TYPE": 0, "GF_MAX_VER_DIST_cleared": 50.0}
    # Exact ceiling pin, ranges for GF_ACTION / RTL_TYPE (not exact: left out), missing pins left out
    m = {"px4_params": {"GF_MAX_VER_DIST": 60, "GF_ACTION": {"min": 2, "max": 3}}}
    assert geomod.px4_block(m) == {"GF_MAX_VER_DIST_cleared": 60.0}
    assert geomod.px4_block({"px4_params": {"GF_ACTION": 2.5, "RTL_TYPE": True}}) == {}
    # Unreadable manifest: no block, the loader leaves PX4's values alone
    assert geomod.px4_block({"_error": "release manifest missing/unreadable"}) == {}
    assert geomod.px4_block(None) == {}


def test_fence_message_px4_block_follows_manifest_and_changes_hash(tmp_path, monkeypatch):
    monkeypatch.setenv("DRONEOS_GIT_SHA", "abc1234def56")
    f, c, a = _make_site_app(tmp_path)
    # No fence: the null message still carries the manifest's px4 block (cleared ceiling for the loader)
    a.state.push_fences(force=True)
    wire0 = f.pushed["drone1"]
    assert wire0["fence"] is None
    assert wire0["px4"] == {"GF_ACTION": 3, "RTL_TYPE": 0, "GF_MAX_VER_DIST_cleared": 50.0}
    r = c.put("/api/v1/geofence", json={"inclusion": _square(90), "max_altitude_m": 50, "rtl_return_alt_m": 30},
              headers=ADMIN)
    assert r.status_code == 200, r.text
    wire1 = f.pushed["drone1"]
    assert wire1["px4"] == {"GF_ACTION": 3, "RTL_TYPE": 0, "GF_MAX_VER_DIST_cleared": 50.0}
    h1 = wire1["hash"]
    n_pushed = len(f.pushed_history)

    # Only the GF_ACTION pin changes: new hash, re-sent without a forced push, and the loader re-applies it
    assert c.post("/api/v1/bvlos/freeze", headers=ADMIN).status_code == 200
    frozen = json.loads(a.state.gate.frozen_path.read_text(encoding="utf-8"))
    frozen["px4_params"]["GF_ACTION"] = 5
    del frozen["px4_params"]["RTL_TYPE"]
    a.state.gate.frozen_path.write_text(json.dumps(frozen), encoding="utf-8")
    a.state.push_fences()
    wire2 = f.pushed["drone1"]
    assert len(f.pushed_history) > n_pushed
    assert wire2["hash"] != h1
    assert wire2["fence"] == wire1["fence"]
    assert wire2["px4"] == {"GF_ACTION": 5, "GF_MAX_VER_DIST_cleared": 50.0}
    gf = c.get("/api/v1/geofence", headers=PILOT).json()
    assert gf["drones"]["drone1"]["configured_hash"] == wire2["hash"]
    assert gf["drones"]["drone1"]["onboard"] is True


def test_flight_area_and_hash_deterministic_across_0_1_and_3_online_drones(tmp_path):
    boundary = _square(90)
    results = []
    for label, names, live in (
        ("zero", (), None),
        ("one_slow", ("drone1",), {"drone1": {"MPC_XY_VEL_MAX": 5.0}}),
        (
            "three_mixed",
            ("drone1", "drone2", "drone3"),
            {"drone1": {"MPC_XY_VEL_MAX": 6.0}, "drone2": {"MPC_XY_VEL_MAX": 8.0}, "drone3": {"MPC_XY_VEL_MAX": 12.0}},
        ),
    ):
        sub = tmp_path / label
        sub.mkdir()
        _, c, _ = _make_site_app(sub, drone_names=names, live_params=live)
        r = c.put("/api/v1/geofence", json={"inclusion": boundary, "max_altitude_m": 50}, headers=ADMIN)
        assert r.status_code == 200, (label, r.text)
        results.append(r.json())

    fa0 = results[0]["fence"]["flight_area"]
    m0 = results[0]["fence"]["margin"]
    for res in results[1:]:
        assert res["fence"]["flight_area"] == fa0
        assert res["fence"]["margin"] == m0
    assert results[1]["drones"]["drone1"]["configured_hash"] == results[2]["drones"]["drone1"]["configured_hash"]
    assert results[2]["drones"]["drone1"]["configured_hash"] == results[2]["drones"]["drone3"]["configured_hash"]


def test_commands_checked_against_flight_area_with_exact_messages(tmp_path):
    f, c, _ = _make_site_app(tmp_path)
    # L-shaped boundary: raw reflex corner at (45, 45), flight-area reflex corner at ~(13, 13)
    l_pts_ne = [(-100, -100), (100, -100), (100, 45), (45, 45), (45, 100), (-100, 100)]
    r_put = c.put(
        "/api/v1/geofence",
        json={"inclusion": [_ll(n, e) for n, e in l_pts_ne], "max_altitude_m": 50},
        headers=ADMIN,
    )
    assert r_put.status_code == 200, r_put.text

    f.states["drone1"].update(arming_state="ARMED", local_x=0.0, local_y=0.0, local_z=-25.0, latitude=SITE[0], longitude=SITE[1])

    # 1) Target inside property boundary (N80 E0 < 100 m) but outside 68 m flight area -> 422 with REQ-07 message
    r_out = c.post("/api/v1/drones/drone1/goto", json={"north": 80, "east": 0, "altitude": 25}, headers=PILOT)
    assert r_out.status_code == 422
    assert r_out.json()["detail"] == (
        "refused: N80 E0 is outside the flight area (32 m inside the property boundary so the drone can stop in time)"
    )

    # 2) Path crossing outside L-shaped flight area between two valid flight-area points (-20, 60) -> (60, -20):
    #    midpoint (20, 20) is inside raw L-shape (< 45) but outside flight-area reflex corner (~13, 13) -> 422
    lat_s, lon_s = geomod.to_latlon(SITE, -20.0, 60.0)
    f.states["drone1"].update(local_x=-20.0, local_y=60.0, latitude=lat_s, longitude=lon_s)
    r_cross = c.post("/api/v1/drones/drone1/goto", json={"north": 60, "east": -20, "altitude": 25}, headers=PILOT)
    assert r_cross.status_code == 422
    assert "is outside the flight area (32 m inside the property boundary so the drone can stop in time) (on the way there)" in r_cross.json()["detail"]

    # 3) Altitude 46 m (below 50 m property ceiling, above 42 m flight-area ceiling) -> 422 with REQ-07 message
    f.states["drone1"].update(local_x=0.0, local_y=0.0, latitude=SITE[0], longitude=SITE[1])
    r_alt = c.post("/api/v1/drones/drone1/goto", json={"north": 10, "east": 0, "altitude": 46}, headers=PILOT)
    assert r_alt.status_code == 422
    assert r_alt.json()["detail"] == (
        "refused: 46 m is above the flight area's 42 m ceiling (property ceiling 50 m - 8 m stopping margin)"
    )


def test_preflight_geofence_checks_live_speed_limits_and_missing_limits(tmp_path, monkeypatch):
    monkeypatch.setenv("DRONEOS_GIT_SHA", "abc1234def56")
    f, c, _ = _make_site_app(tmp_path)
    rp = _ll(30.0, 0.0)
    body = {
        "inclusion": _square(90),
        "max_altitude_m": 50,
        "min_cruise_altitude_m": 25,
        "rtl_return_alt_m": 30,
        "rally_points": [{"name": "R1", "lat": rp[0], "lon": rp[1], "alt_m": 0.0}],
    }
    assert c.put("/api/v1/geofence", json=body, headers=ADMIN).status_code == 200
    assert c.post("/api/v1/bvlos/freeze", headers=ADMIN).status_code == 200

    # Passes at the pins (with BVLOS Mode off as well as on)
    pf_ok = c.get("/api/v1/drones/drone1/preflight", headers=PILOT).json()
    assert pf_ok["ready"] is True, pf_ok["checks"]

    # Live MPC_XY_VEL_MAX = 12 -> needs 52 m > 32 m -> geofence check fails naming both numbers and live speed
    f.caps["drone1"]["px4_params"]["MPC_XY_VEL_MAX"] = 12.0
    pf_fast = c.get("/api/v1/drones/drone1/preflight", headers=PILOT).json()
    gf_fast = next(x for x in pf_fast["checks"] if x["id"] == "geofence")
    assert gf_fast["ok"] is False
    assert "fence margin 32 m is less than the 52 m this drone needs at its live MPC_XY_VEL_MAX 12 m/s" in gf_fast["detail"]

    # Live MPC_Z_VEL_MAX_UP = 4 -> w=4.5 -> 1 + 4.5 + 4.5^2/6 + 4.5*3/8 = 10.56 -> 11 m > 8 m
    f.caps["drone1"]["px4_params"]["MPC_XY_VEL_MAX"] = 8.0
    f.caps["drone1"]["px4_params"]["MPC_Z_VEL_MAX_UP"] = 4.0
    pf_climb = c.get("/api/v1/drones/drone1/preflight", headers=PILOT).json()
    gf_climb = next(x for x in pf_climb["checks"] if x["id"] == "geofence")
    assert gf_climb["ok"] is False
    assert "vertical fence margin 8 m is less than the 11 m this drone needs at its live MPC_Z_VEL_MAX_UP 4 m/s" in gf_climb["detail"]

    # Missing live speed/braking limit -> geofence check fails with unknown limits reason
    f.caps["drone1"]["px4_params"]["MPC_Z_VEL_MAX_UP"] = 3.0
    del f.caps["drone1"]["px4_params"]["MPC_XY_VEL_MAX"]
    pf_missing = c.get("/api/v1/drones/drone1/preflight", headers=PILOT).json()
    gf_missing = next(x for x in pf_missing["checks"] if x["id"] == "geofence")
    assert gf_missing["ok"] is False
    assert "live PX4 speed limits unknown: cannot confirm the fence margin" in gf_missing["detail"]


def test_get_geofence_contract_preserves_existing_keys_and_adds_flight_area_and_margin(tmp_path):
    _, c, _ = _make_site_app(tmp_path)
    rp = _ll(-20.0, 25.0)
    body = {
        "inclusion": _square(90),
        "exclusions": [_square(5, 45, 0)],
        "max_altitude_m": 50,
        "min_cruise_altitude_m": 25,
        "rtl_return_alt_m": 30,
        "rally_points": [{"name": "R1", "lat": rp[0], "lon": rp[1], "alt_m": 0.0}],
    }
    assert c.put("/api/v1/geofence", json=body, headers=ADMIN).status_code == 200
    fence = c.get("/api/v1/geofence", headers=PILOT).json()["fence"]

    for existing_key in (
        "inclusion",
        "exclusions",
        "max_altitude_m",
        "min_cruise_altitude_m",
        "rtl_return_alt_m",
        "rally_points",
        "updated",
        "by",
    ):
        assert existing_key in fence
    assert fence["max_altitude_m"] == 50.0
    assert set(fence["flight_area"].keys()) == {"inclusion", "exclusions", "max_altitude_m"}
    assert fence["flight_area"]["max_altitude_m"] == 42.0
    assert set(fence["margin"].keys()) == {"horizontal_m", "vertical_m", "terms", "basis"}
    assert fence["margin"]["horizontal_m"] == 32
    assert fence["margin"]["vertical_m"] == 8
