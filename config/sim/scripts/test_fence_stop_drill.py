"""Unit tests for fence_stop_drill helpers on synthetic data (no simulator required)."""

import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import fence_stop_drill as fsd  # noqa: E402

M_PER_DEG = 111320.0
SYNTHETIC_ORIGIN = (0.0, 0.0)


def _latlon_from_ne(north_m, east_m, origin=SYNTHETIC_ORIGIN):
    lat = origin[0] + north_m / M_PER_DEG
    lon = origin[1] + east_m / (M_PER_DEG * math.cos(math.radians(origin[0])))
    return [round(lat, 7), round(lon, 7)]


def _square_poly(half_m, origin=SYNTHETIC_ORIGIN):
    corners_ne = [
        (half_m, -half_m),
        (half_m, half_m),
        (-half_m, half_m),
        (-half_m, -half_m),
    ]
    return [_latlon_from_ne(n, e, origin) for n, e in corners_ne]


def _make_geofence_get_body(with_flight_area=True, exclusions=None, fa_exclusions=None):
    prop_inc = _square_poly(100.0)
    fence = {
        "inclusion": prop_inc,
        "exclusions": list(exclusions or []),
        "max_altitude_m": 50.0,
        "min_cruise_altitude_m": 0.0,
        "rtl_return_alt_m": 30.0,
        "rally_points": [],
    }
    if with_flight_area:
        fence["flight_area"] = {
            "inclusion": _square_poly(67.95),
            "exclusions": list(fa_exclusions or []),
            "max_altitude_m": 42.0,
        }
        fence["margin"] = {
            "horizontal_m": 32.05,
            "vertical_m": 8.0,
        }
    return {"fence": fence, "drones": {}}


def test_derive_expected_fence_with_flight_area():
    resp = _make_geofence_get_body(with_flight_area=True)
    derived = fsd.derive_expected_px4_fence(resp)

    assert derived["source"] == "flight_area"
    assert derived["max_altitude_m"] == pytest.approx(42.0)
    assert derived["property_ceiling_m"] == pytest.approx(50.0)
    assert derived["margin_horizontal_m"] == pytest.approx(32.05)
    assert derived["margin_vertical_m"] == pytest.approx(8.0)
    assert derived["inclusion"] == resp["fence"]["flight_area"]["inclusion"]
    assert derived["property_inclusion"] == resp["fence"]["inclusion"]
    assert derived["exclusions"] == []


def test_derive_expected_fence_without_flight_area_falls_back_to_property():
    resp = _make_geofence_get_body(with_flight_area=False)
    derived = fsd.derive_expected_px4_fence(resp)

    assert derived["source"] == "property"
    assert derived["max_altitude_m"] == pytest.approx(50.0)
    assert derived["property_ceiling_m"] == pytest.approx(50.0)
    assert derived["margin_horizontal_m"] is None
    assert derived["margin_vertical_m"] is None
    assert derived["inclusion"] == resp["fence"]["inclusion"]
    assert derived["property_inclusion"] == resp["fence"]["inclusion"]
    assert derived["exclusions"] == []


def test_derive_expected_fence_rejects_exclusions():
    excl = [_square_poly(10.0)]
    resp_fa = _make_geofence_get_body(with_flight_area=True, fa_exclusions=excl)
    with pytest.raises(fsd.DrillError, match="exclusion"):
        fsd.derive_expected_px4_fence(resp_fa)

    resp_prop = _make_geofence_get_body(with_flight_area=False, exclusions=excl)
    with pytest.raises(fsd.DrillError, match="exclusion"):
        fsd.derive_expected_px4_fence(resp_prop)


def test_fence_readback_match_and_mismatches(tmp_path):
    derived = fsd.derive_expected_px4_fence(_make_geofence_get_body(with_flight_area=True))
    fa_poly = [tuple(pt) for pt in derived["inclusion"]]

    # Equal read-back across 3 drones (including <= 0.02 m quantization jitter) -> match
    jittered_poly = list(fa_poly)
    j_lat, j_lon = _latlon_from_ne(67.965, -67.95)
    jittered_poly[0] = (j_lat, j_lon)
    ok_readbacks = {
        "drone1": {"polygon": fa_poly, "gf_max_ver_dist_m": 42.0},
        "drone2": {"polygon": jittered_poly, "gf_max_ver_dist_m": 42.02},
        "drone3": {"polygon": fa_poly, "gf_max_ver_dist_m": 41.98},
    }
    ok_dir = tmp_path / "ok"
    rep = fsd.write_and_check_fence_readback(ok_dir, derived, ok_readbacks, SYNTHETIC_ORIGIN)
    assert rep["all_match"] is True
    assert rep["source"] == "flight_area"
    assert rep["expected_ceiling_m"] == pytest.approx(42.0)
    assert rep["property_ceiling_m"] == pytest.approx(50.0)
    assert rep["expected_vertices"] == 4
    assert rep["expected_exclusions"] == 0
    assert all(rep["drones"][d]["matches"] is True for d in ("drone1", "drone2", "drone3"))
    saved_ok = json.loads((ok_dir / "fence_readback.json").read_text(encoding="utf-8"))
    assert saved_ok == rep
    assert "inclusion" not in json.dumps(saved_ok)

    # One vertex 0.2 m off -> mismatch, file still written before raising
    off_poly = list(fa_poly)
    off_lat, off_lon = _latlon_from_ne(67.95 + 0.2, -67.95)
    off_poly[0] = (off_lat, off_lon)
    v_err_dir = tmp_path / "vertex_err"
    with pytest.raises(fsd.DrillError):
        fsd.write_and_check_fence_readback(
            v_err_dir,
            derived,
            {
                "drone1": {"polygon": fa_poly, "gf_max_ver_dist_m": 42.0},
                "drone2": {"polygon": off_poly, "gf_max_ver_dist_m": 42.0},
            },
            SYNTHETIC_ORIGIN,
        )
    saved_verr = json.loads((v_err_dir / "fence_readback.json").read_text(encoding="utf-8"))
    assert saved_verr["all_match"] is False
    assert saved_verr["drones"]["drone1"]["matches"] is True
    assert saved_verr["drones"]["drone2"]["matches"] is False
    assert saved_verr["drones"]["drone2"]["max_vertex_diff_m"] == pytest.approx(0.2, abs=1e-2)

    # Ceiling 50 vs 42 -> mismatch, file written before raising
    ceil_err_dir = tmp_path / "ceil_err"
    with pytest.raises(fsd.DrillError):
        fsd.write_and_check_fence_readback(
            ceil_err_dir,
            derived,
            {"drone1": {"polygon": fa_poly, "gf_max_ver_dist_m": 50.0}},
            SYNTHETIC_ORIGIN,
        )
    saved_cerr = json.loads((ceil_err_dir / "fence_readback.json").read_text(encoding="utf-8"))
    assert saved_cerr["drones"]["drone1"]["ceiling_equal"] is False
    assert saved_cerr["drones"]["drone1"]["matches"] is False

    # Vertex count differs -> mismatch, file written before raising
    cnt_err_dir = tmp_path / "cnt_err"
    with pytest.raises(fsd.DrillError):
        fsd.write_and_check_fence_readback(
            cnt_err_dir,
            derived,
            {"drone1": {"polygon": fa_poly[:3], "gf_max_ver_dist_m": 42.0}},
            SYNTHETIC_ORIGIN,
        )
    saved_cnt = json.loads((cnt_err_dir / "fence_readback.json").read_text(encoding="utf-8"))
    assert saved_cnt["drones"]["drone1"]["vertex_count"] == 3
    assert saved_cnt["drones"]["drone1"]["vertices_equal"] is False
    assert saved_cnt["drones"]["drone1"]["max_vertex_diff_m"] is None
    assert saved_cnt["drones"]["drone1"]["matches"] is False


def test_vh_start_altitude_from_expected_ceiling():
    assert fsd.vh_start_altitude_m(42.0) == pytest.approx(36.0)
    assert fsd.vh_start_altitude_m(50.0) == pytest.approx(44.0)

    specs_42 = fsd._build_run_specs(["VH"], 1, px4_ceiling_m=42.0)
    assert specs_42[0]["start_alt_m"] == pytest.approx(36.0)

    specs_50 = fsd._build_run_specs(["VH"], 1, px4_ceiling_m=50.0)
    assert specs_50[0]["start_alt_m"] == pytest.approx(44.0)


def test_containment_verdict_and_dual_summary_verdicts():
    # Horizontal: 13.5 m property margin and landed inside -> pass
    c_ok = fsd.evaluate_containment(
        kind="horizontal",
        margin_to_property_m=13.5,
        landed_margin_inside_flight_area_m=60.0,
        landed_alt_agl_m=0.1,
    )
    assert c_ok["landed_inside_flight_area"] is True
    assert c_ok["containment_pass"] is True

    # Horizontal: 3.9 m property margin -> fail
    c_low_h = fsd.evaluate_containment(
        kind="horizontal",
        margin_to_property_m=3.9,
        landed_margin_inside_flight_area_m=60.0,
        landed_alt_agl_m=0.1,
    )
    assert c_low_h["containment_pass"] is False

    # Vertical: ceiling margin 0.9 m -> fail; 1.2 m -> pass
    c_low_v = fsd.evaluate_containment(
        kind="vertical",
        margin_to_property_m=20.0,
        landed_margin_inside_flight_area_m=60.0,
        landed_alt_agl_m=0.0,
        margin_to_property_ceiling_m=0.9,
    )
    assert c_low_v["containment_pass"] is False

    c_ok_v = fsd.evaluate_containment(
        kind="vertical",
        margin_to_property_m=20.0,
        landed_margin_inside_flight_area_m=60.0,
        landed_alt_agl_m=0.0,
        margin_to_property_ceiling_m=1.2,
    )
    assert c_ok_v["containment_pass"] is True

    # Landed outside flight area (negative margin or |alt| > 2.5 m) -> fail
    c_out = fsd.evaluate_containment(
        kind="horizontal",
        margin_to_property_m=15.0,
        landed_margin_inside_flight_area_m=-0.4,
        landed_alt_agl_m=0.1,
    )
    assert c_out["landed_inside_flight_area"] is False
    assert c_out["containment_pass"] is False

    c_high_alt = fsd.evaluate_containment(
        kind="horizontal",
        margin_to_property_m=15.0,
        landed_margin_inside_flight_area_m=40.0,
        landed_alt_agl_m=2.8,
    )
    assert c_high_alt["landed_inside_flight_area"] is False
    assert c_high_alt["containment_pass"] is False

    # compute_landed_containment on synthetic last-sample ULog arrays
    fa_poly = _square_poly(67.95)
    home_pt = _latlon_from_ne(0.0, 0.0)
    loaded = {
        "gp_lat": [home_pt[0], home_pt[0]],
        "gp_lon": [home_pt[1], home_pt[1]],
        "gp_alt_agl": [30.0, 0.15],
    }
    c_ulog = fsd.compute_landed_containment(
        loaded,
        expected_px4_poly=fa_poly,
        kind="horizontal",
        margin_to_property_m=13.5,
    )
    assert c_ulog["landed_margin_inside_flight_area_m"] == pytest.approx(67.95, abs=0.05)
    assert c_ulog["landed_inside_flight_area"] is True
    assert c_ulog["containment_pass"] is True

    # Summary keeps measurement verdict separate from containment verdict
    fake_records = [
        {
            "run_id": "H8_N_1",
            "set": "H8",
            "kind": "horizontal",
            "drone": "drone1",
            "v_cap_mps": 8.0,
            "v_peak": 8.2,
            "latency_flag_s": 0.15,
            "latency_mode_s": 0.20,
            "d_max_m": 16.0,
            "residual_m": -1.2,
            "margin_to_property_m": 3.9,
            "margin_to_property_ceiling_m": 19.5,
            "landed_margin_inside_flight_area_m": 65.0,
            "landed_alt_agl_m": 0.1,
            "landed_inside_flight_area": True,
            "containment_pass": False,
        },
        {
            "run_id": "V_1",
            "set": "V",
            "kind": "vertical",
            "drone": "drone2",
            "v_cap_mps": 8.0,
            "w_cap_mps": 3.0,
            "w_peak": 3.1,
            "latency_flag_s": 0.12,
            "latency_mode_s": 0.18,
            "z_over_m": 6.5,
            "residual_v_m": 3.5,
            "margin_to_property_m": 67.0,
            "margin_to_property_ceiling_m": 1.5,
            "landed_margin_inside_flight_area_m": 67.0,
            "landed_alt_agl_m": 0.05,
            "landed_inside_flight_area": True,
            "containment_pass": True,
        },
    ]
    summaries = fsd.summarize_runs(fake_records, set_order=("H8", "V"))
    by_set = {s["set"]: s for s in summaries}
    # H8: measurement PASS (lat 0.2 <= 1.0, res -1.2 <= 3.0), containment FAIL (3.9 < 4.0)
    assert by_set["H8"]["verdict"] == "PASS"
    assert by_set["H8"]["containment_verdict"] == "FAIL"
    # V: measurement FAIL (res_v 3.5 > 3.0), containment PASS (ceil 1.5 >= 1.0, prop 67 >= 4.0, landed)
    assert by_set["V"]["verdict"] == "FAIL"
    assert by_set["V"]["containment_verdict"] == "PASS"

    report_txt = fsd.format_summary_report(fake_records, [], summaries)
    assert "PASS" in report_txt and "FAIL" in report_txt
    assert "Contain" in report_txt


def test_summary_files_written_when_later_step_or_restore_raises(tmp_path):
    sample_record = {
        "run_id": "V_1",
        "set": "V",
        "kind": "vertical",
        "axis": "Z",
        "drone": "drone1",
        "v_cap_mps": 8.0,
        "w_cap_mps": 3.0,
        "w_peak": 3.05,
        "latency_flag_s": 0.10,
        "latency_mode_s": 0.15,
        "z_over_m": 2.4,
        "residual_v_m": -0.2,
        "margin_to_property_m": 67.9,
        "margin_to_property_ceiling_m": 5.6,
        "landed_margin_inside_flight_area_m": 67.9,
        "landed_alt_agl_m": 0.1,
        "landed_inside_flight_area": True,
        "containment_pass": True,
    }

    # Case 1: Run 1 recorded, then Run 2 raises; restore succeeds -> summary written with error, exception re-raised
    dir_run_err = tmp_path / "run_err"
    dir_run_err.mkdir()
    records_1 = []
    discarded_1 = []

    def body_fails_after_one():
        records_1.append(dict(sample_record))
        raise fsd.DrillError("VH_1 timed out waiting for disarm")

    def cleanup_ok(rep):
        rep["fence_restored"] = True
        rep["params_restored"] = True
        return rep

    with pytest.raises(fsd.DrillError, match="VH_1 timed out"):
        fsd.run_with_cleanup_and_summary(
            results_dir=dir_run_err,
            records=records_1,
            discarded=discarded_1,
            selected_sets=["V", "VH"],
            runs_per_case=1,
            body_fn=body_fails_after_one,
            cleanup_fn=cleanup_ok,
        )

    s_json_1 = json.loads((dir_run_err / "summary.json").read_text(encoding="utf-8"))
    s_txt_1 = (dir_run_err / "summary.txt").read_text(encoding="utf-8")
    assert s_json_1["valid_runs"] == 1
    assert s_json_1["restore_verified"] is True
    assert "VH_1 timed out" in s_json_1["error"]
    assert "V" in s_txt_1

    # Case 2: Run 1 recorded, body succeeds, restore fails -> summary written with restore_verified=False & error
    dir_restore_err = tmp_path / "restore_err"
    dir_restore_err.mkdir()
    records_2 = [dict(sample_record)]

    def cleanup_fails(rep):
        rep["fence_restored"] = False
        rep["params_restored"] = True
        raise fsd.DrillError("restore verification failed")

    with pytest.raises(fsd.DrillError, match="restore verification failed"):
        fsd.run_with_cleanup_and_summary(
            results_dir=dir_restore_err,
            records=records_2,
            discarded=[],
            selected_sets=["V"],
            runs_per_case=1,
            body_fn=lambda: None,
            cleanup_fn=cleanup_fails,
        )

    s_json_2 = json.loads((dir_restore_err / "summary.json").read_text(encoding="utf-8"))
    assert s_json_2["valid_runs"] == 1
    assert s_json_2["restore_verified"] is False
    assert "restore verification failed" in s_json_2["error"]
    assert (dir_restore_err / "summary.txt").is_file()

    # Case 3: Zero valid runs recorded when body fails -> no summary files written
    dir_zero = tmp_path / "zero_runs"
    dir_zero.mkdir()
    with pytest.raises(fsd.DrillError, match="read-back mismatch"):
        fsd.run_with_cleanup_and_summary(
            results_dir=dir_zero,
            records=[],
            discarded=[],
            selected_sets=["V"],
            runs_per_case=1,
            body_fn=lambda: (_ for _ in ()).throw(fsd.DrillError("read-back mismatch")),
            cleanup_fn=cleanup_ok,
        )
    assert not (dir_zero / "summary.json").exists()
    assert not (dir_zero / "summary.txt").exists()


def test_validation_guards_for_malformed_inputs_and_small_polygon():
    # Missing keys in flight_area raise DrillError cleanly
    bad_fa = _make_geofence_get_body(with_flight_area=True)
    del bad_fa["fence"]["flight_area"]["max_altitude_m"]
    with pytest.raises(fsd.DrillError, match="flight_area"):
        fsd.derive_expected_px4_fence(bad_fa)

    # Unknown run kind raises ValueError instead of silently falling through
    with pytest.raises(ValueError, match="unknown run kind"):
        fsd.evaluate_containment(
            kind="diagonal",
            margin_to_property_m=15.0,
            landed_margin_inside_flight_area_m=30.0,
            landed_alt_agl_m=0.0,
        )

    # Corridor start point guard: valid on +/-67.95 m square, rejected if polygon is narrower than inset
    fa_ne = [(-67.95, -67.95), (67.95, -67.95), (67.95, 67.95), (-67.95, 67.95)]
    assert fsd._compute_corridor_start_ne(fa_ne, "N") == pytest.approx((7.95, 0.0))

    tiny_ne = [(-25.0, -25.0), (25.0, -25.0), (25.0, 25.0), (-25.0, 25.0)]
    with pytest.raises(fsd.DrillError, match="not safely inside"):
        fsd._compute_corridor_start_ne(tiny_ne, "N")
