"""Unit tests for flight log post-flight report, failsafe verdict, FAA CSV export, and frozen-version stamp."""

import csv
import io
import json
import logging
import os

os.environ["FLEET_API_NO_AUTOSTART"] = "1"

from fastapi.testclient import TestClient

import app as appmod
import flights
from test_app import FakeFleet


def test_build_version_stamp_includes_git_sha_and_px4_params(tmp_path, monkeypatch):
    pfile = tmp_path / "px4_params.txt"
    pfile.write_text("# comment\nNAV_DLL_ACT 2\nMPC_XY_CRUISE 10.5\n")
    caps = {
        "drone_core_build": "0.1.0 (Nov  9 2026 00:00:00)",
        "modes": [{"name": "PATROL", "registered": True}],
    }
    fence_st = {"hash": "abc123def456"}
    monkeypatch.delenv("FLEET_API_SITL", raising=False)
    stamp_no_live = flights.build_version_stamp(caps=caps, fence_st=fence_st, git_sha="deadbeef1234", params_path=pfile)
    assert stamp_no_live["px4_params"] is None
    assert stamp_no_live["px4_params_source"] == "unavailable"
    assert stamp_no_live["px4_params_sha256"] is None

    stamp = flights.build_version_stamp(caps=caps, fence_st=fence_st, git_sha="deadbeef1234", params_path=pfile, sitl=True)
    assert stamp["git_sha"] == "deadbeef1234"
    assert stamp["drone_core_git_sha"] is None
    assert stamp["drone_core_build"] == "0.1.0 (Nov  9 2026 00:00:00)"
    assert stamp["onboard_modes"] == ["PATROL"]
    assert stamp["px4_params"] == {"NAV_DLL_ACT": 2, "MPC_XY_CRUISE": 10.5}
    assert stamp["px4_params_source"] == "sitl_baseline"
    assert isinstance(stamp["px4_params_sha256"], str) and len(stamp["px4_params_sha256"]) == 12
    assert stamp["geofence_onboard_hash"] == "abc123def456"


def test_build_version_stamp_live_params_are_only_what_px4_reported(tmp_path):
    pfile = tmp_path / "px4_params.txt"
    pfile.write_text("NAV_DLL_ACT 2\nEKF2_BARO_CTRL 1\n")
    caps = {
        "drone_core_git_sha": "abcdef012345",
        "drone_core_build": "0.1.0 (Nov 19 2026 03:00:00)",
        "px4_params": {"EKF2_BARO_CTRL": 0, "COM_DL_LOSS_T": 10},
        "modes": [{"name": "PATROL", "registered": True}],
    }
    stamp = flights.build_version_stamp(caps=caps, git_sha="112233445566", params_path=pfile)
    assert stamp["git_sha"] == "112233445566"
    assert stamp["drone_core_git_sha"] == "abcdef012345"
    assert stamp["px4_params_source"] == "live_px4"
    assert stamp["px4_params"] == {"EKF2_BARO_CTRL": 0, "COM_DL_LOSS_T": 10}   # no sim-file values under "live"
    assert isinstance(stamp["px4_params_sha256"], str) and len(stamp["px4_params_sha256"]) == 12


def test_build_version_stamp_merges_live_drone_core_sha_digests_and_14_px4_params(tmp_path, monkeypatch):
    pfile = tmp_path / "px4_params.txt"
    pfile.write_text("NAV_DLL_ACT 2\nEKF2_BARO_CTRL 1\n")
    monkeypatch.setenv("DRONEOS_FLEET_API_IMAGE_DIGEST", "sha256:412c8645e420a9255def7dd77d003bfac98bb85ee8d517a8534c79a434b92228")
    live_14 = {
        "NAV_DLL_ACT": 2,
        "COM_DL_LOSS_T": 10,
        "COM_FAIL_ACT_T": 5.0,
        "COM_OBL_RC_ACT": 3,
        "COM_LOW_BAT_ACT": 3,
        "GF_ACTION": 3,
        "GF_MAX_HOR_DIST": 300.0,
        "GF_MAX_VER_DIST": 120.0,
        "RTL_TYPE": 0,
        "RTL_RETURN_ALT": 30.0,
        "EKF2_HGT_REF": 1,
        "EKF2_BARO_CTRL": 1,
        "EKF2_BARO_NOISE": 3.5,
        "NAV_TRAFF_AVOID": 1,
    }
    caps = {
        "drone_core_git_sha": "abcdef012345",
        "drone_core_image_digest": "sha256:99887766554433221100ffeeddccbbaa99887766554433221100ffeeddccbbaa",
        "drone_core_build": "0.1.0 (Nov 19 2026 03:00:00)",
        "px4_params": live_14,
        "modes": [{"name": "PATROL", "registered": True}],
    }
    stamp = flights.build_version_stamp(
        caps=caps,
        fence_st={"hash": "fence00112233"},
        git_sha="112233445566",
        params_path=pfile,
        fence_configured_hash="fence00112233",
    )
    assert stamp["git_sha"] == "112233445566"
    assert stamp["fleet_api_image_digest"].startswith("sha256:412c8645e420")
    assert stamp["drone_core_git_sha"] == "abcdef012345"
    assert stamp["drone_core_image_digest"].startswith("sha256:998877665544")
    assert stamp["container_digests"] == {
        "fleet_api": stamp["fleet_api_image_digest"],
        "drone_core": stamp["drone_core_image_digest"],
    }
    assert stamp["px4_params_source"] == "live_px4"
    for key in flights.SAFETY_CRITICAL_PX4_PARAMS:
        assert key in stamp["px4_params"]
        assert stamp["px4_params"][key] == live_14[key]
    assert isinstance(stamp["px4_params_sha256"], str) and len(stamp["px4_params_sha256"]) == 12
    # Deterministic hash check
    stamp2 = flights.build_version_stamp(caps=caps, git_sha="112233445566", params_path=pfile)
    assert stamp2["px4_params_sha256"] == stamp["px4_params_sha256"]
    assert stamp["geofence_onboard_hash"] == "fence00112233"
    assert stamp["geofence_configured_hash"] == "fence00112233"


def test_ros_fleet_on_caps_preserves_drone_core_git_sha_digest_and_px4_params():
    import fleet as fleetmod

    rf = fleetmod.RosFleet.__new__(fleetmod.RosFleet)
    import threading
    rf._lock = threading.Lock()
    rf._caps = {}
    rf._on_caps("drone1", {"data": json.dumps({
        "drone": "drone1",
        "drone_core_git_sha": "abcdef012345",
        "drone_core_image_digest": "sha256:deadbeef0000111122223333444455556666777788889999aaaabbbbccccdddd",
        "drone_core_build": "drone_core 0.0.1",
        "px4_params": {"NAV_DLL_ACT": 2, "COM_FAIL_ACT_T": 5.0, "RTL_RETURN_ALT": 30.0},
        "modes": [{"name": "PATROL", "registered": True}],
    })})
    caps = rf.capabilities("drone1")
    assert caps["drone_core_git_sha"] == "abcdef012345"
    assert caps["drone_core_image_digest"].startswith("sha256:deadbeef0000")
    assert caps["px4_params"] == {"NAV_DLL_ACT": 2, "COM_FAIL_ACT_T": 5.0, "RTL_RETURN_ALT": 30.0}


def test_ros_fleet_on_caps_keeps_px4_firmware_remote_id_and_logger_health():
    import threading
    import fleet as fleetmod

    rf = fleetmod.RosFleet.__new__(fleetmod.RosFleet)
    rf._lock = threading.Lock()
    rf._caps = {}
    rf._on_caps("drone1", {"data": json.dumps({
        "drone": "drone1",
        "drone_core_git_sha": "3e9825784c02",
        "px4_firmware_version": "1.18.0",
        "px4_git_sha": "99c40407ff",
        "remote_id": {"status_ok": False, "error": "Open Drone ID system missing", "com_arm_odid": 0},
        "onboard_logger_ok": True,
        "onboard_disk_free_mb": 42150.5,
        "px4_link_ok": True,
        "px4_link_age_s": 0.4,
        "px4_params": {"COM_ARM_ODID": 0, "NAV_TRAFF_A_VER": 500.0},
    })})
    caps = rf.capabilities("drone1")
    assert caps["px4_firmware_version"] == "1.18.0"
    assert caps["px4_git_sha"] == "99c40407ff"
    assert caps["remote_id"] == {"status_ok": False, "error": "Open Drone ID system missing", "com_arm_odid": 0}
    assert caps["onboard_logger_ok"] is True
    assert caps["onboard_disk_free_mb"] == 42150.5
    assert caps["px4_link_ok"] is True and caps["px4_link_age_s"] == 0.4
    # link to PX4 stale: firmware fields go null and stay null in the cloud (fail closed)
    rf._on_caps("drone1", {"data": json.dumps({"drone": "drone1", "px4_firmware_version": None, "px4_git_sha": None,
                                                "remote_id": "bad", "px4_link_ok": False})})
    caps = rf.capabilities("drone1")
    assert caps["px4_firmware_version"] is None and caps["px4_git_sha"] is None
    assert caps["remote_id"] is None and caps["px4_link_ok"] is False


def test_build_report_stamps_version_and_detects_amsl_drift():
    samples = [
        {"t": 100.0, "agl": 0.0, "local_x": 0.0, "local_y": 0.0, "altitude": 250.10, "landing_state": "ON_GROUND", "battery_voltage": 16.2},
        {"t": 115.0, "agl": 5.01, "local_x": 0.0, "local_y": 0.0, "altitude": 252.10, "landing_state": "AIRBORNE", "battery_voltage": 15.9},
        {"t": 130.0, "agl": 0.0, "local_x": 0.0, "local_y": 0.0, "altitude": 244.77, "landing_state": "ON_GROUND", "battery_voltage": 16.0},
    ]
    events = [{"command": "takeoff", "operator": "pilot1", "args": {"altitude": 2.0}}]
    vstamp = flights.build_version_stamp(sitl=True)
    report = flights.build_report("20261104-221242_drone1", "drone1", 100.0, 130.0, samples, events, version=vstamp)
    assert "version" in report
    assert isinstance(report["version"]["git_sha"], str) and len(report["version"]["git_sha"]) >= 7
    assert report["version"]["px4_params"].get("NAV_DLL_ACT") == 2
    assert report["verdict"] == "ANOMALY"
    assert report["altitude"]["amsl_drift_m"] == -5.33
    assert report["altitude"]["effective_peak_agl_m"] == 7.33


def test_build_report_flags_failsafe_and_rtl_recovery():
    samples = [
        {"t": 1000.0, "agl": 0.0, "altitude": 100.0, "nav_state": "AUTO_TAKEOFF", "landing_state": "TAKING_OFF", "battery_voltage": 16.4},
        {"t": 1015.0, "agl": 20.0, "altitude": 120.0, "nav_state": "PATROL", "landing_state": "AIRBORNE", "battery_voltage": 16.1},
        {"t": 1020.0, "agl": 20.1, "altitude": 120.1, "nav_state": "AUTO_LOITER", "landing_state": "AIRBORNE", "battery_voltage": 16.1, "failsafe_reasons": ["gcs_connection_lost"]},
        {"t": 1030.0, "agl": 30.05, "altitude": 130.05, "nav_state": "AUTO_RTL", "landing_state": "AIRBORNE", "battery_voltage": 16.0, "failsafe_reasons": ["gcs_connection_lost"]},
        {"t": 1040.0, "agl": 0.0, "altitude": 100.1, "nav_state": "AUTO_RTL", "landing_state": "ON_GROUND", "battery_voltage": 16.0},
    ]
    events = [{"command": "patrol", "operator": "patrol", "args": {"altitude": 20.0}}]
    vstamp = flights.build_version_stamp(caps={"px4_params": {"NAV_DLL_ACT": 2, "RTL_RETURN_ALT": 30.0}}, git_sha="deadbeef1234")
    report = flights.build_report("20261112-054000_drone1", "drone1", 1000.0, 1040.0, samples, events, version=vstamp)
    assert report["operator"] == "patrol"
    assert report["altitude"]["commanded_agl_m"] == 20.0
    assert report["altitude"]["overshoot_m"] == 0.1
    assert report["failsafes"] == {"triggered": True, "reasons": ["gcs_connection_lost"]}
    assert report["verdict"] == "WARNING"
    assert not any(f["subsystem"] == "Vertical Position Controller" for f in report["findings"])
    assert any(f["subsystem"].startswith("Failsafe") and "gcs_connection_lost" in f["title"] and "AUTO_RTL" in f["detail"] for f in report["findings"])


def test_flight_store_csv_export_and_path_traversal_guard(tmp_path, monkeypatch):
    monkeypatch.setenv("FLEET_API_FLIGHTS", str(tmp_path))
    fid = "20261112-054500_drone1"
    rows = [
        {"t": 1700000000.0, "agl": 0.0, "arming_state": "ARMED", "nav_state": "AUTO_TAKEOFF", "landing_state": "ON_GROUND", "latitude": 0.0, "longitude": 0.0, "altitude": 10.0, "battery_voltage": 16.5, "failsafe_reasons": []},
        {"t": 1700000005.5, "agl": 10.0, "arming_state": "ARMED", "nav_state": "AUTO_RTL", "landing_state": "AIRBORNE", "latitude": 0.001, "longitude": 0.001, "altitude": 20.0, "battery_voltage": 16.2, "failsafe_reasons": ["gcs_connection_lost"]},
        {"t": 1700000015.0, "agl": 0.0, "arming_state": "DISARMED", "nav_state": "AUTO_RTL", "landing_state": "ON_GROUND", "latitude": 0.0, "longitude": 0.0, "altitude": 10.1, "battery_voltage": 16.1, "failsafe_reasons": []},
    ]
    (tmp_path / f"{fid}.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    vstamp = flights.build_version_stamp(
        caps={
            "drone_core_git_sha": "b0093087adcd",
            "drone_core_image_digest": "sha256:1234567890abcdef1234567890abcdef1234567890abcdef1234567890abcdef",
            "px4_params": {"NAV_DLL_ACT": 2, "RTL_RETURN_ALT": 30.0, "NAV_TRAFF_AVOID": 1},
        },
        fence_st={"hash": "f00dbabe1234"},
        git_sha="deadbeef9999",
        fleet_api_image_digest="sha256:fedcba0987654321fedcba0987654321fedcba0987654321fedcba0987654321",
    )
    rep = flights.build_report(fid, "drone1", 1700000000.0, 1700000015.0, rows, [], version=vstamp)
    (tmp_path / f"{fid}.report.json").write_text(json.dumps(rep, indent=2))

    store = flights.FlightStore(tmp_path)
    assert store.get_report("../etc/passwd") is None
    assert store.get_raw_path("../etc/passwd") is None
    assert store.get_csv("../etc/passwd") is None

    csv_text = store.get_csv(fid)
    meta = flights.parse_csv_metadata(csv_text)
    assert meta["flight_id"] == fid
    assert meta["git_sha"] == "deadbeef9999"
    assert meta["fleet_api_image_digest"].startswith("sha256:fedcba098765")
    assert meta["drone_core_git_sha"] == "b0093087adcd"
    assert meta["drone_core_image_digest"].startswith("sha256:1234567890ab")
    assert meta["px4_params_source"] == "live_px4"
    assert meta["px4_params_sha256"] == vstamp["px4_params_sha256"]
    assert meta["px4_params"]["RTL_RETURN_ALT"] == 30.0
    assert meta["geofence_onboard_hash"] == "f00dbabe1234"

    data_lines = [line for line in csv_text.splitlines() if not line.startswith("#")]
    parsed = list(csv.DictReader(io.StringIO("\n".join(data_lines))))
    assert len(parsed) == 3
    assert parsed[0]["elapsed_s"] == "0.0"
    assert parsed[1]["elapsed_s"] == "5.5"
    assert parsed[1]["nav_state"] == "AUTO_RTL"
    assert parsed[1]["failsafe_reasons"] == "gcs_connection_lost"

    app = appmod.create_app(
        fleet=FakeFleet(),
        tokens={"tok1": "pilot1"},
        log_path=str(tmp_path / "cmd.jsonl"),
        control_path=str(tmp_path / "ctl.json"),
        jobs_path=str(tmp_path / "jobs.jsonl"),
        geofence_path=str(tmp_path / "fence.json"),
    )
    client = TestClient(app)
    hdr = {"Authorization": "Bearer tok1"}

    r_dl = client.get(f"/api/v1/flights/{fid}?download=1", headers=hdr)
    assert r_dl.status_code == 200
    assert f'{fid}.report.json' in r_dl.headers.get("content-disposition", "")
    assert r_dl.json()["verdict"] == "WARNING"

    r_csv = client.get(f"/api/v1/flights/{fid}/csv", headers=hdr)
    assert r_csv.status_code == 200
    assert "text/csv" in r_csv.headers.get("content-type", "")
    assert f'{fid}.csv' in r_csv.headers.get("content-disposition", "")
    assert "gcs_connection_lost" in r_csv.text


def _mk_stamped_row(t_sec, agl, nav="AUTO_LOITER", armed="ARMED", fs=None, arrival_skew_s=0.0):
    sec = int(t_sec)
    nsec = int(round((t_sec - sec) * 1_000_000_000))
    return {
        "t": round(t_sec + arrival_skew_s, 3),
        "agl": round(agl, 2),
        "header": {"stamp": {"sec": sec, "nanosec": nsec}},
        "arming_state": armed,
        "nav_state": nav,
        "landing_state": "AIRBORNE" if agl > 0.2 else "ON_GROUND",
        "altitude": round(245.0 + agl, 2),
        "battery_voltage": 16.1,
        "compass_heading": 172.4,
        "failsafe": bool(fs),
        "failsafe_reasons": list(fs or []),
    }


def test_partial_mid_flight_gap_merge_deduplicates_jitter_and_trims_stale_disarm(tmp_path):
    store = flights.FlightStore(tmp_path)
    fid = "20261120-053947_drone1"
    base_t = 1795153187.5

    # Full onboard 4 Hz flight (81 samples over 20.0 s: 0..5 s takeoff/cruise, 5.25..14.75 s Hold->RTL during outage, 15..20 s land/disarm)
    onboard_rows = []
    for i in range(81):
        t = round(base_t + i * 0.25, 3)
        is_last = i == 80
        agl = 0.0 if (i == 0 or is_last) else (30.0 if 24 <= i < 60 else 20.0)
        nav = "AUTO_TAKEOFF" if i < 8 else ("AUTO_RTL" if i >= 24 else "AUTO_LOITER")
        fs = ["gcs_connection_lost"] if 22 <= i <= 75 else []
        row = _mk_stamped_row(t, agl, nav=nav, armed="DISARMED" if is_last else "ARMED", fs=fs)
        row["heading_deg"] = 172.4
        onboard_rows.append(row)

    # Cloud saw 0..5 s (21 samples with +90 ms WebSocket arrival jitter), missed 5.25..19.75 s (59 samples) + true disarm,
    # and only saw a stale post-reconnect DISARMED sample 14 s after actual disarm!
    cloud_rows = [
        _mk_stamped_row(round(base_t + i * 0.25, 3), 0.0 if i == 0 else 20.0, arrival_skew_s=0.09)
        for i in range(21)
    ]
    cloud_rows.append(_mk_stamped_row(round(base_t + 34.0, 3), 0.0, armed="DISARMED", arrival_skew_s=0.04))

    (tmp_path / f"{fid}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in cloud_rows))
    vstamp = flights.build_version_stamp(
        caps={"drone_core_git_sha": "facefeed5678", "px4_params": {"NAV_DLL_ACT": 2, "RTL_RETURN_ALT": 30.0}},
        git_sha="cafebabe1234",
    )
    pre_rep = flights.build_report(fid, "drone1", cloud_rows[0]["t"], cloud_rows[-1]["t"], cloud_rows, [], version=vstamp)
    (tmp_path / f"{fid}.report.json").write_text(json.dumps(pre_rep, indent=2))

    entry = {
        "id": fid,
        "start_time": onboard_rows[0]["t"],
        "end_time": onboard_rows[-1]["t"],
        "home_z": 0.0,
        "samples_count": len(onboard_rows),
        "complete": True,
        "px4_ulog_file": "2026-11-20/05_39_47.ulg",
        "px4_ulog_sha256": "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
        "px4_ulog_size": 22766714,
    }

    needs_samples, needs_ulog_only, target_id = store.needs_onboard_sync("drone1", entry)
    assert (needs_samples, needs_ulog_only, target_id) == (True, False, fid)

    rep = store.sync_onboard_flight(
        "drone1",
        entry,
        onboard_samples=onboard_rows,
        events_fn=lambda d, t0, t1: [{"command": "takeoff", "operator": "pilot1", "args": {"altitude": 20.0}}],
        version=vstamp,
    )
    assert rep["samples_count"] == 81
    assert rep["duration_s"] == 20.0  # stale +34 s post-reconnect DISARMED row trimmed!
    assert rep["altitude"]["effective_peak_agl_m"] == 30.0
    assert rep["altitude"]["overshoot_m"] == 0.0
    assert rep["failsafes"] == {"triggered": True, "reasons": ["gcs_connection_lost"]}
    assert rep["recording"]["onboard_backfilled"] is True
    assert rep["recording"]["backfilled_samples"] == 60
    assert rep["recording"]["px4_ulog_sha256"] == entry["px4_ulog_sha256"]
    assert rep["version"]["onboard_backfilled"] is True
    assert rep["version"]["backfilled_samples"] == 60
    assert rep["version"]["px4_ulog_sha256"] == entry["px4_ulog_sha256"]

    stored_samples = store.read_samples(fid)
    assert len(stored_samples) == 81
    assert store.max_sample_gap(stored_samples) <= 0.26
    assert store.needs_onboard_sync("drone1", entry) == (False, False, fid)

    csv_text = store.get_csv(fid)
    meta = flights.parse_csv_metadata(csv_text)
    assert meta["onboard_backfilled"] is True
    assert meta["backfilled_samples"] == 60
    assert meta["px4_ulog_file"] == "2026-11-20/05_39_47.ulg"
    assert meta["px4_ulog_sha256"] == entry["px4_ulog_sha256"]


def test_full_offline_landing_backfill_via_ros_fleet_chunked_service(tmp_path):
    import threading
    import fleet as fleetmod

    store = flights.FlightStore(tmp_path)
    fid = "20261120-060000_drone1"
    base_t = 1795154400.0
    onboard_rows = [
        _mk_stamped_row(
            round(base_t + i * 0.25, 3),
            0.0 if i in (0, 249) else 25.0,
            nav="AUTO_RTL" if i >= 40 else "AUTO_TAKEOFF",
            armed="DISARMED" if i == 249 else "ARMED",
            fs=["gcs_connection_lost"] if 40 <= i < 249 else [],
        )
        for i in range(250)
    ]
    entry_no_sha = {
        "id": fid,
        "start_time": onboard_rows[0]["t"],
        "end_time": onboard_rows[-1]["t"],
        "home_z": 0.0,
        "samples_count": 250,
        "complete": True,
        "px4_ulog_file": None,
        "px4_ulog_sha256": None,
    }

    rf = fleetmod.RosFleet.__new__(fleetmod.RosFleet)
    rf._lock = threading.Lock()
    rf._stop = threading.Event()
    rf._flight_store = store
    rf._events_fn = lambda d, t0, t1: []
    rf._flight_logs = {}
    rf._caps = {"drone1": {"drone_core_git_sha": "facefeed5678", "px4_params": {"NAV_DLL_ACT": 2, "RTL_RETURN_ALT": 30.0}}}
    rf._fence_status = {"drone1": {"hash": "feedface9999"}}
    rf._fence_pushed_hash = {"drone1": "feedface9999"}
    rf._onboard_flights_index = {"drone1": [entry_no_sha]}
    rf._needs_index_refresh = set()

    class _DummyRos:
        is_connected = True

    rf._ros = _DummyRos()
    svc_calls = []

    def _fake_call(name, service, service_type, args=None):
        svc_calls.append((name, service, service_type, dict(args or {})))
        off = int(args["offset"])
        lim = int(args["limit"])
        chunk = onboard_rows[off : off + lim]
        return {
            "success": True,
            "message": "ok",
            "metadata_json": json.dumps(entry_no_sha),
            "samples_jsonl": [json.dumps(r) for r in chunk],
            "has_more": (off + len(chunk)) < len(onboard_rows),
        }

    rf.call = _fake_call
    rf._sync_onboard_flights_once()

    # 250 samples fetched in 2 chunks (200 + 50)
    assert len(svc_calls) == 2
    assert svc_calls[0][3] == {"flight_id": fid, "offset": 0, "limit": 200}
    assert svc_calls[1][3] == {"flight_id": fid, "offset": 200, "limit": 200}

    rep = store.get_report(fid)
    assert rep is not None
    assert rep["samples_count"] == 250
    assert rep["recording"]["onboard_backfilled"] is True
    assert rep["recording"]["backfilled_samples"] == 250
    assert rep["recording"]["px4_ulog_sha256"] is None

    # 1.5 s later, flight_spooler publishes settled .ulg SHA-256 -> stamped without re-downloading 250 samples!
    entry_with_sha = {
        **entry_no_sha,
        "px4_ulog_file": "2026-11-20/06_00_00.ulg",
        "px4_ulog_sha256": "abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789",
    }
    rf._onboard_flights_index = {"drone1": [entry_with_sha]}
    rf._sync_onboard_flights_once()
    assert len(svc_calls) == 2  # zero extra sample fetches!

    rep2 = store.get_report(fid)
    assert rep2["version"]["px4_ulog_sha256"] == entry_with_sha["px4_ulog_sha256"]
    assert rep2["recording"]["px4_ulog_sha256"] == entry_with_sha["px4_ulog_sha256"]
    assert rep2["recording"]["px4_ulog_file"] == "2026-11-20/06_00_00.ulg"


def test_interrupted_orphan_jsonl_across_utc_second_boundary_merges_without_duplicate(tmp_path):
    store = flights.FlightStore(tmp_path)
    cloud_id = "20261120-060512_drone1"
    onboard_id = "20261120-060513_drone1"
    base_t = 1795154712.98

    # Cloud wrote 10 pre-outage `.jsonl` rows before rosbridge dropped (no `.report.json` written yet)
    cloud_rows = [_mk_stamped_row(round(base_t + i * 0.25, 3), 0.0 if i == 0 else 15.0, arrival_skew_s=0.05) for i in range(10)]
    (tmp_path / f"{cloud_id}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in cloud_rows))

    # Onboard spooler named the flight at 06:05:13 (+20 ms across UTC second boundary) and recorded 40 samples through disarm
    onboard_rows = [
        _mk_stamped_row(
            round(base_t + i * 0.25, 3),
            0.0 if i in (0, 39) else 25.0,
            nav="AUTO_RTL" if i >= 12 else "AUTO_TAKEOFF",
            armed="DISARMED" if i == 39 else "ARMED",
            fs=["gcs_connection_lost"] if 12 <= i < 39 else [],
        )
        for i in range(40)
    ]
    entry = {
        "id": onboard_id,
        "start_time": onboard_rows[0]["t"],
        "end_time": onboard_rows[-1]["t"],
        "home_z": 0.0,
        "samples_count": 40,
        "complete": True,
        "px4_ulog_file": "2026-11-20/06_05_13.ulg",
        "px4_ulog_sha256": "1111222233334444555566667777888899990000aaaabbbbccccddddeeeeffff",
    }

    assert store.find_matching_flight_id("drone1", entry) == cloud_id
    rep = store.sync_onboard_flight("drone1", entry, onboard_samples=onboard_rows)
    assert rep["id"] == cloud_id
    assert rep["samples_count"] == 40
    assert rep["recording"]["onboard_flight_id"] == onboard_id
    assert rep["recording"]["backfilled_samples"] == 30
    assert len(store.list_reports(drone="drone1")) == 1
    assert not (tmp_path / f"{onboard_id}.report.json").exists()


def test_rtl_followed_by_failsafe_hold_at_rtl_ceiling_does_not_flag_overshoot():
    base_t = 1795155082.0
    samples = [
        _mk_stamped_row(base_t + 0.0, 0.0, nav="AUTO_TAKEOFF"),
        _mk_stamped_row(base_t + 5.0, 20.0, nav="AUTO_LOITER"),
        _mk_stamped_row(base_t + 10.0, 29.8, nav="AUTO_RTL"),
        # GCS link loss during AUTO_RTL briefly enters 5 s AUTO_LOITER Hold at 29.86 m before resuming AUTO_RTL
        _mk_stamped_row(base_t + 15.0, 29.86, nav="AUTO_LOITER", fs=["gcs_connection_lost"]),
        _mk_stamped_row(base_t + 20.0, 29.9, nav="AUTO_RTL", fs=["gcs_connection_lost"]),
        _mk_stamped_row(base_t + 40.0, 0.0, nav="AUTO_LOITER", armed="DISARMED"),
    ]
    vstamp = flights.build_version_stamp(
        caps={"drone_core_git_sha": "facefeed5678", "px4_params": {"NAV_DLL_ACT": 2, "RTL_RETURN_ALT": 30.0}},
        git_sha="cafebabe1234",
    )
    rep = flights.build_report(
        "20261120-061123_drone2",
        "drone2",
        samples[0]["t"],
        samples[-1]["t"],
        samples,
        [{"command": "takeoff", "operator": "pilot1", "args": {"altitude": 20.0}}],
        version=vstamp,
    )
    assert rep["altitude"]["overshoot_m"] == 0.0
    assert rep["verdict"] == "WARNING"
    assert all(f["subsystem"] != "Vertical Position Controller" for f in rep["findings"])


def test_gps_loss_auto_descend_does_not_false_positive_frozen_amsl_drift():
    base_t = 1795159419.0
    samples = [
        {
            "t": base_t + 0.0,
            "agl": 0.0,
            "altitude": 247.03,
            "global_position_valid": True,
            "position_valid": True,
            "position_trusted": True,
            "gps_fix_type": "3D",
            "gps_satellites_used": 10,
            "gps_hdop": 0.70,
            "gps_vdop": 1.10,
            "gps_accuracy_horizontal": 0.90,
            "gps_accuracy_vertical": 1.78,
            "nav_state": "AUTO_TAKEOFF",
            "arming_state": "ARMED",
            "landing_state": "ON_GROUND",
        },
        {
            "t": base_t + 15.0,
            "agl": 29.91,
            "altitude": 277.02,
            "global_position_valid": True,
            "position_valid": True,
            "position_trusted": True,
            "gps_fix_type": "3D",
            "gps_satellites_used": 10,
            "gps_hdop": 0.72,
            "gps_vdop": 1.14,
            "gps_accuracy_horizontal": 0.92,
            "gps_accuracy_vertical": 1.80,
            "nav_state": "AUTO_LOITER",
            "arming_state": "ARMED",
            "landing_state": "AIRBORNE",
        },
        # GPS lost at ~30 m above Home: VehicleGlobalPosition.alt freezes at 277.02 while baro descends to 0.56 m above Home
        {
            "t": base_t + 25.0,
            "agl": 22.0,
            "altitude": 277.02,
            "global_position_valid": False,
            "position_valid": False,
            "position_trusted": False,
            "gps_fix_type": "NONE",
            "gps_satellites_used": 0,
            "gps_hdop": 100.0,
            "gps_vdop": 100.0,
            "gps_accuracy_horizontal": 100.0,
            "gps_accuracy_vertical": 100.0,
            "nav_state": "AUTO_DESCEND",
            "arming_state": "ARMED",
            "landing_state": "AIRBORNE",
            "failsafe_reasons": ["global_position_invalid", "local_position_invalid"],
            "estimator_warnings": ["dead_reckoning", "no_position_aiding"],
        },
        {
            "t": base_t + 68.0,
            "agl": 0.56,
            "altitude": 277.02,
            "global_position_valid": False,
            "position_valid": False,
            "position_trusted": False,
            "gps_fix_type": "NONE",
            "gps_satellites_used": 0,
            "gps_hdop": 100.0,
            "gps_vdop": 100.0,
            "gps_accuracy_horizontal": 100.0,
            "gps_accuracy_vertical": 100.0,
            "nav_state": "AUTO_DESCEND",
            "arming_state": "DISARMED",
            "landing_state": "LANDED",
            "failsafe_reasons": ["global_position_invalid", "local_position_invalid"],
            "estimator_warnings": ["no_position_aiding"],
        },
    ]
    rep = flights.build_report("20261120-072339_drone1", "drone1", samples[0]["t"], samples[-1]["t"], samples, [])
    assert rep["altitude"]["amsl_drift_m"] is None
    assert rep["verdict"] == "WARNING"
    assert all("AMSL altitude reference drifted" not in f["title"] for f in rep["findings"])
    fs_finding = next(f for f in rep["findings"] if f["subsystem"].startswith("Failsafe"))
    assert "AUTO_DESCEND" in fs_finding["detail"]
    assert rep["navigation"]["gps_loss_samples"] == 2
    assert rep["navigation"]["hdop_max"] == 0.72
    assert rep["navigation"]["h_acc_max_m"] == 0.92
    csv_text = flights.build_csv(samples, start_t=samples[0]["t"], report=rep)
    data_lines = [l for l in csv_text.splitlines() if l and not l.startswith("#")]
    reader = list(csv.DictReader(io.StringIO("\n".join(data_lines))))
    assert reader[0]["gps_eph_m"] == "0.9"
    assert reader[0]["gps_epv_m"] == "1.78"



def _row(t, agl, nav, x=0.0, y=0.0, land="AIRBORNE", armed="ARMED", fs=None, gps="3D", sats=10, pv=True):
    return {"t": t, "agl": agl, "altitude": 250.0 + agl, "nav_state": nav, "local_x": x, "local_y": y,
            "landing_state": land, "arming_state": armed, "failsafe_reasons": fs or [], "gps_fix_type": gps,
            "gps_satellites_used": sats, "position_valid": pv, "global_position_valid": pv}


_VER = {"git_sha": "abc", "px4_params": {"RTL_RETURN_ALT": 30.0, "GF_ACTION": 3, "RTL_TYPE": 0}}


def test_classifies_geofence_breach_rtl():
    s = [_row(0, 0, "AUTO_TAKEOFF", land="ON_GROUND"), _row(10, 20, "AUTO_LOITER", x=40),
         _row(12, 20, "AUTO_LOITER", x=40, fs=["geofence_breached"]),
         _row(13.5, 22, "AUTO_RTL", x=40, fs=["geofence_breached"]), _row(25, 30, "AUTO_RTL", x=10),
         _row(50, 0.1, "AUTO_RTL", x=0.3, land="LANDED", armed="DISARMED")]
    rep = flights.build_report("f1", "drone1", 0, 50, s, [], version=_VER)
    f = next(x for x in rep["findings"] if x.get("code") == "geofence_breach_rtl")
    assert f["severity"] == "INFO" and "1.5 s" in f["title"]
    assert "rally_point_landing" not in [x.get("code") for x in rep["findings"]]     # back at Home
    s2 = s[:3] + [_row(20, 20, "AUTO_LOITER", x=45, fs=["geofence_breached"])]
    f2 = flights.classify_bvlos_events(s2, _VER)[0]
    assert f2["code"] == "geofence_breach_rtl" and f2["severity"] == "CRITICAL"


def test_classifies_rally_point_landing():
    ver_rp = {**_VER, "rally_points": [{"name": "R1", "lat": 46.999, "lon": 7.999, "alt_m": 0.0, "north_m": 5.1, "east_m": -27.8}]}
    s = [_row(0, 0, "AUTO_TAKEOFF", land="ON_GROUND"), _row(10, 18, "AUTO_LOITER", x=7.5, y=-41.7),
         _row(12, 18, "AUTO_RTL", x=7.5, y=-41.7), _row(20, 29.9, "AUTO_RTL", x=6, y=-33),
         _row(60, 0.2, "AUTO_RTL", x=5.1, y=-27.8, land="LANDED", armed="DISARMED")]
    rep = flights.build_report("f2", "drone1", 0, 60, s, [], version=ver_rp)
    codes = [x.get("code") for x in rep["findings"]]
    assert codes[0] == "rally_point_landing" and rep["verdict"] == "NOMINAL"
    assert "28.3 m from Home" in rep["findings"][0]["title"] and "29.9 m above Home" in rep["findings"][0]["detail"]


def test_classifies_gps_loss_controlled_descent_and_runaway():
    s = [_row(0, 0, "AUTO_TAKEOFF", land="ON_GROUND"), _row(15, 30, "AUTO_LOITER"),
         _row(16, 30, "AUTO_LOITER", gps="NONE", sats=0),
         _row(21, 29.9, "AUTO_DESCEND", gps="NONE", sats=0, pv=False, fs=["local_position_invalid"]),
         _row(67, 0.5, "AUTO_DESCEND", gps="NONE", sats=0, pv=False, land="LANDED", armed="DISARMED")]
    f = flights.classify_bvlos_events(s, _VER)
    assert [x["code"] for x in f] == ["gps_loss_controlled_descent"]
    assert f[0]["severity"] == "INFO" and "0.64 m/s" in f[0]["title"] and "disarmed" in f[0]["detail"]
    climb = s[:3] + [_row(20, 36, "AUTO_DESCEND", gps="NONE", sats=0, pv=False)] + s[3:]
    assert flights.classify_bvlos_events(climb, _VER)[0]["severity"] == "WARNING"     # 6 m climb after loss
    no_descend = s[:3] + [_row(30, 30, "AUTO_LOITER", gps="NONE", sats=0, pv=False)]
    assert flights.classify_bvlos_events(no_descend, _VER)[0]["severity"] == "CRITICAL"


def test_faa_bundle_is_deterministic_and_checksummed(tmp_path):
    import hashlib as _h
    import zipfile
    store = flights.FlightStore(tmp_path)
    s = [{"t": 100.0, "agl": 0.0, "altitude": 250.0, "landing_state": "ON_GROUND", "arming_state": "ARMED"},
         {"t": 110.0, "agl": 20.0, "altitude": 270.0, "landing_state": "AIRBORNE", "arming_state": "ARMED"},
         {"t": 130.0, "agl": 0.0, "altitude": 250.1, "landing_state": "LANDED", "arming_state": "DISARMED"}]
    fid = "20261123-000000_drone1"
    (tmp_path / f"{fid}.jsonl").write_text("".join(json.dumps(x) + "\n" for x in s))
    ver = {"git_sha": "abc1234def56", "px4_params": {"NAV_DLL_ACT": 2}, "px4_ulog_sha256": "ab" * 32,
           "px4_ulog_file": "2026-11-23/00_00_00.ulg"}
    rec = [{"command": "preflight_receipt", "args": {"drone": "drone1", "time": 99.0, "checks": {"gps": True, "battery": True},
                                                    "manifest": {"hash": "0123456789ab"}, "signature": "f" * 64}}]
    rep = flights.build_report(fid, "drone1", 100.0, 130.0, s, rec, version=ver)
    (tmp_path / f"{fid}.report.json").write_text(json.dumps(rep))
    man = {"release": "frozen-abc1234", "px4_firmware_version": "1.18.0", "_comment": "x"}
    a, b = flights.build_bundle(store, fid, man), flights.build_bundle(store, fid, man)
    assert a == b                                            # deterministic bytes
    z = zipfile.ZipFile(io.BytesIO(a))
    names = sorted(n.split("/", 1)[1] for n in z.namelist())
    assert names == sorted([f"{fid}.report.json", f"{fid}.csv", f"{fid}.jsonl", "bvlos_release.json", "SUMMARY.md",
                            "PX4_ULOG.sha256", "SHA256SUMS.txt"])
    sums = z.read(f"{fid}/SHA256SUMS.txt").decode().splitlines()
    for line in sums:                                        # every line checks out, as "sha256sum -c" needs
        h, n = line.split("  ", 1)
        assert _h.sha256(z.read(f"{fid}/{n}")).hexdigest() == h
    assert z.read(f"{fid}/PX4_ULOG.sha256").decode() == "ab" * 32 + "  00_00_00.ulg\n"
    summ = z.read(f"{fid}/SUMMARY.md").decode()
    assert "Passed 2/2 checks" in summ and "abc1234def56" in summ and "frozen-abc1234" in summ
    assert "_comment" not in z.read(f"{fid}/bvlos_release.json").decode()
    assert flights.build_bundle(store, "../etc/passwd", man) is None and flights.build_bundle(store, "nope_drone1", man) is None


def test_bundle_endpoint(tmp_path):
    f = FakeFleet()
    a = appmod.create_app(fleet=f, tokens={"tr": "alice"}, log_path=tmp_path / "log.jsonl", control_path=tmp_path / "c.json",
                          jobs_path=tmp_path / "j.json", geofence_path=tmp_path / "g.json", plugins={})
    c = TestClient(a)
    store = flights.FlightStore(tmp_path / "flights")
    s = [{"t": 1.0, "agl": 0.0, "landing_state": "ON_GROUND"}, {"t": 5.0, "agl": 0.0, "landing_state": "LANDED", "arming_state": "DISARMED"}]
    fid = "20261123-000001_drone1"
    (store.dir / f"{fid}.jsonl").write_text("".join(json.dumps(x) + "\n" for x in s))
    (store.dir / f"{fid}.report.json").write_text(json.dumps(flights.build_report(fid, "drone1", 1.0, 5.0, s, [])))
    r = c.get(f"/api/v1/flights/{fid}/bundle.zip", headers={"Authorization": "Bearer tr"})
    assert r.status_code == 200 and r.headers["content-type"] == "application/zip" and r.content[:2] == b"PK"
    assert c.get("/api/v1/flights/missing_drone1/bundle.zip", headers={"Authorization": "Bearer tr"}).status_code == 404



def test_daa_audit_trail_in_report_findings_and_csv():
    s = [_row(0, 0, "AUTO_TAKEOFF", land="ON_GROUND"), _row(10, 30, "PATROL", x=20),
         _row(40, 30, "AUTO_RTL", x=15), _row(70, 0.1, "AUTO_RTL", land="LANDED", armed="DISARMED")]
    ev = [{"time": "2026-11-23T04:45:54Z", "command": "traffic_alert", "drone": "drone1",
           "args": {"icao": "00f022", "callsign": "SIMDAA1", "tier": "caution", "range_m": 3001.1}},
          {"time": "2026-11-23T04:46:00Z", "command": "traffic_alert", "drone": "drone1",
           "args": {"icao": "00f022", "callsign": "SIMDAA1", "tier": "warning", "range_m": 2721.8}},
          {"time": "2026-11-23T04:46:01Z", "command": "traffic_avoidance_triggered", "drone": "drone1",
           "args": {"icao": "00f022", "callsign": "SIMDAA1", "range_m": 2700.0, "prev_mode": "PATROL", "action": "AUTO_RTL"}},
          {"time": "2026-11-23T04:47:00Z", "command": "landing_zone_occupied", "drone": "drone1", "message": "person 3 m",
           "args": {"occupants": [{"label": "person", "distance_m": 3.0}]}}]
    rep = flights.build_report("daa_drone1", "drone1", 0, 70, s, ev, version=_VER)
    d = rep["daa"]
    assert (d["caution_alerts"], d["warning_alerts"], d["avoidance_triggered"], d["landing_zone_occupied"]) == (1, 1, 1, 1)
    assert d["aircraft"] == ["00f022"] and d["closest_range_m"] == 2700.0 and d["recovered"] is True
    assert [t["event"] for t in d["timeline"]] == ["traffic_advisory", "traffic_conflict_warning", "traffic_avoidance_triggered", "landing_zone_occupied"]
    codes = {f.get("code"): f["severity"] for f in rep["findings"]}
    assert codes["traffic_avoidance_triggered"] == "INFO" and codes["traffic_conflict_warning"] == "INFO"
    assert codes["landing_zone_occupied"] == "WARNING" and rep["verdict"] == "WARNING"
    csv_text = flights.build_csv(s, report=rep)
    assert "# daa_warning_alerts: 1" in csv_text and "# daa_avoidance_triggered: 1" in csv_text and "traffic_conflict_warning" in csv_text


def test_unanswered_traffic_warning_is_a_warning():
    s = [_row(0, 0, "AUTO_TAKEOFF", land="ON_GROUND"), _row(10, 30, "PATROL"), _row(60, 30, "PATROL")]
    ev = [{"time": "t", "command": "traffic_alert", "args": {"icao": "a1", "tier": "warning", "range_m": 400.0}}]
    rep = flights.build_report("daa2_drone1", "drone1", 0, 60, s, ev, version=_VER)
    f = next(f for f in rep["findings"] if f.get("code") == "traffic_conflict_warning")
    assert f["severity"] == "CRITICAL" and "No avoidance" in f["detail"]
    assert rep["verdict"] == "ANOMALY"



def test_offline_flight_report_pending_until_backfill_then_has_onboard_events(tmp_path, monkeypatch):
    import threading
    import fleet as fleetmod

    store = flights.FlightStore(tmp_path / "flights")
    rf = fleetmod.RosFleet.__new__(fleetmod.RosFleet)
    rf._lock = threading.Lock()
    rf._stop = threading.Event()
    rf._backfill_wake = threading.Event()
    rf._flight_store = store
    rf._events_fn = lambda d, t0, t1: []
    rf._flight_logs = {}
    rf._caps = {"drone1": {"drone_core_git_sha": "facefeed5678"}}
    rf._fence_status = {}
    rf._fence_pushed_hash = {}
    rf._needs_index_refresh = set()
    rf._onboard_flights_index = {"drone1": []}          # this drone has an onboard spooler

    class _DummyRos:
        is_connected = True

    rf._ros = _DummyRos()
    base = 1795154400.0
    clock = [base]
    monkeypatch.setattr(fleetmod.time, "time", lambda: clock[0])
    for i in range(8):                                    # 2 s live, then the ground link drops
        clock[0] = base + i * 0.25
        rf._record_flight_sample("drone1", {"arming_state": "ARMED", "local_z": -20.0, "nav_state": "AUTO_LOITER"})
    clock[0] = base + 40.0                                # reconnect after an offline RTL and landing
    rf._record_flight_sample("drone1", {"arming_state": "DISARMED", "local_z": 0.0, "nav_state": "AUTO_LAND"})
    fid = store.list_reports()[0]["id"]
    rep = store.get_report(fid)
    assert rep["recording"]["backfill_pending"] is True
    assert rep["findings"][0]["title"] == "Report incomplete: waiting for the drone's onboard log"

    a = appmod.create_app(fleet=FakeFleet(), tokens={"tr": "alice"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "c.json", jobs_path=tmp_path / "j.json",
                          geofence_path=tmp_path / "g.json", plugins={})
    r = TestClient(a).get(f"/api/v1/flights/{fid}/bundle.zip", headers={"Authorization": "Bearer tr"})
    assert r.status_code == 409 and "onboard log" in r.json()["detail"]

    onboard_rows = [_mk_stamped_row(round(base + i * 0.25, 3), 0.0 if i in (0, 159) else 20.0,
                                    nav="AUTO_RTL" if i >= 40 else "AUTO_LOITER",
                                    armed="DISARMED" if i == 159 else "ARMED") for i in range(160)]
    onboard_events = [
        {"time": "2026-11-20T06:00:12Z", "t": base + 12.0, "operator": "onboard", "drone": "drone1",
         "command": "traffic_avoidance_triggered", "ok": True, "message": "drone left AUTO_LOITER for AUTO_RTL",
         "args": {"icao": "abc123", "range_m": 390.0, "prev_mode": "AUTO_LOITER", "action": "AUTO_RTL"}},
    ]
    entry = {"id": "20261120-060000_drone1", "start_time": onboard_rows[0]["t"], "end_time": onboard_rows[-1]["t"],
             "home_z": 0.0, "samples_count": len(onboard_rows), "complete": True, "events_count": 1}

    def _fake_call(name, service, service_type, args=None):
        off, lim = int(args["offset"]), int(args["limit"])
        chunk = onboard_rows[off: off + lim]
        return {"success": True, "metadata_json": json.dumps({**entry, "events": onboard_events}),
                "samples_jsonl": [json.dumps(x) for x in chunk], "has_more": off + len(chunk) < len(onboard_rows)}

    rf.call = _fake_call
    rf._onboard_flights_index = {"drone1": [entry]}
    rf._sync_onboard_flights_once()
    rep = store.get_report(fid)
    assert rep["recording"]["backfill_pending"] is False and rep["recording"]["onboard_backfilled"] is True
    assert rep["recording"]["onboard_events"] == 1
    assert rep["daa"]["avoidance_triggered"] == 1
    assert store.needs_onboard_sync("drone1", entry) == (False, False, fid)
    assert store.needs_onboard_sync("drone1", {**entry, "events_count": 2})[0] is True   # a later onboard event


def test_merge_onboard_events_drops_ones_the_ground_logged():
    g = [{"time": "2026-11-20T06:00:12Z", "command": "traffic_avoidance_triggered", "args": {"icao": "abc123"}}]
    o = [{"time": "2026-11-20T06:00:13Z", "t": 1795154413.2, "command": "traffic_avoidance_triggered",
          "args": {"icao": "abc123"}},
         {"time": "2026-11-20T06:00:05Z", "t": 1795154405.0, "command": "traffic_alert", "args": {"icao": "abc123"}}]
    out = flights.merge_onboard_events(g, o)
    assert [e["command"] for e in out] == ["traffic_alert", "traffic_avoidance_triggered"]
    assert out[1] is g[0]
    # SITL 2026-12-07: the fleet API names a simulated aircraft "~f00001", traffic_bridge "f00001": same one
    g2 = [{"time": "2026-12-07T19:22:49Z", "command": "traffic_alert", "args": {"icao": "~f00001", "tier": "warning"}}]
    o2 = [{"time": "2026-12-07T19:22:50Z", "command": "traffic_alert", "args": {"icao": "f00001", "tier": "warning"}}]
    assert flights.merge_onboard_events(g2, o2) == g2


def test_mavlink_ulog_identity_and_status_passthrough(tmp_path):
    store = flights.FlightStore(tmp_path)
    fid = "20261120-080000_drone1"
    base_t = 1795161600.0
    rows = [
        _mk_stamped_row(base_t, 0.0, nav="AUTO_TAKEOFF"),
        _mk_stamped_row(base_t + 10.0, 20.0, nav="AUTO_LOITER"),
        _mk_stamped_row(base_t + 20.0, 0.0, nav="AUTO_LAND", armed="DISARMED"),
    ]
    entry_initial = {
        "id": fid,
        "start_time": rows[0]["t"],
        "end_time": rows[-1]["t"],
        "home_z": 0.0,
        "samples_count": len(rows),
        "complete": True,
        "px4_ulog_file": None,
        "px4_ulog_sha256": None,
        "px4_ulog_status": None,
    }
    rep1 = store.sync_onboard_flight("drone1", entry_initial, onboard_samples=rows)
    assert rep1["recording"]["px4_ulog_file"] is None
    assert rep1["recording"]["px4_ulog_status"] is None

    # Metadata-only update with log_id=0 (falsy int!), mtime_utc, status='ok', file=None
    sha = "ab" * 32
    entry_mav = {
        **entry_initial,
        "px4_ulog_sha256": sha,
        "px4_ulog_status": "ok",
        "px4_log_id": 0,
        "px4_log_mtime_utc": "2026-11-20T08:00:21Z",
    }
    assert store.needs_onboard_sync("drone1", entry_mav) == (False, True, fid)
    rep2 = store.sync_onboard_flight("drone1", entry_mav, onboard_samples=None)
    for section in (rep2["recording"], rep2["version"]):
        assert section["px4_ulog_file"] is None
        assert section["px4_ulog_sha256"] == sha
        assert section["px4_ulog_status"] == "ok"
        assert section["px4_log_id"] == 0
        assert section["px4_log_mtime_utc"] == "2026-11-20T08:00:21Z"
    assert store.needs_onboard_sync("drone1", entry_mav) == (False, False, fid)

    csv_meta = flights.parse_csv_metadata(store.get_csv(fid))
    assert csv_meta["px4_ulog_file"] is None
    assert csv_meta["px4_ulog_sha256"] == sha
    assert csv_meta["px4_ulog_status"] == "ok"
    assert csv_meta["px4_log_id"] == 0
    assert csv_meta["px4_log_mtime_utc"] == "2026-11-20T08:00:21Z"


def test_daa_warning_requires_post_warning_response_within_budget():
    base = 1795409160.0
    warn_ev = [{
        "time": "2026-11-23T04:46:10Z",
        "t": base + 10.0,
        "operator": "traffic",
        "command": "traffic_alert",
        "drone": "drone1",
        "args": {"icao": "a1b2c3", "tier": "warning", "range_m": 410.0},
    }]
    # Loiter before warning + continues flying + normal AUTO_LAND at the end + no avoidance -> CRITICAL unanswered
    s_unanswered = [
        _row(base + 0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"),
        _row(base + 5.0, 25.0, "AUTO_LOITER"),
        _row(base + 10.0, 25.0, "AUTO_LOITER"),
        _row(base + 25.0, 25.0, "AUTO_LOITER"),
        _row(base + 45.0, 10.0, "AUTO_LAND"),
        _row(base + 55.0, 0.0, "AUTO_LAND", land="LANDED", armed="DISARMED"),
    ]
    rep_unans = flights.build_report("daa_unans_drone1", "drone1", base, base + 55.0, s_unanswered, warn_ev, version=_VER)
    f_unans = next(f for f in rep_unans["findings"] if f.get("code") == "traffic_conflict_warning")
    assert f_unans["severity"] == "CRITICAL"
    assert rep_unans["daa"]["recovered"] is False
    assert rep_unans["verdict"] == "ANOMALY"

    # RTL 2 s after warning -> answered (INFO)
    s_fast = [
        _row(base + 0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"),
        _row(base + 5.0, 25.0, "PATROL"),
        _row(base + 12.0, 25.0, "AUTO_RTL"),
        _row(base + 40.0, 0.0, "AUTO_RTL", land="LANDED", armed="DISARMED"),
    ]
    rep_fast = flights.build_report("daa_fast_drone1", "drone1", base, base + 40.0, s_fast, warn_ev, version=_VER)
    f_fast = next(f for f in rep_fast["findings"] if f.get("code") == "traffic_conflict_warning")
    assert f_fast["severity"] == "INFO"
    assert rep_fast["daa"]["recovered"] is True

    # RTL 5 s after warning -> WARNING with measured delay
    s_slow = [
        _row(base + 0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"),
        _row(base + 5.0, 25.0, "PATROL"),
        _row(base + 15.0, 25.0, "AUTO_RTL"),
        _row(base + 45.0, 0.0, "AUTO_RTL", land="LANDED", armed="DISARMED"),
    ]
    rep_slow = flights.build_report("daa_slow_drone1", "drone1", base, base + 45.0, s_slow, warn_ev, version=_VER)
    f_slow = next(f for f in rep_slow["findings"] if f.get("code") == "traffic_conflict_warning")
    assert f_slow["severity"] == "WARNING"
    assert "5.0 s" in f_slow["detail"] or "5.0 s" in f_slow["title"]


def test_daa_report_descend_hold_from_loiter_and_warning_fields():
    import pytest

    base = 1795410000.0
    # Drone already in AUTO_LOITER at 30 m; warning arrives at +10 s, DESCEND_HOLD accepted at +11.2 s (nav_state stays AUTO_LOITER)
    samples = [
        _row(base + 0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"),
        _row(base + 5.0, 30.0, "AUTO_LOITER"),
        _row(base + 11.0, 30.0, "AUTO_LOITER"),
        _row(base + 20.0, 20.0, "AUTO_LOITER"),
        _row(base + 45.0, 30.0, "AUTO_RTL"),
        _row(base + 70.0, 0.0, "AUTO_RTL", land="LANDED", armed="DISARMED"),
    ]
    events = [
        {
            "time": "2026-11-23T05:00:10Z",
            "t": base + 10.0,
            "operator": "traffic",
            "drone": "drone1",
            "command": "traffic_alert",
            "ok": False,
            "args": {"icao": "abc123", "callsign": "N123", "tier": "warning", "alt_datum": "pressure", "range_m": 1500.0, "rel_alt_m": 60.0},
        },
        {
            "time": "2026-11-23T05:00:11Z",
            "t": base + 11.2,
            "operator": "drone_core",
            "drone": "drone1",
            "command": "traffic_avoidance_triggered",
            "ok": True,
            "args": {"icao": "abc123", "callsign": "N123", "phase": "START", "action": "DESCEND_HOLD", "result": "accepted",
                     "alt_datum": "pressure", "prev_mode": "AUTO_LOITER", "range_m": 1430.0, "target_alt_amsl_m": 120.0},
        },
        {
            "time": "2026-11-23T05:00:45Z",
            "t": base + 45.0,
            "operator": "drone_core",
            "drone": "drone1",
            "command": "traffic_avoidance_cleared",
            "ok": True,
            "args": {"icao": "abc123", "phase": "CLEARED", "action": "RTL", "result": "accepted", "alt_datum": "pressure"},
        },
    ]
    rep = flights.build_report("daa_descend_drone1", "drone1", base, base + 70.0, samples, events, version=_VER)
    d = rep["daa"]
    assert d["warning_alerts"] == 1 and d["avoidance_triggered"] == 1 and d["unanswered_warnings"] == 0
    assert d["recovered"] is True and d["max_response_delay_s"] == pytest.approx(1.2, abs=0.01)
    wr = d["warning_responses"][0]
    assert wr["answered"] is True
    assert wr["action"] == "DESCEND_HOLD"
    assert wr["alt_datum"] == "pressure"
    assert wr["warning_time"] == "2026-11-23T05:00:10Z"
    assert wr["response_time_s"] == pytest.approx(1.2, abs=0.01)
    assert rep["verdict"] == "NOMINAL"

    # Ground / manual / PX4-failsafe ALERT_ONLY event also records action="ALERT_ONLY" with datum and response_time_s
    alert_only_events = [
        {
            "time": "2026-11-23T05:10:00Z",
            "t": base + 10.0,
            "operator": "traffic",
            "drone": "drone1",
            "command": "traffic_alert",
            "ok": False,
            "args": {"icao": "def456", "tier": "warning", "alt_datum": "hae", "range_m": 800.0},
        },
        {
            "time": "2026-11-23T05:10:00Z",
            "t": base + 10.3,
            "operator": "drone_core",
            "drone": "drone1",
            "command": "traffic_avoidance_alert",
            "ok": True,
            "args": {"icao": "def456", "phase": "ALERT_ONLY", "action": "NONE", "alt_datum": "hae", "reason": "pilot flying"},
        },
    ]
    d_ao = flights.daa_summary(alert_only_events, [_row(base + 10.0, 25.0, "POSCTL")])
    assert d_ao["unanswered_warnings"] == 0
    assert d_ao["warning_responses"][0]["action"] == "ALERT_ONLY"
    assert d_ao["warning_responses"][0]["alt_datum"] == "hae"
    assert d_ao["warning_responses"][0]["response_time_s"] == pytest.approx(0.3, abs=0.01)


def test_link_loss_outcome_and_return_latency():
    # Link loss while job keeps flying, then normal land -> CRITICAL
    s_ignored = [
        _row(0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"),
        _row(5.0, 25.0, "AUTO_LOITER"),
        _row(8.0, 25.0, "PATROL"),
        _row(10.0, 25.0, "PATROL", fs=["gcs_connection_lost"]),
        _row(25.0, 25.0, "PATROL", fs=["gcs_connection_lost"]),
        _row(35.0, 25.0, "PATROL"),
        _row(50.0, 10.0, "AUTO_LAND"),
        _row(60.0, 0.0, "AUTO_LAND", land="LANDED", armed="DISARMED"),
    ]
    rep_ign = flights.build_report("ll_ign_drone1", "drone1", 0.0, 60.0, s_ignored, [], version=_VER)
    assert rep_ign["verdict"] == "ANOMALY"
    assert any(f["severity"] == "CRITICAL" and "link" in f["title"].lower() for f in rep_ign["findings"])
    fs_generic = next(f for f in rep_ign["findings"] if f["subsystem"].startswith("Failsafe"))
    assert "AUTO_LOITER" not in fs_generic["detail"]

    # RTL 20 s after loss -> WARNING with time
    s_late = [
        _row(0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"),
        _row(8.0, 25.0, "PATROL"),
        _row(10.0, 25.0, "AUTO_LOITER", fs=["gcs_connection_lost"]),
        _row(30.0, 30.0, "AUTO_RTL", fs=["gcs_connection_lost"]),
        _row(60.0, 0.0, "AUTO_RTL", land="LANDED", armed="DISARMED"),
    ]
    rep_late = flights.build_report("ll_late_drone1", "drone1", 0.0, 60.0, s_late, [], version=_VER)
    f_late = next(f for f in rep_late["findings"] if f.get("code") == "link_loss_failsafe")
    assert f_late["severity"] == "WARNING"
    assert "20.0 s" in f_late["title"] or "20.0 s" in f_late["detail"]

    # RTL 5 s after loss -> handled (INFO)
    s_ok = [
        _row(0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"),
        _row(8.0, 25.0, "PATROL"),
        _row(10.0, 25.0, "AUTO_LOITER", fs=["gcs_connection_lost"]),
        _row(15.0, 30.0, "AUTO_RTL", fs=["gcs_connection_lost"]),
        _row(45.0, 0.0, "AUTO_RTL", land="LANDED", armed="DISARMED"),
    ]
    rep_ok = flights.build_report("ll_ok_drone1", "drone1", 0.0, 45.0, s_ok, [], version=_VER)
    f_ok = next(f for f in rep_ok["findings"] if f.get("code") == "link_loss_failsafe")
    assert f_ok["severity"] == "INFO"


def test_headline_is_worst_severity_finding():
    # Geofence breach handled by AUTO_RTL (INFO) + severe same-pad AMSL drift (CRITICAL) -> headline is CRITICAL
    s_drift = [
        {**_row(0.0, 0.0, "AUTO_TAKEOFF", x=0.0, y=0.0, land="ON_GROUND"), "altitude": 250.0},
        {**_row(10.0, 20.0, "AUTO_LOITER", x=40.0, y=0.0, fs=["geofence_breached"]), "altitude": 270.0},
        {**_row(11.0, 25.0, "AUTO_RTL", x=40.0, y=0.0, fs=["geofence_breached"]), "altitude": 275.0},
        {**_row(40.0, 0.0, "AUTO_RTL", x=0.2, y=0.0, land="LANDED", armed="DISARMED"), "altitude": 245.0},
    ]
    rep = flights.build_report("hl_drone1", "drone1", 0.0, 40.0, s_drift, [], version=_VER)
    assert rep["verdict"] == "ANOMALY"
    assert any(f["severity"] == "INFO" for f in rep["findings"])
    assert rep["findings"][0]["severity"] == "CRITICAL"
    assert rep["headline"] == rep["findings"][0]["title"]


def test_rtl_landing_spot_verified_against_recorded_rally_points():
    ver_with_rally = {
        **_VER,
        "rally_points": [{"name": "R1", "lat": 47.0002695, "lon": 8.0, "alt_m": 0.0, "north_m": 30.0, "east_m": 0.0}],
    }
    # 150 m from Home and 120 m from R1 -> CRITICAL
    s_far = [
        _row(0.0, 0.0, "AUTO_TAKEOFF", x=0.0, y=0.0, land="ON_GROUND"),
        _row(10.0, 25.0, "AUTO_RTL", x=80.0, y=0.0),
        _row(40.0, 0.1, "AUTO_RTL", x=150.0, y=0.0, land="LANDED", armed="DISARMED"),
    ]
    rep_far = flights.build_report("rp_far_drone1", "drone1", 0.0, 40.0, s_far, [], version=ver_with_rally)
    f_far = next(f for f in rep_far["findings"] if f.get("code") == "rally_point_landing")
    assert f_far["severity"] == "CRITICAL"
    assert "landed away from Home and every rally point" in (f_far["title"] + " " + f_far["detail"])
    assert "150.0 m" in (f_far["title"] + " " + f_far["detail"])

    # Within 10 m of recorded rally point R1 -> INFO
    s_at_rp = [
        _row(0.0, 0.0, "AUTO_TAKEOFF", x=0.0, y=0.0, land="ON_GROUND"),
        _row(10.0, 25.0, "AUTO_RTL", x=35.0, y=0.0),
        _row(40.0, 0.1, "AUTO_RTL", x=28.0, y=2.0, land="LANDED", armed="DISARMED"),
    ]
    rep_rp = flights.build_report("rp_ok_drone1", "drone1", 0.0, 40.0, s_at_rp, [], version=ver_with_rally)
    f_rp = next(f for f in rep_rp["findings"] if f.get("code") == "rally_point_landing")
    assert f_rp["severity"] == "INFO"

    # No rally data recorded -> WARNING "landing spot not verified"
    rep_none = flights.build_report("rp_none_drone1", "drone1", 0.0, 40.0, s_at_rp, [], version=_VER)
    f_none = next(f for f in rep_none["findings"] if f.get("code") == "rally_point_landing")
    assert f_none["severity"] == "WARNING"
    assert "landing spot not verified" in (f_none["title"] + " " + f_none["detail"]).lower()


def test_amsl_drift_omitted_when_landing_away_from_takeoff():
    ver_with_rally = {
        **_VER,
        "rally_points": [{"name": "R1", "lat": 47.0002695, "lon": 8.0, "alt_m": -4.0, "north_m": 30.0, "east_m": 0.0}],
    }
    s = [
        {**_row(0.0, 0.0, "AUTO_TAKEOFF", x=0.0, y=0.0, land="ON_GROUND"), "altitude": 250.0},
        {**_row(10.0, 20.0, "PATROL", x=25.0, y=0.0), "altitude": 270.0},
        {**_row(20.0, 30.0, "AUTO_RTL", x=30.0, y=0.0), "altitude": 280.0},
        {**_row(45.0, 0.0, "AUTO_RTL", x=30.0, y=0.0, land="LANDED", armed="DISARMED"), "altitude": 246.0},
    ]
    evs = [{"command": "takeoff", "operator": "pilot1", "args": {"altitude": 20.0}}]
    rep = flights.build_report("drift_rally_drone1", "drone1", 0.0, 45.0, s, evs, version=ver_with_rally)
    assert rep["altitude"]["amsl_drift_m"] is None
    assert rep["altitude"].get("amsl_drift_note")
    assert rep["altitude"]["overshoot_m"] == 0.0
    assert not any("AMSL altitude reference drifted" in f["title"] for f in rep["findings"])


def test_report_operator_skips_system_sources():
    s = [
        _row(0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"),
        _row(10.0, 20.0, "AUTO_LOITER"),
        _row(20.0, 0.0, "AUTO_LAND", land="LANDED", armed="DISARMED"),
    ]
    evs = [
        {"command": "takeoff", "operator": "pilot1", "args": {"altitude": 20.0}},
        {"command": "traffic_alert", "operator": "traffic", "args": {"icao": "abc123", "tier": "caution", "range_m": 900.0}},
        {"command": "job_end", "operator": "fleet-api", "args": {"plugin": "patrol"}},
        {"command": "mode_completed", "operator": "px4", "args": {"mode": "AUTO_LAND"}},
    ]
    rep = flights.build_report("op_drone1", "drone1", 0.0, 20.0, s, evs, version=_VER)
    assert rep["operator"] == "pilot1"

    rep_sys = flights.build_report("op_sys_drone1", "drone1", 0.0, 20.0, s, evs[1:], version=_VER)
    assert rep_sys["operator"] == "unknown"


def test_gps_fix_reports_unknown_and_worst_airborne():
    s_no_gps = [
        {"t": 0.0, "agl": 0.0, "landing_state": "ON_GROUND", "arming_state": "ARMED"},
        {"t": 10.0, "agl": 15.0, "landing_state": "AIRBORNE", "arming_state": "ARMED"},
        {"t": 20.0, "agl": 0.0, "landing_state": "LANDED", "arming_state": "DISARMED"},
    ]
    rep_no_gps = flights.build_report("gps_none_drone1", "drone1", 0.0, 20.0, s_no_gps, [], version=_VER)
    assert rep_no_gps["navigation"]["gps_fix"] == "UNKNOWN"

    s_degraded = [
        _row(0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND", gps="3D"),
        _row(10.0, 20.0, "AUTO_LOITER", land="AIRBORNE", gps="3D"),
        _row(15.0, 20.0, "AUTO_LOITER", land="AIRBORNE", gps="2D"),
        _row(25.0, 0.0, "AUTO_LAND", land="LANDED", armed="DISARMED", gps="3D"),
    ]
    rep_deg = flights.build_report("gps_deg_drone1", "drone1", 0.0, 25.0, s_degraded, [], version=_VER)
    assert rep_deg["navigation"]["gps_fix"] == "2D"
    assert rep_deg["navigation"]["gps_fix_first"] == "3D"


def test_sync_keeps_flight_time_stamp_and_unstamped_is_not_recorded(tmp_path):
    store = flights.FlightStore(tmp_path)
    fid = "20261125-010000_drone1"
    base_t = 1795500000.0
    cloud_rows = [_mk_stamped_row(base_t, 0.0, nav="AUTO_TAKEOFF")]
    onboard_rows = [
        _mk_stamped_row(base_t, 0.0, nav="AUTO_TAKEOFF"),
        _mk_stamped_row(base_t + 5.0, 20.0, nav="AUTO_LOITER"),
        _mk_stamped_row(base_t + 10.0, 0.0, nav="AUTO_LAND", armed="DISARMED"),
    ]
    (tmp_path / f"{fid}.jsonl").write_text(json.dumps(cloud_rows[0]) + "\n")
    flight_ver = {
        "git_sha": "111111111111",
        "drone_core_git_sha": None,
        "px4_params": {"NAV_DLL_ACT": 2, "RTL_RETURN_ALT": 30.0},
        "px4_params_sha256": "aaaaaaaaaaaa",
        "px4_params_source": "live_px4",
    }
    pre_rep = flights.build_report(fid, "drone1", base_t, base_t, cloud_rows, [], version=flight_ver)
    (tmp_path / f"{fid}.report.json").write_text(json.dumps(pre_rep))

    sync_ver = {
        "git_sha": "999999999999",
        "drone_core_git_sha": "222222222222",
        "px4_params": {"NAV_DLL_ACT": 0, "RTL_RETURN_ALT": 50.0},
        "px4_params_sha256": "bbbbbbbbbbbb",
        "px4_params_source": "live_px4",
    }
    entry = {"id": fid, "start_time": base_t, "end_time": base_t + 10.0, "samples_count": 3, "complete": True}
    synced = store.sync_onboard_flight("drone1", entry, onboard_samples=onboard_rows, version=sync_ver)
    assert synced["version"]["git_sha"] == "111111111111"
    assert synced["version"]["px4_params"] == {"NAV_DLL_ACT": 2, "RTL_RETURN_ALT": 30.0}
    assert synced["version"]["drone_core_git_sha"] == "222222222222"
    assert "drone_core_git_sha" in (synced["version"].get("sync_time_keys") or [])

    # Unstamped flight on disk -> marked not recorded, never stamped with current HEAD
    fid2 = "20261125-020000_drone1"
    (tmp_path / f"{fid2}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in onboard_rows))
    re_rep = store.reanalyze(fid2)
    assert re_rep["version"]["git_sha"] is None
    assert re_rep["version"].get("stamp_status") == "not_recorded"
    assert any(f["severity"] == "WARNING" and "not recorded" in f["title"].lower() for f in re_rep["findings"])


def test_bundle_uses_flight_time_manifest_and_flags_changed_manifest(tmp_path):
    import zipfile

    store = flights.FlightStore(tmp_path)
    s = [
        {"t": 100.0, "agl": 0.0, "local_x": 0.0, "local_y": 0.0, "altitude": 250.0, "landing_state": "ON_GROUND", "arming_state": "ARMED", "gps_fix_type": "3D"},
        {"t": 110.0, "agl": 20.0, "local_x": 0.0, "local_y": 0.0, "altitude": 270.0, "landing_state": "AIRBORNE", "arming_state": "ARMED", "gps_fix_type": "3D"},
        {"t": 120.0, "agl": 0.0, "local_x": 0.0, "local_y": 0.0, "altitude": 250.0, "landing_state": "LANDED", "arming_state": "DISARMED", "gps_fix_type": "3D"},
    ]
    # 1. Flight-time manifest snapshotted in version -> bundle uses it over export-time manifest
    fid1 = "20261125-030000_drone1"
    (tmp_path / f"{fid1}.jsonl").write_text("".join(json.dumps(x) + "\n" for x in s))
    flight_man = {"release": "frozen-1111111", "px4_firmware_version": "1.18.0", "px4_params": {"NAV_DLL_ACT": 2}}
    export_man = {"release": "frozen-9999999", "px4_firmware_version": "1.18.0", "px4_params": {"NAV_DLL_ACT": 0}}
    ver1 = {**_VER, "manifest": flight_man}
    rep1 = flights.build_report(fid1, "drone1", 100.0, 120.0, s, [], version=ver1)
    (tmp_path / f"{fid1}.report.json").write_text(json.dumps(rep1))
    z1 = zipfile.ZipFile(io.BytesIO(flights.build_bundle(store, fid1, export_man)))
    bundled_man1 = json.loads(z1.read(f"{fid1}/bvlos_release.json").decode())
    assert bundled_man1["release"] == "frozen-1111111"
    assert "frozen-1111111" in z1.read(f"{fid1}/SUMMARY.md").decode()

    # 2. No flight-time snapshot + export-time manifest differs from preflight receipt hash -> CRITICAL + SUMMARY note
    fid2 = "20261125-030001_drone1"
    (tmp_path / f"{fid2}.jsonl").write_text("".join(json.dumps(x) + "\n" for x in s))
    rec_ev = [{
        "command": "preflight_receipt",
        "operator": "pilot1",
        "args": {
            "drone": "drone1",
            "operator": "pilot1",
            "time": 99.0,
            "checks": {"software": True},
            "manifest": {"release": "frozen-1111111", "hash": "0123456789ab"},
            "signature": "a" * 64,
        },
    }]
    rep2 = flights.build_report(fid2, "drone1", 100.0, 120.0, s, rec_ev, version=_VER)
    (tmp_path / f"{fid2}.report.json").write_text(json.dumps(rep2))
    z2 = zipfile.ZipFile(io.BytesIO(flights.build_bundle(store, fid2, export_man)))
    summ2 = z2.read(f"{fid2}/SUMMARY.md").decode()
    bundled_rep2 = json.loads(z2.read(f"{fid2}/{fid2}.report.json").decode())
    assert "manifest changed since flight" in summ2.lower()
    assert bundled_rep2["verdict"] == "ANOMALY"
    assert any(f["severity"] == "CRITICAL" and "manifest" in f["title"].lower() for f in bundled_rep2["findings"])


def test_version_stamp_params_unavailable_without_live_or_sitl(tmp_path, monkeypatch):
    pfile = tmp_path / "px4_params.txt"
    pfile.write_text("NAV_DLL_ACT 2\nRTL_RETURN_ALT 30.0\n")
    monkeypatch.delenv("FLEET_API_SITL", raising=False)

    stamp_real = flights.build_version_stamp(caps={"drone_core_git_sha": "abc123456789"}, git_sha="deadbeef1234", params_path=pfile)
    assert stamp_real["px4_params"] is None
    assert stamp_real["px4_params_sha256"] is None
    assert stamp_real["px4_params_source"] == "unavailable"

    s = [_row(0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"), _row(10.0, 0.0, "AUTO_LAND", land="LANDED", armed="DISARMED")]
    rep = flights.build_report("p_unavail_drone1", "drone1", 0.0, 10.0, s, [], version=stamp_real)
    assert any(f["severity"] == "WARNING" and "unavailable" in (f["title"] + " " + f["detail"]).lower() for f in rep["findings"])

    monkeypatch.setenv("FLEET_API_SITL", "1")
    stamp_sitl = flights.build_version_stamp(caps={"drone_core_git_sha": "abc123456789"}, git_sha="deadbeef1234", params_path=pfile)
    assert stamp_sitl["px4_params_source"] == "sitl_baseline"
    assert stamp_sitl["px4_params"] == {"NAV_DLL_ACT": 2, "RTL_RETURN_ALT": 30.0}


def test_bundle_includes_readable_local_ulog_else_notes_drone_storage(tmp_path):
    import hashlib as _h
    import zipfile

    store = flights.FlightStore(tmp_path / "flights")
    s = [{"t": 1.0, "agl": 0.0, "local_x": 0.0, "local_y": 0.0, "landing_state": "ON_GROUND", "gps_fix_type": "3D"},
         {"t": 5.0, "agl": 0.0, "local_x": 0.0, "local_y": 0.0, "landing_state": "LANDED", "arming_state": "DISARMED", "gps_fix_type": "3D"}]

    # 1. Readable local SITL .ulg -> included in bundle and SHA256SUMS.txt
    ulog_bytes = b"ULog\x01\x12\x35\x01" + b"\x00" * 32
    ulog_sha = _h.sha256(ulog_bytes).hexdigest()
    ulog_path = tmp_path / "05_39_47.ulg"
    ulog_path.write_bytes(ulog_bytes)

    fid1 = "20261125-040000_drone1"
    (store.dir / f"{fid1}.jsonl").write_text("".join(json.dumps(x) + "\n" for x in s))
    ver1 = {**_VER, "px4_ulog_file": str(ulog_path), "px4_ulog_sha256": ulog_sha, "px4_ulog_status": "ok"}
    rep1 = flights.build_report(fid1, "drone1", 1.0, 5.0, s, [], version=ver1)
    (store.dir / f"{fid1}.report.json").write_text(json.dumps(rep1))
    z1 = zipfile.ZipFile(io.BytesIO(flights.build_bundle(store, fid1, {"release": "dev", "px4_firmware_version": "1.18.0", "px4_params": {"NAV_DLL_ACT": 2}})))
    assert z1.read(f"{fid1}/05_39_47.ulg") == ulog_bytes
    sums1 = z1.read(f"{fid1}/SHA256SUMS.txt").decode()
    assert f"{ulog_sha}  05_39_47.ulg" in sums1

    # 2. Unreadable / remote drone .ulg -> hash-only + SUMMARY note
    fid2 = "20261125-040001_drone1"
    remote_sha = "cd" * 32
    (store.dir / f"{fid2}.jsonl").write_text("".join(json.dumps(x) + "\n" for x in s))
    ver2 = {**_VER, "px4_ulog_file": None, "px4_ulog_sha256": remote_sha, "px4_ulog_status": "ok",
            "px4_log_id": 7, "px4_log_mtime_utc": "2026-11-25T04:00:05Z"}
    rep2 = flights.build_report(fid2, "drone1", 1.0, 5.0, s, [], version=ver2)
    (store.dir / f"{fid2}.report.json").write_text(json.dumps(rep2))
    z2 = zipfile.ZipFile(io.BytesIO(flights.build_bundle(store, fid2, {"release": "dev", "px4_firmware_version": "1.18.0", "px4_params": {"NAV_DLL_ACT": 2}})))
    names2 = [n.split("/", 1)[1] for n in z2.namelist()]
    assert not any(n.endswith(".ulg") for n in names2)
    assert "PX4_ULOG.sha256" in names2
    summ2 = z2.read(f"{fid2}/SUMMARY.md").decode()
    assert "PX4 log not included: stored on the drone" in summ2
    assert "7" in summ2 and "2026-11-25T04:00:05Z" in summ2 and remote_sha in summ2


def test_report_surfaces_onboard_spooler_integrity_flags(tmp_path):
    store = flights.FlightStore(tmp_path)
    fid = "20261125-050000_drone1"
    base_t = 1795600000.0
    rows = [
        _mk_stamped_row(base_t, 0.0, nav="AUTO_TAKEOFF"),
        _mk_stamped_row(base_t + 10.0, 20.0, nav="AUTO_LOITER"),
        _mk_stamped_row(base_t + 20.0, 0.0, nav="AUTO_LAND", armed="DISARMED"),
    ]
    entry = {
        "id": fid,
        "start_time": base_t,
        "end_time": base_t + 20.0,
        "samples_count": len(rows),
        "complete": True,
        "home_unknown": True,
        "truncated_lines": 4,
        "resumed_after_gap": 6.25,
        "unknown_arming_samples": 3,
        "px4_ulog_status": "not_stable",
    }
    rep = store.sync_onboard_flight("drone1", entry, onboard_samples=rows, version=dict(_VER))
    findings = rep["findings"]
    assert any(f["severity"] == "WARNING" and "height above home" in (f["title"] + " " + f["detail"]).lower() for f in findings)
    assert any(f["severity"] == "WARNING" and "4" in (f["title"] + " " + f["detail"]) and "truncat" in (f["title"] + " " + f["detail"]).lower() for f in findings)
    assert any(f["severity"] == "WARNING" and "6.25" in (f["title"] + " " + f["detail"]) for f in findings)
    assert any(f["severity"] == "INFO" and "3" in (f["title"] + " " + f["detail"]) and "arming" in (f["title"] + " " + f["detail"]).lower() for f in findings)
    assert any(f["severity"] == "WARNING" and "not_stable" in (f["title"] + " " + f["detail"]) for f in findings)


def test_pending_ulog_never_reports_ok_and_transitions_cleanly_to_ok(tmp_path):
    import zipfile

    store = flights.FlightStore(tmp_path / "pending_flights")
    fid = "20261210-080000_drone1"
    base_t = 1795700000.0
    rows = [
        _mk_stamped_row(base_t, 0.0, nav="AUTO_TAKEOFF"),
        _mk_stamped_row(base_t + 10.0, 20.0, nav="AUTO_LOITER"),
        _mk_stamped_row(base_t + 20.0, 0.0, nav="AUTO_LAND", armed="DISARMED"),
    ]
    # Live flight recorded at flight_time with NOMINAL baseline before onboard ULog status arrives
    (store.dir / f"{fid}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
    live_rep = flights.build_report(fid, "drone1", base_t, base_t + 20.0, rows, [], version=dict(_VER))
    assert live_rep["verdict"] == "NOMINAL"
    (store.dir / f"{fid}.report.json").write_text(json.dumps(live_rep), encoding="utf-8")

    entry_pending = {
        "id": fid,
        "start_time": base_t,
        "end_time": base_t + 20.0,
        "samples_count": len(rows),
        "complete": True,
        "px4_ulog_file": None,
        "px4_ulog_sha256": None,
        "px4_ulog_bytes": 65536,
        "px4_ulog_status": "pending",
        "px4_log_id": 4,
        "px4_log_mtime_utc": "2026-12-10T08:00:21Z",
    }
    assert store.needs_onboard_sync("drone1", entry_pending) == (True, False, fid)
    rep_p = store.sync_onboard_flight("drone1", entry_pending, onboard_samples=rows)
    assert rep_p["verdict"] == "WARNING"
    assert rep_p["recording"]["px4_ulog_status"] == "pending"
    assert rep_p["recording"]["px4_ulog_sha256"] is None
    assert rep_p["recording"]["px4_ulog_bytes"] == 65536
    warn_f = next(f for f in rep_p["findings"] if f.get("code") == "px4_ulog_status_warning")
    assert warn_f["severity"] == "WARNING"
    assert "log hash pending" in warn_f["title"].lower()
    assert "65536" in warn_f["title"]

    # SUMMARY.md in bundle while pending clearly says log hash pending
    z_p = zipfile.ZipFile(io.BytesIO(flights.build_bundle(store, fid, {"release": "dev", "px4_firmware_version": "1.18.0", "px4_params": {"NAV_DLL_ACT": 2}})))
    assert "log hash pending on the drone" in z_p.read(f"{fid}/SUMMARY.md").decode()

    # Metadata-only progress update triggers sync and updates px4_ulog_bytes
    entry_prog = {**entry_pending, "px4_ulog_bytes": 131072}
    assert store.needs_onboard_sync("drone1", entry_prog) == (False, True, fid)
    rep_prog = store.sync_onboard_flight("drone1", entry_prog, onboard_samples=None)
    assert rep_prog["recording"]["px4_ulog_bytes"] == 131072

    # Transition to ok with timing and simulation crosscheck fields clears warning
    final_sha = "cd" * 32
    entry_ok = {
        **entry_pending,
        "px4_ulog_sha256": final_sha,
        "px4_ulog_size": 262144,
        "px4_ulog_bytes": 262144,
        "px4_ulog_status": "ok",
        "px4_ulog_download_s": 4.25,
        "px4_ulog_rate_Bps": 61680.9,
        "px4_ulog_crosscheck": "match",
    }
    assert store.needs_onboard_sync("drone1", entry_ok) == (False, True, fid)
    rep_ok = store.sync_onboard_flight("drone1", entry_ok, onboard_samples=None)
    assert rep_ok["verdict"] == "NOMINAL"
    assert not any(f.get("code") == "px4_ulog_status_warning" for f in rep_ok["findings"])
    assert rep_ok["recording"]["px4_ulog_sha256"] == final_sha
    assert rep_ok["recording"]["px4_ulog_download_s"] == 4.25
    assert rep_ok["recording"]["px4_ulog_rate_Bps"] == 61680.9
    assert rep_ok["recording"]["px4_ulog_crosscheck"] == "match"
    csv_meta = flights.parse_csv_metadata(store.get_csv(fid))
    assert csv_meta["px4_ulog_bytes"] == 262144
    assert csv_meta["px4_ulog_download_s"] == 4.25
    assert csv_meta["px4_ulog_rate_Bps"] == 61680.9
    assert csv_meta["px4_ulog_crosscheck"] == "match"

    # Defensive check: status='ok' without a SHA-256 is never treated as ok
    rep_bad_ok = flights.build_report("no_sha_drone1", "drone1", base_t, base_t + 20.0, rows, [],
                                      version=dict(_VER), recording={"px4_ulog_status": "ok", "px4_ulog_sha256": None})
    assert rep_bad_ok["verdict"] == "WARNING"
    assert any(f.get("code") == "px4_ulog_status_warning" for f in rep_bad_ok["findings"])


def test_geofence_breach_auto_land_is_handled_not_critical():
    s = [
        _row(0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"),
        _row(10.0, 20.0, "AUTO_LOITER", x=40.0, fs=["geofence_breached"]),
        _row(11.0, 18.0, "AUTO_LAND", x=40.0, fs=["geofence_breached"]),
        _row(30.0, 0.0, "AUTO_LAND", x=40.0, land="LANDED", armed="DISARMED"),
    ]
    # GF_ACTION=3 (Return) recorded, PX4 did AUTO_LAND -> WARNING (differs from GF_ACTION), never CRITICAL
    rep_diff = flights.build_report("gf_land_diff_drone1", "drone1", 0.0, 30.0, s, [], version=_VER)
    f_diff = next(f for f in rep_diff["findings"] if f.get("code") == "geofence_breach_rtl")
    assert f_diff["severity"] == "WARNING"
    assert rep_diff["verdict"] != "ANOMALY"

    # GF_ACTION=5 (Land) recorded, PX4 did AUTO_LAND -> INFO
    ver_land = {**_VER, "px4_params": {**_VER["px4_params"], "GF_ACTION": 5}}
    rep_match = flights.build_report("gf_land_ok_drone1", "drone1", 0.0, 30.0, s, [], version=ver_land)
    f_match = next(f for f in rep_match["findings"] if f.get("code") == "geofence_breach_rtl")
    assert f_match["severity"] == "INFO"


def test_latlon_rally_distance_and_mismatched_local_ulog_excluded(tmp_path):
    import zipfile

    # Pure GPS lat/lon rally distance verification (no local_x/local_y)
    ver_gps_rp = {
        **_VER,
        "rally_points": [{"name": "R1", "lat": 47.0002695, "lon": 8.0}],
    }
    s_gps = [
        {"t": 0.0, "agl": 0.0, "latitude": 47.0, "longitude": 8.0, "altitude": 400.0, "nav_state": "AUTO_TAKEOFF", "landing_state": "ON_GROUND", "arming_state": "ARMED", "gps_fix_type": "3D", "global_position_valid": True},
        {"t": 20.0, "agl": 30.0, "latitude": 47.0002, "longitude": 8.0, "altitude": 430.0, "nav_state": "AUTO_RTL", "landing_state": "AIRBORNE", "arming_state": "ARMED", "gps_fix_type": "3D", "global_position_valid": True},
        {"t": 40.0, "agl": 0.1, "latitude": 47.0002695, "longitude": 8.0, "altitude": 402.0, "nav_state": "AUTO_RTL", "landing_state": "LANDED", "arming_state": "DISARMED", "gps_fix_type": "3D", "global_position_valid": True},
    ]
    rep_gps = flights.build_report("gps_rp_drone1", "drone1", 0.0, 40.0, s_gps, [], version=ver_gps_rp)
    f_rp = next(f for f in rep_gps["findings"] if f.get("code") == "rally_point_landing")
    assert f_rp["severity"] == "INFO"
    assert rep_gps["altitude"]["amsl_drift_m"] is None

    # Local .ulg whose SHA-256 mismatches recorded px4_ulog_sha256 is excluded and flagged CRITICAL
    store = flights.FlightStore(tmp_path / "flights")
    tampered_ulog = tmp_path / "tampered.ulg"
    tampered_ulog.write_bytes(b"ULog\x01\x12\x35\x01tampered")
    fid = "20261125-060000_drone1"
    (store.dir / f"{fid}.jsonl").write_text("".join(json.dumps(x) + "\n" for x in s_gps))
    ver_tampered = {**_VER, "rally_points": ver_gps_rp["rally_points"], "px4_ulog_file": str(tampered_ulog), "px4_ulog_sha256": "ef" * 32, "px4_ulog_status": "ok"}
    (store.dir / f"{fid}.report.json").write_text(json.dumps(flights.build_report(fid, "drone1", 0.0, 40.0, s_gps, [], version=ver_tampered)))
    z = zipfile.ZipFile(io.BytesIO(flights.build_bundle(store, fid, {"release": "dev", "px4_firmware_version": "1.18.0", "px4_params": {"NAV_DLL_ACT": 2}})))
    assert not any(n.endswith(".ulg") for n in z.namelist())
    brep = json.loads(z.read(f"{fid}/{fid}.report.json").decode())
    assert brep["verdict"] == "ANOMALY"
    assert any(f.get("code") == "px4_ulog_sha256_mismatch" and f["severity"] == "CRITICAL" for f in brep["findings"])


def test_zero_sample_orphan_flight_syncs_and_builds_report(tmp_path):
    store = flights.FlightStore(tmp_path / "flights")
    fid = "20261120-030000_drone1"
    entry = {
        "id": fid,
        "start_time": 1795155600.0,
        "end_time": 1795155625.0,
        "home_z": None,
        "home_unknown": True,
        "samples_count": 0,
        "samples_missing": True,
        "complete": True,
        "interrupted": True,
        "events_count": 1,
        "events": [
            {
                "time": "2026-11-20T03:00:10Z",
                "t": 1795155610.0,
                "operator": "drone_core",
                "drone": "drone1",
                "command": "traffic_avoidance_triggered",
                "args": {"icao": "abc123", "prev_mode": "PATROL", "action": "AUTO_RTL"},
                "ok": True,
                "message": "DAA abort to AUTO_RTL",
            }
        ],
    }
    needs_s, needs_u, target_id = store.needs_onboard_sync("drone1", entry)
    assert (needs_s, needs_u, target_id) == (True, False, fid)
    rep = store.sync_onboard_flight("drone1", entry, onboard_samples=[])
    assert rep is not None
    assert rep["samples_count"] == 0
    assert rep["recording"]["samples_missing"] is True
    assert rep["altitude"]["reported_max_agl_m"] is None
    assert rep["verdict"] != "NOMINAL"
    assert any(f.get("code") == "onboard_samples_missing" for f in rep["findings"])
    assert any(e.get("command") == "traffic_avoidance_triggered" for e in rep["events"])
    assert store.needs_onboard_sync("drone1", entry) == (False, False, fid)
    assert store.get_csv(fid) is not None
    assert flights.build_bundle(store, fid, manifest={"release": "r1"}) is not None


def test_onboard_height_above_home_samples_report_like_old_agl_samples(tmp_path):
    """The onboard recorder now spools height_above_home (null while PX4 Home is unknown) and meta.home; old
    flights spooled agl. Both report the same heights."""
    t0 = 1795200000.0
    old = [_row(t0 + i, h, nav, land="ON_GROUND" if h == 0.0 else "AIRBORNE", armed="DISARMED" if i == 30 else "ARMED")
           for i, (h, nav) in enumerate([(0.0, "AUTO_TAKEOFF")] + [(15.0, "AUTO_LOITER")] * 29 + [(0.0, "AUTO_LAND")])]
    new = [{**{k: v for k, v in r.items() if k != "agl"}, "height_above_home": r["agl"]} for r in old]
    rep_old = flights.build_report("old_drone1", "drone1", t0, t0 + 30, old, [], version=_VER)
    rep_new = flights.build_report("new_drone1", "drone1", t0, t0 + 30, new, [], version=_VER)
    assert rep_new["altitude"] == rep_old["altitude"] and rep_new["altitude"]["reported_max_agl_m"] == 15.0
    assert rep_new["series"] == rep_old["series"]
    assert rep_new["findings"] == rep_old["findings"] and rep_new["verdict"] == rep_old["verdict"]

    # Home valid only from the 3rd sample on (home_unknown false, meta.home filled later); an in-flight Home
    # update recorded onboard shows up in the flight's events
    store = flights.FlightStore(tmp_path / "flights")
    late = [dict(r, height_above_home=None) if i < 2 else r for i, r in enumerate(new)]
    home = {"lat": 47.0, "lon": 8.0, "alt_amsl": 400.0, "x": 0.0, "y": 0.0, "z": -2.0, "update_count": 3}
    ev = {"time": "2026-11-20T06:00:12Z", "t": t0 + 12.0, "operator": "onboard", "drone": "drone1",
          "command": "home_changed", "ok": True, "message": "PX4 Home updated in flight (update 3 -> 4, moved 0.0 m)",
          "args": dict(home, update_count=4, prev_update_count=3, moved_m=0.0), "source": "onboard"}
    entry = {"id": "20261120-070000_drone1", "start_time": t0, "end_time": t0 + 30, "home": home,
             "home_z": None, "home_unknown": False, "samples_count": len(late), "complete": True,
             "events_count": 1, "events": [ev]}
    rep = store.sync_onboard_flight("drone1", entry, onboard_samples=late)
    assert rep["recording"]["home_unknown"] is False
    assert not any(f.get("code") == "onboard_home_unknown" for f in rep["findings"])
    assert rep["altitude"]["reported_max_agl_m"] == 15.0
    assert [p["agl"] for p in rep["series"][:3]] == [None, None, 15.0]
    assert any(e.get("command") == "home_changed" for e in rep["events"])

    # Home never valid: heights unknown and flagged
    never = [dict(r, height_above_home=None) for r in new]
    rep2 = store.sync_onboard_flight("drone1", {**entry, "id": "20261120-080000_drone1", "home": None,
                                                "home_unknown": True, "events_count": 0, "events": []},
                                     onboard_samples=never)
    assert rep2["altitude"]["reported_max_agl_m"] is None
    f = next(f for f in rep2["findings"] if f.get("code") == "onboard_home_unknown")
    assert "PX4 Home was never valid" in f["detail"] and "AGL" not in f["detail"] + f["title"]


def _ev(time_s, command, args, operator="drone_core", ok=True):
    return {"time": time_s, "operator": operator, "drone": "drone1", "command": command, "args": args, "ok": ok}


# drone1's DAA events from the SITL hover drill (fleet command log): DESCEND_HOLD at 14:25:58, warnings
# every ~10 s while the episode lasted, CLEARED (recovery RTL) at 14:27:25. The report used to count the three
# warnings after the trigger as unanswered.
HOVER_DRILL_EVENTS = [
    _ev("2026-12-11T14:25:38Z", "traffic_alert", {"icao": "~f00001", "callsign": "DAACHK", "tier": "caution",
                                                    "alt_datum": "pressure", "range_m": 4499.9}, operator="traffic"),
    _ev("2026-12-11T14:25:58Z", "traffic_avoidance_triggered", {
        "icao": "f00001", "callsign": "DAACHK", "phase": "START", "action": "DESCEND_HOLD", "result": "accepted",
        "alt_datum": "pressure", "prev_mode": "AUTO_LOITER", "range_m": 3306.3, "by": "drone_core"}),
    _ev("2026-12-11T14:25:59Z", "traffic_alert", {"icao": "~f00001", "callsign": "DAACHK", "tier": "warning",
                                                    "alt_datum": "pressure", "range_m": 3294.2}, operator="traffic"),
    _ev("2026-12-11T14:26:25Z", "traffic_alert", {"icao": "~f00001", "callsign": "DAACHK", "tier": "warning",
                                                    "alt_datum": "pressure", "range_m": 2013.9}, operator="traffic"),
    _ev("2026-12-11T14:26:35Z", "traffic_alert", {"icao": "~f00001", "callsign": "DAACHK", "tier": "warning",
                                                    "alt_datum": "pressure", "range_m": 1380.1}, operator="traffic"),
    _ev("2026-12-11T14:26:46Z", "traffic_alert", {"icao": "~f00001", "callsign": "DAACHK", "tier": "warning",
                                                    "alt_datum": "pressure", "range_m": 783.9}, operator="traffic"),
    _ev("2026-12-11T14:27:25Z", "traffic_avoidance_cleared", {
        "icao": "f00001", "callsign": "DAACHK", "phase": "CLEARED", "action": "RTL", "result": "no_ack",
        "alt_datum": "unknown", "by": "drone_core"}, ok=False),
]


def test_warnings_during_an_active_avoidance_episode_are_answered():
    d = flights.daa_summary(HOVER_DRILL_EVENTS)
    assert d["warning_alerts"] == 4 and d["avoidance_triggered"] == 1
    assert d["unanswered_warnings"] == 0 and d["recovered"] is True
    assert [r["action"] for r in d["warning_responses"]] == ["DESCEND_HOLD"] * 4
    assert [r["delay_s"] for r in d["warning_responses"]] == [0.0] * 4
    assert [f["severity"] for f in flights.daa_findings(d) if f["code"] == "traffic_conflict_warning"] == ["INFO"]


def test_episode_only_covers_its_own_aircraft_and_its_own_time():
    other = _ev("2026-12-11T14:26:30Z", "traffic_alert", {"icao": "~a1b2c3", "tier": "warning",
                                                          "alt_datum": "pressure", "range_m": 900.0}, operator="traffic")
    after = _ev("2026-12-11T14:27:40Z", "traffic_alert", {"icao": "~f00001", "tier": "warning",
                                                          "alt_datum": "pressure", "range_m": 700.0}, operator="traffic")
    d = flights.daa_summary(HOVER_DRILL_EVENTS + [other, after])
    by = {(r["icao"], r["time"]): r["answered"] for r in d["warning_responses"]}
    assert by[("~a1b2c3", "2026-12-11T14:26:30Z")] is False   # a different aircraft: not covered
    assert by[("~f00001", "2026-12-11T14:27:40Z")] is False   # after CLEARED and nothing new: unanswered
    assert d["unanswered_warnings"] == 2


def test_episode_without_cleared_event_lasts_to_the_end_of_the_flight():
    evs = [e for e in HOVER_DRILL_EVENTS if e["command"] != "traffic_avoidance_cleared"]
    assert flights.daa_summary(evs)["unanswered_warnings"] == 0


def test_px4_link_ok_follows_companion_mavlink_freshness(monkeypatch):
    """capabilities.px4_link_ok uses the pre-flight check's freshness (mavlink_rx_age_s), not drone_core's slower
    copy, which stayed true through 7 s of MAVLink loss in SITL."""
    import fleet as fleetmod
    import preflight as preflightmod

    clock = [1000.0]
    monkeypatch.setattr(fleetmod.time, "monotonic", lambda: clock[0])
    rf = fleetmod.RosFleet("127.0.0.1", 9090)
    rf._on_caps("drone1", {"data": json.dumps({"px4_firmware_version": "1.18.0", "px4_link_ok": True,
                                                "px4_link_age_s": None})})
    assert rf.capabilities("drone1")["px4_link_ok"] is True  # no companion status yet: drone_core's value

    rf._on_companion_status("drone1", {"data": json.dumps({"mavlink_rx_age_s": 0.3})})
    caps = rf.capabilities("drone1")
    assert caps["px4_link_ok"] is True and caps["px4_link_age_s"] == 0.3

    # link lost: the spooler keeps reporting a growing age, or stops publishing (age extrapolated)
    rf._on_companion_status("drone1", {"data": json.dumps({"mavlink_rx_age_s": preflightmod.MAVLINK_MAX_AGE_S + 0.2})})
    caps = rf.capabilities("drone1")
    assert caps["px4_link_ok"] is False and caps["px4_link_age_s"] == preflightmod.MAVLINK_MAX_AGE_S + 0.2
    rf._on_companion_status("drone1", {"data": json.dumps({"mavlink_rx_age_s": 1.0})})
    clock[0] += 7.0
    caps = rf.capabilities("drone1")
    assert caps["px4_link_ok"] is False and caps["px4_link_age_s"] == 8.0
    rf._on_companion_status("drone1", {"data": json.dumps({"mavlink_rx_age_s": None})})  # no packets at all
    caps = rf.capabilities("drone1")
    assert caps["px4_link_ok"] is False and caps["px4_link_age_s"] is None


def test_ulog_refusal_reason_reaches_the_report(tmp_path):
    """The spooler refused a .ulg over its size cap; the reason must land in the report (px4_ulog_error), and an
    index entry that gains the reason later must trigger a ULog-only re-sync."""
    store = flights.FlightStore(tmp_path)
    fid = "20261211-141210_drone1"
    base_t = 1796998330.0
    rows = [_mk_stamped_row(round(base_t + i * 0.25, 3), 0.0 if i in (0, 40) else 10.0,
                            armed="DISARMED" if i == 40 else "ARMED") for i in range(41)]
    reason = "MAVLink log 36 size 347205578 exceeds cap 268435456"
    entry = {"id": fid, "start_time": rows[0]["t"], "end_time": rows[-1]["t"], "home_z": 0.0,
             "samples_count": len(rows), "complete": True, "px4_ulog_status": "error", "px4_ulog_error": None}
    rep = store.sync_onboard_flight("drone1", entry, onboard_samples=rows, events_fn=lambda d, t0, t1: [],
                                    version=flights.build_version_stamp(caps={}, git_sha="cafebabe1234"))
    assert rep["recording"]["px4_ulog_status"] == "error" and rep["recording"]["px4_ulog_error"] is None

    entry = {**entry, "px4_ulog_error": reason}
    assert store.needs_onboard_sync("drone1", entry) == (False, True, fid)
    rep = store.sync_onboard_flight("drone1", entry, onboard_samples=None, events_fn=lambda d, t0, t1: [])
    assert rep["recording"]["px4_ulog_error"] == reason
    assert any(reason in (f.get("title", "") + f.get("detail", "")) for f in rep["findings"])
    assert store.needs_onboard_sync("drone1", entry) == (False, False, fid)


def test_onboard_sync_leaves_the_next_flight_alone_after_a_quick_rearm(tmp_path):
    """A drone that re-arms 1 s after disarming: the sync of the finished flight must not take the new flight's open
    record (that wrote one duplicate report of the old flight per sync tick and split the new flight)."""
    import threading
    import fleet as fleetmod

    store = flights.FlightStore(tmp_path)
    fid = "20261120-060000_drone1"
    base_t = 1795154400.0
    onboard_rows = [_mk_stamped_row(round(base_t + i * 0.25, 3), 0.0 if i in (0, 119) else 25.0,
                                    armed="DISARMED" if i == 119 else "ARMED") for i in range(120)]
    # The ground recorded the finished flight with a gap, so it still needs the onboard samples
    cloud_rows = onboard_rows[:40] + onboard_rows[80:]
    (tmp_path / f"{fid}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in cloud_rows))
    rep0 = flights.build_report(fid, "drone1", base_t, onboard_rows[-1]["t"], cloud_rows, [])
    (tmp_path / f"{fid}.report.json").write_text(json.dumps(rep0))
    entry = {"id": fid, "start_time": onboard_rows[0]["t"], "end_time": onboard_rows[-1]["t"], "home_z": 0.0,
             "samples_count": len(onboard_rows), "complete": True}
    next_rec = {"id": "20261120-060031_drone1", "path": str(tmp_path / "20261120-060031_drone1.jsonl"),
                "start_t": onboard_rows[-1]["t"] + 1.0, "version": {}, "rows": []}

    rf = fleetmod.RosFleet.__new__(fleetmod.RosFleet)
    rf._lock = threading.Lock()
    rf._stop = threading.Event()
    rf._flight_store = store
    rf._events_fn = lambda d, t0, t1: []
    rf._flight_logs = {"drone1": next_rec}
    rf._caps = {"drone1": {}}
    rf._fence_status = {}
    rf._fence_pushed_hash = {}
    rf._onboard_flights_index = {"drone1": [entry]}
    rf._needs_index_refresh = set()

    class _DummyRos:
        is_connected = True

    rf._ros = _DummyRos()

    def _fake_call(name, service, service_type, args=None):
        off, lim = int(args["offset"]), int(args["limit"])
        chunk = onboard_rows[off: off + lim]
        return {"success": True, "metadata_json": json.dumps(entry), "samples_jsonl": [json.dumps(r) for r in chunk],
                "has_more": off + len(chunk) < len(onboard_rows)}

    rf.call = _fake_call
    rf._sync_onboard_flights_once()
    rf._sync_onboard_flights_once()

    assert rf._flight_logs.get("drone1") is next_rec          # the new flight keeps recording
    assert [r["id"] for r in store.list_reports(drone="drone1")] == [fid]
    rep = store.get_report(fid)
    assert rep["samples_count"] == 120 and rep["recording"]["onboard_backfilled"] is True


def _dia_rows(t_disarm, h, reason, latch_lag=False, vacc=1.78):
    """Flight that ends with PX4 disarming in the air, modeled on the 2026-12-11 sitl2 runs (J e-stop: drone2
    COMMAND_EXTERNAL at 9.86 m; D2 forced disarm: drone3 COMMAND_INTERNAL at 19.55 m). The stored recordings predate
    disarmed_in_air on samples, so these rows are synthetic. After the disarm the vehicle falls; its AMSL estimate
    then reads like a +h m "ground drift", which is what the old reports headlined."""
    base = 246.5
    rows = [
        {**_row(0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"), "altitude": base},
        {**_row(5.0, h * 0.5, "AUTO_TAKEOFF"), "altitude": base + h * 0.5},
        {**_row(t_disarm - 0.2, h - 0.02, "AUTO_LOITER"), "altitude": base + h - 0.02},
        {**_row(t_disarm, h, "AUTO_LOITER", land="LANDED", armed="DISARMED"), "altitude": base + h,
         "disarmed_in_air": not latch_lag, "last_disarm_reason": reason},
        {**_row(t_disarm + 0.2, h - 0.2, "AUTO_LOITER", land="LANDED", armed="DISARMED"), "altitude": base + h - 0.2,
         "disarmed_in_air": True, "last_disarm_reason": reason},
        {**_row(t_disarm + 1.5, h * 0.4, "AUTO_LOITER", land="LANDED", armed="DISARMED"), "altitude": base + h * 0.4,
         "disarmed_in_air": True, "last_disarm_reason": reason},
    ]
    for r in rows:
        r["gps_accuracy_vertical"] = vacc
    return rows


def test_forced_disarm_in_air_headlines_critical_finding_not_amsl_drift():
    # D2: `commander disarm -f` on drone3 at 19.3 m; an unanswered geofence breach is a second CRITICAL finding.
    s = _dia_rows(36.5, 19.55, "COMMAND_INTERNAL")
    s[1:1] = [_row(2.0, 5.0, "AUTO_LOITER", x=40.0, fs=["geofence_breached"])]
    s[0]["altitude"] = 246.52
    rep = flights.build_report("dia_d2_drone3", "drone3", 0.0, 36.5, s, [], version=_VER)
    assert rep["verdict"] == "ANOMALY"
    top = rep["findings"][0]
    assert top["code"] == "disarmed_in_air" and top["severity"] == "CRITICAL"
    assert rep["headline"] == top["title"]
    assert "19.6 m above Home" in top["title"] and "T+36.5 s" in top["title"] and "COMMAND_INTERNAL" in top["title"]
    assert top["height_above_home_m"] == 19.55 and top["t_rel_s"] == 36.5 and top["disarm_reason"] == "COMMAND_INTERNAL"
    assert "UTC" in top["detail"]
    assert any(f["severity"] == "CRITICAL" and f.get("code") == "geofence_breach_rtl" for f in rep["findings"][1:])
    # The fall is not read as baro drift
    assert not any("AMSL altitude reference drifted" in f["title"] for f in rep["findings"])
    assert rep["altitude"]["amsl_drift_m"] is None and "disarmed in the air" in rep["altitude"]["amsl_drift_note"]


def test_estop_disarm_in_air_time_is_the_disarm_edge_even_when_the_latch_lags():
    # J: `droneos kill` on drone2 at 9.8 m (COMMAND_EXTERNAL); drone_core's latch shows up one sample after DISARMED.
    s = _dia_rows(15.1, 9.86, "COMMAND_EXTERNAL", latch_lag=True)
    rep = flights.build_report("dia_estop_drone2", "drone2", 0.0, 16.6, s, [], version=_VER)
    top = rep["findings"][0]
    assert top["code"] == "disarmed_in_air" and top["severity"] == "CRITICAL"
    assert top["t_rel_s"] == 15.1 and top["height_above_home_m"] == 9.86
    assert "COMMAND_EXTERNAL" in rep["headline"] and "9.9 m above Home" in rep["headline"]
    assert not any("AMSL altitude reference drifted" in f["title"] for f in rep["findings"])


def test_normal_landing_has_no_disarmed_in_air_finding():
    s = [{**_row(0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"), "last_disarm_reason": "LANDING"},
         _row(10.0, 10.0, "AUTO_LOITER"),
         {**_row(30.0, 0.0, "AUTO_LAND", land="LANDED", armed="DISARMED"), "disarmed_in_air": False,
          "last_disarm_reason": "LANDING"}]
    rep = flights.build_report("dia_none_drone1", "drone1", 0.0, 30.0, s, [], version=_VER)
    assert not any(f.get("code") == "disarmed_in_air" for f in rep["findings"])


def _drift_rows(drift, vacc=1.78, cmd_peak=40.0):
    rows = [
        {**_row(0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"), "altitude": 247.82},
        {**_row(30.0, cmd_peak, "AUTO_LOITER"), "altitude": 247.82 + cmd_peak},
        {**_row(120.0, 0.0, "AUTO_LAND", x=0.3, land="LANDED", armed="DISARMED"), "altitude": 247.82 + drift},
    ]
    for r in rows:
        r["gps_accuracy_vertical"] = vacc
    return rows


def test_amsl_drift_inside_gnss_height_noise_is_not_an_anomaly():
    # sitl2 I 'below' drill: -1.80 m between arm and disarm with PX4 SITL's GNSS vacc 1.78 m (v1.18 GZBridge.cpp:714).
    evs = [{"command": "takeoff", "operator": "pilot1", "args": {"altitude": 40.0}}]
    rep = flights.build_report("drift_below_drone2", "drone2", 0.0, 120.0, _drift_rows(-1.80), evs, version=_VER)
    assert rep["altitude"]["amsl_drift_m"] == -1.8
    assert rep["verdict"] != "ANOMALY"
    assert rep["altitude"]["amsl_drift_sigma_m"] == 2.52           # sqrt(1.78^2 + 1.78^2)
    assert not any("AMSL altitude reference drifted" in f["title"] for f in rep["findings"])
    # GNSS noise is not evidence of a climb: no drift-inflated overshoot either
    assert rep["altitude"]["effective_peak_agl_m"] == 40.0 and rep["altitude"]["overshoot_m"] == 0.0
    assert not any("overshoot" in f["title"].lower() for f in rep["findings"])


def test_amsl_drift_beyond_gnss_height_noise_still_flagged():
    evs = [{"command": "takeoff", "operator": "pilot1", "args": {"altitude": 40.0}}]
    # 2 sigma = 5.03 m, 3 sigma = 7.55 m with vacc 1.78 m
    rep_w = flights.build_report("drift_w_drone2", "drone2", 0.0, 120.0, _drift_rows(-6.0), evs, version=_VER)
    f_w = next(f for f in rep_w["findings"] if "AMSL altitude reference drifted" in f["title"])
    assert f_w["severity"] == "WARNING" and rep_w["verdict"] == "ANOMALY"
    assert rep_w["altitude"]["effective_peak_agl_m"] == 46.0
    rep_c = flights.build_report("drift_c_drone2", "drone2", 0.0, 120.0, _drift_rows(+8.0), evs, version=_VER)
    f_c = next(f for f in rep_c["findings"] if "AMSL altitude reference drifted" in f["title"])
    assert f_c["severity"] == "CRITICAL" and rep_c["verdict"] == "ANOMALY"
    # A receiver claiming 0.3 m vacc: EKF2 floors the GNSS height noise at 1.5 * EKF2_GPS_P_NOISE (0.75 m), so the
    # same -1.80 m is 1.7 sigma (not flagged) and -2.5 m is beyond 2 sigma (1.06 m * 2 = 2.12 m).
    assert not any("AMSL" in f["title"] for f in flights.build_report(
        "drift_rtk_ok", "drone2", 0.0, 120.0, _drift_rows(-1.8, vacc=0.3), evs, version=_VER)["findings"])
    assert any("AMSL" in f["title"] for f in flights.build_report(
        "drift_rtk_bad", "drone2", 0.0, 120.0, _drift_rows(-2.5, vacc=0.3), evs, version=_VER)["findings"])


def test_back_to_back_onboard_flights_settle_instead_of_restamping_each_other(tmp_path):
    # Two flights 0.4 s apart: the second has no local record of its own, so its time match (5 s slack) found the
    # first one's. Each sync pass then stamped the second flight's ulog digest over the first's report and the next
    # pass stamped it back, every 5 s, for good (seen: ~100 re-stamps per flight in 10 min, one CPU core busy).
    import threading
    import fleet as fleetmod

    store = flights.FlightStore(tmp_path)
    t_a = 1797053368.7
    rows_a = [_mk_stamped_row(t_a + i, 5.0 if 0 < i < 20 else 0.0) for i in range(21)]
    rows_b = [_mk_stamped_row(t_a + 20.4 + i, 5.0 if 0 < i < 20 else 0.0) for i in range(21)]
    fid_a, fid_b = "20261212-052928_drone3", "20261212-053048_drone3"

    def entry(fid, rows, sha):
        return {"id": fid, "start_time": rows[0]["t"], "end_time": rows[-1]["t"], "samples_count": len(rows),
                "complete": True, "px4_ulog_file": None, "px4_ulog_sha256": sha, "px4_ulog_status": "ok"}

    e_a, e_b = entry(fid_a, rows_a, "aa" * 32), entry(fid_b, rows_b, "bb" * 32)
    store.sync_onboard_flight("drone3", e_a, onboard_samples=rows_a)     # the first flight, already synced

    rf = fleetmod.RosFleet.__new__(fleetmod.RosFleet)
    rf._lock = threading.Lock()
    rf._stop = threading.Event()
    rf._flight_store = store
    rf._events_fn = lambda d, t0, t1: []
    rf._flight_logs = {}
    rf._caps = {"drone3": {}}
    rf._fence_status = {}
    rf._fence_pushed_hash = {}
    rf._onboard_flights_index = {"drone3": [e_b, e_a]}
    rf._needs_index_refresh = set()

    class _DummyRos:
        is_connected = True

    rf._ros = _DummyRos()
    fetched = []

    def _fake_call(name, service, service_type, args=None):
        fid = args["flight_id"]
        fetched.append(fid)
        rows, e = (rows_a, e_a) if fid == fid_a else (rows_b, e_b)
        chunk = rows[int(args["offset"]):int(args["offset"]) + int(args["limit"])]
        return {"success": True, "message": "ok", "metadata_json": json.dumps(e),
                "samples_jsonl": [json.dumps(r) for r in chunk],
                "has_more": int(args["offset"]) + len(chunk) < len(rows)}

    rf.call = _fake_call
    rf._sync_onboard_flights_once()
    assert fetched == [fid_b]                                   # the second flight gets its own report
    reports = {fid: (tmp_path / f"{fid}.report.json").read_text() for fid in (fid_a, fid_b)}
    assert json.loads(reports[fid_a])["recording"]["px4_ulog_sha256"] == "aa" * 32
    assert json.loads(reports[fid_b])["recording"]["px4_ulog_sha256"] == "bb" * 32
    for _ in range(3):                                          # settled: later passes change nothing
        rf._sync_onboard_flights_once()
        assert fetched == [fid_b]
        assert {fid: (tmp_path / f"{fid}.report.json").read_text() for fid in (fid_a, fid_b)} == reports


def test_needs_onboard_sync_reuses_its_answer_until_the_flight_or_entry_changes(tmp_path, monkeypatch):
    store = flights.FlightStore(tmp_path)
    t0 = 1797053368.7
    rows = [_mk_stamped_row(t0 + i, 5.0 if 0 < i < 20 else 0.0) for i in range(21)]
    fid = "20261212-052928_drone3"
    entry = {"id": fid, "start_time": rows[0]["t"], "end_time": rows[-1]["t"], "samples_count": len(rows),
             "complete": True, "px4_ulog_file": None, "px4_ulog_sha256": "aa" * 32, "px4_ulog_status": "ok"}
    store.sync_onboard_flight("drone3", entry, onboard_samples=rows)
    reads = []
    real = store.read_samples
    monkeypatch.setattr(store, "read_samples", lambda f: reads.append(f) or real(f))
    assert store.needs_onboard_sync("drone3", entry) == (False, False, fid)
    assert store.needs_onboard_sync("drone3", dict(entry)) == (False, False, fid)
    assert len(reads) == 1                                      # the second ask parsed nothing
    assert store.needs_onboard_sync("drone3", {**entry, "px4_ulog_sha256": "bb" * 32}) == (False, True, fid)
    with (tmp_path / f"{fid}.jsonl").open("a") as fp:          # the flight's own samples changed
        fp.write(json.dumps(_mk_stamped_row(t0 + 21, 0.0)) + "\n")
    n = len(reads)
    store.needs_onboard_sync("drone3", entry)
    assert len(reads) == n + 1
    (tmp_path / f"{fid}.report.json").unlink()                 # the report is gone: asks again, needs a sync
    assert store.needs_onboard_sync("drone3", entry) == (True, False, fid)


def test_needs_onboard_sync_time_match_is_asked_again_when_a_flight_is_added(tmp_path):
    store = flights.FlightStore(tmp_path)
    t0 = 1797053368.7
    rows = [_mk_stamped_row(t0 + i, 5.0 if 0 < i < 20 else 0.0) for i in range(21)]
    entry = {"id": "20261212-052929_drone3", "start_time": rows[0]["t"], "end_time": rows[-1]["t"],
             "samples_count": len(rows), "complete": True, "px4_ulog_status": "ok"}
    assert store.needs_onboard_sync("drone3", entry) == (True, False, "20261212-052929_drone3")   # nothing local
    ground = {**entry, "id": "20261212-052928_drone3"}            # the ground's record, 1 s off, arrives
    store.sync_onboard_flight("drone3", ground, onboard_samples=rows)
    assert store.needs_onboard_sync("drone3", entry) == (False, False, "20261212-052928_drone3")


def test_ulog_download_progress_updates_the_report_in_place_and_is_not_logged_as_stamped(tmp_path, caplog):
    # While PX4's log downloads, the spooler moves px4_ulog_bytes about once a second. Each move used to re-read
    # every sample, rebuild the report and log "ulog digest stamped: <id> (None)" though nothing was stamped.
    import threading
    import fleet as fleetmod

    store = flights.FlightStore(tmp_path / "progress_flights")
    fid = "20261210-090000_drone1"
    base_t = 1795703600.0
    rows = [
        _mk_stamped_row(base_t, 0.0, nav="AUTO_TAKEOFF"),
        _mk_stamped_row(base_t + 10.0, 20.0, nav="AUTO_LOITER"),
        _mk_stamped_row(base_t + 20.0, 0.0, nav="AUTO_LAND", armed="DISARMED"),
    ]
    (store.dir / f"{fid}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
    entry = {"id": fid, "start_time": base_t, "end_time": base_t + 20.0, "samples_count": len(rows), "complete": True,
             "px4_ulog_file": None, "px4_ulog_sha256": None, "px4_ulog_bytes": 65536, "px4_ulog_status": "pending",
             "px4_log_id": 4, "px4_log_mtime_utc": "2026-12-10T09:00:21Z"}
    store.sync_onboard_flight("drone1", entry, onboard_samples=rows, version=dict(_VER))
    store.needs_onboard_sync("drone1", entry)                             # the sample count is cached from here on

    rf = fleetmod.RosFleet.__new__(fleetmod.RosFleet)
    rf._lock, rf._stop, rf._flight_store = threading.Lock(), threading.Event(), store
    rf._events_fn, rf._flight_logs, rf._needs_index_refresh = (lambda d, t0, t1: []), {}, set()
    rf._ros = type("R", (), {"is_connected": True})()
    rf.call = lambda *a, **k: (_ for _ in ()).throw(AssertionError("no sample fetch for a progress update"))

    reads = []
    real_read = store.read_samples
    store.read_samples = lambda i: reads.append(i) or real_read(i)
    caplog.set_level(logging.DEBUG, logger=fleetmod.log.name)
    prog = {**entry, "px4_ulog_bytes": 131072, "px4_ulog_download_s": 2.5, "px4_ulog_rate_Bps": 26214.4}
    rf._onboard_flights_index = {"drone1": [prog]}
    rf._sync_onboard_flights_once()
    assert reads == []                                                    # the samples weren't read again
    assert not [r for r in caplog.records if "stamped" in r.getMessage()]
    assert [r.levelno for r in caplog.records if "ulog download" in r.getMessage()] == [logging.DEBUG]
    rep = store.get_report(fid)
    store.read_samples = real_read
    full = flights.build_report(fid, "drone1", rep["start_time"], rep["end_time"], rows, rep.get("events") or [],
                                version=rep["version"], recording=rep["recording"])
    assert rep["recording"]["px4_ulog_bytes"] == 131072 and rep["recording"]["px4_ulog_rate_Bps"] == 26214.4
    assert rep["findings"] == full["findings"] and rep["headline"] == full["headline"]
    assert "131072 B downloaded" in next(f["title"] for f in rep["findings"] if f["code"] == "px4_ulog_status_warning")
    assert rep["recording"] == full["recording"] and rep["verdict"] == full["verdict"]

    # The finished log is stamped and logged as stamped, through the full rebuild.
    caplog.clear()
    done = {**prog, "px4_ulog_bytes": 262144, "px4_ulog_size": 262144, "px4_ulog_status": "ok",
            "px4_ulog_sha256": "ab" * 32}
    rf._onboard_flights_index = {"drone1": [done]}
    rf._sync_onboard_flights_once()
    assert [r.getMessage() for r in caplog.records if "stamped" in r.getMessage()] == \
        [f"onboard flight ulog digest stamped: {fid} ({'ab' * 32})"]
    assert not any(f["code"] == "px4_ulog_status_warning" for f in store.get_report(fid)["findings"])


def test_create_app_default_flights_dir_uses_state_dir_not_var_lib(tmp_path, monkeypatch):
    from pathlib import Path

    fake_home = tmp_path / "home"
    fake_home.mkdir()
    monkeypatch.setenv("HOME", str(fake_home))
    monkeypatch.delenv("FLEET_API_FLIGHTS", raising=False)
    monkeypatch.delenv("FLEET_API_LOG", raising=False)
    monkeypatch.delenv("FLEET_API_TOKENS", raising=False)

    f1 = FakeFleet()
    f1._flight_store = None
    app1 = appmod.create_app(
        fleet=f1,
        tokens={"tok1": "pilot1"},
        log_path=None,
        control_path=str(tmp_path / "ctl1.json"),
        jobs_path=str(tmp_path / "jobs1.json"),
        installed_plugins_path=str(tmp_path / "plugins1.json"),
        operators_path=str(tmp_path / "ops1.json"),
        geofence_path=str(tmp_path / "fence1.json"),
        plugins={},
    )
    store1 = getattr(app1.state, "flight_store", f1._flight_store)
    assert store1 is not None
    assert store1.dir != Path("/var/lib/droneos/flights")
    assert store1.dir == fake_home / ".local" / "state" / "droneos" / "flights"

    custom_state = tmp_path / "custom_state"
    monkeypatch.setenv("FLEET_API_LOG", str(custom_state / "log.jsonl"))
    f2 = FakeFleet()
    f2._flight_store = None
    app2 = appmod.create_app(
        fleet=f2,
        tokens={"tok1": "pilot1"},
        log_path=None,
        control_path=str(tmp_path / "ctl2.json"),
        jobs_path=str(tmp_path / "jobs2.json"),
        installed_plugins_path=str(tmp_path / "plugins2.json"),
        operators_path=str(tmp_path / "ops2.json"),
        geofence_path=str(tmp_path / "fence2.json"),
        plugins={},
    )
    store2 = getattr(app2.state, "flight_store", f2._flight_store)
    assert store2 is not None
    assert store2.dir != Path("/var/lib/droneos/flights")
    assert store2.dir == custom_state / "flights"


def test_ros_fleet_get_flight_store_defaults_to_local_state(tmp_path, monkeypatch):
    import fleet as fleetmod

    fake_home = tmp_path / "home"
    fake_home.mkdir()
    monkeypatch.setenv("HOME", str(fake_home))
    monkeypatch.delenv("FLEET_API_FLIGHTS", raising=False)

    rf = fleetmod.RosFleet.__new__(fleetmod.RosFleet)
    rf._flight_store = None
    store = rf._get_flight_store()
    assert store.dir == fake_home / ".local" / "state" / "droneos" / "flights"


def test_flight_store_logs_warning_when_mkdir_raises_oserror(tmp_path, caplog):
    blocker = tmp_path / "not_a_dir"
    blocker.write_text("file")
    bad_dir = blocker / "flights"

    with caplog.at_level(logging.WARNING, logger="droneos.flights"):
        store = flights.FlightStore(bad_dir)

    assert store.dir == bad_dir
    assert any(
        r.name == "droneos.flights" and r.levelno == logging.WARNING and str(bad_dir) in r.getMessage()
        for r in caplog.records
    )
