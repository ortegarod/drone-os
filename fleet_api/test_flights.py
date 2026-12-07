"""Unit tests for flight log post-flight report, failsafe verdict, FAA CSV export, and frozen-version stamp."""

import csv
import io
import json
import os

os.environ["FLEET_API_NO_AUTOSTART"] = "1"

from fastapi.testclient import TestClient

import app as appmod
import flights
from test_app import FakeFleet


def test_build_version_stamp_includes_git_sha_and_px4_params(tmp_path):
    pfile = tmp_path / "px4_params.txt"
    pfile.write_text("# comment\nNAV_DLL_ACT 2\nMPC_XY_CRUISE 10.5\n")
    caps = {
        "drone_core_build": "0.1.0 (Nov  9 2026 00:00:00)",
        "modes": [{"name": "PATROL", "registered": True}],
    }
    fence_st = {"hash": "abc123def456"}
    stamp = flights.build_version_stamp(caps=caps, fence_st=fence_st, git_sha="deadbeef1234", params_path=pfile)
    assert stamp["git_sha"] == "deadbeef1234"
    assert stamp["drone_core_git_sha"] is None
    assert stamp["drone_core_build"] == "0.1.0 (Nov  9 2026 00:00:00)"
    assert stamp["onboard_modes"] == ["PATROL"]
    assert stamp["px4_params"] == {"NAV_DLL_ACT": 2, "MPC_XY_CRUISE": 10.5}
    assert stamp["px4_params_source"] == "config_file"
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
        "px4_firmware_version": "1.15.4",
        "px4_git_sha": "99c40407ff",
        "remote_id": {"status_ok": False, "error": "Open Drone ID system missing", "com_arm_odid": 0},
        "onboard_logger_ok": True,
        "onboard_disk_free_mb": 42150.5,
        "px4_link_ok": True,
        "px4_link_age_s": 0.4,
        "px4_params": {"COM_ARM_ODID": 0, "NAV_TRAFF_A_VER": 500.0},
    })})
    caps = rf.capabilities("drone1")
    assert caps["px4_firmware_version"] == "1.15.4"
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
        {"t": 100.0, "agl": 0.0, "altitude": 250.10, "landing_state": "ON_GROUND", "battery_voltage": 16.2},
        {"t": 115.0, "agl": 5.01, "altitude": 252.10, "landing_state": "IN_AIR", "battery_voltage": 15.9},
        {"t": 130.0, "agl": 0.0, "altitude": 244.77, "landing_state": "ON_GROUND", "battery_voltage": 16.0},
    ]
    events = [{"command": "takeoff", "operator": "pilot1", "args": {"altitude": 2.0}}]
    report = flights.build_report("20261104-221242_drone1", "drone1", 100.0, 130.0, 0.0, samples, events)
    assert "version" in report
    assert isinstance(report["version"]["git_sha"], str) and len(report["version"]["git_sha"]) >= 7
    assert report["version"]["px4_params"].get("NAV_DLL_ACT") == 2
    assert report["verdict"] == "ANOMALY"
    assert report["altitude"]["amsl_drift_m"] == -5.33
    assert report["altitude"]["effective_peak_agl_m"] == 7.33


def test_build_report_flags_failsafe_and_rtl_recovery():
    samples = [
        {"t": 1000.0, "agl": 0.0, "altitude": 100.0, "nav_state": "AUTO_TAKEOFF", "landing_state": "TAKING_OFF", "battery_voltage": 16.4},
        {"t": 1015.0, "agl": 20.0, "altitude": 120.0, "nav_state": "PATROL", "landing_state": "IN_AIR", "battery_voltage": 16.1},
        {"t": 1020.0, "agl": 20.1, "altitude": 120.1, "nav_state": "AUTO_LOITER", "landing_state": "IN_AIR", "battery_voltage": 16.1, "failsafe_reasons": ["gcs_connection_lost"]},
        {"t": 1030.0, "agl": 30.05, "altitude": 130.05, "nav_state": "AUTO_RTL", "landing_state": "IN_AIR", "battery_voltage": 16.0, "failsafe_reasons": ["gcs_connection_lost"]},
        {"t": 1040.0, "agl": 0.0, "altitude": 100.1, "nav_state": "AUTO_RTL", "landing_state": "ON_GROUND", "battery_voltage": 16.0},
    ]
    events = [{"command": "patrol", "operator": "patrol", "args": {"altitude": 20.0}}]
    vstamp = flights.build_version_stamp(caps={"px4_params": {"NAV_DLL_ACT": 2, "RTL_RETURN_ALT": 30.0}}, git_sha="deadbeef1234")
    report = flights.build_report("20261112-054000_drone1", "drone1", 1000.0, 1040.0, 0.0, samples, events, version=vstamp)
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
        {"t": 1700000005.5, "agl": 10.0, "arming_state": "ARMED", "nav_state": "AUTO_RTL", "landing_state": "IN_AIR", "latitude": 0.001, "longitude": 0.001, "altitude": 20.0, "battery_voltage": 16.2, "failsafe_reasons": ["gcs_connection_lost"]},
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
    rep = flights.build_report(fid, "drone1", 1700000000.0, 1700000015.0, 0.0, rows, [], version=vstamp)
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
        "landing_state": "IN_AIR" if agl > 0.2 else "ON_GROUND",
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
    pre_rep = flights.build_report(fid, "drone1", cloud_rows[0]["t"], cloud_rows[-1]["t"], 0.0, cloud_rows, [], version=vstamp)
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
        0.0,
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
            "landing_state": "IN_AIR",
        },
        # GPS lost at ~30 m AGL: VehicleGlobalPosition.alt freezes at 277.02 while baro descends to 0.56 m AGL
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
            "landing_state": "IN_AIR",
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
    rep = flights.build_report("20261120-072339_drone1", "drone1", samples[0]["t"], samples[-1]["t"], 0.0, samples, [])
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



def _row(t, agl, nav, x=0.0, y=0.0, land="IN_AIR", armed="ARMED", fs=None, gps="3D", sats=10, pv=True):
    return {"t": t, "agl": agl, "altitude": 250.0 + agl, "nav_state": nav, "local_x": x, "local_y": y,
            "landing_state": land, "arming_state": armed, "failsafe_reasons": fs or [], "gps_fix_type": gps,
            "gps_satellites_used": sats, "position_valid": pv, "global_position_valid": pv}


_VER = {"git_sha": "abc", "px4_params": {"RTL_RETURN_ALT": 30.0, "GF_ACTION": 3, "RTL_TYPE": 0}}


def test_classifies_geofence_breach_rtl():
    s = [_row(0, 0, "AUTO_TAKEOFF", land="ON_GROUND"), _row(10, 20, "AUTO_LOITER", x=40),
         _row(12, 20, "AUTO_LOITER", x=40, fs=["geofence_breached"]),
         _row(13.5, 22, "AUTO_RTL", x=40, fs=["geofence_breached"]), _row(25, 30, "AUTO_RTL", x=10),
         _row(50, 0.1, "AUTO_RTL", x=0.3, land="LANDED", armed="DISARMED")]
    rep = flights.build_report("f1", "drone1", 0, 50, 0.0, s, [], version=_VER)
    f = rep["findings"][0]
    assert f["code"] == "geofence_breach_rtl" and f["severity"] == "INFO" and "1.5 s" in f["title"]
    assert "rally_point_landing" not in [x.get("code") for x in rep["findings"]]     # back at Home
    s2 = s[:3] + [_row(20, 20, "AUTO_LOITER", x=45, fs=["geofence_breached"])]
    f2 = flights.classify_bvlos_events(s2, _VER)[0]
    assert f2["code"] == "geofence_breach_rtl" and f2["severity"] == "CRITICAL"


def test_classifies_rally_point_landing():
    s = [_row(0, 0, "AUTO_TAKEOFF", land="ON_GROUND"), _row(10, 18, "AUTO_LOITER", x=7.5, y=-41.7),
         _row(12, 18, "AUTO_RTL", x=7.5, y=-41.7), _row(20, 29.9, "AUTO_RTL", x=6, y=-33),
         _row(60, 0.2, "AUTO_RTL", x=5.1, y=-27.8, land="LANDED", armed="DISARMED")]
    rep = flights.build_report("f2", "drone1", 0, 60, 0.0, s, [], version=_VER)
    codes = [x.get("code") for x in rep["findings"]]
    assert codes[0] == "rally_point_landing" and rep["verdict"] == "NOMINAL"
    assert "28.3 m from Home" in rep["findings"][0]["title"] and "29.9 m AGL" in rep["findings"][0]["detail"]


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
         {"t": 110.0, "agl": 20.0, "altitude": 270.0, "landing_state": "IN_AIR", "arming_state": "ARMED"},
         {"t": 130.0, "agl": 0.0, "altitude": 250.1, "landing_state": "LANDED", "arming_state": "DISARMED"}]
    fid = "20261123-000000_drone1"
    (tmp_path / f"{fid}.jsonl").write_text("".join(json.dumps(x) + "\n" for x in s))
    ver = {"git_sha": "abc1234def56", "px4_params": {"NAV_DLL_ACT": 2}, "px4_ulog_sha256": "ab" * 32,
           "px4_ulog_file": "2026-11-23/00_00_00.ulg"}
    rec = [{"command": "preflight_receipt", "args": {"drone": "drone1", "time": 99.0, "checks": {"gps": True, "battery": True},
                                                    "manifest": {"hash": "0123456789ab"}, "signature": "f" * 64}}]
    rep = flights.build_report(fid, "drone1", 100.0, 130.0, 0.0, s, rec, version=ver)
    (tmp_path / f"{fid}.report.json").write_text(json.dumps(rep))
    man = {"release": "frozen-abc1234", "px4_firmware_version": "1.15.4", "_comment": "x"}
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
    (store.dir / f"{fid}.report.json").write_text(json.dumps(flights.build_report(fid, "drone1", 1.0, 5.0, 0.0, s, [])))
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
    rep = flights.build_report("daa_drone1", "drone1", 0, 70, 0.0, s, ev, version=_VER)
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
    rep = flights.build_report("daa2_drone1", "drone1", 0, 60, 0.0, s, ev, version=_VER)
    f = next(f for f in rep["findings"] if f.get("code") == "traffic_conflict_warning")
    assert f["severity"] == "WARNING" and "No avoidance" in f["detail"]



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
    rf._home_z = {"drone1": 0.0}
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
