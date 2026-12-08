import hashlib
import json
import math
import os
import struct
import sys
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import flight_spooler as fs


def _make_ulog_bytes(payload=b"px4-uorb-frames" * 100, start_us=123456789):
    return fs.ULOG_MAGIC_V1 + struct.pack("<Q", start_us) + payload


def _state(
    t,
    armed=True,
    local_z=-2.0,
    nav="AUTO_LOITER",
    landing="AIRBORNE",
    failsafe=False,
    reasons=None,
    roll=1.5,
    hdg=92.345,
):
    sec = int(t)
    nsec = int(round((t - sec) * 1e9))
    return {
        "header": {"stamp": {"sec": sec, "nanosec": nsec}, "frame_id": "base_link"},
        "drone_name": "drone1",
        "local_x": 12.5,
        "local_y": -4.2,
        "local_z": local_z,
        "local_yaw": 1.61,
        "compass_heading": hdg,
        "position_valid": True,
        "velocity_x": 3.0,
        "velocity_y": 0.5,
        "velocity_z": -0.2,
        "velocity_valid": True,
        "nav_state": nav,
        "arming_state": "ARMED" if armed else "DISARMED",
        "landing_state": landing if armed else "LANDED",
        "latitude": 0.0010,
        "longitude": 0.0010,
        "altitude": 25.4,
        "global_position_valid": True,
        "battery_voltage": 15.8,
        "battery_remaining": 0.84,
        "gps_fix_type": "3D",
        "gps_satellites_used": 12,
        "gps_hdop": 0.7,
        "gps_vdop": 0.9,
        "gps_accuracy_horizontal": 0.4,
        "gps_accuracy_vertical": 0.6,
        "failsafe": failsafe,
        "failsafe_reasons": list(reasons or []),
        "roll_deg": roll,
        "pitch_deg": -2.1,
        "position_trusted": True,
        "estimator_warnings": [],
    }


def test_ulog_header_and_sha256(tmp_path):
    raw = _make_ulog_bytes(b"ulog-body-content", start_us=987654321)
    assert fs.parse_ulog_header(raw) == 987654321
    assert fs.parse_ulog_header(b"NOT_ULOG_12345678") is None
    assert fs.parse_ulog_header(fs.ULOG_MAGIC_V1) is None

    p = tmp_path / "05_00_20.ulg"
    p.write_bytes(raw)
    digest, size = fs.sha256_ulog_file(p)
    assert size == len(raw)
    assert digest == hashlib.sha256(raw).hexdigest()

    with pytest.raises(ValueError, match="exceeds max_bytes"):
        fs.sha256_ulog_file(p, max_bytes=16)

    bad = tmp_path / "bad.ulg"
    bad.write_bytes(b"0123456789abcdef0123")
    with pytest.raises(ValueError, match="Invalid ULog"):
        fs.sha256_ulog_file(bad)


def test_resolve_sitl_ulog_new_and_boot_log(tmp_path):
    log_root = tmp_path / "rootfs" / "0" / "log"
    date_dir = log_root / "2026-11-20"
    date_dir.mkdir(parents=True)

    old_ulg = date_dir / "04_00_00.ulg"
    old_ulg.write_bytes(_make_ulog_bytes(b"old"))
    snap = fs.snapshot_ulog_dir(log_root)

    arm_t = time.time()
    new_bytes = _make_ulog_bytes(b"flight-data-complete")
    new_ulg = date_dir / "05_10_00.ulg"
    new_ulg.write_bytes(new_bytes)

    rel, sha, sz = fs.resolve_sitl_ulog(
        log_root, snap, arm_t, time.time(), postflight_wait_s=0.01, settle_poll_s=0.02, max_wait_s=1.0
    )
    assert rel == "2026-11-20/05_10_00.ulg"
    assert sha == hashlib.sha256(new_bytes).hexdigest()
    assert sz == len(new_bytes)

    # SDLOG_MODE=1 boot_until_disarm fallback: existing boot .ulg grows during armed window
    snap2 = fs.snapshot_ulog_dir(log_root)
    grown_bytes = _make_ulog_bytes(b"boot-log-extended-on-first-flight" * 4)
    old_ulg.write_bytes(grown_bytes)
    rel2, sha2, sz2 = fs.resolve_sitl_ulog(
        log_root, snap2, arm_t, time.time(), postflight_wait_s=0.01, settle_poll_s=0.02, max_wait_s=1.0
    )
    assert rel2 == "2026-11-20/04_00_00.ulg"
    assert sha2 == hashlib.sha256(grown_bytes).hexdigest()
    assert sz2 == len(grown_bytes)


def test_resolve_mavlink_ulog_with_packet_loss_recovery():
    ulog_bytes = _make_ulog_bytes(bytes(range(256)) * 20, start_us=555000)

    class _Pkt:
        def __init__(self, kind, **kw):
            self._kind = kind
            for k, v in kw.items():
                setattr(self, k, v)

        def get_srcSystem(self):
            return 1

    class _FakeMav:
        def __init__(self, parent):
            self.p = parent

        def log_request_list_send(self, sysid, comp, start, end):
            assert start == 0  # must force fresh PX4 kLogRoot rescan
            self.p.queue.append(
                _Pkt("LOG_ENTRY", id=0, num_logs=2, last_log_num=1, time_utc=1795140000, size=128)
            )
            self.p.queue.append(
                _Pkt("LOG_ENTRY", id=1, num_logs=2, last_log_num=1, time_utc=1795150906, size=len(ulog_bytes))
            )

        def log_request_data_send(self, sysid, comp, log_id, ofs, count):
            assert log_id == 1
            end = min(len(ulog_bytes), ofs + count)
            pos = ofs
            while pos < end:
                chunk = ulog_bytes[pos : min(end, pos + 90)]
                # Simulate one dropped packet at offset 180 on first attempt
                if pos == 180 and not self.p.dropped_once:
                    self.p.dropped_once = True
                    pos += len(chunk)
                    continue
                padded = list(chunk) + [0] * (90 - len(chunk))
                self.p.queue.append(_Pkt("LOG_DATA", id=log_id, ofs=pos, count=len(chunk), data=padded))
                pos += len(chunk)

        def log_request_end_send(self, sysid, comp):
            self.p.ended = True

    class _FakeConn:
        def __init__(self):
            self.queue = []
            self.dropped_once = False
            self.ended = False
            self.closed = False
            self.mav = _FakeMav(self)

        def recv_match(self, type, blocking=True, timeout=0.1):
            for i, pkt in enumerate(self.queue):
                if pkt._kind in type:
                    return self.queue.pop(i)
            return None

        def close(self):
            self.closed = True

    fake_conn = _FakeConn()
    status_out = {}
    fname, digest, total = fs.resolve_mavlink_ulog(
        "udpin:127.0.0.1:14541",
        sysid=1,
        arm_wall_t=1795150820.0,
        disarm_wall_t=1795150905.0,
        postflight_wait_s=0.0,
        timeout_s=5.0,
        conn_factory=lambda _url: fake_conn,
        status_out=status_out,
    )
    assert fname is None
    assert status_out["px4_log_id"] == 1
    assert status_out["px4_ulog_status"] == "ok"
    assert total == len(ulog_bytes)
    assert digest == hashlib.sha256(ulog_bytes).hexdigest()
    assert fake_conn.ended is True
    assert fake_conn.closed is True


def test_spooler_arm_to_disarm_transitions_chunking_and_flights_compat(tmp_path):
    log_root = tmp_path / "ulog"
    (log_root / "2026-11-20").mkdir(parents=True)
    ulog_bytes = _make_ulog_bytes(b"complete-lost-link-rtl-ulog")

    notifications = []

    def fast_resolver(_fid, _snap, _arm_t, _disarm_t):
        p = log_root / "2026-11-20" / "05_20_00.ulg"
        p.write_bytes(ulog_bytes)
        sha, sz = fs.sha256_ulog_file(p)
        return "2026-11-20/05_20_00.ulg", sha, sz

    eng = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=tmp_path / "onboard_flights",
        rate_hz=4.0,
        max_flights=50,
        ulog_resolver=fast_resolver,
        on_index_changed=lambda: notifications.append(1),
    )

    t0 = 1795152000.0
    mono = 100.0
    # Disarmed ground reference home_z = -2.0 m
    eng.process_drone_state(_state(t0 - 0.2, armed=False, local_z=-2.0), now_mono=mono - 0.2, now_wall=t0 - 0.2)

    # Feed 65 seconds of 10 Hz DroneState across link loss -> Hold -> AUTO_RTL -> Disarm (~260 samples at 4 Hz)
    for step in range(650):
        cur_t = t0 + step * 0.1
        cur_m = mono + step * 0.1
        if step < 200:
            nav, failsafe, reasons, z = "OFFBOARD", False, [], -22.0  # 20.0 m AGL
        elif step < 250:
            nav, failsafe, reasons, z = "AUTO_LOITER", True, ["gcs_connection_lost"], -22.0  # 5 s Hold
        elif step < 550:
            nav, failsafe, reasons, z = "AUTO_RTL", True, ["gcs_connection_lost"], -32.0  # 30.0 m RTL
        else:
            nav, failsafe, reasons, z = "AUTO_RTL", True, ["gcs_connection_lost"], -2.1
        # Inject NaN roll_deg on one frame to verify strict RFC 8259 JSON serialization
        roll = float("nan") if step == 0 else 2.5
        eng.process_drone_state(
            _state(cur_t, armed=True, local_z=z, nav=nav, failsafe=failsafe, reasons=reasons, roll=roll),
            now_mono=cur_m,
            now_wall=cur_t,
        )

    # Terminal DISARMED frame 30 ms after last 10 Hz sample (must always be captured)
    end_t = t0 + 65.03
    eng.process_drone_state(
        _state(end_t, armed=False, local_z=-2.0, nav="AUTO_LOITER", failsafe=False),
        now_mono=mono + 65.03,
        now_wall=end_t,
    )
    eng.wait_pending_ulog(timeout=3.0)

    idx = eng.index_payload()
    assert idx["drone"] == "drone1"
    assert len(idx["flights"]) == 1
    fmeta = idx["flights"][0]
    fid = fmeta["id"]
    assert fmeta["complete"] is True
    assert fmeta["px4_ulog_file"] == "2026-11-20/05_20_00.ulg"
    assert fmeta["px4_ulog_sha256"] == hashlib.sha256(ulog_bytes).hexdigest()
    assert 255 <= fmeta["samples_count"] <= 275

    # Chunked fetch pagination (~200 lines per call)
    ok0, _, idx_json, empty_chunk, more0 = eng.get_flight_chunk("", 0, 200)
    assert ok0 and not more0 and empty_chunk == []
    assert json.loads(idx_json)["flights"][0]["id"] == fid

    collected = []
    ofs = 0
    calls = 0
    while True:
        ok, msg, mjson, lines, has_more = eng.get_flight_chunk(fid, ofs, 200)
        assert ok, msg
        assert len(lines) <= 200
        collected.extend(json.loads(ln) for ln in lines)
        ofs += len(lines)
        calls += 1
        if not has_more:
            break
    assert calls == 2  # ~262 lines -> 200 + ~62
    assert len(collected) == fmeta["samples_count"]
    assert collected[0]["arming_state"] == "ARMED"
    assert collected[0]["roll_deg"] is None  # NaN sanitized cleanly
    assert collected[0]["agl"] == 20.0
    assert collected[0]["heading_deg"] == round(92.345, 2)
    assert collected[-1]["arming_state"] == "DISARMED"
    assert collected[-1]["agl"] == 0.0
    assert any(r["nav_state"] == "AUTO_LOITER" and r["failsafe"] for r in collected)
    assert any(r["nav_state"] == "AUTO_RTL" and r["agl"] == 30.0 for r in collected)

    # Path traversal rejected
    ok_bad, _, _, _, _ = eng.get_flight_chunk("../etc/passwd", 0, 10)
    assert ok_bad is False

    # Verify 100% compatibility with fleet_api/flights.py build_report & build_csv
    repo_root = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(repo_root / "fleet_api"))
    import flights as flightsmod

    report = flightsmod.build_report(fid, "drone1", fmeta["start_time"], fmeta["end_time"], collected, [])
    assert report["samples_count"] == len(collected)
    assert report["failsafes"]["triggered"] is True
    assert "gcs_connection_lost" in report["failsafes"]["reasons"]
    csv_text = flightsmod.build_csv(collected, start_t=fmeta["start_time"])
    csv_lines = [ln for ln in csv_text.strip().splitlines() if not ln.startswith("#")]
    assert len(csv_lines) == len(collected) + 1


def test_ring_buffer_cap_multi_drone_isolation_and_crash_recovery(tmp_path):
    shared_dir = tmp_path / "shared_flights"
    e2 = fs.FlightSpoolerEngine(drone="drone2", directory=shared_dir, max_flights=5)
    e2.process_drone_state(_state(1795160000.0, armed=True), now_mono=1.0, now_wall=1795160000.0)
    e2.process_drone_state(_state(1795160005.0, armed=False), now_mono=6.0, now_wall=1795160005.0)
    d2_id = e2.index_payload()["flights"][0]["id"]

    e1 = fs.FlightSpoolerEngine(drone="drone1", directory=shared_dir, max_flights=3)
    for idx in range(5):
        base = 1795161000.0 + idx * 60.0
        e1.process_drone_state(_state(base, armed=True), now_mono=idx * 10.0, now_wall=base)
        e1.process_drone_state(_state(base + 2.0, armed=False), now_mono=idx * 10.0 + 2.0, now_wall=base + 2.0)

    f1_ids = [f["id"] for f in e1.index_payload()["flights"]]
    assert len(f1_ids) == 3
    # Newest-first ordering
    assert f1_ids[0] > f1_ids[1] > f1_ids[2]
    # drone2's flight in the shared directory is untouched
    assert (shared_dir / f"{d2_id}.jsonl").exists()

    # Simulate an unclosed mid-flight .jsonl left behind by companion power loss
    crash_id = "20261120-099999_drone1"
    (shared_dir / f"{crash_id}.jsonl").write_text(
        json.dumps(_state(1795170000.0, armed=True)) + "\n" + json.dumps(_state(1795170000.5, armed=True)) + "\n",
        encoding="utf-8",
    )
    e1_reloaded = fs.FlightSpoolerEngine(drone="drone1", directory=shared_dir, max_flights=5)
    reloaded_ids = {f["id"]: f for f in e1_reloaded.index_payload()["flights"]}
    assert crash_id in reloaded_ids
    assert reloaded_ids[crash_id]["samples_count"] == 2


def test_ros_drone_state_msg_conversion_if_available():
    DroneState = pytest.importorskip("drone_interfaces.msg").DroneState
    m = DroneState()
    m.header.stamp.sec = 1795152100
    m.header.stamp.nanosec = 250000000
    m.header.frame_id = "base_link"
    m.drone_name = "drone1"
    m.local_z = -22.0
    m.compass_heading = 180.25
    if hasattr(m, "compass_heading_valid"):
        m.compass_heading_valid = True
    m.arming_state = "ARMED"
    m.nav_state = "AUTO_RTL"
    m.landing_state = "AIRBORNE"
    m.failsafe = True
    m.failsafe_reasons = ["gcs_connection_lost"]
    m.roll_deg = float("nan")
    m.pitch_deg = -3.5

    row = fs.drone_state_to_sample(m, home_z=-2.0)
    encoded = json.dumps(row, allow_nan=False)
    parsed = json.loads(encoded)
    assert parsed["t"] == 1795152100.25
    assert parsed["agl"] == 20.0
    assert parsed["heading_deg"] == 180.25
    assert parsed["roll_deg"] is None
    assert parsed["pitch_deg"] == -3.5
    assert parsed["failsafe_reasons"] == ["gcs_connection_lost"]



def test_onboard_events_kept_with_flight_for_backfill(tmp_path):
    """DAA and mode events seen onboard while the ground link is down go into the flight's metadata."""
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "of", ulog_resolver=lambda *a: (None, None, None))
    t0 = 1795152000.0
    assert eng.process_traffic_conflict({"icao": "abc123", "range_m": 400.0}, now_wall=t0 - 1) is False  # no flight
    eng.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=9.5, now_wall=t0 - 0.5)
    eng.process_drone_state(_state(t0, armed=True, local_z=-2.0), now_mono=10.0, now_wall=t0)
    assert eng.process_traffic_conflict({"icao": "abc123", "callsign": "N1", "range_m": 400.0, "rel_alt_m": 20.0,
                                         "ttc_s": 30.0}, now_wall=t0 + 5)
    assert eng.process_traffic_avoidance({"icao": "abc123", "callsign": "N1", "range_m": 390.0,
                                          "prev_mode": "AUTO_LOITER", "action": "AUTO_RTL"}, now_wall=t0 + 5.5)
    eng.process_drone_state(_state(t0 + 20, armed=False, local_z=-2.0), now_mono=30.0, now_wall=t0 + 20)
    assert eng.process_mode_completed("AUTO_LAND", "SUCCESS", now_wall=t0 + 21)          # touchdown, just after disarm
    assert eng.process_mode_completed("AUTO_LAND", "SUCCESS", now_wall=t0 + 40) is False # not part of any flight
    eng.wait_pending_ulog(2.0)
    entry = eng.index_payload()["flights"][0]
    assert entry["events_count"] == 3
    ok, _, meta_json, _, _ = eng.get_flight_chunk(entry["id"], 0, 10)
    evs = json.loads(meta_json)["events"]
    assert ok and [e["command"] for e in evs] == ["traffic_alert", "traffic_avoidance_triggered", "mode_completed"]
    assert evs[0]["args"]["tier"] == "warning" and evs[0]["operator"] == "onboard"
    assert evs[1]["args"]["prev_mode"] == "AUTO_LOITER" and evs[2]["args"] == {"mode": "AUTO_LAND"}
    eng.close()
    eng2 = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "of")   # survives a companion reboot
    assert eng2.index_payload()["flights"][0]["events_count"] == 3


def test_unknown_arming_state_keeps_flight_open_and_counts_samples(tmp_path):
    eng = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=tmp_path / "unk_arming",
        rate_hz=4.0,
        ulog_resolver=lambda *a: (None, None, None),
    )
    t0 = 1795180000.0
    eng.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=9.5, now_wall=t0 - 0.5)
    eng.process_drone_state(_state(t0, armed=True, local_z=-22.0), now_mono=10.0, now_wall=t0)

    unk1 = _state(t0 + 1.0, armed=False, local_z=-25.0)
    unk1["arming_state"] = "UNKNOWN"
    unk2 = _state(t0 + 1.1, armed=False, local_z=0.0)
    unk2["arming_state"] = ""
    eng.process_drone_state(unk1, now_mono=11.0, now_wall=t0 + 1.0)
    eng.process_drone_state(unk2, now_mono=11.1, now_wall=t0 + 1.1)

    eng.process_drone_state(_state(t0 + 2.0, armed=True, local_z=-32.0), now_mono=12.0, now_wall=t0 + 2.0)
    eng.process_drone_state(_state(t0 + 5.0, armed=False, local_z=-2.0), now_mono=15.0, now_wall=t0 + 5.0)
    eng.wait_pending_ulog(2.0)

    flights = eng.index_payload()["flights"]
    assert len(flights) == 1
    fmeta = flights[0]
    assert fmeta["complete"] is True
    assert fmeta["home_z"] == -2.0
    assert fmeta["unknown_arming_samples"] == 2

    ok, _, meta_json, lines, has_more = eng.get_flight_chunk(fmeta["id"], 0, 100)
    assert ok and not has_more
    meta = json.loads(meta_json)
    assert meta["unknown_arming_samples"] == 2
    rows = [json.loads(ln) for ln in lines]
    assert [r["arming_state"] for r in rows] == ["ARMED", "ARMED", "DISARMED"]
    assert [r["agl"] for r in rows] == [20.0, 30.0, 0.0]


def test_restart_mid_flight_resumes_and_airborne_start_marks_home_unknown(tmp_path):
    spool_dir = tmp_path / "mid_flight_resume"
    t0 = 1795181000.0
    eng1 = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=spool_dir,
        rate_hz=4.0,
        ulog_resolver=lambda *a: (None, None, None),
    )
    eng1.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t0 - 0.5)
    eng1.process_drone_state(_state(t0, armed=True, local_z=-22.0), now_mono=1.0, now_wall=t0)
    assert eng1.process_traffic_conflict({"icao": "abc123", "range_m": 410.0}, now_wall=t0 + 2.0)
    eng1.process_drone_state(_state(t0 + 5.0, armed=True, local_z=-27.0), now_mono=6.0, now_wall=t0 + 5.0)
    orig_id = eng1.index_payload()["flights"][0]["id"]
    eng1.close()

    # Restart 15 s later while still airborne at -32 m (30 m AGL relative to original -2 m home_z)
    eng2 = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=spool_dir,
        rate_hz=4.0,
        ulog_resolver=lambda *a: (None, None, None),
    )
    unk = _state(t0 + 19.8, armed=False, local_z=0.0)
    unk["arming_state"] = "UNKNOWN"
    eng2.process_drone_state(unk, now_mono=0.2, now_wall=t0 + 19.8)
    eng2.process_drone_state(_state(t0 + 20.0, armed=True, local_z=-32.0), now_mono=0.5, now_wall=t0 + 20.0)
    eng2.process_drone_state(_state(t0 + 30.0, armed=False, local_z=-2.0), now_mono=10.5, now_wall=t0 + 30.0)
    eng2.wait_pending_ulog(2.0)

    flights = eng2.index_payload()["flights"]
    assert len(flights) == 1
    resumed = flights[0]
    assert resumed["id"] == orig_id
    assert resumed["complete"] is True
    assert resumed["home_z"] == -2.0
    assert resumed["events_count"] == 1
    assert resumed["resumed_after_gap"] == pytest.approx(15.0)
    ok, _, meta_json, lines, _ = eng2.get_flight_chunk(orig_id, 0, 100)
    assert ok
    meta = json.loads(meta_json)
    assert meta["resumed_after_gap"] == pytest.approx(15.0)
    assert len(meta["events"]) == 1
    rows = [json.loads(ln) for ln in lines]
    assert [r["agl"] for r in rows] == [20.0, 25.0, 30.0, 0.0]

    # First-ever ARMED with no prior DISARMED ground reference -> home_z=None, agl=None, home_unknown=True
    eng3 = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=tmp_path / "no_ground_ref",
        rate_hz=4.0,
        ulog_resolver=lambda *a: (None, None, None),
    )
    eng3.process_drone_state(_state(t0 + 200.0, armed=True, local_z=-32.0), now_mono=1.0, now_wall=t0 + 200.0)
    eng3.process_drone_state(_state(t0 + 210.0, armed=False, local_z=-2.0), now_mono=11.0, now_wall=t0 + 210.0)
    eng3.wait_pending_ulog(2.0)
    f3 = eng3.index_payload()["flights"][0]
    assert f3["home_z"] is None
    assert f3["home_unknown"] is True
    ok3, _, meta3_json, lines3, _ = eng3.get_flight_chunk(f3["id"], 0, 100)
    assert ok3
    meta3 = json.loads(meta3_json)
    assert meta3["home_z"] is None and meta3["home_unknown"] is True
    rows3 = [json.loads(ln) for ln in lines3]
    assert all(r["agl"] is None for r in rows3)

    # Gap > 120 s after an incomplete flight starts a new flight instead of merging unrelated flights
    gap_dir = tmp_path / "gap_over_120s"
    eng4 = fs.FlightSpoolerEngine(drone="drone1", directory=gap_dir, ulog_resolver=lambda *a: (None, None, None))
    eng4.process_drone_state(_state(t0, armed=True, local_z=-22.0), now_mono=1.0, now_wall=t0)
    old_incomplete_id = eng4.index_payload()["flights"][0]["id"]
    eng4.close()

    eng5 = fs.FlightSpoolerEngine(drone="drone1", directory=gap_dir, ulog_resolver=lambda *a: (None, None, None))
    eng5.process_drone_state(_state(t0 + 125.0, armed=True, local_z=-30.0), now_mono=1.0, now_wall=t0 + 125.0)
    ids5 = [f["id"] for f in eng5.index_payload()["flights"]]
    assert len(ids5) == 2 and old_incomplete_id in ids5
    eng5.close()


def test_state_callback_oserror_is_logged_and_next_message_processed(tmp_path, monkeypatch):
    import types

    errors = []

    class _FakeLogger:
        def info(self, msg):
            pass

        def warning(self, msg):
            pass

        def error(self, msg):
            errors.append(msg)

    class _FakeNode:
        def __init__(self, name):
            self._name = name
            self._logger = _FakeLogger()

        def get_logger(self):
            return self._logger

        def create_publisher(self, *a, **kw):
            return types.SimpleNamespace(publish=lambda _m: None)

        def create_subscription(self, *a, **kw):
            return types.SimpleNamespace()

        def create_service(self, *a, **kw):
            return types.SimpleNamespace()

        def create_timer(self, *a, **kw):
            return types.SimpleNamespace()

        def destroy_node(self):
            pass

    fake_rclpy = types.ModuleType("rclpy")
    fake_rclpy.init = lambda *a, **kw: None
    fake_rclpy.ok = lambda: False
    fake_rclpy.shutdown = lambda: None
    fake_rclpy.executors = types.SimpleNamespace(ExternalShutdownException=RuntimeError)

    fake_node_mod = types.ModuleType("rclpy.node")
    fake_node_mod.Node = _FakeNode

    fake_qos_mod = types.ModuleType("rclpy.qos")
    fake_qos_mod.QoSProfile = lambda **kw: kw
    fake_qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1, TRANSIENT_LOCAL=2)
    fake_qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    fake_qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1, RELIABLE=2)

    fake_std = types.ModuleType("std_msgs")
    fake_std_msg = types.ModuleType("std_msgs.msg")
    fake_std_msg.String = lambda data="": types.SimpleNamespace(data=data)

    fake_di = types.ModuleType("drone_interfaces")
    fake_di_msg = types.ModuleType("drone_interfaces.msg")
    fake_di_msg.DroneState = object
    fake_di_msg.ModeCompleted = object
    fake_di_srv = types.ModuleType("drone_interfaces.srv")
    fake_di_srv.GetOnboardFlight = object

    for mod_name, mod_obj in (
        ("rclpy", fake_rclpy),
        ("rclpy.node", fake_node_mod),
        ("rclpy.qos", fake_qos_mod),
        ("std_msgs", fake_std),
        ("std_msgs.msg", fake_std_msg),
        ("drone_interfaces", fake_di),
        ("drone_interfaces.msg", fake_di_msg),
        ("drone_interfaces.srv", fake_di_srv),
    ):
        monkeypatch.setitem(sys.modules, mod_name, mod_obj)

    t0 = 1795182000.0

    def _drive_spin(node):
        node._on_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0))
        node._on_drone_state(_state(t0, armed=True, local_z=-22.0, nav="OFFBOARD"))

        real_fp = node.engine._active["fp"]
        fail_writes = [True, True]

        class _FlakyWriter:
            def write(self, data):
                if fail_writes and fail_writes.pop(0):
                    raise OSError(28, "No space left on device")
                return real_fp.write(data)

            def flush(self):
                return real_fp.flush()

            def fileno(self):
                return real_fp.fileno()

            def close(self):
                return real_fp.close()

        node.engine._active["fp"] = _FlakyWriter()
        # Two failing state callbacks in quick succession: caught, logged at error (throttled to 1), node stays alive
        node._on_drone_state(_state(t0 + 1.0, armed=True, local_z=-25.0, nav="AUTO_LOITER"))
        node._on_drone_state(_state(t0 + 1.1, armed=True, local_z=-26.0, nav="AUTO_RTL"))
        assert len(errors) == 1
        assert "No space left on device" in errors[0]

        # Disk recovers: next state and disarm succeed on the same flight
        node._on_drone_state(_state(t0 + 2.0, armed=True, local_z=-32.0, nav="AUTO_RTL"))
        # Event callbacks also catch exceptions and log at error without crashing the node
        node._on_json_event(
            types.SimpleNamespace(data='{"icao":"abc"}'),
            lambda _d: (_ for _ in ()).throw(OSError(5, "Input/output error")),
        )
        assert any("Input/output error" in e for e in errors)
        node._on_drone_state(_state(t0 + 5.0, armed=False, local_z=-2.0, nav="AUTO_RTL"))

    fake_rclpy.spin = _drive_spin
    cli_args = fs.parse_args(["--drone", "drone1", "--dir", str(tmp_path / "cb_oserror")])
    fs.run_ros_node(cli_args)

    eng_check = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "cb_oserror")
    flights = eng_check.index_payload()["flights"]
    assert len(flights) == 1
    assert flights[0]["complete"] is True
    assert flights[0]["samples_count"] == 3


def test_torn_and_nul_last_line_reloads_and_prunes(tmp_path):
    spool_dir = tmp_path / "torn_tail"
    spool_dir.mkdir(parents=True)
    fid_torn = "20261120-010000_drone1"
    fid_nul = "20261120-010500_drone1"
    t0 = 1795183000.0

    valid_lines = "".join(
        json.dumps(fs.drone_state_to_sample(_state(t0 + i, armed=True, local_z=-12.0), home_z=-2.0)) + "\n"
        for i in range(3)
    ).encode("utf-8")
    (spool_dir / f"{fid_torn}.jsonl").write_bytes(valid_lines + b'{"t":1795183003.0,"arming_state":"ARM')
    (spool_dir / f"{fid_nul}.jsonl").write_bytes(valid_lines + b"\x00" * 48 + b"\n")

    eng = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=spool_dir,
        max_flights=2,
        ulog_resolver=lambda *a: (None, None, None),
    )
    by_id = {f["id"]: f for f in eng.index_payload()["flights"]}
    assert fid_torn in by_id and fid_nul in by_id
    for fid in (fid_torn, fid_nul):
        assert by_id[fid]["samples_count"] == 3
        assert by_id[fid]["truncated_lines"] == 1
        assert by_id[fid]["interrupted"] is True
        ok, _, meta_json, lines, has_more = eng.get_flight_chunk(fid, 0, 10)
        assert ok and not has_more and len(lines) == 3
        meta = json.loads(meta_json)
        assert meta["truncated_lines"] == 1 and meta["interrupted"] is True

    # Add 2 newer complete flights (max_flights=2) -> both torn flights are pruned like any other
    for i in range(2):
        bt = t0 + 1000.0 + i * 60.0
        eng.process_drone_state(_state(bt - 0.5, armed=False, local_z=-2.0), now_mono=10.0 + i * 10, now_wall=bt - 0.5)
        eng.process_drone_state(_state(bt, armed=True, local_z=-22.0), now_mono=10.5 + i * 10, now_wall=bt)
        eng.process_drone_state(_state(bt + 5.0, armed=False, local_z=-2.0), now_mono=15.5 + i * 10, now_wall=bt + 5.0)
    eng.wait_pending_ulog(2.0)

    assert not (spool_dir / f"{fid_torn}.jsonl").exists()
    assert not (spool_dir / f"{fid_torn}.meta.json").exists()
    assert not (spool_dir / f"{fid_nul}.jsonl").exists()
    assert not (spool_dir / f"{fid_nul}.meta.json").exists()


def test_reload_incomplete_flight_preserves_events_and_extra_meta(tmp_path):
    spool_dir = tmp_path / "preserve_events"
    t0 = 1795184000.0
    eng1 = fs.FlightSpoolerEngine(drone="drone1", directory=spool_dir)
    eng1.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t0 - 0.5)
    eng1.process_drone_state(_state(t0, armed=True, local_z=-22.0), now_mono=1.0, now_wall=t0)
    assert eng1.process_traffic_conflict({"icao": "abc123", "range_m": 400.0}, now_wall=t0 + 1.0)
    assert eng1.process_traffic_avoidance({"icao": "abc123", "range_m": 380.0, "prev_mode": "PATROL", "action": "AUTO_RTL"}, now_wall=t0 + 1.5)
    fid = eng1.index_payload()["flights"][0]["id"]
    eng1.close()

    # Inject an extra unknown key into .meta.json before reload
    mp = spool_dir / f"{fid}.meta.json"
    raw_meta = json.loads(mp.read_text(encoding="utf-8"))
    raw_meta["custom_audit_tag"] = "keep-me"
    mp.write_text(json.dumps(raw_meta), encoding="utf-8")

    eng2 = fs.FlightSpoolerEngine(drone="drone1", directory=spool_dir)
    fmeta = eng2.index_payload()["flights"][0]
    assert fmeta["id"] == fid
    assert fmeta["complete"] is False
    assert fmeta["events_count"] == 2

    reloaded_meta = json.loads(mp.read_text(encoding="utf-8"))
    assert [e["command"] for e in reloaded_meta["events"]] == ["traffic_alert", "traffic_avoidance_triggered"]
    assert reloaded_meta["custom_audit_tag"] == "keep-me"


def test_growing_sitl_ulog_past_settle_deadline_not_hashed(tmp_path, monkeypatch):
    import threading

    log_root = tmp_path / "ulog"
    date_dir = log_root / "2026-11-20"
    date_dir.mkdir(parents=True)
    cand = date_dir / "06_00_00.ulg"

    orig_resolve = fs.resolve_sitl_ulog

    def _fast_sitl_resolve(ulog_dir, pre_snap, arm_t, disarm_t, **kw):
        kw.setdefault("postflight_wait_s", 0.01)
        kw.setdefault("settle_poll_s", 0.03)
        kw.setdefault("max_wait_s", 0.09)
        return orig_resolve(ulog_dir, pre_snap, arm_t, disarm_t, **kw)

    monkeypatch.setattr(fs, "resolve_sitl_ulog", _fast_sitl_resolve)

    eng = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "sitl_unstable", ulog_dir=log_root)
    t0 = time.time()
    eng.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t0 - 0.5)
    eng.process_drone_state(_state(t0, armed=True, local_z=-22.0), now_mono=1.0, now_wall=t0)

    cand.write_bytes(_make_ulog_bytes(b"initial"))
    stop_grow = threading.Event()

    def _keep_growing():
        with cand.open("ab") as fp:
            while not stop_grow.is_set():
                fp.write(b"x" * 64)
                fp.flush()
                time.sleep(0.01)

    grow_th = threading.Thread(target=_keep_growing, daemon=True)
    grow_th.start()
    try:
        eng.process_drone_state(_state(t0 + 2.0, armed=False, local_z=-2.0), now_mono=3.0, now_wall=t0 + 2.0)
        eng.wait_pending_ulog(timeout=2.0)
    finally:
        stop_grow.set()
        grow_th.join(timeout=1.0)

    fmeta = eng.index_payload()["flights"][0]
    assert fmeta["px4_ulog_sha256"] is None
    assert fmeta["px4_ulog_file"] is None
    assert fmeta["px4_ulog_status"] == "not_stable"
    ok, _, meta_json, _, _ = eng.get_flight_chunk(fmeta["id"], 0, 10)
    assert ok and json.loads(meta_json)["px4_ulog_status"] == "not_stable"


def test_mavlink_resolver_fails_closed_and_records_log_id_mtime_without_filename(tmp_path, monkeypatch):
    ulog_bytes = _make_ulog_bytes(b"real-mavlink-flight-log" * 10, start_us=777000)

    class _Pkt:
        def __init__(self, kind, **kw):
            self._kind = kind
            self.__dict__.update(kw)

        def get_srcSystem(self):
            return 1

    def _make_conn(entries, drop_list_once=False):
        # Fill sequential PX4 log table 0..max_id so num_logs == max_id + 1 matches MavlinkLogHandler
        by_id = {lid: (lid, tutc, sz) for lid, tutc, sz in entries}
        max_id = max(by_id) if by_id else -1
        full_entries = [by_id.get(i, (i, 100000, 128)) for i in range(max_id + 1)]

        class _Mav:
            def __init__(self, parent):
                self.p = parent
                self.dropped_list = False

            def log_request_list_send(self, sysid, comp, start, end):
                n = len(full_entries)
                if n == 0:
                    self.p.queue.append(_Pkt("LOG_ENTRY", id=0, num_logs=0, last_log_num=0, time_utc=0, size=0))
                    return
                for lid, tutc, sz in full_entries:
                    if start <= lid <= end:
                        if drop_list_once and not self.dropped_list and lid == max_id:
                            self.dropped_list = True
                            continue
                        self.p.queue.append(_Pkt("LOG_ENTRY", id=lid, num_logs=n, last_log_num=n - 1, time_utc=tutc, size=sz))

            def log_request_data_send(self, sysid, comp, log_id, ofs, count):
                self.p.requested_ids.append(log_id)
                end = min(len(ulog_bytes), ofs + count)
                pos = ofs
                while pos < end:
                    chunk = ulog_bytes[pos : min(end, pos + 90)]
                    padded = list(chunk) + [0] * (90 - len(chunk))
                    self.p.queue.append(_Pkt("LOG_DATA", id=log_id, ofs=pos, count=len(chunk), data=padded))
                    pos += len(chunk)

            def log_request_end_send(self, sysid, comp):
                self.p.ended = True

        class _Conn:
            def __init__(self):
                self.queue = []
                self.requested_ids = []
                self.ended = False
                self.closed = False
                self.mav = _Mav(self)

            def recv_match(self, type, blocking=True, timeout=0.1):
                for i, pkt in enumerate(self.queue):
                    if pkt._kind in type:
                        return self.queue.pop(i)
                return None

            def close(self):
                self.closed = True

        return _Conn()

    t_arm = 1795185000.0
    t_disarm = 1795185060.0

    # 1. Only older logs (e.g. 1 hour old, plus high log_id in readdir order) -> fail closed, not_found
    old_conn = _make_conn([(0, int(t_arm) - 3600, len(ulog_bytes)), (9, int(t_arm) - 300, len(ulog_bytes))])
    orig_mav_resolve = fs.resolve_mavlink_ulog

    monkeypatch.setattr(
        fs,
        "resolve_mavlink_ulog",
        lambda url, **kw: orig_mav_resolve(url, **{**kw, "postflight_wait_s": 0.0, "conn_factory": lambda _u: old_conn}),
    )
    eng_old = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "mav_old", mavlink_url="udpin:127.0.0.1:14541")
    eng_old.process_drone_state(_state(t_arm - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t_arm - 0.5)
    eng_old.process_drone_state(_state(t_arm, armed=True, local_z=-22.0), now_mono=1.0, now_wall=t_arm)
    eng_old.process_drone_state(_state(t_disarm, armed=False, local_z=-2.0), now_mono=61.0, now_wall=t_disarm)
    eng_old.wait_pending_ulog(2.0)

    fold = eng_old.index_payload()["flights"][0]
    assert fold["px4_ulog_sha256"] is None
    assert fold["px4_ulog_file"] is None
    assert fold["px4_ulog_status"] == "not_found"
    assert old_conn.requested_ids == []

    # 2. Matching log (even with one dropped LOG_ENTRY re-requested) -> px4_ulog_file is None, px4_log_id and px4_log_mtime_utc recorded
    match_mtime = int(t_disarm) + 2
    match_conn = _make_conn([(0, int(t_arm) - 3600, 512), (7, match_mtime, len(ulog_bytes))], drop_list_once=True)
    monkeypatch.setattr(
        fs,
        "resolve_mavlink_ulog",
        lambda url, **kw: orig_mav_resolve(url, **{**kw, "postflight_wait_s": 0.0, "conn_factory": lambda _u: match_conn}),
    )
    eng_ok = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "mav_ok", mavlink_url="udpin:127.0.0.1:14541")
    eng_ok.process_drone_state(_state(t_arm - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t_arm - 0.5)
    eng_ok.process_drone_state(_state(t_arm, armed=True, local_z=-22.0), now_mono=1.0, now_wall=t_arm)
    eng_ok.process_drone_state(_state(t_disarm, armed=False, local_z=-2.0), now_mono=61.0, now_wall=t_disarm)
    eng_ok.wait_pending_ulog(2.0)

    fok = eng_ok.index_payload()["flights"][0]
    expected_iso = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(match_mtime))
    assert fok["px4_ulog_file"] is None
    assert fok["px4_ulog_sha256"] == hashlib.sha256(ulog_bytes).hexdigest()
    assert fok["px4_log_id"] == 7
    assert fok["px4_log_mtime_utc"] == expected_iso
    assert fok["px4_ulog_status"] == "ok"

    # 3. Multiple qualifying logs -> pick closest after disarm and record ambiguity
    amb_conn = _make_conn([
        (2, int(t_arm) - 2, len(ulog_bytes)),
        (5, int(t_disarm) + 30, len(ulog_bytes)),
        (3, int(t_disarm) + 2, len(ulog_bytes)),
    ])
    amb_status = {}
    amb_file, amb_sha, _ = orig_mav_resolve(
        "udpin:127.0.0.1:14541",
        sysid=1,
        arm_wall_t=t_arm,
        disarm_wall_t=t_disarm,
        postflight_wait_s=0.0,
        conn_factory=lambda _u: amb_conn,
        status_out=amb_status,
    )
    assert amb_file is None
    assert amb_sha == hashlib.sha256(ulog_bytes).hexdigest()
    assert amb_status["px4_log_id"] == 3
    assert amb_status["px4_ulog_ambiguous"] is True
    assert amb_status["px4_ulog_status"] == "ambiguous"


def test_nan_local_z_yields_null_agl_and_orphan_files_cleaned(tmp_path):
    s = _state(1795190000.0, armed=True, local_z=float("nan"))
    sample = fs.drone_state_to_sample(s, home_z=-2.0)
    assert sample["agl"] is None
    assert sample["local_z"] is None

    spool_dir = tmp_path / "orphans"
    spool_dir.mkdir(parents=True)
    (spool_dir / ".20261120-020000_drone1.meta.json.tmp").write_text("{", encoding="utf-8")
    (spool_dir / "20261120-020000_drone1.meta.json").write_text('{"drone":"drone1"}', encoding="utf-8")
    (spool_dir / "20261120-020000_drone2.meta.json").write_text('{"drone":"drone2"}', encoding="utf-8")
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=spool_dir)
    assert not (spool_dir / ".20261120-020000_drone1.meta.json.tmp").exists()
    assert (spool_dir / "20261120-020000_drone1.meta.json").exists()
    assert (spool_dir / "20261120-020000_drone2.meta.json").exists()
    by_id = {f["id"]: f for f in eng.index_payload()["flights"]}
    assert by_id["20261120-020000_drone1"]["samples_missing"] is True


def test_spooler_failed_traffic_avoidance_records_ok_false_and_reason(tmp_path):
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "of_fail", ulog_resolver=lambda *a: (None, None, None))
    t0 = 1795191000.0
    eng.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t0 - 0.5)
    eng.process_drone_state(_state(t0, armed=True, local_z=-22.0), now_mono=1.0, now_wall=t0)
    assert eng.process_traffic_avoidance(
        {"icao": "abc123", "callsign": "N1", "range_m": 390.0, "rel_alt_m": 10.0,
         "prev_mode": "PATROL", "action": "NONE", "result": "failed", "reason": "RTL: denied; LAND: denied"},
        now_wall=t0 + 2.0,
    )
    eng.process_drone_state(_state(t0 + 10.0, armed=False, local_z=-2.0), now_mono=11.0, now_wall=t0 + 10.0)
    eng.wait_pending_ulog(2.0)
    fid = eng.index_payload()["flights"][0]["id"]
    ok, _, meta_json, _, _ = eng.get_flight_chunk(fid, 0, 10)
    assert ok
    ev = json.loads(meta_json)["events"][0]
    assert ev["command"] == "traffic_avoidance_triggered"
    assert ev["ok"] is False
    assert "RTL: denied" in ev["message"]
    assert ev["args"]["reason"] == "RTL: denied; LAND: denied"


def test_orphan_meta_preserved_and_indexed_with_samples_missing(tmp_path):
    spool_dir = tmp_path / "orphan_keep"
    spool_dir.mkdir(parents=True)
    fid = "20261120-040000_drone1"
    meta_path = spool_dir / f"{fid}.meta.json"
    meta_path.write_text(
        json.dumps({
            "id": fid,
            "drone": "drone1",
            "start_time": 1795160000.0,
            "end_time": 1795160015.0,
            "events": [{"t": 1795160005.0, "command": "traffic_avoidance_triggered", "ok": True}],
        }),
        encoding="utf-8",
    )
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=spool_dir)
    assert meta_path.exists()
    by_id = {f["id"]: f for f in eng.index_payload()["flights"]}
    assert fid in by_id
    assert by_id[fid]["samples_missing"] is True
    assert by_id[fid]["samples_count"] == 0
    assert by_id[fid]["events_count"] == 1
    ok, _, meta_json, chunk, has_more = eng.get_flight_chunk(fid, 0, 10)
    assert ok is True and chunk == [] and has_more is False
    assert len(json.loads(meta_json)["events"]) == 1
