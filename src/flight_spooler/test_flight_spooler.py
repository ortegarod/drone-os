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
    fname, digest, total = fs.resolve_mavlink_ulog(
        "udpin:127.0.0.1:14541",
        sysid=1,
        arm_wall_t=1795150820.0,
        disarm_wall_t=1795150905.0,
        postflight_wait_s=0.0,
        timeout_s=5.0,
        conn_factory=lambda _url: fake_conn,
    )
    assert fname.endswith(".ulg")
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

    report = flightsmod.build_report(fid, "drone1", fmeta["start_time"], fmeta["end_time"], fmeta["home_z"], collected, [])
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
