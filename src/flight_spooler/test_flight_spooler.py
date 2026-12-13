import hashlib
import json
import math
import os
import struct
import sys
import threading
import time
import types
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
    home_z=-2.0,
    home_count=1,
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
        # PX4 Home as drone_core reports it; home_z=None = Home not valid
        "home_valid": home_z is not None,
        "home_lat": 0.0 if home_z is not None else float("nan"),
        "home_lon": 0.0 if home_z is not None else float("nan"),
        "home_alt_amsl": 23.4 if home_z is not None else float("nan"),
        "home_x": 0.0,
        "home_y": 0.0,
        "home_z": home_z if home_z is not None else float("nan"),
        "home_update_count": home_count,
        "height_above_home": (home_z - local_z) if home_z is not None else float("nan"),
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
                _Pkt("LOG_ENTRY", id=0, num_logs=2, last_log_num=2, time_utc=1795140000, size=128)
            )
            self.p.queue.append(
                _Pkt("LOG_ENTRY", id=1, num_logs=2, last_log_num=2, time_utc=1795150906, size=len(ulog_bytes))
            )

        def log_request_data_send(self, sysid, comp, log_id, ofs, count):
            self.p.data_requests.append((log_id, ofs, count))
            if log_id != 1:
                # one byte of another log first, so PX4 reopens id 1 from the new list (mavlink_log_handler.cpp:312-331)
                assert (log_id, ofs, count) == (0, 0, 1) and len(self.p.data_requests) == 1
                return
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
            self.queue = [_Pkt("HEARTBEAT")]
            self.data_requests = []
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
    assert fake_conn.data_requests[0] == (0, 0, 1)


class _Px4LogHandler:
    """MAVLink log handler as PX4 v1.18 implements it (src/modules/mavlink/mavlink_log_handler.cpp): every
    LOG_REQUEST_LIST rescans and renumbers (:269-288), LOG_ENTRY.last_log_num = num_logs (:283, :508), and
    LOG_REQUEST_DATA keeps the open file while the id is the same one (:312-331), closing it only once it has
    been sent to its end (:124-129)."""

    class Pkt:
        def __init__(self, kind, **kw):
            self._kind = kind
            self.__dict__.update(kw)

        def get_srcSystem(self):
            return 1

    def __init__(self, files, open_id=None, open_bytes=None):
        self.files = files                       # [(time_utc, bytes)] in directory-read order
        self.open = (open_id, open_bytes)        # file left open by an interrupted earlier download
        self.queue = [self.Pkt("HEARTBEAT")]
        self.mav = self
        self.closed = False

    def log_request_list_send(self, sysid, comp, start, end):
        n = len(self.files)
        for lid, (t, raw) in enumerate(self.files):
            if lid >= start:
                self.queue.append(self.Pkt("LOG_ENTRY", id=lid, num_logs=n, last_log_num=n if end == 0xFFFF else end,
                                           time_utc=t, size=len(raw)))

    def log_request_data_send(self, sysid, comp, log_id, ofs, count):
        if log_id >= len(self.files):
            return
        if log_id != self.open[0]:
            self.open = (log_id, self.files[log_id][1])
        raw = self.open[1]
        pos, end = ofs, min(len(raw), ofs + count)
        while pos < end:
            chunk = raw[pos:min(end, pos + 90)]
            self.queue.append(self.Pkt("LOG_DATA", id=log_id, ofs=pos, count=len(chunk),
                                       data=list(chunk) + [0] * (90 - len(chunk))))
            pos += len(chunk)
        if end >= len(raw):
            self.open = (None, None)

    def log_request_end_send(self, sysid, comp):
        pass

    def recv_match(self, type, blocking=True, timeout=0.1):
        for i, pkt in enumerate(self.queue):
            if pkt._kind in type:
                return self.queue.pop(i)
        return None

    def close(self):
        self.closed = True


def test_resolve_mavlink_ulog_px4_v1_18_list_and_stale_open_file():
    """PX4 v1.18 sends last_log_num = num_logs (v1.15 sent num_logs - 1): the list must still complete. An earlier
    interrupted download left another file open under the id this flight's log now has; without making PX4 reopen
    it, the download would hash that other file."""
    mine = _make_ulog_bytes(b"this-flight" * 40, start_us=1000)
    stale = _make_ulog_bytes(b"an-older-flight" * 60, start_us=2000)   # longer: PX4 would serve its bytes
    t_arm, t_disarm = 1795300000.0, 1795300060.0
    px4 = _Px4LogHandler([(100000, b"x" * 64), (int(t_disarm) + 1, mine)], open_id=1, open_bytes=stale)
    st = {}
    _f, digest, total = fs.resolve_mavlink_ulog(
        "udpin:127.0.0.1:14541", sysid=1, arm_wall_t=t_arm, disarm_wall_t=t_disarm, postflight_wait_s=0.0,
        timeout_s=5.0, conn_factory=lambda _u: px4, status_out=st)
    assert st["px4_ulog_status"] == "ok" and st["px4_log_id"] == 1
    assert digest == hashlib.sha256(mine).hexdigest() and total == len(mine)


def test_resolve_mavlink_ulog_restarts_an_incomplete_list_from_zero():
    """A lost LOG_ENTRY makes the resolver ask for the whole list again (PX4 renumbers on every list, so a
    partial re-request from the gap could mix two scans)."""
    mine = _make_ulog_bytes(b"flight" * 30, start_us=3000)
    t_arm, t_disarm = 1795310000.0, 1795310060.0
    px4 = _Px4LogHandler([(100000, b"x" * 64), (int(t_disarm) + 1, mine), (100001, b"y" * 64)])
    starts = []
    real_list = px4.log_request_list_send

    def _list(sysid, comp, start, end):
        starts.append((start, end))
        real_list(sysid, comp, start, end)
        if len(starts) == 1:
            px4.queue = [p for p in px4.queue if not (p._kind == "LOG_ENTRY" and p.id == 2)]   # one entry lost

    px4.log_request_list_send = _list
    st = {}
    _f, digest, _t = fs.resolve_mavlink_ulog(
        "udpin:127.0.0.1:14541", sysid=1, arm_wall_t=t_arm, disarm_wall_t=t_disarm, postflight_wait_s=0.0,
        timeout_s=5.0, conn_factory=lambda _u: px4, status_out=st)
    assert starts == [(0, 0xFFFF), (0, 0xFFFF)]
    assert st["px4_ulog_status"] == "ok" and digest == hashlib.sha256(mine).hexdigest()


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
    # PX4 Home z = -2.0 m
    eng.process_drone_state(_state(t0 - 0.2, armed=False, local_z=-2.0), now_mono=mono - 0.2, now_wall=t0 - 0.2)

    # Feed 65 seconds of 10 Hz DroneState across link loss -> Hold -> AUTO_RTL -> Disarm (~260 samples at 4 Hz)
    for step in range(650):
        cur_t = t0 + step * 0.1
        cur_m = mono + step * 0.1
        if step < 200:
            nav, failsafe, reasons, z = "OFFBOARD", False, [], -22.0  # 20.0 m above Home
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
    assert collected[0]["height_above_home"] == 20.0 and "agl" not in collected[0]
    assert collected[0]["heading_deg"] == round(92.345, 2)
    assert collected[-1]["arming_state"] == "DISARMED"
    assert collected[-1]["height_above_home"] == 0.0
    assert any(r["nav_state"] == "AUTO_LOITER" and r["failsafe"] for r in collected)
    assert any(r["nav_state"] == "AUTO_RTL" and r["height_above_home"] == 30.0 for r in collected)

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


class _FakeDroneStateMsg:
    """Attribute-style stand-in for drone_interfaces/msg/DroneState (unset fields read as 0 / empty list)."""

    _LISTS = ("active_warnings", "critical_failures", "failsafe_reasons", "estimator_warnings")

    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return [] if name in self._LISTS else 0


def test_ros_msg_sample_keeps_disarmed_in_air_and_reason():
    # The e-stop / forced-disarm reports need these on every onboard sample (sitl2 P3).
    hdr = types.SimpleNamespace(stamp=types.SimpleNamespace(sec=1797011908, nanosec=192000000), frame_id="base_link")
    m = _FakeDroneStateMsg(header=hdr, drone_name="drone2", arming_state="DISARMED", landing_state="LANDED",
                           nav_state="AUTO_LOITER", height_above_home=9.86, disarmed_in_air=True,
                           last_disarm_reason="COMMAND_EXTERNAL")
    row = json.loads(json.dumps(fs.drone_state_to_sample(m), allow_nan=False))
    assert row["disarmed_in_air"] is True
    assert row["last_disarm_reason"] == "COMMAND_EXTERNAL"
    m2 = _FakeDroneStateMsg(header=hdr, drone_name="drone2", arming_state="ARMED", disarmed_in_air=False,
                            last_disarm_reason="")
    row2 = fs.drone_state_to_sample(m2)
    assert row2["disarmed_in_air"] is False and row2["last_disarm_reason"] is None


def test_ros_drone_state_msg_conversion_if_available():
    DroneState = pytest.importorskip("drone_interfaces.msg").DroneState
    m = DroneState()
    m.header.stamp.sec = 1795152100
    m.header.stamp.nanosec = 250000000
    m.header.frame_id = "base_link"
    m.drone_name = "drone1"
    m.local_z = -22.0
    m.home_valid = True
    m.height_above_home = 20.0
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

    row = fs.drone_state_to_sample(m)
    encoded = json.dumps(row, allow_nan=False)
    parsed = json.loads(encoded)
    assert parsed["t"] == 1795152100.25
    assert parsed["height_above_home"] == 20.0 and parsed["home_valid"] is True
    assert parsed["heading_deg"] == 180.25
    assert parsed["roll_deg"] is None
    assert parsed["pitch_deg"] == -3.5
    assert parsed["failsafe_reasons"] == ["gcs_connection_lost"]



def test_onboard_events_kept_with_flight_for_backfill(tmp_path):
    """Typed TrafficStatus warning start/end, TrafficAvoidance phases, and mode completions go into flight metadata."""
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "of", ulog_resolver=lambda *a: (None, None, None))
    t0 = 1795152000.0
    warn_status = {
        "surveillance_ok": True,
        "conflicts": [{
            "icao_address": 0xABC123,
            "callsign": "N1",
            "tier": 3,
            "alt_datum": 1,
            "range_m": 400.0,
            "rel_alt_m": 20.0,
            "time_to_loss_of_wc_s": 12.0,
            "t_cpa_s": 18.0,
            "hmd_m": 15.0,
        }],
    }
    assert eng.process_traffic_status(warn_status, now_wall=t0 - 1) is False  # no flight
    eng.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=9.5, now_wall=t0 - 0.5)
    eng.process_drone_state(_state(t0, armed=True, local_z=-2.0), now_mono=10.0, now_wall=t0)
    assert eng.process_traffic_status(warn_status, now_wall=t0 + 5) is True
    # Repeated 4 Hz TrafficStatus with the same warning ICAO does not duplicate traffic_alert
    assert eng.process_traffic_status(warn_status, now_wall=t0 + 5.25) is False
    assert eng.process_traffic_avoidance(
        {
            "icao_address": 0xABC123,
            "callsign": "N1",
            "phase": 0,
            "action": 2,
            "result": 0,
            "alt_datum": 1,
            "range_m": 390.0,
            "rel_alt_m": 20.0,
            "prev_nav_state": "AUTO_LOITER",
            "target_alt_amsl_m": 120.0,
        },
        now_wall=t0 + 5.5,
    )
    # Warning clears in TrafficStatus -> records traffic_warning_cleared
    assert eng.process_traffic_status({"surveillance_ok": True, "conflicts": []}, now_wall=t0 + 15.0) is True
    # Episode recovery -> records traffic_avoidance_cleared
    assert eng.process_traffic_avoidance(
        {
            "icao_address": 0xABC123,
            "callsign": "N1",
            "phase": 2,
            "action": 4,
            "result": 0,
            "alt_datum": 1,
            "prev_nav_state": "AUTO_LOITER",
            "reason": "clear for 20 s",
        },
        now_wall=t0 + 35.0,
    )
    eng.process_drone_state(_state(t0 + 40, armed=False, local_z=-2.0), now_mono=50.0, now_wall=t0 + 40)
    assert eng.process_mode_completed("AUTO_LAND", "SUCCESS", now_wall=t0 + 41)          # touchdown, just after disarm
    assert eng.process_mode_completed("AUTO_LAND", "SUCCESS", now_wall=t0 + 60) is False # not part of any flight
    eng.wait_pending_ulog(2.0)
    entry = eng.index_payload()["flights"][0]
    assert entry["events_count"] == 5
    ok, _, meta_json, _, _ = eng.get_flight_chunk(entry["id"], 0, 10)
    evs = json.loads(meta_json)["events"]
    assert ok and [e["command"] for e in evs] == [
        "traffic_alert",
        "traffic_avoidance_triggered",
        "traffic_warning_cleared",
        "traffic_avoidance_cleared",
        "mode_completed",
    ]
    assert evs[0]["args"]["tier"] == "warning" and evs[0]["args"]["alt_datum"] == "pressure" and evs[0]["operator"] == "onboard"
    assert evs[1]["args"]["prev_mode"] == "AUTO_LOITER" and evs[1]["args"]["action"] == "DESCEND_HOLD"
    assert evs[4]["args"] == {"mode": "AUTO_LAND"}
    eng.close()
    eng2 = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "of")   # survives a companion reboot
    assert eng2.index_payload()["flights"][0]["events_count"] == 5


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
    assert fmeta["home"]["z"] == -2.0 and fmeta["home_unknown"] is False
    assert fmeta["unknown_arming_samples"] == 2

    ok, _, meta_json, lines, has_more = eng.get_flight_chunk(fmeta["id"], 0, 100)
    assert ok and not has_more
    meta = json.loads(meta_json)
    assert meta["unknown_arming_samples"] == 2
    rows = [json.loads(ln) for ln in lines]
    assert [r["arming_state"] for r in rows] == ["ARMED", "ARMED", "DISARMED"]
    assert [r["height_above_home"] for r in rows] == [20.0, 30.0, 0.0]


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
    assert eng1.process_traffic_status(
        {"surveillance_ok": True, "conflicts": [{"icao_address": 0xABC123, "tier": 3, "alt_datum": 1, "range_m": 410.0}]},
        now_wall=t0 + 2.0,
    )
    eng1.process_drone_state(_state(t0 + 5.0, armed=True, local_z=-27.0), now_mono=6.0, now_wall=t0 + 5.0)
    orig_id = eng1.index_payload()["flights"][0]["id"]
    eng1.close()

    # Restart 15 s later while still airborne at -32 m (30 m above the -2 m Home)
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
    assert resumed["home"]["z"] == -2.0 and resumed["home_unknown"] is False
    assert resumed["events_count"] == 1
    assert resumed["resumed_after_gap"] == pytest.approx(15.0)
    ok, _, meta_json, lines, _ = eng2.get_flight_chunk(orig_id, 0, 100)
    assert ok
    meta = json.loads(meta_json)
    assert meta["resumed_after_gap"] == pytest.approx(15.0)
    assert len(meta["events"]) == 1
    rows = [json.loads(ln) for ln in lines]
    assert [r["height_above_home"] for r in rows] == [20.0, 25.0, 30.0, 0.0]

    # Armed while PX4 Home is not valid for the whole flight -> home=None, height_above_home=None, home_unknown=True
    eng3 = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=tmp_path / "no_ground_ref",
        rate_hz=4.0,
        ulog_resolver=lambda *a: (None, None, None),
    )
    eng3.process_drone_state(_state(t0 + 200.0, armed=True, local_z=-32.0, home_z=None), now_mono=1.0, now_wall=t0 + 200.0)
    eng3.process_drone_state(_state(t0 + 210.0, armed=False, local_z=-2.0, home_z=None), now_mono=11.0, now_wall=t0 + 210.0)
    eng3.wait_pending_ulog(2.0)
    f3 = eng3.index_payload()["flights"][0]
    assert f3["home"] is None
    assert f3["home_unknown"] is True
    ok3, _, meta3_json, lines3, _ = eng3.get_flight_chunk(f3["id"], 0, 100)
    assert ok3
    meta3 = json.loads(meta3_json)
    assert meta3["home"] is None and meta3["home_unknown"] is True
    rows3 = [json.loads(ln) for ln in lines3]
    assert all(r["height_above_home"] is None for r in rows3)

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
    fake_rclpy.ok = lambda: True   # live context: run_ros_node re-raises an exception (a failed assert) from spin
    fake_rclpy.shutdown = lambda: None
    fake_rclpy.try_shutdown = lambda: None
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
    fake_di_msg.TrafficStatus = object
    fake_di_msg.TrafficAvoidance = object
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
        # Typed traffic callbacks also catch exceptions and log at error without crashing the node
        orig_proc = node.engine.process_traffic_status
        node.engine.process_traffic_status = lambda _m: (_ for _ in ()).throw(OSError(5, "Input/output error"))
        try:
            node._on_traffic_status(types.SimpleNamespace(conflicts=[]))
        finally:
            node.engine.process_traffic_status = orig_proc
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
        json.dumps(fs.drone_state_to_sample(_state(t0 + i, armed=True, local_z=-12.0))) + "\n"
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
    assert eng1.process_traffic_status(
        {"surveillance_ok": True, "conflicts": [{"icao_address": 0xABC123, "tier": 3, "alt_datum": 1, "range_m": 400.0}]},
        now_wall=t0 + 1.0,
    )
    assert eng1.process_traffic_avoidance(
        {"icao_address": 0xABC123, "phase": 0, "action": 2, "result": 0, "alt_datum": 1, "range_m": 380.0, "prev_nav_state": "PATROL"},
        now_wall=t0 + 1.5,
    )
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
    ulog_bytes = _make_ulog_bytes(b"initial-mavlink-complete")

    orig_resolve = fs.resolve_sitl_ulog

    def _fast_sitl_resolve(ulog_dir, pre_snap, arm_t, disarm_t, **kw):
        kw.setdefault("postflight_wait_s", 0.01)
        kw.setdefault("settle_poll_s", 0.03)
        kw.setdefault("max_wait_s", 0.09)
        return orig_resolve(ulog_dir, pre_snap, arm_t, disarm_t, **kw)

    monkeypatch.setattr(fs, "resolve_sitl_ulog", _fast_sitl_resolve)

    def _fake_mav_resolve(_url, **kw):
        st_out = kw.get("status_out")
        if isinstance(st_out, dict):
            st_out["px4_log_id"] = 0
            st_out["px4_log_mtime_utc"] = "2026-11-20T06:00:02Z"
            st_out["px4_ulog_status"] = "ok"
            st_out["px4_ulog_bytes"] = len(ulog_bytes)
        return None, hashlib.sha256(ulog_bytes).hexdigest(), len(ulog_bytes)

    monkeypatch.setattr(fs, "resolve_mavlink_ulog", _fake_mav_resolve)

    eng = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=tmp_path / "sitl_unstable",
        ulog_crosscheck_dir=log_root,
        mavlink_url="udpin:127.0.0.1:14541",
    )
    t0 = time.time()
    eng.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t0 - 0.5)
    eng.process_drone_state(_state(t0, armed=True, local_z=-22.0), now_mono=1.0, now_wall=t0)

    cand.write_bytes(ulog_bytes)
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
        direct_st = {}
        assert _fast_sitl_resolve(log_root, {}, t0, t0 + 2.0, status_out=direct_st) == (None, None, None)
        assert direct_st["px4_ulog_status"] == "not_stable"

        eng.process_drone_state(_state(t0 + 2.0, armed=False, local_z=-2.0), now_mono=3.0, now_wall=t0 + 2.0)
        eng.wait_pending_ulog(timeout=2.0)
    finally:
        stop_grow.set()
        grow_th.join(timeout=1.0)

    fmeta = eng.index_payload()["flights"][0]
    assert fmeta["px4_ulog_file"] is None
    assert fmeta["px4_ulog_status"] == "ok"
    assert fmeta["px4_ulog_crosscheck"] == "not_stable"
    ok, _, meta_json, _, _ = eng.get_flight_chunk(fmeta["id"], 0, 10)
    assert ok and json.loads(meta_json)["px4_ulog_crosscheck"] == "not_stable"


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
                        self.p.queue.append(_Pkt("LOG_ENTRY", id=lid, num_logs=n, last_log_num=n, time_utc=tutc, size=sz))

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
                self.queue = [_Pkt("HEARTBEAT")]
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


def test_nan_local_z_yields_null_height_and_orphan_files_cleaned(tmp_path):
    s = _state(1795190000.0, armed=True, local_z=float("nan"))
    sample = fs.drone_state_to_sample(s)
    assert sample["height_above_home"] is None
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


def test_home_from_drone_core_valid_later_and_in_flight_changes_are_events(tmp_path):
    spool_dir = tmp_path / "px4_home"
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=spool_dir, rate_hz=4.0,
                                 ulog_resolver=lambda *a: (None, None, None))
    t0 = 1795192000.0
    # Disarmed on the ground: nothing latched, no flight
    eng.process_drone_state(_state(t0 - 1.0, armed=False, local_z=-9.0, home_z=None), now_mono=0.0, now_wall=t0 - 1.0)
    # Armed before PX4 Home is valid
    eng.process_drone_state(_state(t0, armed=True, local_z=-2.0, home_z=None), now_mono=1.0, now_wall=t0)
    fid = eng.index_payload()["flights"][0]["id"]
    assert json.loads(eng.get_flight_chunk(fid, 0, 1)[2])["home"] is None
    assert eng.index_payload()["flights"][0]["home_unknown"] is True
    # Home becomes valid in flight: meta.home filled, home_unknown cleared, no event
    eng.process_drone_state(_state(t0 + 1.0, armed=True, local_z=-12.0, home_count=3), now_mono=2.0, now_wall=t0 + 1.0)
    meta = json.loads(eng.get_flight_chunk(fid, 0, 1)[2])
    assert meta["home"] == {"lat": 0.0, "lon": 0.0, "alt_amsl": 23.4, "x": 0.0, "y": 0.0, "z": -2.0, "update_count": 3}
    assert meta["home_unknown"] is False and not meta.get("events")
    # Same update_count between spool ticks: nothing recorded; a new update_count is an event (even between ticks)
    eng.process_drone_state(_state(t0 + 1.1, armed=True, local_z=-12.0, home_count=3), now_mono=2.1, now_wall=t0 + 1.1)
    eng.process_drone_state(_state(t0 + 1.2, armed=True, local_z=-12.0, home_z=-5.0, home_count=4),
                            now_mono=2.2, now_wall=t0 + 1.2)
    eng.process_drone_state(_state(t0 + 1.3, armed=True, local_z=-12.0, home_z=None, home_count=4),
                            now_mono=2.3, now_wall=t0 + 1.3)   # Home briefly invalid: no event
    eng.process_drone_state(_state(t0 + 1.4, armed=True, local_z=-12.0, home_z=-5.0, home_count=4),
                            now_mono=2.4, now_wall=t0 + 1.4)
    eng.process_drone_state(_state(t0 + 9.0, armed=False, local_z=-5.0, home_z=-5.0, home_count=4),
                            now_mono=10.0, now_wall=t0 + 9.0)
    eng.wait_pending_ulog(2.0)

    ok, _, meta_json, lines, _ = eng.get_flight_chunk(fid, 0, 100)
    meta = json.loads(meta_json)
    assert ok and meta["home"]["update_count"] == 3 and meta["home_unknown"] is False   # Home at open / first valid
    assert "home_z" not in meta
    [ev] = meta["events"]
    assert ev["command"] == "home_changed" and ev["ok"] is True and ev["operator"] == "onboard"
    assert ev["args"]["update_count"] == 4 and ev["args"]["prev_update_count"] == 3
    assert ev["args"]["z"] == -5.0 and ev["args"]["moved_m"] == 3.0
    assert ev["args"]["at"] == "arming"   # within 10 s of arming: PX4 sets Home itself then
    assert ev["message"] == "PX4 set Home at arming (update 3 -> 4, moved 3.0 m)"
    rows = [json.loads(ln) for ln in lines]
    assert [r["height_above_home"] for r in rows] == [None, 10.0, None, 0.0]   # 4 Hz: t0+1.3 is spooled
    assert all("agl" not in r for r in rows)

    # Survives a companion reboot; the index carries Home
    eng.close()
    entry = fs.FlightSpoolerEngine(drone="drone1", directory=spool_dir).index_payload()["flights"][0]
    assert entry["home"]["update_count"] == 3 and entry["home_unknown"] is False and entry["events_count"] == 1


def test_home_valid_at_arming_is_recorded_at_open_and_changes_say_when(tmp_path):
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path, ulog_resolver=lambda *a: (None, None, None))
    t0 = 1795193000.0
    eng.process_drone_state(_state(t0, armed=True, local_z=-2.0, landing="LANDED", home_count=7),
                            now_mono=1.0, now_wall=t0)
    fid = eng.index_payload()["flights"][0]["id"]
    meta = json.loads(eng.get_flight_chunk(fid, 0, 1)[2])
    assert meta["home"]["update_count"] == 7 and meta["home"]["z"] == -2.0 and meta["home_unknown"] is False
    # Takeoff detected at t0+12 and PX4 sets Home again; a later move is a real in-flight change
    eng.process_drone_state(_state(t0 + 12, armed=True, local_z=-3.0, landing="AIRBORNE", home_count=7),
                            now_mono=13.0, now_wall=t0 + 12)
    eng.process_drone_state(_state(t0 + 13, armed=True, local_z=-3.0, home_count=8), now_mono=14.0, now_wall=t0 + 13)
    eng.process_drone_state(_state(t0 + 40, armed=True, local_z=-30.0, home_z=-12.0, home_count=9),
                            now_mono=41.0, now_wall=t0 + 40)
    evs = json.loads(eng.get_flight_chunk(fid, 0, 1)[2])["events"]
    assert [e["args"]["at"] for e in evs] == ["takeoff", "flight"]
    assert evs[0]["message"] == "PX4 set Home at takeoff (update 7 -> 8, moved 0.0 m)"
    assert evs[1]["message"] == ("PX4 Home changed in flight (update 8 -> 9, moved 10.0 m); "
                                 "heights are now relative to the new Home")
    eng.close()


def _old_row(t, agl, local_z, armed=True):
    """A sample as recorded before height_above_home: agl = disarmed local_z - local_z."""
    row = {k: v for k, v in _state(t, armed=armed, local_z=local_z).items()
           if not k.startswith("home_") and k != "height_above_home"}
    row.update(t=t, agl=agl)
    return row


def test_old_format_flights_load_resume_and_report_as_before(tmp_path):
    spool_dir = tmp_path / "old_format"
    spool_dir.mkdir()
    t0 = 1795194000.0
    old_rows = [_old_row(t0, 0.0, -2.0), _old_row(t0 + 10, 20.0, -22.0), _old_row(t0 + 20, 0.0, -2.0, armed=False)]
    # Complete flight with meta (home_z), incomplete one without meta (home_z inferred from agl + local_z),
    # and one recorded with no ground reference (agl null)
    done, nometa, unknown = "20261121-010000_drone1", "20261121-020000_drone1", "20261121-030000_drone1"
    for fid in (done, nometa, unknown):
        rows = old_rows if fid != unknown else [dict(r, agl=None) for r in old_rows[:2]]
        (spool_dir / f"{fid}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
    (spool_dir / f"{done}.meta.json").write_text(json.dumps({
        "id": done, "drone": "drone1", "start_time": t0, "end_time": t0 + 20, "home_z": -2.0, "home_unknown": False,
        "samples_count": 3, "complete": True, "interrupted": False, "truncated_lines": 0, "unknown_arming_samples": 0,
    }), encoding="utf-8")

    eng = fs.FlightSpoolerEngine(drone="drone1", directory=spool_dir, ulog_resolver=lambda *a: (None, None, None))
    by_id = {f["id"]: f for f in eng.index_payload()["flights"]}
    assert (by_id[done]["home_z"], by_id[done]["home_unknown"], by_id[done]["home"]) == (-2.0, False, None)
    assert (by_id[nometa]["home_z"], by_id[nometa]["home_unknown"]) == (-2.0, False)
    assert (by_id[unknown]["home_z"], by_id[unknown]["home_unknown"]) == (None, True)
    for fid in (nometa, unknown):
        assert "home" not in json.loads((spool_dir / f"{fid}.meta.json").read_text())

    # The fleet API's report reads the old agl samples exactly as before
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "fleet_api"))
    import flights as flightsmod
    _, _, _, lines, _ = eng.get_flight_chunk(done, 0, 100)
    rep = flightsmod.build_report(done, "drone1", t0, t0 + 20, [json.loads(ln) for ln in lines], [])
    assert rep["altitude"]["reported_max_agl_m"] == 20.0
    assert [p["agl"] for p in rep["series"]] == [0.0, 20.0, 0.0]

    # An old-format incomplete flight resumed after an upgrade keeps home_z; new samples carry
    # height_above_home and the meta gains PX4 Home
    eng.close()
    resume_dir = tmp_path / "old_resume"
    resume_dir.mkdir()
    rid = "20261121-040000_drone1"
    (resume_dir / f"{rid}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in old_rows[:2]), encoding="utf-8")
    (resume_dir / f"{rid}.meta.json").write_text(json.dumps({
        "id": rid, "drone": "drone1", "start_time": t0, "end_time": t0 + 10, "home_z": -2.0, "home_unknown": False,
        "samples_count": 2, "complete": False,
    }), encoding="utf-8")
    eng2 = fs.FlightSpoolerEngine(drone="drone1", directory=resume_dir, ulog_resolver=lambda *a: (None, None, None))
    eng2.process_drone_state(_state(t0 + 15, armed=True, local_z=-27.0), now_mono=1.0, now_wall=t0 + 15)
    eng2.process_drone_state(_state(t0 + 20, armed=False, local_z=-2.0), now_mono=6.0, now_wall=t0 + 20)
    eng2.wait_pending_ulog(2.0)
    ok, _, meta_json, lines, _ = eng2.get_flight_chunk(rid, 0, 100)
    meta = json.loads(meta_json)
    assert ok and meta["id"] == rid and meta["resumed_after_gap"] == pytest.approx(5.0)
    assert meta["home_z"] == -2.0 and meta["home"]["z"] == -2.0 and meta["home_unknown"] is False
    rows = [json.loads(ln) for ln in lines]
    assert [flightsmod._hah(r) for r in rows] == [0.0, 20.0, 25.0, 0.0]
    eng2.close()


def test_mavlink_waits_for_px4_heartbeat_before_request():
    """pymavlink udpin drops sends before learning the peer address from an inbound packet."""
    ulog_bytes = _make_ulog_bytes(b"hb-gated-ulog" * 8, start_us=333000)

    class _Pkt:
        def __init__(self, kind, src_sys=1, src_comp=1, **kw):
            self._kind = kind
            self._src_sys = src_sys
            self._src_comp = src_comp
            self.__dict__.update(kw)

        def get_srcSystem(self):
            return self._src_sys

        def get_srcComponent(self):
            return self._src_comp

    class _UdpinMav:
        def __init__(self, parent):
            self.p = parent

        def log_request_list_send(self, sysid, comp, start, end):
            self.p.sends.append(("list", self.p.peer_known, start, end))
            if not self.p.peer_known:
                return  # udpin drops sends before first inbound packet
            self.p.queue.append(_Pkt("LOG_ENTRY", id=0, num_logs=1, last_log_num=1, time_utc=1795200062, size=len(ulog_bytes)))

        def log_request_data_send(self, sysid, comp, log_id, ofs, count):
            self.p.sends.append(("data", self.p.peer_known, ofs, count))
            if not self.p.peer_known:
                return
            end = min(len(ulog_bytes), ofs + count)
            pos = ofs
            while pos < end:
                chunk = ulog_bytes[pos : min(end, pos + 90)]
                padded = list(chunk) + [0] * (90 - len(chunk))
                self.p.queue.append(_Pkt("LOG_DATA", id=log_id, ofs=pos, count=len(chunk), data=padded))
                pos += len(chunk)

        def log_request_end_send(self, sysid, comp):
            self.p.sends.append(("end", self.p.peer_known))

    class _UdpinConn:
        def __init__(self, inbound_schedule):
            self.schedule = list(inbound_schedule)  # [(mono_t, pkt), ...]
            self.queue = []
            self.peer_known = False
            self.sends = []
            self.sends_before_hb = 0
            self.got_px4_hb = False
            self.now = 100.0
            self.mav = _UdpinMav(self)

        def sleep(self, dt):
            self.now += max(0.0, float(dt))

        def recv_match(self, type, blocking=True, timeout=0.1):
            while self.schedule and self.schedule[0][0] <= self.now:
                _, pkt = self.schedule.pop(0)
                self.queue.append(pkt)
            for i, pkt in enumerate(self.queue):
                if pkt._kind in type:
                    self.peer_known = True
                    out = self.queue.pop(i)
                    if out._kind == "HEARTBEAT" and out.get_srcSystem() == 1 and out.get_srcComponent() == 1 and getattr(out, "autopilot", 12) != 8:
                        self.sends_before_hb = len(self.sends)
                        self.got_px4_hb = True
                    return out
            self.now += min(float(timeout or 0.1), 0.25)
            return None

        def close(self):
            pass

    # Ignore wrong sysid, wrong compid, and GCS/invalid autopilot heartbeats; wait for PX4 sysid=1 compid=1 at +0.8 s
    conn = _UdpinConn([
        (100.2, _Pkt("HEARTBEAT", src_sys=2, src_comp=1, autopilot=12)),
        (100.4, _Pkt("HEARTBEAT", src_sys=1, src_comp=190, autopilot=12)),
        (100.6, _Pkt("HEARTBEAT", src_sys=1, src_comp=1, autopilot=8)),
        (100.8, _Pkt("HEARTBEAT", src_sys=1, src_comp=1, autopilot=12)),
    ])
    status_out = {}
    fname, sha, sz = fs.resolve_mavlink_ulog(
        "udpin:127.0.0.1:14541",
        sysid=1,
        arm_wall_t=1795200000.0,
        disarm_wall_t=1795200060.0,
        postflight_wait_s=0.0,
        conn_factory=lambda _u: conn,
        clock=lambda: conn.now,
        sleep=conn.sleep,
        status_out=status_out,
    )
    assert conn.got_px4_hb is True
    assert conn.sends_before_hb == 0
    assert all(s[1] is True for s in conn.sends)  # zero sends occurred before peer_known
    assert conn.sends[0][0] == "list"
    assert fname is None and sz == len(ulog_bytes)
    assert sha == hashlib.sha256(ulog_bytes).hexdigest()
    assert status_out["px4_ulog_status"] == "ok"

    # When no PX4 HEARTBEAT ever arrives, zero sends happen (including no LOG_REQUEST_END) and TimeoutError is raised
    dead_conn = _UdpinConn([])
    with pytest.raises(TimeoutError):
        fs.resolve_mavlink_ulog(
            "udpin:127.0.0.1:14541",
            sysid=1,
            arm_wall_t=1795200000.0,
            disarm_wall_t=1795200060.0,
            postflight_wait_s=0.0,
            conn_factory=lambda _u: dead_conn,
            clock=lambda: dead_conn.now,
            sleep=dead_conn.sleep,
        )
    assert dead_conn.sends == []


def test_single_rerequest_per_gap():
    """Drop 1 frame in a 700-frame burst (63000 B < 64 KiB window); expect <= 2 LOG_REQUEST_DATA."""
    body = bytes((i * 37) & 0xFF for i in range(700 * 90 - 16))
    ulog_bytes = _make_ulog_bytes(body, start_us=444000)
    assert len(ulog_bytes) == 700 * 90

    class _Pkt:
        def __init__(self, kind, **kw):
            self._kind = kind
            self.__dict__.update(kw)

        def get_srcSystem(self):
            return 1

        def get_srcComponent(self):
            return 1

    class _BurstMav:
        def __init__(self, parent):
            self.p = parent

        def log_request_list_send(self, sysid, comp, start, end):
            self.p.queue.append(_Pkt("LOG_ENTRY", id=0, num_logs=1, last_log_num=1, time_utc=1795201062, size=len(ulog_bytes)))

        def log_request_data_send(self, sysid, comp, log_id, ofs, count):
            self.p.data_requests.append((ofs, count))
            end = min(len(ulog_bytes), ofs + count)
            pos = ofs
            while pos < end:
                chunk = ulog_bytes[pos : min(end, pos + 90)]
                # Drop frame #10 (offset 900) on the first burst; 689 subsequent out-of-order frames follow
                if pos == 900 and not self.p.dropped_once:
                    self.p.dropped_once = True
                    pos += len(chunk)
                    continue
                padded = list(chunk) + [0] * (90 - len(chunk))
                self.p.queue.append(_Pkt("LOG_DATA", id=log_id, ofs=pos, count=len(chunk), data=padded))
                pos += len(chunk)

        def log_request_end_send(self, sysid, comp):
            self.p.ended = True

    class _BurstConn:
        def __init__(self):
            self.queue = [_Pkt("HEARTBEAT")]
            self.dropped_once = False
            self.data_requests = []
            self.ended = False
            self.now = 200.0
            self.mav = _BurstMav(self)

        def recv_match(self, type, blocking=True, timeout=0.1):
            for i, pkt in enumerate(self.queue):
                if pkt._kind in type:
                    self.now += 0.0005  # 0.5 ms per frame -> 700 frames take 0.35 s (< 1 s cooldown)
                    return self.queue.pop(i)
            self.now += float(timeout or 0.1)
            return None

        def close(self):
            pass

    conn = _BurstConn()
    status_out = {}
    _, sha, sz = fs.resolve_mavlink_ulog(
        "udpin:127.0.0.1:14541",
        sysid=1,
        arm_wall_t=1795201000.0,
        disarm_wall_t=1795201060.0,
        postflight_wait_s=0.0,
        conn_factory=lambda _u: conn,
        clock=lambda: conn.now,
        sleep=lambda dt: setattr(conn, "now", conn.now + dt),
        status_out=status_out,
    )
    assert len(conn.data_requests) <= 2
    assert conn.data_requests == [(0, len(ulog_bytes)), (900, len(ulog_bytes) - 900)]
    assert sz == len(ulog_bytes)
    assert sha == hashlib.sha256(ulog_bytes).hexdigest()
    assert status_out["px4_ulog_status"] == "ok"


def test_mavlink_download_progress_budget():
    """Simulated clock delivers 20 MiB at 60 kB/s (~349.5 s > old 45 s cap); expects ok and exact SHA-256."""
    total_sz = 20 * 1024 * 1024
    pattern = (b"DroneOS-ULog-20MB-stream-frame!" * 32)[:1024]
    need_body = total_sz - 16
    body = pattern * (need_body // len(pattern)) + pattern[: need_body % len(pattern)]
    ulog_bytes = _make_ulog_bytes(body, start_us=888000)
    assert len(ulog_bytes) == total_sz
    mv = memoryview(ulog_bytes)

    class _Pkt:
        __slots__ = ("_kind", "id", "num_logs", "last_log_num", "time_utc", "size", "ofs", "count", "data")

        def __init__(self, kind, **kw):
            self._kind = kind
            for k, v in kw.items():
                setattr(self, k, v)

        def get_srcSystem(self):
            return 1

        def get_srcComponent(self):
            return 1

    class _SlowMav:
        def __init__(self, parent):
            self.p = parent

        def log_request_list_send(self, sysid, comp, start, end):
            self.p.ctrl_queue.append(
                _Pkt("LOG_ENTRY", id=0, num_logs=1, last_log_num=1, time_utc=1795210302, size=total_sz)
            )

        def log_request_data_send(self, sysid, comp, log_id, ofs, count):
            self.p.cur_pos = int(ofs)
            self.p.cur_end = min(total_sz, int(ofs) + int(count))

        def log_request_end_send(self, sysid, comp):
            self.p.ended = True

    class _SlowConn:
        def __init__(self, rate_bps=60000.0):
            self.ctrl_queue = [_Pkt("HEARTBEAT")]
            self.cur_pos = 0
            self.cur_end = 0
            self.ended = False
            self.now = 1000.0
            self.rate_bps = float(rate_bps)
            self.mav = _SlowMav(self)

        def sleep(self, dt):
            self.now += max(0.0, float(dt))

        def recv_match(self, type, blocking=True, timeout=0.1):
            for i, pkt in enumerate(self.ctrl_queue):
                if pkt._kind in type:
                    return self.ctrl_queue.pop(i)
            if "LOG_DATA" in type and self.cur_pos < self.cur_end:
                pos = self.cur_pos
                n = min(90, self.cur_end - pos)
                self.cur_pos = pos + n
                self.now += n / self.rate_bps
                return _Pkt("LOG_DATA", id=0, ofs=pos, count=n, data=mv[pos : pos + n])
            self.now += float(timeout or 0.1)
            return None

        def close(self):
            pass

    conn = _SlowConn(rate_bps=60000.0)
    progress_seen = []
    status_out = {}
    fname, sha, sz = fs.resolve_mavlink_ulog(
        "udpin:127.0.0.1:14541",
        sysid=1,
        arm_wall_t=1795210000.0,
        disarm_wall_t=1795210300.0,
        postflight_wait_s=0.0,
        stall_s=10.0,
        min_rate_bps=20000.0,
        max_s=1800.0,
        progress_cb=lambda b, tot, lid, mt: progress_seen.append(b),
        conn_factory=lambda _u: conn,
        clock=lambda: conn.now,
        sleep=conn.sleep,
        status_out=status_out,
    )
    assert fname is None
    assert sz == total_sz
    assert sha == hashlib.sha256(ulog_bytes).hexdigest()
    assert status_out["px4_ulog_status"] == "ok"
    assert status_out["px4_ulog_download_s"] == pytest.approx(total_sz / 60000.0, abs=1.0)
    assert status_out["px4_ulog_rate_Bps"] == pytest.approx(60000.0, rel=0.01)
    assert progress_seen[0] == 0 and progress_seen[-1] == total_sz and len(progress_seen) > 10
    assert conn.ended is True

    # Exceeding --ulog-max-s (e.g. max_s=30 s for a 350 s transfer) fails closed with TimeoutError
    capped_conn = _SlowConn(rate_bps=60000.0)
    with pytest.raises(TimeoutError, match="ceiling"):
        fs.resolve_mavlink_ulog(
            "udpin:127.0.0.1:14541",
            sysid=1,
            arm_wall_t=1795210000.0,
            disarm_wall_t=1795210300.0,
            postflight_wait_s=0.0,
            stall_s=10.0,
            min_rate_bps=20000.0,
            max_s=30.0,
            conn_factory=lambda _u: capped_conn,
            clock=lambda: capped_conn.now,
            sleep=capped_conn.sleep,
        )


def test_stall_gives_pending_then_retry_on_restart(tmp_path, monkeypatch):
    """A stalled MAVLink download records status='pending' and px4_ulog_bytes, then retries to 'ok' on restart."""
    ulog_bytes = _make_ulog_bytes(b"stall-then-recover-payload-" * 200, start_us=919000)
    half = (len(ulog_bytes) // 2 // 90) * 90
    t_arm = 1795220000.0
    t_disarm = 1795220060.0

    class _Pkt:
        def __init__(self, kind, **kw):
            self._kind = kind
            self.__dict__.update(kw)

        def get_srcSystem(self):
            return 1

        def get_srcComponent(self):
            return 1

    def _build_conn(stall_at=None):
        class _Mav:
            def __init__(self, p):
                self.p = p

            def log_request_list_send(self, sysid, comp, start, end):
                self.p.queue.append(
                    _Pkt("LOG_ENTRY", id=2, num_logs=3, last_log_num=3, time_utc=int(t_disarm) + 1, size=len(ulog_bytes))
                )
                self.p.queue.append(_Pkt("LOG_ENTRY", id=0, num_logs=3, last_log_num=3, time_utc=100000, size=64))
                self.p.queue.append(_Pkt("LOG_ENTRY", id=1, num_logs=3, last_log_num=3, time_utc=100000, size=64))

            def log_request_data_send(self, sysid, comp, log_id, ofs, count):
                limit = len(ulog_bytes) if stall_at is None else min(stall_at, len(ulog_bytes))
                end = min(limit, ofs + count)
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
                self.queue = [_Pkt("HEARTBEAT")]
                self.ended = False
                self.now = 500.0
                self.mav = _Mav(self)

            def sleep(self, dt):
                self.now += max(0.0, float(dt))

            def recv_match(self, type, blocking=True, timeout=0.1):
                for i, pkt in enumerate(self.queue):
                    if pkt._kind in type:
                        self.now += 0.002
                        return self.queue.pop(i)
                self.now += float(timeout or 0.1)
                return None

            def close(self):
                pass

        return _Conn()

    orig_resolve = fs.resolve_mavlink_ulog
    stalled_conn = _build_conn(stall_at=half)
    monkeypatch.setattr(
        fs,
        "resolve_mavlink_ulog",
        lambda url, **kw: orig_resolve(
            url,
            **{
                **kw,
                "postflight_wait_s": 0.0,
                "conn_factory": lambda _u: stalled_conn,
                "clock": lambda: stalled_conn.now,
                "sleep": stalled_conn.sleep,
            },
        ),
    )

    spool_dir = tmp_path / "stall_retry"
    eng1 = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=spool_dir,
        mavlink_url="udpin:127.0.0.1:14541",
        ulog_stall_s=2.0,
    )
    eng1.process_drone_state(_state(t_arm - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t_arm - 0.5)
    eng1.process_drone_state(_state(t_arm, armed=True, local_z=-20.0), now_mono=1.0, now_wall=t_arm)
    eng1.process_drone_state(_state(t_disarm, armed=False, local_z=-2.0), now_mono=61.0, now_wall=t_disarm)
    eng1.wait_pending_ulog(timeout=3.0)

    f1 = eng1.index_payload()["flights"][0]
    fid = f1["id"]
    assert f1["px4_ulog_status"] == "pending"
    assert f1["px4_ulog_sha256"] is None
    assert f1["px4_ulog_bytes"] == half
    assert f1["px4_log_id"] == 2
    assert stalled_conn.ended is True
    disk_meta = json.loads((spool_dir / f"{fid}.meta.json").read_text(encoding="utf-8"))
    assert disk_meta["px4_ulog_status"] == "pending"
    assert disk_meta["px4_ulog_bytes"] == half
    eng1.close()

    # Restart spooler while disarmed -> retries the pending flight on startup and completes with ok
    good_conn = _build_conn(stall_at=None)
    monkeypatch.setattr(
        fs,
        "resolve_mavlink_ulog",
        lambda url, **kw: orig_resolve(
            url,
            **{
                **kw,
                "postflight_wait_s": 0.0,
                "conn_factory": lambda _u: good_conn,
                "clock": lambda: good_conn.now,
                "sleep": good_conn.sleep,
            },
        ),
    )
    eng2 = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=spool_dir,
        mavlink_url="udpin:127.0.0.1:14541",
        ulog_stall_s=2.0,
    )
    eng2.wait_pending_ulog(timeout=3.0)
    f2 = eng2.index_payload()["flights"][0]
    assert f2["id"] == fid
    assert f2["px4_ulog_status"] == "ok"
    assert f2["px4_ulog_sha256"] == hashlib.sha256(ulog_bytes).hexdigest()
    assert f2["px4_ulog_size"] == len(ulog_bytes)
    assert f2["px4_ulog_bytes"] == len(ulog_bytes)
    assert f2["px4_ulog_download_s"] >= 0.0
    assert f2["px4_ulog_rate_Bps"] > 0.0
    disk_meta2 = json.loads((spool_dir / f"{fid}.meta.json").read_text(encoding="utf-8"))
    assert "px4_ulog_error" not in disk_meta2
    eng2.close()


def test_abort_on_arm_sends_log_request_end_and_resumes(tmp_path, monkeypatch):
    """Re-arming mid-download sends LOG_REQUEST_END, leaves flight 1 pending, and finishes both after next disarm."""
    import threading

    ulog1 = _make_ulog_bytes(b"flight-one-ulog-data-" * 120, start_us=101000)
    ulog2 = _make_ulog_bytes(b"flight-two-ulog-data-" * 140, start_us=202000)
    t1_arm, t1_disarm = 1795230000.0, 1795230030.0
    t2_arm, t2_disarm = 1795230035.0, 1795230070.0

    mid_transfer_reached = threading.Event()
    first_conn_holder = []

    class _Pkt:
        def __init__(self, kind, **kw):
            self._kind = kind
            self.__dict__.update(kw)

        def get_srcSystem(self):
            return 1

        def get_srcComponent(self):
            return 1

    def _conn_factory(attempt_num):
        logs = [(0, int(t1_disarm) + 1, ulog1)]
        if attempt_num >= 2:
            logs.append((1, int(t2_disarm) + 1, ulog2))

        class _Mav:
            def __init__(self, p):
                self.p = p

            def log_request_list_send(self, sysid, comp, start, end):
                for lid, mt, raw in logs:
                    self.p.queue.append(_Pkt("LOG_ENTRY", id=lid, num_logs=len(logs), last_log_num=len(logs), time_utc=mt, size=len(raw)))

            def log_request_data_send(self, sysid, comp, log_id, ofs, count):
                raw = dict((lid, b) for lid, _, b in logs)[log_id]
                end = min(len(raw), ofs + count)
                pos = ofs
                while pos < end:
                    chunk = raw[pos : min(end, pos + 90)]
                    padded = list(chunk) + [0] * (90 - len(chunk))
                    self.p.queue.append(_Pkt("LOG_DATA", id=log_id, ofs=pos, count=len(chunk), data=padded))
                    pos += len(chunk)

            def log_request_end_send(self, sysid, comp):
                self.p.end_count += 1

        class _Conn:
            def __init__(self):
                self.queue = [_Pkt("HEARTBEAT")]
                self.end_count = 0
                self.closed = False
                self.data_served = 0
                self.mav = _Mav(self)

            def recv_match(self, type, blocking=True, timeout=0.1):
                if attempt_num == 1 and "LOG_DATA" in type and self.data_served >= 5:
                    mid_transfer_reached.set()
                    time.sleep(min(0.05, float(timeout or 0.05)))
                    return None
                for i, pkt in enumerate(self.queue):
                    if pkt._kind in type:
                        if pkt._kind == "LOG_DATA":
                            self.data_served += 1
                        return self.queue.pop(i)
                return None

            def close(self):
                self.closed = True

        c = _Conn()
        if attempt_num == 1:
            first_conn_holder.append(c)
        return c

    attempts = [0]
    orig_resolve = fs.resolve_mavlink_ulog

    def _patched_resolve(url, **kw):
        attempts[0] += 1
        idx = attempts[0]
        return orig_resolve(url, **{**kw, "postflight_wait_s": 0.0, "conn_factory": lambda _u: _conn_factory(idx)})

    monkeypatch.setattr(fs, "resolve_mavlink_ulog", _patched_resolve)

    eng = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=tmp_path / "abort_on_arm",
        mavlink_url="udpin:127.0.0.1:14541",
        ulog_stall_s=5.0,
    )
    eng.process_drone_state(_state(t1_arm - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t1_arm - 0.5)
    eng.process_drone_state(_state(t1_arm, armed=True, local_z=-20.0), now_mono=1.0, now_wall=t1_arm)
    eng.process_drone_state(_state(t1_disarm, armed=False, local_z=-2.0), now_mono=31.0, now_wall=t1_disarm)

    assert mid_transfer_reached.wait(timeout=3.0)
    assert eng.index_payload()["flights"][0]["px4_ulog_status"] == "pending"

    # Re-arm mid-download -> worker aborts, sends LOG_REQUEST_END, and keeps flight 1 pending
    eng.process_drone_state(_state(t2_arm, armed=True, local_z=-25.0), now_mono=36.0, now_wall=t2_arm)
    eng.wait_pending_ulog(timeout=2.0)
    assert first_conn_holder[0].end_count >= 1
    assert first_conn_holder[0].closed is True
    by_id_mid = {f["id"]: f for f in eng.index_payload()["flights"]}
    f1_id = min(by_id_mid.keys())
    assert by_id_mid[f1_id]["px4_ulog_status"] == "pending"
    assert by_id_mid[f1_id]["px4_ulog_sha256"] is None

    # Disarm flight 2 -> both flight 1 and flight 2 download to completion with exact SHA-256 and no ambiguity
    eng.process_drone_state(_state(t2_disarm, armed=False, local_z=-2.0), now_mono=71.0, now_wall=t2_disarm)
    eng.wait_pending_ulog(timeout=3.0)
    by_id_done = {f["id"]: f for f in eng.index_payload()["flights"]}
    assert len(by_id_done) == 2
    f2_id = max(by_id_done.keys())
    assert by_id_done[f1_id]["px4_ulog_status"] == "ok"
    assert by_id_done[f1_id]["px4_ulog_ambiguous"] is False
    assert by_id_done[f1_id]["px4_ulog_sha256"] == hashlib.sha256(ulog1).hexdigest()
    assert by_id_done[f2_id]["px4_ulog_status"] == "ok"
    assert by_id_done[f2_id]["px4_ulog_ambiguous"] is False
    assert by_id_done[f2_id]["px4_ulog_sha256"] == hashlib.sha256(ulog2).hexdigest()
    eng.close()


def test_crosscheck_dir_used_only_as_oracle(tmp_path, monkeypatch):
    """--ulog-crosscheck-dir never acts as a source; with MAVLink it verifies match/mismatch/not_found."""
    # --ulog-dir is removed without deprecation
    with pytest.raises(SystemExit):
        fs.parse_args(["--drone", "drone1", "--ulog-dir", str(tmp_path)])
    parsed = fs.parse_args(["--drone", "drone1", "--ulog-crosscheck-dir", str(tmp_path)])
    assert parsed.ulog_crosscheck_dir == str(tmp_path)

    log_root = tmp_path / "rootfs_log"
    date_dir = log_root / "2026-12-10"
    date_dir.mkdir(parents=True)
    ulog_bytes = _make_ulog_bytes(b"identical-mavlink-and-disk-ulog-" * 30, start_us=707000)

    orig_sitl = fs.resolve_sitl_ulog
    monkeypatch.setattr(
        fs,
        "resolve_sitl_ulog",
        lambda d, snap, a, b, **kw: orig_sitl(d, snap, a, b, **{**kw, "settle_poll_s": 0.01, "max_wait_s": 0.2}),
    )

    class _Pkt:
        def __init__(self, kind, **kw):
            self._kind = kind
            self.__dict__.update(kw)

        def get_srcSystem(self):
            return 1

        def get_srcComponent(self):
            return 1

    def _make_mav_conn(raw_bytes, mtime_utc):
        class _Mav:
            def __init__(self, p):
                self.p = p

            def log_request_list_send(self, sysid, comp, start, end):
                self.p.queue.append(_Pkt("LOG_ENTRY", id=4, num_logs=5, last_log_num=5, time_utc=mtime_utc, size=len(raw_bytes)))
                for lid in range(4):
                    self.p.queue.append(_Pkt("LOG_ENTRY", id=lid, num_logs=5, last_log_num=5, time_utc=100000, size=64))

            def log_request_data_send(self, sysid, comp, log_id, ofs, count):
                end = min(len(raw_bytes), ofs + count)
                pos = ofs
                while pos < end:
                    chunk = raw_bytes[pos : min(end, pos + 90)]
                    padded = list(chunk) + [0] * (90 - len(chunk))
                    self.p.queue.append(_Pkt("LOG_DATA", id=log_id, ofs=pos, count=len(chunk), data=padded))
                    pos += len(chunk)

            def log_request_end_send(self, sysid, comp):
                self.p.ended = True

        class _Conn:
            def __init__(self):
                self.queue = [_Pkt("HEARTBEAT")]
                self.ended = False
                self.mav = _Mav(self)

            def recv_match(self, type, blocking=True, timeout=0.1):
                for i, pkt in enumerate(self.queue):
                    if pkt._kind in type:
                        return self.queue.pop(i)
                return None

            def close(self):
                pass

        return _Conn()

    # 1. Crosscheck dir WITHOUT mavlink_url -> never used as a ULog source
    t0 = time.time()
    (date_dir / "01_00_00.ulg").write_bytes(ulog_bytes)
    eng_nosrc = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "nosrc", ulog_crosscheck_dir=log_root)
    eng_nosrc.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t0 - 0.5)
    eng_nosrc.process_drone_state(_state(t0, armed=True, local_z=-20.0), now_mono=1.0, now_wall=t0)
    eng_nosrc.process_drone_state(_state(t0 + 2.0, armed=False, local_z=-2.0), now_mono=3.0, now_wall=t0 + 2.0)
    eng_nosrc.wait_pending_ulog(1.0)
    fnosrc = eng_nosrc.index_payload()["flights"][0]
    assert fnosrc["px4_ulog_status"] is None
    assert fnosrc["px4_ulog_sha256"] is None
    eng_nosrc.close()

    # 2. Crosscheck dir + MAVLink with matching disk file -> MAVLink is the source, px4_ulog_crosscheck == "match"
    orig_mav = fs.resolve_mavlink_ulog
    t1 = time.time()
    conn_match = _make_mav_conn(ulog_bytes, int(t1) + 2)
    monkeypatch.setattr(
        fs,
        "resolve_mavlink_ulog",
        lambda url, **kw: orig_mav(url, **{**kw, "postflight_wait_s": 0.0, "conn_factory": lambda _u: conn_match}),
    )
    eng_match = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=tmp_path / "cc_match",
        ulog_crosscheck_dir=log_root,
        mavlink_url="udpin:127.0.0.1:14541",
    )
    eng_match.process_drone_state(_state(t1 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t1 - 0.5)
    eng_match.process_drone_state(_state(t1, armed=True, local_z=-20.0), now_mono=1.0, now_wall=t1)
    (date_dir / "01_05_00.ulg").write_bytes(ulog_bytes)
    eng_match.process_drone_state(_state(t1 + 2.0, armed=False, local_z=-2.0), now_mono=3.0, now_wall=t1 + 2.0)
    eng_match.wait_pending_ulog(2.0)
    fmatch = eng_match.index_payload()["flights"][0]
    assert fmatch["px4_ulog_file"] is None  # MAVLink source never invents a file path
    assert fmatch["px4_log_id"] == 4
    assert fmatch["px4_ulog_status"] == "ok"
    assert fmatch["px4_ulog_crosscheck"] == "match"
    assert fmatch["px4_ulog_sha256"] == hashlib.sha256(ulog_bytes).hexdigest()
    eng_match.close()

    # 3. Crosscheck mismatch -> px4_ulog_crosscheck == "mismatch" and px4_ulog_status == "error"
    t2 = time.time()
    conn_mis = _make_mav_conn(ulog_bytes, int(t2) + 2)
    monkeypatch.setattr(
        fs,
        "resolve_mavlink_ulog",
        lambda url, **kw: orig_mav(url, **{**kw, "postflight_wait_s": 0.0, "conn_factory": lambda _u: conn_mis}),
    )
    eng_mis = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=tmp_path / "cc_mis",
        ulog_crosscheck_dir=log_root,
        mavlink_url="udpin:127.0.0.1:14541",
    )
    eng_mis.process_drone_state(_state(t2 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t2 - 0.5)
    eng_mis.process_drone_state(_state(t2, armed=True, local_z=-20.0), now_mono=1.0, now_wall=t2)
    (date_dir / "01_10_00.ulg").write_bytes(_make_ulog_bytes(b"corrupted-different-disk-file", start_us=707000))
    eng_mis.process_drone_state(_state(t2 + 2.0, armed=False, local_z=-2.0), now_mono=3.0, now_wall=t2 + 2.0)
    eng_mis.wait_pending_ulog(2.0)
    fmis = eng_mis.index_payload()["flights"][0]
    assert fmis["px4_ulog_crosscheck"] == "mismatch"
    assert fmis["px4_ulog_status"] == "error"
    assert fmis["px4_ulog_sha256"] is None
    eng_mis.close()

    # 4. Missing disk directory -> MAVLink hash still ok, px4_ulog_crosscheck == "not_found"
    t3 = time.time()
    conn_nf = _make_mav_conn(ulog_bytes, int(t3) + 2)
    monkeypatch.setattr(
        fs,
        "resolve_mavlink_ulog",
        lambda url, **kw: orig_mav(url, **{**kw, "postflight_wait_s": 0.0, "conn_factory": lambda _u: conn_nf}),
    )
    eng_nf = fs.FlightSpoolerEngine(
        drone="drone1",
        directory=tmp_path / "cc_nf",
        ulog_crosscheck_dir=tmp_path / "missing_rootfs_log",
        mavlink_url="udpin:127.0.0.1:14541",
    )
    eng_nf.process_drone_state(_state(t3 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t3 - 0.5)
    eng_nf.process_drone_state(_state(t3, armed=True, local_z=-20.0), now_mono=1.0, now_wall=t3)
    eng_nf.process_drone_state(_state(t3 + 2.0, armed=False, local_z=-2.0), now_mono=3.0, now_wall=t3 + 2.0)
    eng_nf.wait_pending_ulog(2.0)
    fnf = eng_nf.index_payload()["flights"][0]
    assert fnf["px4_ulog_status"] == "ok"
    assert fnf["px4_ulog_crosscheck"] == "not_found"
    assert fnf["px4_ulog_sha256"] == hashlib.sha256(ulog_bytes).hexdigest()
    eng_nf.close()

    # 5. Multi-flight / re-arm: Flight 1's resumed crosscheck must match Flight 1's .ulg, not Flight 2's newer .ulg
    cc_multi = tmp_path / "cc_multi_log" / "2026-12-10"
    cc_multi.mkdir(parents=True)
    ulog_f1 = _make_ulog_bytes(b"flight-one-ulog-body-" * 20, start_us=801000)
    ulog_f2 = _make_ulog_bytes(b"flight-two-ulog-body-" * 25, start_us=802000)
    base_t = 1796900000.0
    p1 = cc_multi / "f1.ulg"
    p2 = cc_multi / "f2.ulg"
    p1.write_bytes(ulog_f1)
    p2.write_bytes(ulog_f2)
    os.utime(p1, (base_t + 11.0, base_t + 11.0))
    os.utime(p2, (base_t + 31.0, base_t + 31.0))
    cc_st_f1 = {}
    rel_f1, sha_f1, _ = fs.resolve_sitl_ulog(
        cc_multi.parent,
        {},
        base_t,
        base_t + 10.0,
        min_mtime_utc=base_t - 5.0,
        max_mtime_utc=base_t + 12.5,
        postflight_wait_s=0.0,
        status_out=cc_st_f1,
    )
    assert cc_st_f1["px4_ulog_status"] == "ok"
    assert rel_f1.endswith("f1.ulg")
    assert sha_f1 == hashlib.sha256(ulog_f1).hexdigest()


def test_ulog_refusal_reason_is_in_the_index(tmp_path, monkeypatch):
    """The fleet API builds the report from /<drone>/onboard_flights: a refused .ulg must carry its reason there,
    not only in the journal (SITL: px4_ulog_status=error with px4_ulog_error=null for a 347 MB boot log)."""
    def _refuse(url, **kw):
        raise ValueError("MAVLink log 36 size 347205578 exceeds cap 268435456")

    monkeypatch.setattr(fs, "resolve_mavlink_ulog", _refuse)
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "cap", mavlink_url="udpin:127.0.0.1:14541")
    t0 = 1_800_000_000.0
    eng.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t0 - 0.5)
    eng.process_drone_state(_state(t0, armed=True, local_z=-20.0), now_mono=1.0, now_wall=t0)
    eng.process_drone_state(_state(t0 + 30.0, armed=False, local_z=-2.0), now_mono=31.0, now_wall=t0 + 30.0)
    eng.wait_pending_ulog(timeout=3.0)
    entry = eng.index_payload()["flights"][0]
    assert entry["px4_ulog_status"] == "error"
    assert entry["px4_ulog_error"] == "MAVLink log 36 size 347205578 exceeds cap 268435456"
    eng.close()


def test_ulog_max_bytes_reaches_the_mavlink_download(tmp_path, monkeypatch):
    """The download size cap is per deployment: 256 MiB by default (X500), raised by the sim's run.sh."""
    assert fs.parse_args(["--drone", "drone1"]).ulog_max_bytes == 256 * 1024 * 1024
    assert fs.parse_args(["--drone", "drone1", "--ulog-max-bytes", "805306368"]).ulog_max_bytes == 805306368
    seen = {}

    def _fake_mav_resolve(_url, **kw):
        seen["max_bytes"] = kw.get("max_bytes")
        return None, None, None

    monkeypatch.setattr(fs, "resolve_mavlink_ulog", _fake_mav_resolve)
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "cap", mavlink_url="udpin:127.0.0.1:14541",
                                 ulog_max_bytes=805306368)
    t0 = time.time()
    eng.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t0 - 0.5)
    eng.process_drone_state(_state(t0, armed=True, local_z=-22.0), now_mono=1.0, now_wall=t0)
    eng.process_drone_state(_state(t0 + 2.0, armed=False, local_z=-2.0), now_mono=3.0, now_wall=t0 + 2.0)
    eng.wait_pending_ulog(timeout=5.0)
    assert seen["max_bytes"] == 805306368
    run_sh = (Path(__file__).resolve().parents[2] / "config" / "sim" / "scripts" / "run.sh").read_text()
    assert "--ulog-max-bytes $((768 * 1024 * 1024))" in run_sh


def test_claimed_px4_logs_are_matched_by_mtime_not_by_renumbered_id(tmp_path, monkeypatch):
    """PX4 renumbers its logs on every listing: a past flight's log id 48 can be this flight's new log next time.
    Seen in SITL: a 37 s flight's log (id 48, mtime inside the window) was skipped as "claimed", status not_found."""
    old, new = (48, 1797033184, 58073574), (48, 1797033612, 8524790)
    assert fs.matching_log_entries([new], 1797033575.3, 1797033732.1, exclude_mtimes={old[1]}) == [new]
    assert fs.matching_log_entries([old, new], 1797033000, 1797033732.1, exclude_mtimes={old[1]}) == [new]
    assert fs.matching_log_entries([new], 1797033575.3, 1797033732.1, exclude_ids={48}) == []   # the old behaviour

    seen = {}

    def _fake_mav_resolve(_url, **kw):
        seen.update(kw)
        return None, None, None

    monkeypatch.setattr(fs, "resolve_mavlink_ulog", _fake_mav_resolve)
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "claims", mavlink_url="udpin:127.0.0.1:14541")
    eng._flights["20261211-234806_drone1"] = {
        "id": "20261211-234806_drone1", "px4_ulog_status": "ok", "px4_log_id": 48,
        "px4_log_mtime_utc": "2026-12-11T23:53:04Z", "arm_wall_t": 1797032889.0, "disarm_wall_t": 1797033183.9,
    }
    t0 = time.time()
    eng.process_drone_state(_state(t0 - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t0 - 0.5)
    eng.process_drone_state(_state(t0, armed=True, local_z=-22.0), now_mono=1.0, now_wall=t0)
    eng.process_drone_state(_state(t0 + 2.0, armed=False, local_z=-2.0), now_mono=3.0, now_wall=t0 + 2.0)
    eng.wait_pending_ulog(timeout=5.0)
    assert seen["exclude_log_mtimes"] == {1797033184} and "exclude_log_ids" not in seen


# A PX4 log that one attempt can't download (aborted by the next arm, or bigger than the per-attempt ceiling at the
# link's rate, e.g. a 204 MB boot-to-disarm log at ~70 KB/s against the 1800 s cap) must continue from the byte it
# reached, never start again at 0: otherwise it never finishes and blocks every later flight's log.
class _ResumePkt:
    def __init__(self, kind, **kw):
        self._kind = kind
        self.__dict__.update(kw)

    def get_srcSystem(self):
        return 1


def test_aborted_ulog_download_resumes_from_reached_offset(tmp_path, monkeypatch):
    """Flight 1's log download is aborted by re-arm after ~30% of the bytes; after the next disarm the
    worker must ask PX4 for LOG_REQUEST_DATA at that offset (not 0) and still produce the exact SHA-256.
    PX4 renumbers log ids on every LOG_REQUEST_LIST (mavlink_log_handler.cpp _init_list_helper), so the
    log is re-identified by (time_utc, size)."""
    ulog1 = _make_ulog_bytes(bytes(range(256)) * 40, start_us=101000)  # 10256 B
    t1_arm, t1_disarm = 1795230000.0, 1795230030.0
    t2_arm, t2_disarm = 1795230035.0, 1795230070.0
    abort_after = 3000  # bytes served on attempt 1 before it stalls (simulates the 25 s gap before re-arm)
    reached = threading.Event()
    first_data_ofs = {}  # attempt -> ofs of the first LOG_REQUEST_DATA

    def _conn_factory(attempt):
        # attempt 2 lists the same log under a different id, plus flight 2's log first
        logs = [(0, int(t1_disarm) + 1, ulog1)] if attempt == 1 else [
            (0, int(t2_disarm) + 1, ulog1[:200] + b"x" * 500),
            (1, int(t1_disarm) + 1, ulog1),
        ]

        class _Mav:
            def __init__(self, p):
                self.p = p

            def log_request_list_send(self, *_a):
                for lid, mt, raw in logs:
                    self.p.queue.append(_ResumePkt("LOG_ENTRY", id=lid, num_logs=len(logs), last_log_num=len(logs),
                                             time_utc=mt, size=len(raw)))

            def log_request_data_send(self, _s, _c, log_id, ofs, count):
                raw = {lid: b for lid, _, b in logs}[log_id]
                if raw is ulog1:
                    first_data_ofs.setdefault(attempt, ofs)
                pos, end = ofs, min(len(raw), ofs + count)
                while pos < end:
                    chunk = raw[pos:min(end, pos + 90)]
                    self.p.queue.append(_ResumePkt("LOG_DATA", id=log_id, ofs=pos, count=len(chunk),
                                             data=list(chunk) + [0] * (90 - len(chunk))))
                    pos += len(chunk)

            def log_request_end_send(self, *_a):
                pass

        class _Conn:
            def __init__(self):
                self.queue = [_ResumePkt("HEARTBEAT")]
                self.served = 0
                self.mav = _Mav(self)

            def recv_match(self, type, blocking=True, timeout=0.1):
                if attempt == 1 and "LOG_DATA" in type and self.served >= abort_after:
                    reached.set()
                    time.sleep(0.02)
                    return None
                for i, pkt in enumerate(self.queue):
                    if pkt._kind in type:
                        if pkt._kind == "LOG_DATA":
                            self.served += pkt.count
                        return self.queue.pop(i)
                return None

            def close(self):
                pass

        return _Conn()

    attempts = [0]
    orig = fs.resolve_mavlink_ulog

    def _patched(url, **kw):
        attempts[0] += 1
        n = attempts[0]
        return orig(url, **{**kw, "postflight_wait_s": 0.0, "conn_factory": lambda _u: _conn_factory(n)})

    monkeypatch.setattr(fs, "resolve_mavlink_ulog", _patched)
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=tmp_path / "resume", mavlink_url="udpin:127.0.0.1:1",
                                 ulog_stall_s=5.0)
    eng.process_drone_state(_state(t1_arm - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t1_arm - 0.5)
    eng.process_drone_state(_state(t1_arm, armed=True, local_z=-20.0), now_mono=1.0, now_wall=t1_arm)
    eng.process_drone_state(_state(t1_disarm, armed=False, local_z=-2.0), now_mono=31.0, now_wall=t1_disarm)
    assert reached.wait(timeout=3.0)
    eng.process_drone_state(_state(t2_arm, armed=True, local_z=-25.0), now_mono=36.0, now_wall=t2_arm)  # abort
    eng.wait_pending_ulog(timeout=2.0)
    f1 = min(f["id"] for f in eng.index_payload()["flights"])
    got = {f["id"]: f for f in eng.index_payload()["flights"]}[f1]
    assert got["px4_ulog_status"] == "pending"
    reached_bytes = got["px4_ulog_bytes"]
    assert reached_bytes >= abort_after

    eng.process_drone_state(_state(t2_disarm, armed=False, local_z=-2.0), now_mono=71.0, now_wall=t2_disarm)
    eng.wait_pending_ulog(timeout=3.0)
    done = {f["id"]: f for f in eng.index_payload()["flights"]}[f1]
    eng.close()

    assert first_data_ofs[1] == 0
    assert first_data_ofs[2] == reached_bytes, f"attempt 2 restarted at {first_data_ofs[2]}, not {reached_bytes}"
    assert done["px4_ulog_status"] == "ok"
    assert done["px4_ulog_sha256"] == hashlib.sha256(ulog1).hexdigest()


def test_download_ceiling_counts_only_remaining_bytes_and_stays_retryable(tmp_path):
    """A log larger than max_s * link rate (the 204 MB boot-to-disarm log at ~75 KB/s vs the 1800 s cap) must not
    turn into a permanent non-retryable 'error': hitting the per-attempt ceiling is a stall (pending)."""
    ulog = _make_ulog_bytes(b"z" * 5000, start_us=1)
    now = [0.0]

    class _Mav:
        def __init__(self, p):
            self.p = p

        def log_request_list_send(self, *_a):
            self.p.queue.append(_ResumePkt("LOG_ENTRY", id=0, num_logs=1, last_log_num=1, time_utc=1795150906, size=len(ulog)))

        def log_request_data_send(self, _s, _c, log_id, ofs, count):
            self.p.next_ofs = ofs

        def log_request_end_send(self, *_a):
            pass

    class _Conn:
        def __init__(self):
            self.queue = [_ResumePkt("HEARTBEAT")]
            self.next_ofs = None
            self.mav = _Mav(self)

        def recv_match(self, type, blocking=True, timeout=0.1):
            for i, pkt in enumerate(self.queue):
                if pkt._kind in type:
                    return self.queue.pop(i)
            if "LOG_DATA" in type and self.next_ofs is not None and self.next_ofs < len(ulog):
                now[0] += 1.0  # slow link: 90 B/s, always making progress (never a 10 s stall)
                o = self.next_ofs
                chunk = ulog[o:o + 90]
                self.next_ofs += len(chunk)
                return _ResumePkt("LOG_DATA", id=0, ofs=o, count=len(chunk), data=list(chunk) + [0] * (90 - len(chunk)))
            return None

        def close(self):
            pass

    # hitting the per-attempt ceiling is retryable (pending), and the next attempt continues where it stopped
    st, resume = {}, fs.UlogPartial(tmp_path / ".f.ulg.part")
    with pytest.raises(fs.UlogStallError):
        fs.resolve_mavlink_ulog("x", sysid=1, arm_wall_t=1795150820.0, disarm_wall_t=1795150905.0,
                                postflight_wait_s=0.0, max_s=5.0, min_rate_bps=1e6, conn_factory=lambda _u: _Conn(),
                                clock=lambda: now[0], sleep=lambda _s: None, status_out=st, resume=resume)
    reached = resume.offset
    assert 0 < reached < len(ulog) and st["px4_ulog_bytes"] == reached
    for _ in range(200):
        try:
            res = fs.resolve_mavlink_ulog("x", sysid=1, arm_wall_t=1795150820.0, disarm_wall_t=1795150905.0,
                                          postflight_wait_s=0.0, max_s=5.0, min_rate_bps=1e6,
                                          conn_factory=lambda _u: _Conn(), clock=lambda: now[0],
                                          sleep=lambda _s: None, status_out=st, resume=resume)
            break
        except fs.UlogStallError:
            assert resume.offset > reached   # every attempt makes progress, none starts again at 0
            reached = resume.offset
    else:
        pytest.fail("never finished")
    assert res[1] == hashlib.sha256(ulog).hexdigest() and res[2] == len(ulog)
    assert st["px4_ulog_bytes"] == len(ulog)


def test_ulog_download_resumes_after_a_spooler_restart(tmp_path, monkeypatch):
    """sim_up (and any service restart) restarts the spooler: a download of a log that needs more than one
    attempt must continue from the offset reached before the restart, not from byte 0, with the exact SHA-256."""
    ulog = _make_ulog_bytes(bytes(range(256)) * 40, start_us=7000)
    t_arm, t_disarm = 1795240000.0, 1795240030.0
    abort_after = 4000
    reached = threading.Event()
    first_data_ofs = {}

    def _conn_factory(attempt):
        class _Mav:
            def __init__(self, p):
                self.p = p

            def log_request_list_send(self, *_a):
                # PX4 renumbers its logs on every list: this flight's log is id <attempt>, older logs fill the rest
                for lid in range(attempt + 1):
                    mine = lid == attempt
                    self.p.queue.append(_ResumePkt("LOG_ENTRY", id=lid, num_logs=attempt + 1, last_log_num=attempt + 1,
                                                   time_utc=int(t_disarm) + 1 if mine else 100000,
                                                   size=len(ulog) if mine else 64))

            def log_request_data_send(self, _s, _c, log_id, ofs, count):
                if log_id != attempt:
                    return  # the one-byte request that makes PX4 reopen the file (another log)
                first_data_ofs.setdefault(attempt, ofs)
                pos, end = ofs, min(len(ulog), ofs + count)
                while pos < end:
                    chunk = ulog[pos:min(end, pos + 90)]
                    self.p.queue.append(_ResumePkt("LOG_DATA", id=log_id, ofs=pos, count=len(chunk),
                                                   data=list(chunk) + [0] * (90 - len(chunk))))
                    pos += len(chunk)

            def log_request_end_send(self, *_a):
                pass

        class _Conn:
            def __init__(self):
                self.queue = [_ResumePkt("HEARTBEAT")]
                self.served = 0
                self.mav = _Mav(self)

            def recv_match(self, type, blocking=True, timeout=0.1):
                if attempt == 1 and "LOG_DATA" in type and self.served >= abort_after:
                    reached.set()
                    time.sleep(0.02)
                    return None
                for i, pkt in enumerate(self.queue):
                    if pkt._kind in type:
                        if pkt._kind == "LOG_DATA":
                            self.served += pkt.count
                        return self.queue.pop(i)
                return None

            def close(self):
                pass

        return _Conn()

    attempts = [0]
    orig = fs.resolve_mavlink_ulog

    def _patched(url, **kw):
        attempts[0] += 1
        n = attempts[0]
        return orig(url, **{**kw, "postflight_wait_s": 0.0, "conn_factory": lambda _u: _conn_factory(n)})

    monkeypatch.setattr(fs, "resolve_mavlink_ulog", _patched)
    spool = tmp_path / "restart"
    eng = fs.FlightSpoolerEngine(drone="drone1", directory=spool, mavlink_url="udpin:127.0.0.1:1", ulog_stall_s=5.0)
    eng.process_drone_state(_state(t_arm - 0.5, armed=False, local_z=-2.0), now_mono=0.5, now_wall=t_arm - 0.5)
    eng.process_drone_state(_state(t_arm, armed=True, local_z=-20.0), now_mono=1.0, now_wall=t_arm)
    eng.process_drone_state(_state(t_disarm, armed=False, local_z=-2.0), now_mono=31.0, now_wall=t_disarm)
    assert reached.wait(timeout=3.0)
    eng.close()  # the node's clean stop: close, then wait for the worker
    eng.wait_pending_ulog(timeout=3.0)
    fid = eng.index_payload()["flights"][0]["id"]
    before = json.loads((spool / f"{fid}.meta.json").read_text())
    assert before["px4_ulog_status"] == "pending" and before["px4_ulog_bytes"] >= abort_after

    eng2 = fs.FlightSpoolerEngine(drone="drone1", directory=spool, mavlink_url="udpin:127.0.0.1:1", ulog_stall_s=5.0)
    eng2.wait_pending_ulog(timeout=3.0)
    done = eng2.index_payload()["flights"][0]
    eng2.close()

    assert first_data_ofs[1] == 0
    assert first_data_ofs[2] == before["px4_ulog_bytes"], (
        f"after the restart the download started again at {first_data_ofs[2]}, not {before['px4_ulog_bytes']}"
    )
    assert done["px4_ulog_status"] == "ok"
    assert done["px4_ulog_sha256"] == hashlib.sha256(ulog).hexdigest()
    assert not list(spool.glob(".*.ulg.part*")), "partial download left behind after the log completed"


def test_ulog_partial_resumes_from_the_last_checkpoint_only(tmp_path):
    """A spooler killed between checkpoints may have written bytes that never reached the disk; only the
    fsync'd prefix is trusted, and a different PX4 log (time_utc, size) starts from 0."""
    data = bytes(range(256)) * 10
    p = fs.UlogPartial(tmp_path / ".x.ulg.part")
    hasher, ofs, hdr = p.open((100, len(data)))
    assert ofs == 0 and hdr == bytearray()
    p.append(data[:1000])
    p.checkpoint()
    p.append(data[1000:1500])  # never checkpointed
    p._fp.flush()
    p.close()

    q = fs.UlogPartial(tmp_path / ".x.ulg.part")
    hasher, ofs, hdr = q.open((100, len(data)))
    assert ofs == 1000 and bytes(hdr) == data[:16]
    assert hasher.hexdigest() == hashlib.sha256(data[:1000]).hexdigest()
    q.close()

    r = fs.UlogPartial(tmp_path / ".x.ulg.part")
    assert r.open((101, len(data)))[1] == 0
    r.discard()
    assert not list(tmp_path.glob(".x.ulg.part*"))


def test_a_download_that_hit_the_old_time_ceiling_is_retried(tmp_path):
    """Before resumable downloads the per-attempt time ceiling was recorded as a non-retryable error
    (drone2's 204 MB log); the spooler retries it like a stall."""
    m = {"id": "20261211-164627_drone2", "complete": True, "px4_ulog_status": "error", "px4_ulog_retryable": False,
         "px4_ulog_error": "Incomplete MAVLink log 83: got 149211956/204461970 B before 1800.0s ceiling"}
    assert fs.FlightSpoolerEngine._is_flight_ulog_retryable(m)
    capped = dict(m, px4_ulog_error="MAVLink log 23 size 466325416 exceeds cap 268435456")
    assert not fs.FlightSpoolerEngine._is_flight_ulog_retryable(capped)
