import json
import math
import socket
import sys
import threading
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import geofence_loader as gl
import mavlink_hub as mh


class _FakeLog:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(("INFO", str(m)))

    def warning(self, m):
        self.lines.append(("WARN", str(m)))

    def error(self, m):
        self.lines.append(("ERR", str(m)))


class _FakePx4Link:
    def __init__(self):
        self.lock = threading.Lock()
        self.stored = []
        self.stored_rally = []
        self.params = {
            "GF_MAX_VER_DIST": (42.0, False),
            "GF_ACTION": (2, True),
            "RTL_TYPE": (1, True),
            "RTL_RETURN_ALT": (60.0, False),
        }
        self.connected = 0
        self.is_armed = False
        self.home = (0.001, 0.001)          # inside _sample_fence()'s inclusion, outside its exclusion
        self.home_calls = 0
        self.boot = 600_000
        self.apply_calls = 0

    def armed(self, timeout=3.0):
        self.apply_calls += 1           # FenceEngine.apply() asks first, so this counts apply attempts
        return self.is_armed

    def boot_ms(self, timeout=2.0):
        return self.boot

    def home_position(self, timeout=3.0):
        self.home_calls += 1
        return self.home

    def connect(self):
        self.connected += 1

    def upload(self, items):
        self.stored = list(items)

    def download(self):
        return list(self.stored)

    def clear(self):
        self.stored = []

    def upload_rally(self, rally_items):
        self.stored_rally = list(rally_items)

    def download_rally(self):
        return list(self.stored_rally)

    def clear_rally(self):
        self.stored_rally = []

    def set_param(self, name, value, is_int=False):
        self.params[name] = (int(value) if is_int else float(value), bool(is_int))


def _sample_fence(with_rally=True, rtl_alt=30.0):
    # Synthetic (0.0, 0.0) Atlantic Ocean coordinates only
    f = {
        "inclusion": [
            [0.0000, 0.0000],
            [0.0020, 0.0000],
            [0.0020, 0.0020],
            [0.0000, 0.0020],
            [0.0000, 0.0000],  # closed ring -> stripped to 4 vertices
        ],
        "exclusions": [
            [
                [0.0005, 0.0005],
                [0.0008, 0.0005],
                [0.0008, 0.0008],
            ]
        ],
        "max_altitude_m": 85.0,
    }
    if rtl_alt is not None:
        f["rtl_return_alt_m"] = rtl_alt
    if with_rally:
        f["rally_points"] = [
            {"name": "Spot 1", "lat": 0.0012, "lon": 0.0014, "alt_m": 0.0},
            {"name": "Spot 2", "lat": 0.0016, "lon": 0.0004, "alt_m": 2.5},
        ]
    return f


def test_to_items_rally_items_and_int32_union_helpers():
    f = _sample_fence(with_rally=True, rtl_alt=32.5)
    items = gl.to_items(f)
    assert len(items) == 7
    assert items[0][0] == gl.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
    assert items[0][3] == 4
    assert items[4][0] == gl.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION
    assert items[4][3] == 3
    assert gl.same(items, list(items))

    rallies = gl.to_rally_items(f["rally_points"])
    assert len(rallies) == 2
    assert rallies[0] == (gl.MAV_CMD_NAV_RALLY_POINT, gl.MAV_FRAME_GLOBAL_RELATIVE_ALT, 0.0012, 0.0014, 0.0)
    assert rallies[1] == (gl.MAV_CMD_NAV_RALLY_POINT, gl.MAV_FRAME_GLOBAL_RELATIVE_ALT, 0.0016, 0.0004, 2.5)
    assert gl.same_rally(rallies, list(rallies))

    for val in (0, 1, 3, -1, 12345):
        packed = gl.pack_int32_as_float(val)
        assert gl.unpack_float_as_int32(packed) == val

    with pytest.raises(gl.FenceError, match="DM_KEY_SAFE_POINTS_MAX"):
        gl.to_rally_items([{"lat": 0.0, "lon": 0.0, "alt_m": 0.0}] * 33)

    with pytest.raises(gl.FenceError, match="rtl_return_alt_m"):
        gl.parse_fence_payload(json.dumps({"fence": _sample_fence(rtl_alt=-5.0), "hash": "1234567890ab"}))


def test_privacy_red_line_never_logs_fence_or_rally_coordinates(monkeypatch, tmp_path):
    monkeypatch.setenv("DRONEOS_STATE_DIR", str(tmp_path))
    link = _FakePx4Link()
    flog = _FakeLog()
    eng = gl.FenceEngine("drone1", link, logger=flog)

    fence = _sample_fence(with_rally=True, rtl_alt=30.0)
    fence["rally_points"][0] = {"name": "Spot 1", "lat": 0.1234567, "lon": -0.7654321, "alt_m": 0.0}
    assert eng.ingest_fence_json(json.dumps({"fence": fence, "hash": "a1b2c3d4e5f6"})) is True
    st = eng.sync_now()
    assert st["verified_at"] and st == {
        "hash": "a1b2c3d4e5f6",
        "points": 7,
        "rally_points": 2,
        "rtl_return_alt_m": 30.0,
        "min_cruise_altitude_m": None,
        "error": None,
        "rejected_hash": None,
        "pending_hash": None,
        "verified_at": st["verified_at"],
    }

    bad_rally = _sample_fence(with_rally=False)
    bad_rally["rally_points"] = [{"lat": 99.8765432, "lon": -0.6543219, "alt_m": 0.0}]
    assert eng.ingest_fence_json(json.dumps({"fence": bad_rally, "hash": "badhash12345"})) is False
    assert eng.ingest_fence_json('{"fence": {"rally_points": [{"lat": 0.3333333') is False

    combined = json.dumps(eng.get_status()) + "\n" + "\n".join(m for _, m in flog.lines)
    for forbidden in ("0.1234567", "-0.7654321", "99.8765432", "0.3333333", "Spot 1"):
        assert forbidden not in combined


def test_fence_and_rally_upload_reapply_empty_and_clear(monkeypatch, tmp_path):
    monkeypatch.setenv("DRONEOS_STATE_DIR", str(tmp_path))
    snap_file = tmp_path / "px4_params_drone1.json"
    snap_file.write_text(json.dumps({"RTL_RETURN_ALT": 60.0}), encoding="utf-8")

    link = _FakePx4Link()
    changes = []
    eng = gl.FenceEngine("drone1", link, on_status_changed=lambda: changes.append(1))

    # 1. Upload fence + 2 rally points + rtl_return_alt_m = 30.0, GF_ACTION / RTL_TYPE from the payload's px4 block
    eng.ingest_fence_json(json.dumps({"fence": _sample_fence(with_rally=True, rtl_alt=30.0), "hash": "112233445566",
                                      "px4": {"GF_ACTION": 3, "RTL_TYPE": 0}}))
    st1 = eng.sync_now()
    assert st1["verified_at"] and st1 == {
        "hash": "112233445566",
        "points": 7,
        "rally_points": 2,
        "rtl_return_alt_m": 30.0,
        "min_cruise_altitude_m": None,
        "error": None,
        "rejected_hash": None,
        "pending_hash": None,
        "verified_at": st1["verified_at"],
    }
    assert link.params["GF_MAX_VER_DIST"] == (85.0, False)
    assert link.params["GF_ACTION"] == (3, True)
    assert link.params["RTL_TYPE"] == (0, True)
    assert link.params["RTL_RETURN_ALT"] == (30.0, False)
    assert json.loads(snap_file.read_text())["RTL_RETURN_ALT"] == 60.0   # no local param snapshot is written

    # 2. Simulate PX4 reboot wiping only safe points in dataman -> verify detects rally mismatch and re-applies
    link.stored_rally = []
    st2 = eng._reconcile_once(eng.want, dirty=False, force_verify=True)
    assert st2["rally_points"] == 2
    assert len(link.stored_rally) == 2

    # 3. Update fence with rally_points=[] -> clears MAV_MISSION_TYPE_RALLY to 0 while keeping 7 fence points
    eng.ingest_fence_json(json.dumps({"fence": _sample_fence(with_rally=False, rtl_alt=28.0), "hash": "778899aabbcc"}))
    st3 = eng.sync_now()
    assert st3["hash"] == "778899aabbcc"
    assert st3["points"] == 7
    assert st3["rally_points"] == 0
    assert st3["rtl_return_alt_m"] == 28.0
    assert link.stored_rally == []
    assert link.params["RTL_RETURN_ALT"] == (28.0, False)

    # 4. Clear entire fence (fence: null) -> clears both fence & rally to 0
    eng.ingest_fence_json(json.dumps({"fence": None, "hash": "000000000000"}))
    st4 = eng.sync_now()
    assert st4["verified_at"] and st4 == {
        "hash": "000000000000",
        "points": 0,
        "rally_points": 0,
        "rtl_return_alt_m": None,
        "min_cruise_altitude_m": None,
        "error": None,
        "rejected_hash": None,
        "pending_hash": None,
        "verified_at": st4["verified_at"],
    }
    assert link.stored == []
    assert link.stored_rally == []
    assert len(changes) >= 4


def test_min_cruise_altitude_echoed_in_status_and_validated(monkeypatch, tmp_path):
    monkeypatch.setenv("DRONEOS_STATE_DIR", str(tmp_path))
    link = _FakePx4Link()
    eng = gl.FenceEngine("drone1", link)
    fence = _sample_fence(with_rally=False, rtl_alt=30.0)
    fence["min_cruise_altitude_m"] = 20.0
    assert eng.ingest_fence_json(json.dumps({"fence": fence, "hash": "f10020000001"})) is True
    st = eng.sync_now()
    assert st["error"] is None
    assert st["min_cruise_altitude_m"] == 20.0

    # Preserved on periodic read-back verify and cleared when fence is cleared
    st_v = eng._reconcile_once(eng.want, dirty=False, force_verify=True)
    assert st_v["min_cruise_altitude_m"] == 20.0

    eng.ingest_fence_json(json.dumps({"fence": None, "hash": "f10020000002"}))
    assert eng.sync_now()["min_cruise_altitude_m"] is None

    for bad_floor in (-1.0, 85.0, 90.0, True, "bad"):
        bad = _sample_fence(with_rally=False)
        bad["min_cruise_altitude_m"] = bad_floor
        with pytest.raises(gl.FenceError, match="min_cruise_altitude_m"):
            gl.parse_fence_payload(json.dumps({"fence": bad, "hash": "badfloor0001"}))


def test_px4_link_wire_protocol_rally_and_int32_params():
    from pymavlink import mavutil

    M = mavutil.mavlink

    class _Msg:
        def __init__(self, mtype, **kw):
            self._mtype = mtype
            for k, v in kw.items():
                setattr(self, k, v)

        def get_type(self):
            return self._mtype

        def get_srcSystem(self):
            return 1

    class _WireMav:
        def __init__(self, parent):
            self.p = parent

        def mission_count_send(self, sysid, comp, count, mission_type):
            assert mission_type == M.MAV_MISSION_TYPE_RALLY
            self.p.expected = count
            self.p.rx.clear()
            if count > 0:
                self.p.q.append(_Msg("MISSION_REQUEST_INT", seq=0, mission_type=mission_type))
            else:
                self.p.q.append(_Msg("MISSION_ACK", type=M.MAV_MISSION_ACCEPTED, mission_type=mission_type))

        def mission_item_int_send(
            self, sysid, comp, seq, frame, cmd, cur, auto, p1, p2, p3, p4, x, y, z, mission_type
        ):
            assert mission_type == M.MAV_MISSION_TYPE_RALLY
            assert frame == M.MAV_FRAME_GLOBAL_RELATIVE_ALT
            assert cmd == M.MAV_CMD_NAV_RALLY_POINT
            self.p.rx.append((seq, frame, cmd, x, y, z, mission_type))
            if len(self.p.rx) < self.p.expected:
                self.p.q.append(_Msg("MISSION_REQUEST_INT", seq=seq + 1, mission_type=mission_type))
            else:
                self.p.q.append(_Msg("MISSION_ACK", type=M.MAV_MISSION_ACCEPTED, mission_type=mission_type))

        def mission_request_list_send(self, sysid, comp, mission_type):
            assert mission_type == M.MAV_MISSION_TYPE_RALLY
            self.p.q.append(_Msg("MISSION_COUNT", count=len(self.p.rx), mission_type=mission_type))

        def mission_request_int_send(self, sysid, comp, seq, mission_type):
            _s, frame, cmd, x, y, z, mt = self.p.rx[seq]
            # Mirror PX4 format_mavlink_mission_item (v1.18 mavlink_mission.cpp:1898-1904): frame=3 stored on upload
            # returns as frame=6 in _int_mode
            dl_frame = M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT if frame == M.MAV_FRAME_GLOBAL_RELATIVE_ALT else frame
            self.p.q.append(_Msg("MISSION_ITEM_INT", seq=seq, frame=dl_frame, command=cmd, x=x, y=y, z=z, mission_type=mt))

        def mission_ack_send(self, sysid, comp, res, mission_type):
            self.p.acked = (res, mission_type)

        def mission_clear_all_send(self, sysid, comp, mission_type):
            assert mission_type == M.MAV_MISSION_TYPE_RALLY
            self.p.rx.clear()
            self.p.q.append(_Msg("MISSION_ACK", type=M.MAV_MISSION_ACCEPTED, mission_type=mission_type))

        def param_set_send(self, sysid, comp, name_bytes, wire_val, param_type):
            name = name_bytes.decode()
            self.p.param_sets.append((name, wire_val, param_type))
            self.p.q.append(_Msg("PARAM_VALUE", param_id=name, param_value=wire_val, param_type=param_type))

    class _WireConn:
        def __init__(self):
            self.q = []
            self.rx = []
            self.expected = 0
            self.acked = None
            self.param_sets = []
            self.mav = _WireMav(self)

        def recv_match(self, type, blocking=True, timeout=0.1):
            tset = {type} if isinstance(type, str) else set(type)
            for i, m in enumerate(self.q):
                if m.get_type() in tset:
                    return self.q.pop(i)
            return None

    link = gl.Px4Link("udpin:127.0.0.1:14600", 1, _FakeLog())
    link.m = _WireConn()

    rally_in = [(gl.MAV_CMD_NAV_RALLY_POINT, gl.MAV_FRAME_GLOBAL_RELATIVE_ALT, 0.0015, -0.0025, 0.0)]
    link.upload_rally(rally_in)
    rally_out = link.download_rally()
    assert gl.same_rally(rally_in, rally_out)
    link.clear_rally()
    assert link.download_rally() == []

    link.set_param("GF_ACTION", 3, is_int=True)
    link.set_param("RTL_TYPE", 0, is_int=True)
    link.set_param("RTL_RETURN_ALT", 30.0, is_int=False)
    assert link.m.param_sets[0][2] == M.MAV_PARAM_TYPE_INT32
    assert gl.unpack_float_as_int32(link.m.param_sets[0][1]) == 3
    assert link.m.param_sets[1][2] == M.MAV_PARAM_TYPE_INT32
    assert gl.unpack_float_as_int32(link.m.param_sets[1][1]) == 0
    assert link.m.param_sets[2] == ("RTL_RETURN_ALT", 30.0, M.MAV_PARAM_TYPE_REAL32)


def test_mavlink_hub_multiplexes_static_and_dynamic_peers_without_contention():
    px4_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    px4_sock.bind(("127.0.0.1", 0))
    px4_port = px4_sock.getsockname()[1]

    peer1 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    peer1.bind(("127.0.0.1", 0))
    p1_port = peer1.getsockname()[1]

    peer2 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    peer2.bind(("127.0.0.1", 0))
    p2_port = peer2.getsockname()[1]

    dyn_client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dyn_client.bind(("127.0.0.1", 0))

    tmp_s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tmp_s.bind(("127.0.0.1", 0))
    unbound_port = tmp_s.getsockname()[1]
    tmp_s.close()

    hub = mh.MavlinkHub(
        upstream_spec=f"udp:127.0.0.1:{px4_port}",
        listen_addr=("127.0.0.1", 0),
        static_peers=[f"127.0.0.1:{p1_port}", f"127.0.0.1:{p2_port}", f"127.0.0.1:{unbound_port}"],
    )
    hub_addr = hub.listen_addr
    hub.start_background()
    try:
        for s in (px4_sock, peer1, peer2, dyn_client):
            s.settimeout(2.0)

        dyn_client.sendto(b"CMD_FROM_DYN", hub_addr)
        data_up1, hub_up_addr = px4_sock.recvfrom(1024)
        assert data_up1 == b"CMD_FROM_DYN"

        px4_sock.sendto(b"PX4_HEARTBEAT_1", hub_up_addr)
        p1_msg, p1_src = peer1.recvfrom(1024)
        p2_msg, _ = peer2.recvfrom(1024)
        dyn_msg, _ = dyn_client.recvfrom(1024)
        assert p1_msg == b"PX4_HEARTBEAT_1"
        assert p2_msg == b"PX4_HEARTBEAT_1"
        assert dyn_msg == b"PX4_HEARTBEAT_1"

        peer1.sendto(b"RALLY_UPLOAD_P1", p1_src)
        data_up2, hub_up_addr2 = px4_sock.recvfrom(1024)
        assert data_up2 == b"RALLY_UPLOAD_P1"
        assert hub_up_addr2 == hub_up_addr
    finally:
        hub.stop()
        for s in (px4_sock, peer1, peer2, dyn_client):
            s.close()


def test_px4_navigator_rejection_is_reported_not_verified(monkeypatch, tmp_path):
    # PX4 keeps the upload in dataman (read-back matches) but navigator/geofence.cpp:309-320 (v1.18) drops a polygon
    # that misses Home / the flying vehicle and only says so in STATUSTEXT.
    monkeypatch.setenv("DRONEOS_STATE_DIR", str(tmp_path))
    link = _FakePx4Link()
    link.fence_rejection = lambda since, wait=1.5: "Geofence invalid, doesn't contain current vehicle position"
    eng = gl.FenceEngine("drone1", link, logger=_FakeLog())
    assert eng.ingest_fence_json(json.dumps({"fence": _sample_fence(), "hash": "bad0bad0bad0"})) is True
    st = eng.sync_now()
    assert st["hash"] is None and st["points"] == 0
    assert "PX4 rejected the fence" in st["error"] and "current vehicle position" in st["error"]
    link.fence_rejection = lambda since, wait=1.5: None
    assert eng.sync_now()["error"] is None


def test_fence_rejection_waits_from_call_and_ignores_stale_texts(monkeypatch):
    # Regression (SITL 2026-11-23): upload + read-back took longer than the old window counted from t_up, so a
    # rejection arriving ~1 s later was missed and a Home-less fence was reported verified.
    link = gl.Px4Link("udpin:127.0.0.1:1", 1, _FakeLog())
    clock = [100.0]
    monkeypatch.setattr(gl.time, "monotonic", lambda: clock[0])
    link.texts = [(99.0, "Geofence invalid, doesn't contain Home position")]   # stale: previous upload
    feed = {103.5: "Geofence invalid, doesn't contain Home position"}         # arrives 3.5 s after upload start
    def fake_recv(types, timeout):
        clock[0] += 0.5
        for ts in [k for k in feed if k <= clock[0]]:
            link.texts.append((clock[0], feed.pop(ts)))
        return None
    link._recv = fake_recv
    clock[0] = 102.0                       # upload started at 100.0, read-back done at 102.0
    assert link.fence_rejection(100.0, wait=4.0) == "Geofence invalid, doesn't contain Home position"
    link.texts = [(99.0, "Geofence invalid, doesn't contain Home position")]
    clock[0] = 102.0
    assert link.fence_rejection(100.0, wait=1.0) is None   # stale text before since is never blamed


def test_fence_rejection_reports_px4_v1_18_fence_load_failure(monkeypatch):
    # PX4 v1.18 clears the whole fence when it can't read it back from dataman (navigator/geofence.cpp:226-231)
    link = gl.Px4Link("udpin:127.0.0.1:1", 1, _FakeLog())
    monkeypatch.setattr(gl.time, "monotonic", lambda: 100.0)
    link.texts = [(100.5, "Geofence load failed, fence is not active")]
    link._recv = lambda types, timeout: None
    assert link.fence_rejection(100.0, wait=0.0) == "Geofence load failed, fence is not active"


def test_home_violations_match_px4_polygon_drop():
    items = gl.to_items(_sample_fence())          # inclusion 0..0.002 square, exclusion 0.0005..0.0008
    assert gl.home_violations(items, (0.001, 0.001)) == []
    assert gl.home_violations(items, (0.01, 0.001)) == ["inclusion polygon does not contain Home"]
    assert gl.home_violations(items, (0.0006, 0.0006)) == ["exclusion polygon contains Home"]


def test_fence_missing_home_is_refused_before_upload(monkeypatch, tmp_path):
    monkeypatch.setenv("DRONEOS_STATE_DIR", str(tmp_path))
    link = _FakePx4Link()
    link.home_position = lambda timeout=3.0: (0.01, 0.001)   # ~1 km outside the inclusion polygon
    eng = gl.FenceEngine("drone1", link, logger=_FakeLog())
    assert eng.ingest_fence_json(json.dumps({"fence": _sample_fence(), "hash": "bad0bad0bad1"})) is True
    st = eng.sync_now()
    assert st["hash"] is None and "PX4 would reject the fence" in st["error"] and link.stored == []
    link.home_position = lambda timeout=3.0: (0.001, 0.001)
    assert eng.sync_now()["error"] is None


def _fence_msg(h, shift=0.0):
    f = _sample_fence()
    f["inclusion"] = [[a + shift, o] for a, o in f["inclusion"]]
    f["exclusions"] = [[[a + shift, o] for a, o in p] for p in f["exclusions"]]
    return json.dumps({"fence": f, "hash": h})


def _engine_with_good_fence(monkeypatch, tmp_path):
    monkeypatch.setenv("DRONEOS_STATE_DIR", str(tmp_path))
    link = _FakePx4Link()
    eng = gl.FenceEngine("drone1", link, logger=_FakeLog())
    eng.ingest_fence_json(_fence_msg("good00000001"))
    st = eng.sync_now()
    assert st["hash"] == "good00000001" and st["error"] is None
    return link, eng, st, list(link.stored)


def test_refusal_reports_the_fence_px4_still_enforces(monkeypatch, tmp_path):
    link, eng, good, items = _engine_with_good_fence(monkeypatch, tmp_path)
    eng.ingest_fence_json(_fence_msg("bad000000001", shift=0.01))     # ~1 km off: misses Home
    st = eng.sync_now()
    assert st["hash"] == "good00000001" and st["points"] == good["points"] and st["rally_points"] == good["rally_points"]
    assert st["rejected_hash"] == "bad000000001" and st["pending_hash"] is None
    assert "PX4 would reject the fence" in st["error"] and link.stored == items


def test_rejected_hash_is_not_rechecked(monkeypatch, tmp_path):
    link, eng, _good, _items = _engine_with_good_fence(monkeypatch, tmp_path)
    eng.ingest_fence_json(_fence_msg("bad000000002", shift=0.01))
    eng.sync_now()
    calls = link.apply_calls
    eng.ingest_fence_json(_fence_msg("bad000000002", shift=0.01))     # fleet_api re-sends the same fence
    assert eng.dirty is False
    ticks = iter([True, True, True, False])
    eng.cv.wait = lambda timeout=None: None                           # worker tick without the 5 s sleep
    eng.worker_loop(lambda: next(ticks))
    assert link.apply_calls == calls and eng.get_status()["rejected_hash"] == "bad000000002"
    eng.ingest_fence_json(_fence_msg("good00000002", shift=0.0001))   # a NEW fence is checked and loaded
    st = eng.sync_now()
    assert st["hash"] == "good00000002" and st["rejected_hash"] is None and st["error"] is None


def test_upload_is_deferred_while_armed(monkeypatch, tmp_path):
    link, eng, good, items = _engine_with_good_fence(monkeypatch, tmp_path)
    link.is_armed = True
    params_before = dict(link.params)
    eng.ingest_fence_json(_fence_msg("next00000001", shift=0.0001))
    st = eng.sync_now()
    assert st["hash"] == "good00000001" and st["pending_hash"] == "next00000001" and st["rejected_hash"] is None
    assert "armed" in st["error"] and link.stored == items and link.params == params_before
    link.is_armed = None                                              # no autopilot heartbeat: also defer
    assert eng.sync_now()["pending_hash"] == "next00000001" and link.stored == items
    link.is_armed = False                                             # landed + disarmed: applied
    st = eng.sync_now()
    assert st["hash"] == "next00000001" and st["pending_hash"] is None and st["error"] is None


def test_no_valid_home_refuses_and_keeps_previous_fence(monkeypatch, tmp_path):
    link, eng, good, items = _engine_with_good_fence(monkeypatch, tmp_path)
    for bad_home in (None, (0.0, 0.0), (float("nan"), 0.001)):
        link.home = bad_home
        eng.ingest_fence_json(_fence_msg("next00000002", shift=0.0001))
        st = eng.sync_now()
        assert st["hash"] == "good00000001" and st["points"] == good["points"] and link.stored == items
        assert st["pending_hash"] == "next00000002" and "no valid Home" in st["error"]
    link.home = (0.0011, 0.0011)
    assert eng.sync_now()["hash"] == "next00000002"


def _tick_worker(eng, monkeypatch, advance_s):
    # one worker pass, with the monotonic clock advanced past the 15 s rejected-context throttle
    base = gl.time.monotonic()
    monkeypatch.setattr(gl.time, "monotonic", lambda: base + advance_s)
    ticks = iter([True, True, False])
    eng.cv.wait = lambda timeout=None: None
    eng.worker_loop(lambda: next(ticks))


def test_rejected_hash_rechecked_after_home_moves_or_px4_reboot(monkeypatch, tmp_path):
    link, eng, _good, items = _engine_with_good_fence(monkeypatch, tmp_path)
    eng.ingest_fence_json(_fence_msg("far000000001", shift=0.01))     # ~1.1 km north: misses Home
    assert eng.sync_now()["rejected_hash"] == "far000000001"
    link.home = (0.001 + 0.5 / 111_320.0, 0.001)                      # Home moved 0.5 m: still rejected
    _tick_worker(eng, monkeypatch, 100.0)
    st = eng.get_status()
    assert st["rejected_hash"] == "far000000001" and st["hash"] == "good00000001" and link.stored == items
    link.home = (0.011, 0.001)                                        # Home now inside the far fence (~1.1 km)
    _tick_worker(eng, monkeypatch, 200.0)
    st = eng.get_status()
    assert st["hash"] == "far000000001" and st["rejected_hash"] is None and st["error"] is None

    link.home = (0.001, 0.001)
    eng.ingest_fence_json(_fence_msg("far000000002", shift=0.01))
    assert eng.sync_now()["rejected_hash"] == "far000000002"
    link.home = (0.011, 0.001)
    link.boot = 1_000_000
    eng._rejected_ctx = ((0.011, 0.001), 5_000_000)                   # same Home as now, but PX4 boot time went back
    _tick_worker(eng, monkeypatch, 300.0)
    assert eng.get_status()["hash"] == "far000000002"                 # reboot alone triggers the re-check


def test_clear_fence_does_not_write_gf_max_ver_dist_without_instruction():
    link = _FakePx4Link()
    flog = _FakeLog()
    eng = gl.FenceEngine("drone1", link, logger=flog)
    eng.ingest_fence_json(json.dumps({"fence": None, "hash": "000000000000"}))
    assert eng.sync_now()["error"] is None
    assert link.params["GF_MAX_VER_DIST"] == (42.0, False)
    assert link.params["GF_ACTION"] == (2, True) and link.params["RTL_TYPE"] == (1, True)
    assert any("GF_MAX_VER_DIST left as PX4 has it" in m for _, m in flog.lines)

    eng.ingest_fence_json(json.dumps({"fence": None, "hash": "000000000001",
                                      "px4": {"GF_MAX_VER_DIST_cleared": 50, "GF_ACTION": 3}}))
    assert eng.sync_now()["error"] is None
    assert link.params["GF_MAX_VER_DIST"] == (50.0, False)
    assert link.params["GF_ACTION"] == (3, True)
    assert link.params["RTL_TYPE"] == (1, True)


def test_upload_writes_gf_action_only_from_payload():
    link = _FakePx4Link()
    eng = gl.FenceEngine("drone1", link)
    eng.ingest_fence_json(json.dumps({"fence": _sample_fence(with_rally=True, rtl_alt=30.0), "hash": "aa0000000001"}))
    assert eng.sync_now()["error"] is None
    assert link.params["GF_MAX_VER_DIST"] == (85.0, False)        # the fence ceiling is part of the fence
    assert link.params["RTL_RETURN_ALT"] == (30.0, False)
    assert link.params["GF_ACTION"] == (2, True)                  # untouched: not in the payload
    assert link.params["RTL_TYPE"] == (1, True)


def test_px4_block_is_validated():
    for bad in ({"GF_ACTION": 9}, {"GF_ACTION": 2.5}, {"RTL_TYPE": "0"}, {"NAV_DLL_ACT": 2}, [3],
                {"GF_MAX_VER_DIST_cleared": -1}, {"GF_ACTION": True}):
        with pytest.raises(gl.FenceError):
            gl.parse_fence_payload(json.dumps({"fence": None, "hash": "abc", "px4": bad}))
    assert gl.parse_fence_payload(json.dumps({"fence": None, "hash": "abc", "px4": {"RTL_TYPE": 0}}))[5] == {"RTL_TYPE": 0}
    assert gl.parse_fence_payload(json.dumps({"fence": None, "hash": "abc"}))[5] == {}


def test_no_local_snapshot_written(monkeypatch, tmp_path):
    monkeypatch.setenv("DRONEOS_STATE_DIR", str(tmp_path))
    link = _FakePx4Link()
    eng = gl.FenceEngine("drone1", link)
    eng.ingest_fence_json(json.dumps({"fence": _sample_fence(with_rally=True, rtl_alt=30.0), "hash": "aa0000000002",
                                      "px4": {"GF_ACTION": 3, "RTL_TYPE": 0}}))
    assert eng.sync_now()["error"] is None
    assert list(tmp_path.iterdir()) == []
    assert not hasattr(gl, "_update_local_param_snapshot")


def test_verify_failure_marks_fence_unverified_with_verified_at_and_recovers(monkeypatch, tmp_path):
    link, eng, good, items = _engine_with_good_fence(monkeypatch, tmp_path)
    assert good.get("verified_at")

    def _fail_download():
        raise gl.FenceError("fence read-back timed out (no MISSION_COUNT)")

    orig_download = link.download
    link.download = _fail_download
    st_unverified = eng._reconcile_once(eng.want, dirty=False, force_verify=True)
    assert st_unverified["hash"] == "good00000001"
    assert st_unverified["points"] == good["points"]
    assert st_unverified["rally_points"] == good["rally_points"]
    assert st_unverified["error"] == "unverified: fence read-back timed out (no MISSION_COUNT)"
    assert st_unverified.get("verified_at") == good["verified_at"]
    assert link.stored == items

    # Forced sync_now while already holding want[0] also verifies and clears error once link recovers
    link.download = orig_download
    st_recovered = eng.sync_now()
    assert st_recovered["hash"] == "good00000001"
    assert st_recovered["points"] == good["points"]
    assert st_recovered["error"] is None
    assert st_recovered.get("verified_at")


def test_mavlink_hub_ignores_non_upstream_datagrams_and_locks_target():
    px4_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rogue_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    peer_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for s in (px4_sock, rogue_sock, peer_sock):
        s.bind(("127.0.0.1", 0))
        s.settimeout(0.2)
    px4_addr = px4_sock.getsockname()
    rogue_addr = rogue_sock.getsockname()
    peer_addr = peer_sock.getsockname()
    hub = mh.MavlinkHub(
        upstream_spec=f"udp:127.0.0.1:{px4_addr[1]}",
        listen_addr="127.0.0.1:0",
        static_peers=[f"127.0.0.1:{peer_addr[1]}"],
        upstream_bind="127.0.0.1:0",
    )
    try:
        ubind = hub.upstream.sock.getsockname()
        rogue_sock.sendto(b"HIJACK", ubind)
        pkts = hub.upstream.recv_packets()
        assert pkts == []
        assert hub.upstream.target == px4_addr

        px4_sock.sendto(b"PX4_HB", ubind)
        pkts_ok = hub.upstream.recv_packets()
        assert pkts_ok == [b"PX4_HB"]
        assert hub.upstream.target == px4_addr

        peer_sock.sendto(b"CMD_TO_PX4", hub.listen_addr)
        hub._drain_hub_sock()
        assert px4_sock.recvfrom(64)[0] == b"CMD_TO_PX4"
        with pytest.raises(socket.timeout):
            rogue_sock.recvfrom(64)
    finally:
        hub.stop()
        for s in (px4_sock, rogue_sock, peer_sock):
            s.close()


def test_is_autopilot_heartbeat_rejects_invalid_autopilot_and_accepts_px4():
    def _frames(mav_type, autopilot):
        try:
            from pymavlink.dialects.v10 import common as mav1
            from pymavlink.dialects.v20 import common as mav2

            m1 = mav1.MAVLink(None, srcSystem=1, srcComponent=1)
            m2 = mav2.MAVLink(None, srcSystem=1, srcComponent=1)
            return (
                bytes(m1.heartbeat_encode(mav_type, autopilot, 0, 0, 0).pack(m1)),
                bytes(m2.heartbeat_encode(mav_type, autopilot, 0, 0, 0).pack(m2)),
            )
        except ImportError:
            payload = bytes([0, 0, 0, 0, mav_type & 0xFF, autopilot & 0xFF, 0, 0, 3])
            body1 = bytes([9, 0, 1, 1, 0]) + payload
            crc1 = mh._crc16_mcrf4xx(body1 + b"\x32")
            v1 = b"\xfe" + body1 + bytes([crc1 & 0xFF, (crc1 >> 8) & 0xFF])
            body2 = bytes([9, 0, 0, 0, 1, 1, 0, 0, 0]) + payload
            crc2 = mh._crc16_mcrf4xx(body2 + b"\x32")
            v2 = b"\xfd" + body2 + bytes([crc2 & 0xFF, (crc2 >> 8) & 0xFF])
            return (v1, v2)

    for gcs_hb in _frames(mav_type=2, autopilot=8):
        assert mh._is_autopilot_heartbeat(gcs_hb) is False

    for px4_hb in _frames(mav_type=2, autopilot=12):
        assert mh._is_autopilot_heartbeat(px4_hb) is True

    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sender.bind(("127.0.0.1", 0))
    up = mh._UdpUpstream(("127.0.0.1", 0), bind_addr=("127.0.0.1", 0))
    try:
        ubind = up.sock.getsockname()
        sender.sendto(_frames(mav_type=2, autopilot=8)[1], ubind)
        assert up.recv_packets() == []
        assert up.target is None

        px4_v2 = _frames(mav_type=2, autopilot=12)[1]
        sender.sendto(px4_v2, ubind)
        assert up.recv_packets() == [px4_v2]
        assert up.target == sender.getsockname()
    finally:
        up.close()
        sender.close()


def test_serial_spec_rtscts_sets_hardware_flow_control(monkeypatch):
    assert mh.parse_upstream_spec("serial:/dev/px4-mavlink:921600:rtscts") == {
        "kind": "serial", "device": "/dev/px4-mavlink", "baud": 921600, "rtscts": True}
    assert mh.parse_upstream_spec("serial:/dev/px4-mavlink:921600")["rtscts"] is False
    for bad in ("serial:/dev/x:921600:xonxoff", "serial:/dev/x:921600:rtscts:extra", "tcp:1.2.3.4:5"):
        with pytest.raises(ValueError):
            mh.parse_upstream_spec(bad)

    from pymavlink import mavutil

    calls = []

    class _StubConn:
        def set_rtscts(self, enable):
            calls.append(enable)

        def close(self):
            pass

    monkeypatch.setattr(mavutil, "mavlink_connection", lambda dev, baud, robust_parsing: _StubConn())
    hub = mh.MavlinkHub(upstream_spec="serial:/dev/px4-mavlink:921600:rtscts", listen_addr="127.0.0.1:0")
    try:
        assert (hub.upstream.device, hub.upstream.baud, hub.upstream.rtscts) == ("/dev/px4-mavlink", 921600, True)
        assert hub.upstream._ensure_open() is True
        assert calls == [True]
    finally:
        hub.stop()

    calls.clear()
    hub = mh.MavlinkHub(upstream_spec="serial:/dev/px4-mavlink:921600", listen_addr="127.0.0.1:0")
    try:
        assert hub.upstream._ensure_open() is True
        assert calls == []
    finally:
        hub.stop()


class _FmtLog(_FakeLog):
    """logging.Logger-style (%-args) fake for mavlink_hub."""

    def info(self, m, *a):
        super().info(m % a)

    def warning(self, m, *a):
        super().warning(m % a)


def test_heartbeat_age_warning_and_recovery():
    from pymavlink.dialects.v20 import common as mav2

    m = mav2.MAVLink(None, srcSystem=1, srcComponent=1)
    px4_hb = bytes(m.heartbeat_encode(2, 12, 0, 0, 0).pack(m))
    other = bytes(m.attitude_encode(0, 0, 0, 0, 0, 0, 0).pack(m))
    log = _FmtLog()
    hub = mh.MavlinkHub(upstream_spec="udp:127.0.0.1:9", listen_addr="127.0.0.1:0", upstream_bind="127.0.0.1:0",
                        logger=log)
    try:
        t0 = hub._started
        hub._note_upstream_packet(px4_hb, t0 + 0.5)
        hub._health_tick(t0 + 2.0)
        assert not any(lvl == "WARN" for lvl, _ in log.lines)
        # Other traffic does not count as a heartbeat
        hub._note_upstream_packet(other, t0 + 3.0)
        hub._health_tick(t0 + 3.6)
        warns = [ln for lvl, ln in log.lines if lvl == "WARN"]
        assert len(warns) == 1 and "no PX4 HEARTBEAT" in warns[0] and "3.1 s" in warns[0]
        hub._health_tick(t0 + 5.0)
        assert len([1 for lvl, _ in log.lines if lvl == "WARN"]) == 1  # one warning per outage
        hub._health_tick(t0 + mh.HEALTH_LOG_PERIOD_S + 0.1)  # periodic line repeats the outage
        assert "PX4 link down" in log.lines[-1][1] and log.lines[-1][0] == "WARN"
        hub._note_upstream_packet(px4_hb, t0 + 12.0)
        assert log.lines[-1][0] == "INFO" and "back" in log.lines[-1][1]
        hub._note_upstream_packet(px4_hb, t0 + 19.0)
        hub._health_tick(t0 + 2 * mh.HEALTH_LOG_PERIOD_S + 0.2)
        assert log.lines[-1] == ("INFO", "PX4 link ok: HEARTBEAT age 1.2 s")
    finally:
        hub.stop()


def test_heartbeat_warning_when_none_ever_seen():
    log = _FmtLog()
    hub = mh.MavlinkHub(upstream_spec="udp:127.0.0.1:9", listen_addr="127.0.0.1:0", upstream_bind="127.0.0.1:0",
                        logger=log)
    try:
        hub._health_tick(hub._started + 4.0)
        assert log.lines[-1][0] == "WARN" and "none seen since start" in log.lines[-1][1]
    finally:
        hub.stop()


def _pads_fence(h="pads00000001", floor=25.0):
    f = _sample_fence()
    f["min_cruise_altitude_m"] = floor
    f["rally_points"] = [
        {"name": "Spot 1", "lat": 0.0012, "lon": 0.0014, "alt_m": 0.0},
        {"name": "Hill", "lat": 0.0016, "lon": 0.0004, "alt_m": 20.0},     # pad ground 20 m above Home ground
        {"name": "Too close", "lat": 0.00105, "lon": 0.001, "alt_m": 0.0},  # ~5.6 m from Home: PX4 RTL ignores it
    ]
    return json.dumps({"fence": f, "hash": h})


def test_landing_pads_content_home_first_rally_ground_heights_and_ne_from_home():
    raw = _pads_fence()
    want = gl.parse_fence_payload(raw)
    d = gl.build_landing_pads("drone1", want[0], (0.001, 0.001), 412.5, want[1], want[2], want[3],
                              gl.parse_site_extras(raw))
    assert d["fence_hash"] == "pads00000001" and d["cruise_floor_m"] == 25.0 and d["home_alt_amsl"] == 412.5
    ids = [p["id"] for p in d["pads"]]
    assert ids == ["home", "rally-1", "rally-2"]                         # rally-3 within 10 m of Home: dropped
    home, spot, hill = d["pads"]
    assert home == {"id": "home", "name": "Home", "is_home": True, "lat": 0.001, "lon": 0.001,
                    "alt_m": 0.0, "north_m": 0.0, "east_m": 0.0}
    assert spot["name"] == "Spot 1" and spot["alt_m"] == 0.0
    assert spot["north_m"] == pytest.approx(0.0002 * 111320.0, abs=0.01)
    assert spot["east_m"] == pytest.approx(0.0004 * 111320.0, abs=0.05)
    assert hill["name"] == "Hill" and hill["alt_m"] == 20.0 and hill["north_m"] > 60 and hill["east_m"] < -60
    assert d["fence_valid"] is True and len(d["inclusion"]) == 4 and len(d["exclusions"]) == 1
    assert len(d["exclusions"][0]) == 3 and d["max_altitude_m"] == 85.0


def test_landing_pads_without_fence_is_home_only_and_no_flight_area():
    raw = json.dumps({"fence": None, "hash": "none00000001"})
    want = gl.parse_fence_payload(raw)
    d = gl.build_landing_pads("drone1", want[0], (0.001, 0.001), None, [], want[2], want[3], gl.parse_site_extras(raw))
    assert [p["id"] for p in d["pads"]] == ["home"] and d["fence_valid"] is False and d["max_altitude_m"] == 0.0
    assert d["cruise_floor_m"] == 0.0 and math.isnan(d["home_alt_amsl"])


def test_landing_pads_published_only_after_a_verified_upload_with_fresh_home(monkeypatch, tmp_path):
    monkeypatch.setenv("DRONEOS_STATE_DIR", str(tmp_path))
    link = _FakePx4Link()
    link.home_alt_amsl = 100.0
    got = []
    eng = gl.FenceEngine("drone1", link, logger=_FakeLog(), on_pads=got.append)
    link.is_armed = True                                                 # deferred: PX4 keeps what it has
    eng.ingest_fence_json(_pads_fence())
    eng.sync_now()
    assert got == []
    link.is_armed = False
    st = eng.sync_now()
    assert st["hash"] == "pads00000001" and len(got) == 1
    assert [p["id"] for p in got[0]["pads"]] == ["home", "rally-1", "rally-2"]
    assert got[0]["pads"][2]["alt_m"] == 20.0 and got[0]["cruise_floor_m"] == 25.0
    link.home = (0.0011, 0.001)                                          # landed elsewhere: Home moved ~11 m north
    eng.sync_now()                                                       # read-back verify: re-published
    assert len(got) == 2 and got[1]["home_lat"] == 0.0011
    assert got[1]["pads"][1]["north_m"] == pytest.approx(got[0]["pads"][1]["north_m"] - 11.13, abs=0.05)
    eng.ingest_fence_json(_fence_msg("bad000000009", shift=0.01))        # refused: misses Home
    eng.sync_now()
    assert len(got) == 2
    link.home = None                                                     # no Home: nothing published
    eng.ingest_fence_json(_pads_fence("pads00000002"))
    eng.sync_now()
    assert len(got) == 2


def test_landing_pads_failure_never_breaks_the_fence_loop(monkeypatch, tmp_path):
    monkeypatch.setenv("DRONEOS_STATE_DIR", str(tmp_path))
    link = _FakePx4Link()

    def boom(_d):
        raise RuntimeError("publisher gone")

    eng = gl.FenceEngine("drone1", link, logger=_FakeLog(), on_pads=boom)
    eng.ingest_fence_json(_pads_fence())
    st = eng.sync_now()
    assert st["hash"] == "pads00000001" and st["error"] is None
