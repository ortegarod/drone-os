import json
import os
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import px4_companion_probe as pcp


class Msg:
    def __init__(self, mtype, src=1, **kw):
        self._t = mtype
        self._src = src
        self.__dict__.update(kw)

    def get_type(self):
        return self._t

    def get_srcSystem(self):
        return self._src


def _int_as_float(v):
    return struct.unpack("<f", struct.pack("<i", v))[0]


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


def test_decode_flight_sw_version_v1_15_4():
    # px4_firmware_version(): major<<24 | minor<<16 | patch<<8 | type (0xFF = FIRMWARE_VERSION_TYPE_OFFICIAL)
    assert pcp.decode_flight_sw_version((1 << 24) | (15 << 16) | (4 << 8) | 0xFF) == "1.15.4"
    assert pcp.decode_flight_sw_version(0) is None
    assert pcp.decode_flight_sw_version("x") is None


def test_decode_git_sha_full_and_vendor_zeroed():
    sha = 0x99C40407FFD7AC18
    assert pcp.decode_git_sha(list(struct.pack("<Q", sha))) == "99c40407ffd7ac18"
    # mavlink_main.cpp:1084-1087: top 5 hash bytes kept, low 3 = vendor version (0 upstream)
    assert pcp.decode_git_sha(struct.pack("<Q", sha & 0xFFFFFFFFFF000000)) == "99c40407ff"
    assert pcp.decode_git_sha([0] * 8) is None
    assert pcp.decode_git_sha([1, 2]) is None
    assert pcp.decode_git_sha(None) is None


def test_decode_param_bytewise_int_and_float():
    assert pcp.decode_param_value(_int_as_float(2), 6) == 2
    assert pcp.decode_param_value(_int_as_float(5000000), 6) == 5000000
    assert pcp.decode_param_value(_int_as_float(-1), 6) == -1
    assert pcp.decode_param_value(30.0, 9) == 30.0
    assert pcp.decode_param_value(float("nan"), 9) is None


def _feed_full(state, odid_param=0, sdlog=0):
    v = (1 << 24) | (15 << 16) | (4 << 8) | 0xFF
    state.handle(Msg("AUTOPILOT_VERSION", flight_sw_version=v, flight_custom_version=list(struct.pack("<Q", 0x99C40407FFD7AC18))))
    for name in pcp.CONTRACT_PARAMS:
        if name == "COM_ARM_ODID":
            state.handle(Msg("PARAM_VALUE", param_id=name, param_value=_int_as_float(odid_param), param_type=6))
        else:
            state.handle(Msg("PARAM_VALUE", param_id=name, param_value=1.5, param_type=9))
    state.handle(Msg("PARAM_VALUE", param_id="SDLOG_MODE", param_value=_int_as_float(sdlog), param_type=6))


def test_payload_full_contract(tmp_path):
    clk = Clock()
    st = pcp.CompanionState(str(tmp_path), clock=clk)
    _feed_full(st, odid_param=1)
    st.handle(Msg("PARAM_VALUE", param_id="UNRELATED", param_value=1.0, param_type=9))
    p = st.payload(wall_now=1.0)
    assert p["px4_firmware_version"] == "1.15.4"
    assert p["px4_git_sha"] == "99c40407ffd7ac18"
    assert p["px4_link_ok"] is True
    assert list(p["px4_params"].keys()) == list(pcp.CONTRACT_PARAMS)
    assert len(p["px4_params"]) == 24
    assert "UNRELATED" not in p["px4_params"] and "SDLOG_MODE" not in p["px4_params"]
    assert p["com_arm_odid"] == 1
    assert p["onboard_logger_ok"] is True
    assert p["onboard_disk_free_mb"] > 0
    assert st.missing_params() == []
    json.dumps(p, allow_nan=False)


def test_logger_not_ok_when_px4_logging_disabled_or_unknown(tmp_path):
    st = pcp.CompanionState(str(tmp_path), clock=Clock())
    assert st.payload()["onboard_logger_ok"] is False  # SDLOG_MODE unknown -> fail closed
    _feed_full(st, sdlog=-1)
    assert st.payload()["onboard_logger_ok"] is False


def test_logger_not_ok_when_dir_missing_or_disk_low(tmp_path, monkeypatch):
    st = pcp.CompanionState(str(tmp_path / "nope"), clock=Clock())
    _feed_full(st)
    assert st.payload()["onboard_logger_ok"] is False
    st2 = pcp.CompanionState(str(tmp_path), clock=Clock())
    _feed_full(st2)
    monkeypatch.setattr(pcp, "disk_free_mb", lambda p: 10.0)
    assert st2.payload()["onboard_logger_ok"] is False


def test_link_stale_nulls_firmware(tmp_path):
    clk = Clock()
    st = pcp.CompanionState(str(tmp_path), clock=clk)
    _feed_full(st)
    clk.t += pcp.LINK_STALE_S + 1
    p = st.payload()
    assert p["px4_link_ok"] is False
    assert p["px4_firmware_version"] is None and p["px4_git_sha"] is None


def test_odid_arm_status_freshness(tmp_path):
    clk = Clock()
    st = pcp.CompanionState(str(tmp_path), clock=clk)
    st.handle(Msg("OPEN_DRONE_ID_ARM_STATUS", status=1, error=b"No ODID basic ID\x00\x00"))
    p = st.payload()
    assert p["odid_mav_fresh"] is True and p["odid_mav_status_ok"] is False
    assert p["odid_mav_error"] == "No ODID basic ID"
    st.handle(Msg("OPEN_DRONE_ID_ARM_STATUS", status=0, error=""))
    assert st.payload()["odid_mav_status_ok"] is True
    clk.t += pcp.ODID_FRESH_S + 0.1
    p = st.payload()
    assert p["odid_mav_fresh"] is False and p["odid_mav_status_ok"] is False


class FakeMav:
    def __init__(self):
        self.cmds = []
        self.reads = []

    def command_long_send(self, *a):
        self.cmds.append(a)

    def param_request_read_send(self, sysid, comp, name, idx):
        self.reads.append((sysid, comp, name, idx))


class FakeConn:
    def __init__(self, msgs):
        self.mav = FakeMav()
        self.msgs = list(msgs)

    def recv_match(self, type=None, blocking=False, timeout=None):
        while self.msgs:
            m = self.msgs.pop(0)
            if m.get_type() in type:
                return m
        return None


def test_probe_requests_ignores_other_sysid_and_emits(tmp_path):
    out = []
    probe = pcp.Px4CompanionProbe("udpout:x", 2, str(tmp_path), out.append)
    v = (1 << 24) | (15 << 16) | (4 << 8) | 0xFF
    probe._conn = FakeConn([
        Msg("AUTOPILOT_VERSION", src=3, flight_sw_version=(9 << 24), flight_custom_version=[1] * 8),
        Msg("AUTOPILOT_VERSION", src=2, flight_sw_version=v, flight_custom_version=list(struct.pack("<Q", 0xABCDEF0123000000))),
        Msg("PARAM_VALUE", src=2, param_id="RTL_RETURN_ALT", param_value=30.0, param_type=9),
        Msg("HEARTBEAT", src=2),
    ])
    nr, npub = probe.poll_once(now=10.0, next_req=0.0, next_pub=100.0, timeout=0)
    # MAV_CMD_REQUEST_MESSAGE(148) to sysid 2 comp 1, never a HEARTBEAT
    assert probe._conn.mav.cmds[0][:5] == (2, 1, 512, 0, 148.0)
    assert len(probe._conn.mav.reads) == len(pcp.CONTRACT_PARAMS) + len(pcp.HEALTH_PARAMS)
    assert all(r[0] == 2 and r[3] == -1 for r in probe._conn.mav.reads)
    assert nr == 12.0  # incomplete -> fast retry
    assert len(out) == 1  # emitted on change before publish period
    assert out[0]["px4_firmware_version"] == "1.15.4"
    assert out[0]["px4_git_sha"] == "abcdef0123"
    assert out[0]["px4_params"] == {"RTL_RETURN_ALT": 30.0}
    # No change, before next_pub -> no emit; no request before next_req
    probe.poll_once(now=11.0, next_req=nr, next_pub=npub, timeout=0)
    assert len(out) == 1 and len(probe._conn.mav.cmds) == 1


def test_probe_sink_error_does_not_raise(tmp_path):
    def bad(_):
        raise RuntimeError("boom")

    probe = pcp.Px4CompanionProbe("udpout:x", 1, str(tmp_path), bad)
    probe._conn = FakeConn([])
    probe.poll_once(now=10.0, next_req=0.0, next_pub=0.0, timeout=0)


def test_write_json_atomic(tmp_path):
    p = tmp_path / "s" / "px4_companion_drone1.json"
    pcp.write_json_atomic(str(p), {"a": 1})
    assert json.loads(p.read_text()) == {"a": 1}
    assert not os.path.exists(str(p) + ".tmp")
