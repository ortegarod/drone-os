import ast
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
    assert pcp.decode_flight_sw_version((1 << 24) | (18 << 16) | (0 << 8) | 0xFF) == "1.18.0"
    assert pcp.decode_flight_sw_version(0) is None
    assert pcp.decode_flight_sw_version("x") is None


def test_decode_git_sha_full_and_vendor_zeroed():
    sha = 0x99C40407FFD7AC18
    # v1.18 mavlink_main.cpp:1342-1347: top 5 bytes are the git hash, low 3 bytes are vendor version
    assert pcp.decode_git_sha(list(struct.pack("<Q", sha))) == "99c40407ff"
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


def _feed_full(state, odid_param=0, sdlog=0, sdlog_backend=3):
    v = (1 << 24) | (18 << 16) | (0 << 8) | 0xFF
    state.handle(Msg("AUTOPILOT_VERSION", flight_sw_version=v, flight_custom_version=list(struct.pack("<Q", 0x99C40407FFD7AC18))))
    for name in pcp.CONTRACT_PARAMS:
        if name == "COM_ARM_ODID":
            state.handle(Msg("PARAM_VALUE", param_id=name, param_value=_int_as_float(odid_param), param_type=6))
        else:
            state.handle(Msg("PARAM_VALUE", param_id=name, param_value=1.5, param_type=9))
    state.handle(Msg("PARAM_VALUE", param_id="SDLOG_MODE", param_value=_int_as_float(sdlog), param_type=6))
    state.handle(Msg("PARAM_VALUE", param_id="SDLOG_BACKEND", param_value=_int_as_float(sdlog_backend), param_type=6))


def test_payload_full_contract(tmp_path):
    clk = Clock()
    st = pcp.CompanionState(str(tmp_path), clock=clk)
    _feed_full(st, odid_param=1)
    st.handle(Msg("PARAM_VALUE", param_id="UNRELATED", param_value=1.0, param_type=9))
    p = st.payload(wall_now=1.0)
    assert p["px4_firmware_version"] == "1.18.0"
    assert p["px4_git_sha"] == "99c40407ff"
    assert p["px4_link_ok"] is True
    assert list(p["px4_params"].keys()) == list(pcp.CONTRACT_PARAMS)
    assert len(p["px4_params"]) == len(pcp.CONTRACT_PARAMS)
    assert "UXRCE_DDS_PTCFG" in p["px4_params"] and "CBRK_USB_CHK" in p["px4_params"]
    assert "UNRELATED" not in p["px4_params"] and "SDLOG_MODE" not in p["px4_params"]
    assert "SDLOG_BACKEND" not in p["px4_params"] and p["px4_sdlog_backend"] == 3
    assert p["com_arm_odid"] == 1
    assert p["onboard_logger_ok"] is True
    assert p["onboard_disk_free_mb"] > 0
    assert st.missing_params() == []
    json.dumps(p, allow_nan=False)


def test_logger_not_ok_when_px4_logging_disabled_or_unknown(tmp_path):
    st = pcp.CompanionState(str(tmp_path), clock=Clock())
    assert st.payload()["onboard_logger_ok"] is False  # SDLOG_BACKEND unknown -> fail closed
    # PX4 v1.18 disables logging with SDLOG_BACKEND=0 (SDLOG_MODE=-1 no longer exists); MAVLink-only (2) writes no
    # .ulg to the SD card, so there is nothing to download.
    for backend in (0, 2):
        _feed_full(st, sdlog_backend=backend)
        p = st.payload()
        assert p["onboard_logger_ok"] is False and "SDLOG_BACKEND" in p["onboard_logger_reason"]
    for backend in (1, 3):
        _feed_full(st, sdlog_backend=backend)
        assert st.payload()["onboard_logger_ok"] is True
    # SDLOG_MODE alone no longer decides: any logging mode with the SD backend on is a running logger.
    _feed_full(st, sdlog=2, sdlog_backend=1)
    assert st.payload()["onboard_logger_ok"] is True


def test_logger_unknown_without_sdlog_backend(tmp_path):
    st = pcp.CompanionState(str(tmp_path), clock=Clock())
    _feed_full(st)
    st.health_params.pop("SDLOG_BACKEND")
    p = st.payload()
    assert p["onboard_logger_ok"] is False and p["onboard_logger_reason"] == "PX4 SDLOG_BACKEND unknown"
    assert "SDLOG_BACKEND" in st.missing_params()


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
    v = (1 << 24) | (18 << 16) | (0 << 8) | 0xFF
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
    assert out[0]["px4_firmware_version"] == "1.18.0"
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


def test_stale_link_nulls_params_and_logger_and_reconnect_rereads_params(tmp_path):
    clk = Clock(100.0)
    out = []
    probe = pcp.Px4CompanionProbe("udpout:x", 1, str(tmp_path), out.append)
    probe.state.clock = clk
    _feed_full(probe.state, odid_param=1, sdlog=0)

    fresh = probe.state.payload(wall_now=100.0)
    assert fresh["px4_link_ok"] is True
    assert fresh["onboard_logger_ok"] is True
    assert fresh["com_arm_odid"] == 1
    assert fresh["px4_sdlog_mode"] == 0
    assert len(fresh["px4_params"]) == len(pcp.CONTRACT_PARAMS)

    # Advance past LINK_STALE_S -> poll_once immediately emits stale state even before next_pub!
    clk.t += pcp.LINK_STALE_S + 1.0
    probe._conn = FakeConn([])
    probe.poll_once(now=clk.t, next_req=999.0, next_pub=999.0, timeout=0)
    stale = out[-1]
    assert stale["px4_link_ok"] is False
    assert stale["px4_firmware_version"] is None
    assert stale["px4_git_sha"] is None
    assert stale["px4_params"] is None
    assert stale["com_arm_odid"] is None
    assert stale["px4_sdlog_mode"] is None
    assert stale["onboard_logger_ok"] is False
    assert isinstance(stale.get("onboard_logger_reason"), str) and stale["onboard_logger_reason"]

    # Reconnect after PX4 reboot: cached params from previous boot must be cleared and re-requested
    v = (1 << 24) | (18 << 16) | (0 << 8) | 0xFF
    probe._conn = FakeConn([
        Msg("AUTOPILOT_VERSION", src=1, flight_sw_version=v, flight_custom_version=list(struct.pack("<Q", 0x99C40407FF000000))),
        Msg("PARAM_VALUE", src=1, param_id="RTL_RETURN_ALT", param_value=45.0, param_type=9),
    ])
    nr, _ = probe.poll_once(now=clk.t, next_req=0.0, next_pub=999.0, timeout=0)
    assert len(probe._conn.mav.reads) == len(pcp.CONTRACT_PARAMS) + len(pcp.HEALTH_PARAMS)
    assert nr == clk.t + 2.0  # still missing contract params + SDLOG_MODE/SDLOG_BACKEND -> fast retry
    reconnected = out[-1]
    assert reconnected["px4_link_ok"] is True
    assert reconnected["px4_params"] == {"RTL_RETURN_ALT": 45.0}
    assert reconnected["com_arm_odid"] is None
    assert reconnected["px4_sdlog_mode"] is None
    assert reconnected["onboard_logger_ok"] is False


def test_decode_git_sha_strips_nonzero_vendor_version():
    # v1.18 mavlink_main.cpp:1342-1347: top 5 bytes = git hash, low 3 bytes = vendor version
    custom = struct.pack("<Q", (0x99C40407FF << 24) | 0x010203)
    assert pcp.decode_git_sha(custom) == "99c40407ff"
    assert pcp.decode_git_sha(list(custom)) == "99c40407ff"
    assert pcp.decode_git_sha(struct.pack("<Q", 0x0000000000010203)) is None


def test_contract_params_covers_all_bvlos_release_pinned_params():
    release_path = Path(__file__).resolve().parents[2] / "config" / "bvlos_release.json"
    pinned = json.loads(release_path.read_text(encoding="utf-8"))["px4_params"]
    missing = sorted(set(pinned) - set(pcp.CONTRACT_PARAMS))
    assert not missing, f"CONTRACT_PARAMS missing pinned BVLOS params: {missing}"
    # Guard the assertion itself: an unprobed pinned key would be flagged
    drift_check = sorted(set({**pinned, "UNPROBED_TEST_PARAM": 1}) - set(pcp.CONTRACT_PARAMS))
    assert drift_check == ["UNPROBED_TEST_PARAM"]
    assert pinned["EKF2_BARO_NOISE"] == 3.5


def test_contract_params_includes_fence_margin_motion_limits(tmp_path):
    expected = (
        "MPC_XY_VEL_MAX",
        "MPC_ACC_HOR",
        "MPC_JERK_AUTO",
        "MPC_Z_VEL_MAX_UP",
        "MPC_ACC_DOWN_MAX",
        "NAV_TRAFF_AVOID",
        "NAV_TRAFF_A_HOR",
        "NAV_TRAFF_A_VER",
        "NAV_TRAFF_COLL_T",
        "SENS_BARO_QNH",
        "UXRCE_DDS_PTCFG",
        "CBRK_USB_CHK",
        "RTL_DESCEND_ALT",
        "RTL_LAND_DELAY",
    )
    assert len(pcp.CONTRACT_PARAMS) == 44
    for name in expected:
        assert name in pcp.CONTRACT_PARAMS
    st = pcp.CompanionState(str(tmp_path), clock=Clock())
    st.handle(Msg("PARAM_VALUE", param_id="RTL_TYPE", param_value=_int_as_float(0), param_type=6))
    st.handle(Msg("PARAM_VALUE", param_id="MPC_XY_VEL_MAX", param_value=8.0, param_type=9))
    assert st.payload()["px4_params"] == {"MPC_XY_VEL_MAX": 8.0, "RTL_TYPE": 0}


def test_contract_params_has_no_param_removed_in_px4_v1_18():
    # PX4 v1.18 never answers a PARAM_REQUEST_READ for these, so the contract would never complete.
    for name in ("GF_PREDICT", "COM_POSCTL_NAVL", "COM_POS_FS_DELAY", "COM_FLTT_LOW_ACT"):
        assert name not in pcp.CONTRACT_PARAMS and name not in pcp.HEALTH_PARAMS, name
    assert "COM_DLL_EXCEPT" in pcp.CONTRACT_PARAMS


def test_cmake_git_version_tracks_commits_and_dirty_tree(tmp_path):
    import subprocess

    script = Path(__file__).resolve().parents[2] / "src" / "drone_core" / "cmake" / "GenerateGitVersion.cmake"
    assert script.is_file()
    ws = tmp_path / "ws"
    dc_src = ws / "src" / "drone_core"
    (ws / "fleet_api").mkdir(parents=True)
    dc_src.mkdir(parents=True)
    tracked = dc_src / "tracked.cpp"
    tracked.write_text("int x = 1;\n", encoding="utf-8")
    out_hdr = tmp_path / "build" / "drone_core_version.hpp"

    def git(*args):
        return subprocess.check_output(["git", *args], cwd=ws, text=True).strip()

    def run_gen(override=""):
        subprocess.check_call([
            "cmake",
            f"-DSRC_DIR={dc_src}",
            f"-DOUT_FILE={out_hdr}",
            f"-DOVERRIDE_SHA={override}",
            "-P",
            str(script),
        ])
        line = [ln for ln in out_hdr.read_text(encoding="utf-8").splitlines() if ln.startswith("#define DRONE_CORE_GIT_SHA ")][0]
        return line.split('"')[1]

    git("init", "-q")
    git("config", "user.email", "build@test.local")
    git("config", "user.name", "build")
    git("add", ".")
    git("commit", "-q", "-m", "initial")
    sha1 = git("rev-parse", "--short=12", "HEAD")
    assert run_gen() == sha1

    # Untracked file must NOT mark tree dirty
    (ws / "untracked_notes.txt").write_text("scratch\n", encoding="utf-8")
    assert run_gen() == sha1

    # New commit updates header on incremental build
    tracked.write_text("int x = 2;\n", encoding="utf-8")
    git("add", "src/drone_core/tracked.cpp")
    git("commit", "-q", "-m", "second")
    sha2 = git("rev-parse", "--short=12", "HEAD")
    assert sha2 != sha1
    assert run_gen() == sha2

    # Uncommitted tracked modification appends -dirty
    tracked.write_text("int x = 3;\n", encoding="utf-8")
    assert run_gen() == f"{sha2}-dirty"

    # Explicit override (used in prod image builds) wins verbatim
    assert run_gen(override="abcdef012345") == "abcdef012345"


def test_cmake_git_version_container_mount_boundary(tmp_path):
    import shutil
    import subprocess

    script = Path(__file__).resolve().parents[2] / "src" / "drone_core" / "cmake" / "GenerateGitVersion.cmake"
    ws = (tmp_path / "ws").resolve()
    dc_src = ws / "src" / "drone_core"
    fleet_dir = ws / "fleet_api"
    build_dir = ws / "build" / "drone_core"
    dc_src.mkdir(parents=True)
    fleet_dir.mkdir(parents=True)
    build_dir.mkdir(parents=True)

    tracked_src = dc_src / "tracked.cpp"
    tracked_src.write_text("int x = 1;\n", encoding="utf-8")
    tracked_outside = ws / "README.md"
    tracked_outside.write_text("root doc\n", encoding="utf-8")
    (fleet_dir / "service.py").write_text("x = 1\n", encoding="utf-8")
    out_hdr = build_dir / "generated_include" / "drone_core_version.hpp"

    def git(*args):
        return subprocess.check_output(["git", *args], cwd=ws, text=True).strip()

    git("init", "-q")
    git("config", "user.email", "build@test.local")
    git("config", "user.name", "build")
    git("add", ".")
    git("commit", "-q", "-m", "initial")
    sha = git("rev-parse", "--short=12", "HEAD")

    # Simulate container layout: fleet_api/ and root-level files are not mounted,
    # and git discovery from src/drone_core stops at the mount boundary.
    shutil.rmtree(fleet_dir)
    tracked_outside.unlink()
    assert not fleet_dir.exists() and not tracked_outside.exists()

    env = {**os.environ, "GIT_CEILING_DIRECTORIES": str(ws)}
    probe = subprocess.run(
        ["git", "-C", str(dc_src), "rev-parse", "--short=12", "HEAD"],
        env=env,
        capture_output=True,
        text=True,
    )
    assert probe.returncode != 0

    def run_gen(override=""):
        subprocess.check_call(
            [
                "cmake",
                f"-DSRC_DIR={dc_src}",
                f"-DOUT_FILE={out_hdr}",
                f"-DOVERRIDE_SHA={override}",
                "-P",
                str(script),
            ],
            cwd=build_dir,
            env=env,
        )
        line = [
            ln
            for ln in out_hdr.read_text(encoding="utf-8").splitlines()
            if ln.startswith("#define DRONE_CORE_GIT_SHA ")
        ][0]
        return line.split('"')[1]

    # Missing tracked files outside src/ when fleet_api/ is absent must NOT mark dirty
    assert run_gen() == sha

    # Modifying a tracked file under src/ must mark dirty
    tracked_src.write_text("int x = 2;\n", encoding="utf-8")
    assert run_gen() == f"{sha}-dirty"

    # Restoring src/ returns to clean SHA even with outside files still missing
    tracked_src.write_text("int x = 1;\n", encoding="utf-8")
    assert run_gen() == sha


def test_contract_params_include_rc_battery_flight_time():
    for name in ("COM_RC_IN_MODE", "NAV_RCL_ACT", "COM_RCL_EXCEPT", "COM_DISARM_LAND", "BAT_LOW_THR", "BAT_CRIT_THR",
                 "BAT_EMERGEN_THR", "COM_FLT_TIME_MAX", "MPC_XY_CRUISE"):
        assert name in pcp.CONTRACT_PARAMS, name
    assert len(set(pcp.CONTRACT_PARAMS)) == len(pcp.CONTRACT_PARAMS)


def test_reports_mavlink_rx_age(tmp_path):
    clk = Clock(200.0)
    out = []
    probe = pcp.Px4CompanionProbe("udpout:127.0.0.1:14550", 1, str(tmp_path), out.append)
    probe.state.clock = clk

    # Before any packet from PX4, mavlink_rx_age_s is None
    assert probe.state.payload(wall_now=200.0)["mavlink_rx_age_s"] is None

    # Ignore non-target sysid and non-autopilot HEARTBEAT (MAV_AUTOPILOT_INVALID == 8)
    probe._conn = FakeConn([
        Msg("HEARTBEAT", src=2, autopilot=12),
        Msg("HEARTBEAT", src=1, autopilot=8),
    ])
    probe.poll_once(now=clk.t, next_req=999.0, next_pub=0.0, timeout=0)
    assert out[-1]["mavlink_rx_age_s"] is None

    # PX4 HEARTBEAT updates mavlink_rx_age_s and triggers immediate fresh emission
    clk.t = 201.0
    probe._conn = FakeConn([Msg("HEARTBEAT", src=1, autopilot=12)])
    probe.poll_once(now=clk.t, next_req=999.0, next_pub=999.0, timeout=0)
    assert out[-1]["mavlink_rx_age_s"] == 0.0

    # Within 5 s silence, age grows without spamming extra emissions before next_pub
    emit_count = len(out)
    clk.t = 204.2
    probe._conn = FakeConn([])
    probe.poll_once(now=clk.t, next_req=999.0, next_pub=999.0, timeout=0)
    assert len(out) == emit_count
    assert probe.state.payload(wall_now=clk.t)["mavlink_rx_age_s"] == 3.2

    # Crossing > 5 s silence immediately emits stale mavlink_rx_age_s even before next_pub
    clk.t = 206.3
    probe._conn = FakeConn([])
    probe.poll_once(now=clk.t, next_req=999.0, next_pub=999.0, timeout=0)
    assert len(out) == emit_count + 1
    assert out[-1]["mavlink_rx_age_s"] == 5.3

    # Reconnect HEARTBEAT immediately emits fresh mavlink_rx_age_s=0.0
    clk.t = 207.0
    probe._conn = FakeConn([Msg("HEARTBEAT", src=1, autopilot=12)])
    probe.poll_once(now=clk.t, next_req=999.0, next_pub=999.0, timeout=0)
    assert len(out) == emit_count + 2
    assert out[-1]["mavlink_rx_age_s"] == 0.0
