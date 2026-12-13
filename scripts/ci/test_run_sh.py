"""Simulation launcher script checks: flight_spooler uses MAVLink ULog resolution + crosscheck oracle, and PX4 SITL
waits for the uXRCE-DDS agent before starting or restarting uxrce_dds_client."""

import os
import socket
import stat
import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SIM_DIR = REPO / "config" / "sim"
RUN_SH = SIM_DIR / "scripts" / "run.sh"
SIM_UP = SIM_DIR / "scripts" / "sim_up.sh"
SIM_ENV = SIM_DIR / "scripts" / "sim_env.sh"


def _stub(path: Path, body: str) -> None:
    path.write_text("#!/bin/bash\n" + body + "\n", encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IEXEC)


def _write_sim_state(tmp_path: Path, **overrides: str) -> Path:
    home = tmp_path / "home"
    (home / ".config" / "droneos-sim" / "state").mkdir(parents=True, exist_ok=True)
    env = {
        "HOME": str(home),
        "PATH": os.environ["PATH"],
        "SIM_NAME": "t",
        "PX4_DIR": str(tmp_path / "px4"),
        **overrides,
    }
    cmd = f'. "{SIM_ENV}" && for v in $SIM_STATE_VARS; do printf "%s=%q\\n" "$v" "${{!v}}"; done'
    out = subprocess.run(["bash", "-c", cmd], env=env, capture_output=True, text=True, check=True).stdout
    (home / ".config" / "droneos-sim" / "state" / "t.env").write_text(out, encoding="utf-8")
    return home


def _spooler_case_block(text):
    in_spooler = False
    lines = []
    for ln in text.splitlines():
        if ln.strip().startswith("spooler)"):
            in_spooler = True
        if in_spooler:
            lines.append(ln)
            if ";;" in ln:
                break
    assert lines, "spooler) case missing from config/sim/scripts/run.sh"
    return "\n".join(lines)


def test_run_sh_spooler_uses_mavlink_with_crosscheck_and_no_ulog_dir():
    text = RUN_SH.read_text(encoding="utf-8")
    assert "--ulog-dir" not in text
    block = _spooler_case_block(text)
    assert "flight_spooler.py" in block
    assert "--mavlink" in block
    assert "--ulog-crosscheck-dir" in block
    r = subprocess.run(["bash", "-n", str(RUN_SH)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_sim_logs_like_the_x500_and_the_baseline_restarts_the_logger():
    """PX4's SITL rcS logs boot-until-disarm with profile 131 (~200 kB/s parked): an idle sim passed the spooler's
    256 MB ULog download cap in ~20 min. The sim uses PX4's hardware defaults instead (the X500 doesn't pin them), and
    the logger reads them only at start, so px4-baseline restarts it with the args rc.logging gives that mode."""
    params = dict(
        ln.split()[:2]
        for ln in (REPO / "config" / "sim" / "px4_params.txt").read_text(encoding="utf-8").splitlines()
        if ln.strip() and not ln.startswith("#")
    )
    assert params["SDLOG_MODE"] == "0" and params["SDLOG_PROFILE"] == "1"
    x500 = (REPO / "config" / "px4" / "x500_companion.params").read_text(encoding="utf-8")
    assert "SDLOG_" not in x500, "if the X500 pins logging, the sim must log the same way"
    text = RUN_SH.read_text(encoding="utf-8")
    block = text[text.index("  px4-baseline)"):text.index('[ "$n_fail" = 0 ] ;;')]
    assert 'restart_module logger "${log_args[@]}"' in block
    assert "log_args=(-b 1000 -t -p ekf2_timestamps)" in block


def test_sim_baseline_disables_px4_failure_injection_by_default():
    """PX4 POSIX SITL rcS sets param set-default SYS_FAILURE_EN 1 at boot so failure_injection_manager starts;
    px4_params.txt must reset the default to 0 (matching hardware) so failure injection is off unless a drill enables it."""
    params = dict(
        ln.split()[:2]
        for ln in (REPO / "config" / "sim" / "px4_params.txt").read_text(encoding="utf-8").splitlines()
        if ln.strip() and not ln.startswith("#")
    )
    assert params.get("SYS_FAILURE_EN") == "0"


def test_run_sh_px4_refuses_to_start_without_dds_agent_and_starts_with_listener(tmp_path):
    """Stock PX4 v1.18.0 closes unsubscribed fd 0 (dataman's request subscription in POSIX SITL) if uxrce_dds_client's
    initial setupSession fails before SendTopicsSubs::init(). run.sh px4 must refuse to launch ./bin/px4 unless UDP
    SIM_DDS_PORT has a listener."""
    px4_bin = tmp_path / "px4" / "build" / "px4_sitl_default" / "bin"
    px4_bin.mkdir(parents=True)
    marker = tmp_path / "px4_ran.txt"
    _stub(px4_bin / "px4", f'echo "$* port=$PX4_UXRCE_DDS_PORT" > "{marker}"')

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()

    home = _write_sim_state(tmp_path, SIM_DDS_PORT=str(port), SIM_AGENT_CONTAINER="micro_agent_service")
    env = {**os.environ, "HOME": str(home), "SIM_AGENT_WAIT_S": "1"}
    r = subprocess.run(["bash", str(RUN_SH), "px4", "t-1"], env=env, capture_output=True, text=True, timeout=15)
    assert r.returncode == 1
    assert f"no uXRCE-DDS agent on UDP {port}" in r.stderr
    assert "micro_agent_service" in r.stderr
    assert not marker.exists()

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as live_sock:
        live_sock.bind(("127.0.0.1", 0))
        live_port = live_sock.getsockname()[1]
        home = _write_sim_state(tmp_path, SIM_DDS_PORT=str(live_port))
        env = {**os.environ, "HOME": str(home), "SIM_AGENT_WAIT_S": "1"}
        r = subprocess.run(["bash", str(RUN_SH), "px4", "t-1"], env=env, capture_output=True, text=True, timeout=15)
    assert r.returncode == 0, r.stderr
    assert marker.read_text(encoding="utf-8").strip() == f"-i 0 port={live_port}"


def test_run_sh_px4_sees_the_dds_agent_without_iproute2(tmp_path):
    """Hosts and CI images without iproute2 have no `ss`: a listening agent must still be seen (and a socket merely
    aimed at the port must not count)."""
    px4_bin = tmp_path / "px4" / "build" / "px4_sitl_default" / "bin"
    px4_bin.mkdir(parents=True)
    marker = tmp_path / "px4_ran.txt"
    _stub(px4_bin / "px4", f'echo "$* port=$PX4_UXRCE_DDS_PORT" > "{marker}"')
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    _stub(stubs / "ss", "exit 127")

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        free_port = probe.getsockname()[1]
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as client:
        client.connect(("127.0.0.1", free_port))  # aimed at the port, not bound to it
        home = _write_sim_state(tmp_path, SIM_DDS_PORT=str(free_port))
        env = {**os.environ, "HOME": str(home), "SIM_AGENT_WAIT_S": "1", "PATH": f"{stubs}:{os.environ['PATH']}"}
        r = subprocess.run(["bash", str(RUN_SH), "px4", "t-1"], env=env, capture_output=True, text=True, timeout=15)
    assert r.returncode == 1
    assert not marker.exists()

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as live_sock:
        live_sock.bind(("127.0.0.1", 0))
        live_port = live_sock.getsockname()[1]
        home = _write_sim_state(tmp_path, SIM_DDS_PORT=str(live_port))
        env = {**os.environ, "HOME": str(home), "SIM_AGENT_WAIT_S": "1", "PATH": f"{stubs}:{os.environ['PATH']}"}
        r = subprocess.run(["bash", str(RUN_SH), "px4", "t-1"], env=env, capture_output=True, text=True, timeout=15)
    assert r.returncode == 0, r.stderr
    assert marker.read_text(encoding="utf-8").strip() == f"-i 0 port={live_port}"


def test_px4_baseline_only_restarts_uxrce_client_after_first_session_connected(tmp_path):
    """Stopping uxrce_dds_client while still disconnected in its initial handshake triggers SendTopicsSubs::reset() on
    zero-initialised fds (fd 0). px4-baseline must skip stop when disconnected and restart cleanly once connected."""
    px4_bin = tmp_path / "px4" / "build" / "px4_sitl_default" / "bin"
    px4_bin.mkdir(parents=True)
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    _stub(stubs / "systemd-cat", "exec cat")
    _stub(px4_bin / "px4-param", "exit 0")
    log_stopped = tmp_path / "logger_stopped"
    _stub(
        px4_bin / "px4-logger",
        f'if [ "$3" = stop ]; then touch "{log_stopped}"; exit 0; fi\n'
        f'if [ "$3" = status ] && [ -f "{log_stopped}" ]; then rm -f "{log_stopped}"; echo "not running"; exit 0; fi\n'
        'echo "INFO  [logger] Running"\n',
    )

    calls = tmp_path / "uxrce_calls.log"
    uxrce_stopped = tmp_path / "uxrce_stopped"
    mode_file = tmp_path / "uxrce_mode"
    _stub(
        px4_bin / "px4-uxrce_dds_client",
        f'echo "$*" >> "{calls}"\n'
        f'if [ "$3" = stop ]; then touch "{uxrce_stopped}"; exit 0; fi\n'
        f'if [ "$3" = status ] && [ -f "{uxrce_stopped}" ]; then rm -f "{uxrce_stopped}"; echo "not running"; exit 0; fi\n'
        f'echo "INFO  [uxrce_dds_client] Running, $(cat "{mode_file}")"\n',
    )

    home = _write_sim_state(tmp_path, SIM_DDS_PORT="8888")
    env = {
        **os.environ,
        "HOME": str(home),
        "PATH": f"{stubs}:{os.environ['PATH']}",
        "SIM_UXRCE_WAIT_S": "1",
    }

    mode_file.write_text("disconnected", encoding="utf-8")
    r = subprocess.run(["bash", str(RUN_SH), "px4-baseline", "t-1"], env=env, capture_output=True, text=True, timeout=30)
    assert r.returncode != 0
    assert "skipping restart" in r.stdout
    recorded = calls.read_text(encoding="utf-8").splitlines()
    assert not [c for c in recorded if " stop" in c], recorded

    calls.unlink()
    mode_file.write_text("connected", encoding="utf-8")
    r = subprocess.run(["bash", str(RUN_SH), "px4-baseline", "t-1"], env=env, capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stdout + r.stderr
    recorded = calls.read_text(encoding="utf-8").splitlines()
    assert any(" stop" in c for c in recorded) and any(" start " in c for c in recorded), recorded


def test_sim_up_starts_agent_container_before_px4_units(tmp_path):
    home = _write_sim_state(tmp_path, SIM_AGENT_CONTAINER="custom_agent")
    state_text = (home / ".config" / "droneos-sim" / "state" / "t.env").read_text(encoding="utf-8")
    assert "SIM_AGENT_CONTAINER=custom_agent" in state_text
    sim_up_text = SIM_UP.read_text(encoding="utf-8")
    assert sim_up_text.index('start "$SIM_AGENT_CONTAINER"') < sim_up_text.index("start $P-px4@$N-$d")
