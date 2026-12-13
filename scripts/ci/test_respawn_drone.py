"""config/sim/scripts/respawn_drone.sh against stub systemctl / gz / PX4 tools (no real sim, no real units)."""

import os
import stat
import subprocess
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SIM_DIR = REPO / "config" / "sim"
RESPAWN = SIM_DIR / "scripts" / "respawn_drone.sh"


def _stub(path, body):
    path.write_text("#!/bin/bash\n" + body + "\n")
    path.chmod(path.stat().st_mode | stat.S_IEXEC)


def _env_from_sim_env(tmp_path, **flags):
    """The state file exactly as sim_up.sh writes it (sim_env.sh + SIM_STATE_VARS), for SIM_NAME=t."""
    home = tmp_path / "home"
    (home / ".config" / "droneos-sim" / "state").mkdir(parents=True)
    env = {"HOME": str(home), "PATH": os.environ["PATH"], "SIM_NAME": "t", "PX4_DIR": str(tmp_path / "px4"), **flags}
    script = f'. "{SIM_DIR}/scripts/sim_env.sh" && for v in $SIM_STATE_VARS; do printf "%s=%q\\n" "$v" "${{!v}}"; done'
    out = subprocess.run(["bash", "-c", script], env=env, capture_output=True, text=True, check=True).stdout
    (home / ".config" / "droneos-sim" / "state" / "t.env").write_text(out)
    return home


def _run(tmp_path, home, listener="echo '    arming_state: 1'"):
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    px4_bin = tmp_path / "px4" / "build" / "px4_sitl_default" / "bin"
    px4_bin.mkdir(parents=True)
    calls = tmp_path / "calls.log"
    _stub(stubs / "systemctl", f'echo "systemctl $*" >> "{calls}"')
    _stub(stubs / "journalctl", "exit 0")
    _stub(stubs / "sleep", "exit 0")
    _stub(stubs / "gz", 'echo "Models:"; exit 0')
    _stub(px4_bin / "px4-listener", listener)
    env = {"HOME": str(home), "PATH": f"{stubs}:{os.environ['PATH']}"}
    t0 = time.monotonic()
    r = subprocess.run(["bash", str(RESPAWN), "1", "t"], env=env, capture_output=True, text=True, timeout=60)
    took = time.monotonic() - t0
    lines = calls.read_text().splitlines() if calls.exists() else []
    started = [ln for ln in lines if " start " in f" {ln} " or " restart " in f" {ln} "]
    return r, started, took


def test_respawn_starts_only_the_companions_the_sim_runs(tmp_path):
    """sim_up.sh leaves a companion off when SIM_<X>=0 (e.g. the geofence loader runs elsewhere); a respawn must not
    start it behind the operator's back, or two loaders / traffic bridges serve the same drone."""
    home = _env_from_sim_env(tmp_path, SIM_GEOFENCE="0", SIM_TRAFFIC="0")
    r, started, _ = _run(tmp_path, home)
    assert r.returncode == 0, r.stderr
    joined = "\n".join(started)
    assert "droneos-mavhub@t-1" in joined and "droneos-spooler@t-1" in joined
    assert "droneos-geofence@t-1" not in joined
    assert "droneos-traffic@t-1" not in joined


def test_respawn_starts_every_companion_by_default(tmp_path):
    home = _env_from_sim_env(tmp_path)
    r, started, _ = _run(tmp_path, home)
    assert r.returncode == 0, r.stderr
    joined = "\n".join(started)
    for unit in ("px4", "mavhub", "geofence", "spooler", "traffic", "home"):
        assert f"droneos-{unit}@t-1" in joined, joined


def test_respawn_restarts_the_home_publisher_only_when_the_sim_runs_it(tmp_path):
    """sim_up.sh starts the PX4 Home publisher (home@) with SIM_HOME=1; after a respawn PX4 sets a new Home, so the
    publisher must come back with it, and stay off when the sim was started with SIM_HOME=0."""
    r, started, _ = _run(tmp_path, _env_from_sim_env(tmp_path, SIM_HOME="1"))
    assert r.returncode == 0, r.stderr
    assert "droneos-home@t-1" in "\n".join(started)
    off = tmp_path / "off"
    off.mkdir()
    r, started, _ = _run(off, _env_from_sim_env(off, SIM_HOME="0"))
    assert r.returncode == 0, r.stderr
    assert "droneos-home@t-1" not in "\n".join(started)


def test_respawn_does_not_hang_on_a_stuck_px4_listener(tmp_path):
    """A wedged PX4 (the reason to respawn) can leave px4-listener blocked on its daemon socket."""
    home = _env_from_sim_env(tmp_path)
    r, started, took = _run(tmp_path, home, listener="exec /bin/sleep 30")
    assert took < 15, f"respawn blocked {took:.0f} s on px4-listener"
    assert r.returncode == 0, r.stderr
