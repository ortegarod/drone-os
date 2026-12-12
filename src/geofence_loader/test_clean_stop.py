"""SIGTERM (systemctl --user stop, docker stop) and SIGINT stop geofence_loader.py, home_publisher.py and mavlink_hub.py
with exit status 0 and no traceback. Runs each node as a subprocess; needs a sourced ROS 2 Humble + DroneOS install, skipped otherwise.

test_*_context_race: rclpy's signal handler shuts the context down from its own thread, so under load the executor
can build its wait set on an already invalid context (journal: "failed to initialize wait set: the given context is
not valid", exit status 1). RACE injects exactly that, deterministically, on the 3rd wait set of the process.
"""
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
RACE = """
import os, runpy, sys, rclpy, rclpy.executors as ex
real, n = ex._rclpy.WaitSet, [0]
def wait_set(*a):
    n[0] += 1
    if n[0] == 3:
        rclpy.get_default_context().shutdown()
    return real(*a)
ex._rclpy.WaitSet = wait_set
sys.argv = sys.argv[1:]
sys.path.insert(0, os.path.dirname(sys.argv[0]))
runpy.run_path(sys.argv[0], run_name="__main__")
"""

pytestmark = pytest.mark.skipif(
    subprocess.run([sys.executable, "-c", "import rclpy, px4_msgs.msg, std_srvs.srv, pymavlink"],
                   capture_output=True).returncode != 0,
    reason="needs a sourced ROS 2 Humble + DroneOS install (rclpy, px4_msgs, std_srvs) and pymavlink")


def _udp_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def run_node(argv, tmp_path, ready=None, sig=None, race=False):
    """Start the node, wait for its `ready` log line, send `sig`; returns (exit status, output)."""
    env = dict(os.environ, ROS_DOMAIN_ID=str(150 + os.getpid() % 80), ROS_LOCALHOST_ONLY="1", PYTHONUNBUFFERED="1")
    cmd = [sys.executable, "-u"] + (["-c", RACE] if race else []) + [str(a) for a in argv]
    log = tmp_path / "node.log"
    with open(log, "wb") as f:
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, cwd=tmp_path)
    try:
        if ready is not None:
            deadline = time.monotonic() + 30
            while ready not in log.read_text(errors="replace"):
                assert p.poll() is None, f"exited early ({p.returncode}):\n{log.read_text(errors='replace')}"
                assert time.monotonic() < deadline, f"not up in 30 s:\n{log.read_text(errors='replace')}"
                time.sleep(0.1)
            time.sleep(1.5)   # a few timer ticks
        if sig is not None:
            p.send_signal(sig)
        rc = p.wait(timeout=30)
    finally:
        if p.poll() is None:
            p.kill()
            p.wait()
    return rc, log.read_text(errors="replace")


def home_argv():
    return [HERE / "home_publisher.py", "--mavlink", f"udpin:127.0.0.1:{_udp_port()}", "--sysid", "1",
            "--px4-namespace", "/b4test/fmu/"]


def geofence_argv():
    return [HERE / "geofence_loader.py", "--drone", "b4test", "--mavlink", f"udpin:127.0.0.1:{_udp_port()}",
            "--sysid", "1"]


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGINT], ids=["SIGTERM", "SIGINT"])
def test_home_publisher_signal_exits_0(tmp_path, sig):
    rc, out = run_node(home_argv(), tmp_path, ready="home publisher on", sig=sig)
    assert rc == 0, out
    assert "Traceback" not in out, out


def test_home_publisher_context_race_exits_0(tmp_path):
    rc, out = run_node(home_argv(), tmp_path, race=True)
    assert rc == 0, out
    assert "Traceback" not in out, out


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGINT], ids=["SIGTERM", "SIGINT"])
def test_geofence_loader_signal_exits_0(tmp_path, sig):
    rc, out = run_node(geofence_argv(), tmp_path, ready="fence+rally ready", sig=sig)
    assert rc == 0, out
    assert "Traceback" not in out, out


def test_geofence_loader_context_race_exits_0(tmp_path):
    rc, out = run_node(geofence_argv(), tmp_path, race=True)
    assert rc == 0, out
    assert "Traceback" not in out, out


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGINT], ids=["SIGTERM", "SIGINT"])
def test_mavlink_hub_signal_exits_0(tmp_path, sig):
    """Not a ROS node: without its own SIGTERM handler it died of the signal (docker stop: exit 143)."""
    argv = [HERE / "mavlink_hub.py", "--upstream", f"udp:127.0.0.1:{_udp_port()}",
            "--listen", f"127.0.0.1:{_udp_port()}", "--peer", f"127.0.0.1:{_udp_port()}"]
    rc, out = run_node(argv, tmp_path, ready="mavlink_hub listening on", sig=sig)
    assert rc == 0, out
    assert "Traceback" not in out, out
