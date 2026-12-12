"""SIGTERM (docker stop / systemctl stop) and SIGINT stop lz_assessor.py and camera_object_detector.py with exit
status 0 and no traceback. Runs each node as a subprocess; needs a sourced ROS 2 Humble + DroneOS install (the camera
detector: tflite_runtime or TensorFlow and the CPU model in <repo>/models), skipped otherwise.

test_*_context_race: rclpy's signal handler shuts the context down from its own thread, so under load the executor
can build its wait set on an already invalid context (journal: "failed to initialize wait set: the given context is
not valid", exit status 1). RACE injects exactly that, deterministically, on the 3rd wait set of the process.
"""
import os
import signal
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

MODELS = HERE.parent.parent / "models"
CPU_MODEL = MODELS / "ssd_mobilenet_v2_coco_quant_postprocess.tflite"


def _imports(mods):
    return subprocess.run([sys.executable, "-c", f"import {mods}"], capture_output=True).returncode == 0


needs_lz = pytest.mark.skipif(not _imports("rclpy, drone_interfaces.msg"),
                              reason="needs a sourced ROS 2 Humble + DroneOS install (rclpy, drone_interfaces)")
needs_detector = pytest.mark.skipif(
    not CPU_MODEL.exists() or not (_imports("rclpy, visualization_msgs.msg, tflite_runtime")
                                   or _imports("rclpy, visualization_msgs.msg, tensorflow")),
    reason=f"needs a sourced ROS 2 Humble, tflite_runtime or TensorFlow, and {CPU_MODEL}")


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



def lz_argv():
    return [HERE / "lz_assessor.py", "--ros-args", "-p", "drone_name:=b4test"]


@needs_lz
@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGINT], ids=["SIGTERM", "SIGINT"])
def test_lz_assessor_signal_exits_0(tmp_path, sig):
    rc, out = run_node(lz_argv(), tmp_path, ready="/b4test/lz_assessment", sig=sig)
    assert rc == 0, out
    assert "Traceback" not in out, out


@needs_lz
def test_lz_assessor_context_race_exits_0(tmp_path):
    rc, out = run_node(lz_argv(), tmp_path, race=True)
    assert rc == 0, out
    assert "Traceback" not in out, out


def detector_argv():
    return [HERE / "camera_object_detector.py", "--ros-args", "-p", "drone_name:=b4test", "-p", "use_edgetpu:=false",
            "-p", f"model_cpu:={CPU_MODEL}", "-p", f"labels_path:={MODELS / 'coco_labels.txt'}"]


@needs_detector
@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGINT], ids=["SIGTERM", "SIGINT"])
def test_camera_object_detector_signal_exits_0(tmp_path, sig):
    rc, out = run_node(detector_argv(), tmp_path, ready="-> /b4test/detections", sig=sig)
    assert rc == 0, out
    assert "Traceback" not in out, out


@needs_detector
def test_camera_object_detector_context_race_exits_0(tmp_path):
    rc, out = run_node(detector_argv(), tmp_path, race=True)
    assert rc == 0, out
    assert "Traceback" not in out, out
