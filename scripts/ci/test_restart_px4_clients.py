"""sim_up's container restart after PX4 restarts (config/sim/scripts/restart_px4_clients.sh): never start a stopped
dev project out of order, and don't churn PX4 registrations before PX4's DDS links are up."""

import os
import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SCRIPT = REPO / "config" / "sim" / "scripts" / "restart_px4_clients.sh"
SIM_UP = REPO / "config" / "sim" / "scripts" / "sim_up.sh"
WANT = ["sim_camera_node", "patrol_node", "patrol_node2", "object_detector_node"]


def _run(tmp_path, running, linked_after=0, drones=2, wait_s=10):
    """running: container names `docker ps` lists. The fake PX4 client reports payload rx > 0 from its
    linked_after-th status call on (per instance)."""
    log = tmp_path / "calls.log"
    docker = tmp_path / "docker"
    docker.write_text(
        "#!/bin/bash\n"
        f"echo \"docker $*\" >> {log}\n"
        f"[ \"$1\" = ps ] && printf '%s\\n' {' '.join(running) or ''}\n"
        "exit 0\n")
    px4 = tmp_path / "px4-uxrce_dds_client"
    px4.write_text(
        "#!/bin/bash\n"
        f"n=$(cat {tmp_path}/n_$2 2>/dev/null || echo 0); echo $((n + 1)) > {tmp_path}/n_$2\n"
        f"echo \"status $2\" >> {log}\n"
        "echo 'INFO  [uxrce_dds_client] Running, connected'\n"
        f"if [ $n -ge {linked_after} ]; then rx=2888; else rx=0; fi\n"
        "echo \"INFO  [uxrce_dds_client] Payload rx:          $rx B/s\"\n")
    for f in (docker, px4):
        f.chmod(0o755)
    env = {**os.environ, "DOCKER": str(docker), "RESTART_WAIT_S": str(wait_s)}
    r = subprocess.run(["bash", str(SCRIPT), str(tmp_path), "0", str(drones), "micro_agent_service", *WANT],
                       capture_output=True, text=True, env=env, timeout=60)
    calls = log.read_text().splitlines() if log.exists() else []
    return r, calls


def test_stopped_dev_project_is_not_started_out_of_order(tmp_path):
    # dev stopped: docker restart would start patrol and the detectors before micro_agent
    r, calls = _run(tmp_path, running=[])
    assert r.returncode == 0, r.stderr
    assert not [c for c in calls if c.startswith("docker restart")]


def test_nothing_restarts_while_the_agent_is_down(tmp_path):
    r, calls = _run(tmp_path, running=["patrol_node", "sim_camera_node"])
    assert r.returncode == 0 and "micro_agent_service not running" in r.stdout
    assert not [c for c in calls if c.startswith("docker restart")]


def test_running_containers_restart_once_every_px4_link_is_up(tmp_path):
    r, calls = _run(tmp_path, running=["micro_agent_service", "patrol_node", "patrol_node2", "sim_camera_node"],
                    linked_after=2)
    assert r.returncode == 0, r.stderr
    restarts = [i for i, c in enumerate(calls) if c.startswith("docker restart")]
    assert len(restarts) == 1
    # only the running ones (object_detector_node is stopped and stays stopped), in one restart
    assert calls[restarts[0]] == "docker restart sim_camera_node patrol_node patrol_node2"
    # after both PX4 instances showed data from the agent
    statuses = calls[:restarts[0]]
    assert statuses.count("status 0") >= 3 and statuses.count("status 1") >= 1
    assert not [c for c in calls[restarts[0] + 1:] if c.startswith("status")]


def test_no_restart_when_a_px4_link_never_comes_up(tmp_path):
    r, calls = _run(tmp_path, running=["micro_agent_service", "patrol_node"], linked_after=10 ** 6, wait_s=2)
    assert r.returncode == 1 and "no DDS link" in r.stderr
    assert not [c for c in calls if c.startswith("docker restart")]


def test_sim_up_restarts_through_the_script():
    text = SIM_UP.read_text(encoding="utf-8")
    assert "restart_px4_clients.sh" in text and "$SIM_RESTART_CONTAINERS" in text
    for f in (SCRIPT, SIM_UP):
        r = subprocess.run(["bash", "-n", str(f)], capture_output=True, text=True)
        assert r.returncode == 0, r.stderr
