"""Simulation launcher script checks: flight_spooler uses MAVLink ULog resolution + crosscheck oracle."""

import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
RUN_SH = REPO / "config" / "sim" / "scripts" / "run.sh"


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
