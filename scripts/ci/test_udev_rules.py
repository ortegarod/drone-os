"""The PX4 udev rules file and the script that installs it on the companion."""

import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
RULES = REPO / "config" / "udev" / "99-droneos-px4.rules"
SCRIPT = REPO / "scripts" / "hw" / "write_udev_rules.sh"

# Synthetic adapters: by-path ids and serials are made up.
ADAPTERS = {
    "ttyUSB0": "ID_PATH=platform-xhci-hcd.0-usb-0:1:1.0\nID_VENDOR_ID=0403\nID_MODEL_ID=6015\nID_SERIAL_SHORT=TESTA001\n",
    "ttyUSB1": "ID_PATH=platform-xhci-hcd.1-usb-0:2:1.0\nID_VENDOR_ID=0403\nID_MODEL_ID=6015\nID_SERIAL_SHORT=TESTB002\n",
    "ttyUSB2": "ID_PATH=platform-xhci-hcd.1-usb-0:3:1.0\nID_VENDOR_ID=10c4\nID_MODEL_ID=ea60\nID_SERIAL_SHORT=0001\n",
}


def active_lines(text):
    return [ln for ln in text.splitlines() if ln.strip() and not ln.lstrip().startswith("#")]


def test_rules_file_has_px4_usb_ids_and_only_placeholders_for_the_uarts():
    lines = active_lines(RULES.read_text())
    usb = sorted(re.search(r'idProduct}=="(\w+)"', ln).group(1) for ln in lines if 'SYMLINK+="px4-usb"' in ln)
    assert usb == ["0035", "0038"]
    assert all('ATTRS{idVendor}=="3185"' in ln for ln in lines)
    # TELEM links are unit-specific: only commented examples in the repo
    assert not any("px4-dds" in ln or "px4-mavlink" in ln for ln in lines)
    text = RULES.read_text()
    assert 'SYMLINK+="px4-dds"' in text and 'SYMLINK+="px4-mavlink"' in text
    assert "pixhawk" not in text and ("26" + "ac") not in text
    assert text.endswith("\n")
    assert sorted(p.name for p in RULES.parent.glob("*px4*")) == [RULES.name]


@pytest.fixture
def env(tmp_path):
    devdir = tmp_path / "dev"
    devdir.mkdir()
    for name in [*ADAPTERS, "ttyAMA2", "ttyAMA3"]:
        (devdir / name).write_text("")
    props = tmp_path / "props"
    props.mkdir()
    for name, text in ADAPTERS.items():
        (props / name).write_text(text)
    calls = tmp_path / "udevadm.calls"
    fake = tmp_path / "udevadm"
    fake.write_text(
        "#!/bin/sh\n"
        f'echo "$*" >> "{calls}"\n'
        'if [ "$1" = info ]; then\n'
        '  for a in "$@"; do case "$a" in --name=*) n="${a#--name=}";; esac; done\n'
        f'  cat "{props}/$(basename "$n")" 2>/dev/null || exit 1\n'
        "fi\n"
    )
    fake.chmod(0o755)
    rules_dir = tmp_path / "rules.d"
    return {
        "dev": devdir,
        "rules_dir": rules_dir,
        "calls": calls,
        "env": {"PATH": "/usr/bin:/bin", "UDEVADM": str(fake), "DRONEOS_UDEV_RULES_DIR": str(rules_dir),
                "DRONEOS_DEV_DIR": str(devdir)},
    }


def run(env, *args, stdin=""):
    return subprocess.run(["bash", str(SCRIPT), *args], env=env["env"], input=stdin, capture_output=True, text=True)


def test_writes_path_rules_idempotently_and_reloads(env):
    r = run(env, "--dds", str(env["dev"] / "ttyUSB0"), "--mavlink", str(env["dev"] / "ttyUSB1"))
    assert r.returncode == 0, r.stderr
    out = env["rules_dir"] / "99-droneos-px4.rules"
    text = out.read_text()
    assert text.startswith("# Written by scripts/hw/write_udev_rules.sh")
    assert RULES.read_text() in text  # px4-usb rules carried over unchanged
    lines = active_lines(text)
    assert 'SUBSYSTEM=="tty", ENV{ID_PATH}=="platform-xhci-hcd.0-usb-0:1:1.0", SYMLINK+="px4-dds", GROUP="dialout", MODE="0660"' in lines
    assert 'SUBSYSTEM=="tty", ENV{ID_PATH}=="platform-xhci-hcd.1-usb-0:2:1.0", SYMLINK+="px4-mavlink", GROUP="dialout", MODE="0660"' in lines
    calls = env["calls"].read_text()
    assert "control --reload-rules" in calls and "trigger --subsystem-match=tty --action=add" in calls

    r2 = run(env, "--dds", str(env["dev"] / "ttyUSB0"), "--mavlink", str(env["dev"] / "ttyUSB1"), "--no-reload")
    assert r2.returncode == 0 and "unchanged" in r2.stdout
    assert out.read_text() == text


def test_serial_match_and_factory_default_serial_refused(env):
    r = run(env, "--match", "serial", "--dds", str(env["dev"] / "ttyUSB0"), "--mavlink", str(env["dev"] / "ttyUSB1"),
            "--no-reload")
    assert r.returncode == 0, r.stderr
    text = (env["rules_dir"] / "99-droneos-px4.rules").read_text()
    assert 'ENV{ID_VENDOR_ID}=="0403", ENV{ID_MODEL_ID}=="6015", ENV{ID_SERIAL_SHORT}=="TESTA001", SYMLINK+="px4-dds"' in text

    r = run(env, "--match", "serial", "--dds", str(env["dev"] / "ttyUSB2"), "--mavlink", str(env["dev"] / "ttyUSB1"),
            "--no-reload")
    assert r.returncode != 0 and "factory default" in r.stderr


def test_pi_uarts_same_device_and_missing_args(env):
    r = run(env, "--dds", str(env["dev"] / "ttyAMA2"), "--mavlink", str(env["dev"] / "ttyAMA3"), "--no-reload")
    assert r.returncode == 0, r.stderr
    text = (env["rules_dir"] / "99-droneos-px4.rules").read_text()
    assert 'SUBSYSTEM=="tty", KERNEL=="ttyAMA2", SYMLINK+="px4-dds"' in text
    assert 'SUBSYSTEM=="tty", KERNEL=="ttyAMA3", SYMLINK+="px4-mavlink"' in text

    r = run(env, "--dds", str(env["dev"] / "ttyUSB0"), "--mavlink", str(env["dev"] / "ttyUSB0"), "--no-reload")
    assert r.returncode != 0 and "same device" in r.stderr
    r = run(env, "--dds", str(env["dev"] / "ttyUSB0"), "--no-reload")
    assert r.returncode != 0 and "both" in r.stderr


def test_old_pixhawk_rules_removed_only_when_confirmed(env):
    env["rules_dir"].mkdir()
    old = env["rules_dir"] / "99-old.rules"
    old.write_text('SUBSYSTEM=="tty", SYMLINK+="pixhawk-' + 'telem2"\n')
    keep = env["rules_dir"] / "99-other.rules"
    keep.write_text('SUBSYSTEM=="usb", SYMLINK+="something"\n')
    args = ("--dds", str(env["dev"] / "ttyUSB0"), "--mavlink", str(env["dev"] / "ttyUSB1"), "--no-reload")
    r = run(env, *args, stdin="n\n")
    assert r.returncode == 0 and old.exists() and "kept" in r.stdout
    r = run(env, *args, stdin="y\n")
    assert r.returncode == 0 and not old.exists()
    assert keep.exists()


def test_lists_devices_without_arguments(env):
    r = run(env)
    assert r.returncode == 0 and "ttyAMA2" in r.stdout
    assert not env["rules_dir"].exists()


@pytest.mark.skipif(shutil.which("shellcheck") is None, reason="shellcheck not installed")
def test_script_is_shellcheck_clean():
    r = subprocess.run(["shellcheck", str(SCRIPT)], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout
