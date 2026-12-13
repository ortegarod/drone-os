"""Sim Home pads are far enough apart that the drones' onboard landing checks can't bring two drones together.

On a return, drone_landing flies to a standoff point look_h / tan(camera pitch) from the pad at look_h above its ground
(lz_logic.hpp beginPad), on the approach bearing or one of 8 compass bearings, so a drone can be anywhere in a disc of
that radius around its pad, at the same height as every other drone doing the same. look_h is at most RTL_DESCEND_ALT
plus the watcher's pause band (the pre-flight gate keeps the cruise floor at or below RTL_DESCEND_ALT). PX4 keeps
flying on its position estimate up to COM_POS_FS_EPH of horizontal error, so each disc grows by that much.
"""

import math
import re
from itertools import combinations
from pathlib import Path

import pytest

SIM = Path(__file__).resolve().parents[1]
REPO = SIM.parents[1]
LZ_LOGIC = REPO / "src" / "drone_landing" / "include" / "drone_landing" / "lz_logic.hpp"
LANDING_NODE = REPO / "src" / "drone_landing" / "src" / "landing_node.cpp"
MIN_GAP_M = 10.0
WORLD_ENVS = sorted((SIM / "worlds").glob("*.env")) + sorted((SIM / "worlds" / "local").glob("*.env"))


def _px4_param(name):
    for ln in (SIM / "px4_params.txt").read_text(encoding="utf-8").splitlines():
        parts = ln.split()
        if len(parts) >= 2 and parts[0] == name:
            return float(parts[1])
    raise AssertionError(f"{name} missing from config/sim/px4_params.txt")


def _cpp_default(path, pattern):
    m = re.search(pattern, path.read_text(encoding="utf-8"))
    assert m, f"{pattern} not found in {path.relative_to(REPO)}"
    return float(m.group(1))


def footprint_radius_m():
    descend = _px4_param("RTL_DESCEND_ALT")
    band = _cpp_default(LZ_LOGIC, r"double band_m\{([\d.]+)\}")
    pitch = _cpp_default(LANDING_NODE, r'declare_parameter<double>\("camera_pitch_deg", ([\d.]+)\)')
    eph = _px4_param("COM_POS_FS_EPH")
    return (descend + band) / math.tan(math.radians(pitch)) + eph


def pads_ne(env_path):
    """{drone: (north, east)} of each spawn pose in the gz world (ENU: x = east, y = north; empty = origin)."""
    env = {}
    for ln in env_path.read_text(encoding="utf-8").splitlines():
        m = re.match(r"\s*(POSE_\d)=['\"]?([^'\"#\s]*)", ln)
        if m:
            env[m.group(1)] = m.group(2)
    pads = {}
    for n in (1, 2, 3):
        x, y = list(map(float, env[f"POSE_{n}"].split(",")[:2])) if env.get(f"POSE_{n}") else [0.0, 0.0]
        pads[f"drone{n}"] = (y, x)
    return pads


def min_footprint_gap_m(pads, radius):
    return min((math.dist(pads[a], pads[b]) - 2 * radius, a, b) for a, b in combinations(sorted(pads), 2))


def test_footprint_radius_comes_from_the_config():
    # RTL_DESCEND_ALT 25 + band 3 at a 45 deg camera = 28 m standoff, + COM_POS_FS_EPH 5 m
    assert footprint_radius_m() == pytest.approx(33.0, abs=0.01)


@pytest.mark.parametrize("env_path", WORLD_ENVS, ids=lambda p: p.name)
def test_landing_check_footprints_stay_apart(env_path):
    gap, a, b = min_footprint_gap_m(pads_ne(env_path), footprint_radius_m())
    assert gap >= MIN_GAP_M, f"{env_path.name}: {a} and {b} landing-check footprints only {gap:.1f} m apart"


def test_the_old_layout_fails():
    old = {"drone1": (0.0, 0.0), "drone2": (-4.0, 0.0), "drone3": (0.0, 4.0)}
    assert min_footprint_gap_m(old, footprint_radius_m())[0] < MIN_GAP_M
