import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import home_publisher as hp


def _yaw_quat(yaw):
    """matrix::Quatf(matrix::Eulerf(0, 0, yaw)) as PX4 HOME_POSITION.hpp:78 sends it (roll = pitch = 0 on a level pad)."""
    return [math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)]


def _home_msg(lat_e7=473977420, lon_e7=85455940, alt_mm=488123, x=1.5, y=-2.25, z=-0.5, yaw=0.3):
    return {"latitude": lat_e7, "longitude": lon_e7, "altitude": alt_mm, "x": x, "y": y, "z": z, "q": _yaw_quat(yaw)}


def test_mapping_converts_dege7_mm_and_quaternion():
    h = hp.home_from_mavlink(_home_msg())
    assert h["lat"] == pytest.approx(47.397742, abs=1e-9)
    assert h["lon"] == pytest.approx(8.545594, abs=1e-9)
    assert h["alt"] == pytest.approx(488.123, abs=1e-9)
    assert (h["x"], h["y"], h["z"]) == (1.5, -2.25, -0.5)
    assert h["yaw"] == pytest.approx(0.3, abs=1e-6)


@pytest.mark.parametrize("yaw", [0.0, 1.2, -2.0, math.pi - 1e-3, -math.pi + 1e-3])
def test_quat_to_yaw_round_trips(yaw):
    assert hp.quat_to_yaw(_yaw_quat(yaw)) == pytest.approx(yaw, abs=1e-6)


def test_quat_to_yaw_identity_is_north():
    assert hp.quat_to_yaw([1.0, 0.0, 0.0, 0.0]) == 0.0


def test_mapping_accepts_pymavlink_style_object():
    class M:
        pass
    m = M()
    for k, v in _home_msg(lat_e7=-338688000, lon_e7=1512093000).items():
        setattr(m, k, v)
    h = hp.home_from_mavlink(m)
    assert h["lat"] == pytest.approx(-33.8688, abs=1e-9)
    assert h["lon"] == pytest.approx(151.2093, abs=1e-9)


@pytest.mark.parametrize("src_system,src_component", [(2, 1), (1, 190), (255, 1), (1, 0)])
def test_rejects_other_system_or_component(src_system, src_component):
    t = hp.HomeTracker(sysid=1)
    assert not t.on_message(_home_msg(), src_system, src_component, now=10.0)
    s = t.snapshot(now=10.0)
    assert not s["valid_hpos"] and s["update_count"] == 0


def test_accepts_autopilot_of_configured_sysid_and_sets_all_valid():
    t = hp.HomeTracker(sysid=3)
    assert t.on_message(_home_msg(), 3, 1, now=10.0)
    s = t.snapshot(now=10.5)
    assert s["valid_hpos"] and s["valid_alt"] and s["valid_lpos"]
    assert s["manual_home"] is False
    assert s["update_count"] == 1
    assert s["lat"] == pytest.approx(47.397742, abs=1e-9)
    assert s["z"] == -0.5


def test_update_count_only_on_position_change():
    t = hp.HomeTracker(sysid=1)
    fields = {"lat_e7": 473977420, "lon_e7": 85455940, "alt_mm": 488123, "x": 1.5, "y": -2.25, "z": -0.5}
    t.on_message(_home_msg(**fields), 1, 1, now=1.0)
    t.on_message(_home_msg(**fields), 1, 1, now=2.0)
    t.on_message(_home_msg(**fields, yaw=1.0), 1, 1, now=3.0)   # yaw alone does not move Home
    assert t.snapshot(now=3.0)["update_count"] == 1
    expected = 1
    for key, value in [("lat_e7", 473977421), ("lon_e7", 85455941), ("alt_mm", 488124),
                       ("x", 20.0), ("y", 0.1), ("z", 0.2)]:
        fields[key] = value
        t.on_message(_home_msg(**fields), 1, 1, now=4.0)
        expected += 1
        assert t.snapshot(now=4.0)["update_count"] == expected, key


def test_stale_after_5_s_keeps_values_but_clears_valid_flags():
    t = hp.HomeTracker(sysid=1)
    t.on_message(_home_msg(), 1, 1, now=100.0)
    assert t.snapshot(now=105.0)["valid_hpos"]                # exactly 5 s: still valid
    s = t.snapshot(now=105.01)
    assert not (s["valid_hpos"] or s["valid_alt"] or s["valid_lpos"])
    assert s["lat"] == pytest.approx(47.397742, abs=1e-9) and s["update_count"] == 1
    t.on_message(_home_msg(), 1, 1, now=106.0)
    s = t.snapshot(now=106.0)
    assert s["valid_hpos"] and s["update_count"] == 1        # same Home again: not a new update


def test_nothing_received_is_invalid_with_zeros():
    s = hp.HomeTracker(sysid=1).snapshot(now=0.0)
    assert not (s["valid_hpos"] or s["valid_alt"] or s["valid_lpos"])
    assert s["update_count"] == 0 and s["lat"] == 0.0 and s["yaw"] == 0.0


def test_request_at_start_then_every_5_s_while_nothing_received():
    t = hp.HomeTracker(sysid=1)
    assert t.request_due(now=0.0)
    assert not t.request_due(now=1.0)
    assert not t.request_due(now=4.9)
    assert t.request_due(now=5.0)
    assert not t.request_due(now=9.0)
    assert t.request_due(now=10.0)


def test_no_request_while_fresh_and_resumes_when_stale():
    t = hp.HomeTracker(sysid=1)
    assert t.request_due(now=0.0)
    t.on_message(_home_msg(), 1, 1, now=1.0)
    for now in (2.0, 5.0, 6.0):
        assert not t.request_due(now=now)
    assert t.request_due(now=6.5)                          # Home 5.5 s old, last request 6.5 s ago
    assert not t.request_due(now=8.0)
    assert t.request_due(now=11.5)


def test_parse_args_defaults_and_ros_args_stripped(monkeypatch):
    monkeypatch.delenv("HOME_MAVLINK_URL", raising=False)
    monkeypatch.delenv("MAV_SYS_ID", raising=False)
    monkeypatch.delenv("PX4_NAMESPACE", raising=False)
    a = hp.parse_args(["--ros-args", "-r", "__node:=x"])
    assert a.mavlink == "udpin:127.0.0.1:14543" and a.sysid == 1 and a.px4_namespace == "/fmu/"
    a = hp.parse_args(["--mavlink", "udpin:127.0.0.1:14613", "--sysid", "2", "--px4-namespace", "/px4_1/fmu/"])
    assert (a.mavlink, a.sysid, a.px4_namespace) == ("udpin:127.0.0.1:14613", 2, "/px4_1/fmu/")
