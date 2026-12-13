import os
import sys

import pytest

os.environ["PATROL_NO_AUTOSTART"] = "1"
sys.path.insert(0, os.path.dirname(__file__))

import recorder as recmod  # noqa: E402


class FakeFleet:
    """What the recorder reads: raw drone_core state + mission status."""

    def __init__(self):
        self.states = {"drone2": {"arming_state": "ARMED", "nav_state": "OFFBOARD", "local_x": 0.0, "local_y": 0.0,
                                  "local_z": -20.0, "battery_remaining": 0.5}}
        self.status = {}

    def snapshot(self, name):
        """(raw DroneState, online, the API's "home"). Home is at the EKF origin unless a test sets one;
        height_above_home follows local_z like drone_core's."""
        if name not in self.states:
            return None
        st = {"home_valid": True, "home_x": 0.0, "home_y": 0.0, "home_z": 0.0, **self.states[name]}
        if st["home_valid"] and isinstance(st.get("local_z"), (int, float)):
            st["height_above_home"] = st["home_z"] - st["local_z"]
        return st, True, {"valid": bool(st["home_valid"]), "lat": st.get("home_lat"), "lon": st.get("home_lon")}

    def mission_status(self, name):
        return dict(self.status)


@pytest.fixture
def env(tmp_path):
    f = FakeFleet()
    finished = []
    rec = recmod.PatrolRecorder(f, str(tmp_path / "patrols"), lambda drone: b"\xff\xd8fake-jpeg", on_finish=finished.append)
    f.finished = finished
    return f, rec
