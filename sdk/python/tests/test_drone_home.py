# Heights and positions are from PX4 Home and are None while Home is unknown: waits never count None as reached.
import pytest

from droneos.client import DroneError
from droneos.drone import Drone


class FakeClient:
    def __init__(self, position):
        self.position = position

    def request(self, method, path, body=None, timeout=30, raw=False):
        if method == "GET":
            return {"online": True, "armed": True, "position": self.position}
        return {"message": "ok"}


def test_takeoff_wait_times_out_while_home_unknown():
    d = Drone.__new__(Drone)
    d.name, d._c = "drone1", FakeClient({"north": None, "east": None, "altitude": None})
    with pytest.raises(DroneError, match="PX4 Home is not known"):
        d.takeoff(10, timeout=0.01)
    with pytest.raises(DroneError, match="PX4 Home is not known"):
        d.goto(10, 0, timeout=0.01)


def test_waits_pass_once_at_target_above_home():
    d = Drone.__new__(Drone)
    d.name, d._c = "drone1", FakeClient({"north": 10.0, "east": 0.2, "altitude": 15.3})
    d.takeoff(15, timeout=1)
    d.goto(10, 0, altitude=15, timeout=1)
