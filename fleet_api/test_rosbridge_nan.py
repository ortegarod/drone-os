"""Nothing fleet_api sends through rosbridge may carry NaN/Infinity: rosbridge parses with ujson, which rejects them
and then fails every later message on the same connection (GCS heartbeat, service calls)."""

import json
import math

import pytest
import roslibpy

import fleet as fleetmod
import traffic as tr
from test_traffic import LAT, LON, Clock, drone, feed_row

try:
    import ujson  # rosbridge_library's parser (protocol.py imports it first when installed)
except ImportError:  # pragma: no cover - CI installs it
    ujson = None


def _strict_loads(text):
    def _refuse(const):
        raise ValueError(f"non-finite JSON constant {const}")

    out = json.loads(text, parse_constant=_refuse)
    if ujson is not None:
        out = ujson.loads(text)
    return out


def _feed_msgs(fetch_rows, base_url="https://api.adsb.lol"):
    pubs = []
    svc = tr.TrafficService(lambda: {"drone1": drone()}, publish_fn=lambda n, m: pubs.append(m),
                            fetch_fn=lambda *a: {"ac": fetch_rows}, base_url=base_url, clock=Clock())
    svc.tick()
    return pubs


def _wire(msg):
    """The publish op as roslibpy puts it on the wire, parsed back by rosbridge's parser."""
    text = json.dumps({"op": "publish", "topic": "/drone1/traffic/feed", "msg": msg})
    return _strict_loads(text)["msg"]


def test_traffic_feed_for_aircraft_without_altitude_or_course_is_strict_json():
    row = feed_row(alt_geom=None, track=None, gs=None, baro_rate=None, geom_rate=None)
    msgs = _feed_msgs([row])
    assert msgs and msgs[-1]["aircraft"]
    rep = _wire(msgs[-1])["aircraft"][0]
    assert rep["alt_pressure_valid"] is True and rep["alt_pressure_m"] == pytest.approx(1300 * tr.FT, abs=0.1)
    for key, flag in tr.REPORT_FLAGGED_FIELDS:
        if key in ("alt_pressure_m", "vertical_rate_mps"):
            continue
        assert rep[flag] is False and rep[key] == 0.0, key


def test_traffic_feed_with_unknown_age_is_strict_json():
    msgs = _feed_msgs([], base_url="off")
    wire = _wire(msgs[-1])
    assert wire["feed_age_valid"] is False and wire["feed_age_s"] == 0.0 and wire["aircraft"] == []


def test_onboard_feed_flags_read_back_as_unknown_not_zero():
    svc = tr.TrafficService(lambda: {"drone1": drone()}, base_url="off", clock=Clock())
    lat, lon = tr._offset(LAT, LON, 3000.0, 0.0)
    svc.on_traffic_onboard("drone1", {"aircraft": [{
        "icao_address": 0xA1B2C3, "lat": lat, "lon": lon, "position_age_s": 0.2,
        "alt_pressure_m": 396.0, "alt_pressure_valid": True, "alt_hae_m": 0.0, "alt_hae_valid": False,
        "course_deg": 0.0, "course_valid": False, "ground_speed_mps": 0.0, "ground_speed_valid": False,
    }]})
    ac = svc._onboard[("drone1", "a1b2c3")]
    assert ac["alt_pressure_m"] == 396.0
    assert ac["alt_hae_m"] is None and ac["course_deg"] is None and ac["ground_speed_mps"] is None


class _Wire:
    """Stands in for roslibpy.Ros: records what would reach rosbridge."""

    id_counter = 1

    def __init__(self):
        self.sent, self.called = [], []

    def send_on_ready(self, message):
        self.sent.append(message)

    def call_sync_service(self, message, timeout):
        self.called.append(message)
        return {"result": {"success": True}}

    def call_async_service(self, message, callback, errback):
        self.called.append(message)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), -math.inf])
def test_guard_drops_non_finite_publish_and_refuses_service_call(caplog, bad):
    wire = _Wire()
    ros = fleetmod.guard_non_finite(wire)

    ok = roslibpy.Message({"op": "publish", "topic": "/drone1/traffic/feed", "msg": {"feed_age_s": 1.0}})
    ros.send_on_ready(ok)
    bad_msg = roslibpy.Message({"op": "publish", "topic": "/drone1/traffic/feed",
                                "msg": {"aircraft": [{"alt_hae_m": bad}]}})
    with caplog.at_level("ERROR", logger="fleet"):
        ros.send_on_ready(bad_msg)
    assert wire.sent == [ok]
    assert "not sending rosbridge publish /drone1/traffic/feed" in caplog.text

    req = roslibpy.Message({"op": "call_service", "service": "/drone1/goto",
                            "args": roslibpy.ServiceRequest({"altitude": bad})})
    with pytest.raises(ValueError, match="non-finite"):
        ros.call_sync_service(req, 1.0)
    errs = []
    ros.call_async_service(req, lambda r: None, errs.append)
    assert wire.called == [] and errs and "non-finite" in errs[0]
    good = roslibpy.Message({"op": "call_service", "service": "/drone1/goto", "args": {"altitude": 10.0}})
    assert ros.call_sync_service(good, 1.0) == {"result": {"success": True}} and wire.called == [good]


def test_command_with_nan_argument_is_a_command_error_not_a_send(monkeypatch):
    wire = _Wire()
    fleet = fleetmod.RosFleet("127.0.0.1", 1)
    fleet._ros = fleetmod.guard_non_finite(wire)
    monkeypatch.setattr(fleetmod.RosFleet, "connected", property(lambda self: True))
    with pytest.raises(fleetmod.CommandError, match="non-finite"):
        fleet._call("drone1", "goto", "drone_interfaces/srv/Goto", {"altitude": float("nan")})
    assert wire.called == []


def test_fleet_connects_through_the_guard(monkeypatch):
    made = []

    class FakeRos(_Wire):
        def __init__(self, host, port):
            super().__init__()
            self.is_connected = False
            self.factory = None
            made.append(self)

        def on(self, *a, **k):
            pass

        def run(self, *a, **k):
            raise fleetmod.roslibpy.core.RosTimeoutError("no rosbridge here")

    monkeypatch.setattr(fleetmod.roslibpy, "Ros", FakeRos)
    fleet = fleetmod.RosFleet("127.0.0.1", 1)
    fleet._ensure_connected()
    assert made and made[0].send_on_ready.__name__ == "send_on_ready" and "guard" in made[0].send_on_ready.__qualname__
