"""Unit tests for `droneos geofence` and the SDK fence helpers."""

import json

import pytest

import droneos
from droneos import cli

FENCE = {
    "inclusion": [[47.0, 8.0], [47.0, 8.001], [46.999, 8.001], [46.999, 8.0]],
    "exclusions": [],
    "max_altitude_m": 60.0,
    "min_cruise_altitude_m": 0.0,
    "rtl_return_alt_m": 30.0,
    "rally_points": [],
    "updated": "2026-11-23T03:00:00Z",
    "by": "admin1",
}


class FenceClient:
    """Fake fleet API: stores the fence; drones report it onboard after `lag` GETs."""

    def __init__(self, fence=FENCE, lag=0):
        self.fence = json.loads(json.dumps(fence)) if fence else None
        self.calls, self.lag, self.gets_since_put = [], lag, 0
        self.onboard_hash = "h0"

    def _hash(self):
        return "h" + str(abs(hash(json.dumps(self.fence, sort_keys=True))) % 10**6)

    def request(self, method, path, body=None, timeout=30, raw=False):
        self.calls.append((method, path, body))
        assert path.startswith("/api/v1/geofence")
        if method == "PUT":
            assert "updated" not in body and "by" not in body   # only editable keys go back
            self.fence = {**body, "updated": "2026-11-23T03:05:00Z", "by": "admin1"}
            self.gets_since_put = 0
        elif method == "POST":
            self.gets_since_put = 0
        else:
            self.gets_since_put += 1
            if self.gets_since_put > self.lag:
                self.onboard_hash = self._hash()
        conf = self._hash()
        d = {"applies": True, "onboard": self.onboard_hash == conf, "hash": self.onboard_hash,
             "configured_hash": conf, "points": 4, "rally_points": len((self.fence or {}).get("rally_points") or []),
             "rtl_return_alt_m": (self.fence or {}).get("rtl_return_alt_m"), "onboard_error": None}
        return {"fence": self.fence, "drones": {"drone1": d, "drone2": {"applies": False, "onboard": None}}}


def test_rally_point_parsing():
    assert cli._rally_points("R1=46.9995,8.0005,2 46.9996,8.0004") == [
        {"name": "R1", "lat": 46.9995, "lon": 8.0005, "alt_m": 2.0},
        {"name": "R2", "lat": 46.9996, "lon": 8.0004, "alt_m": 0.0},
    ]
    assert cli._rally_points("clear") == []
    with pytest.raises(SystemExit):
        cli._rally_points("R1=46.9995")


def test_sdk_set_rally_points_keeps_rest_of_fence():
    c = FenceClient()
    droneos.set_rally_points([("Barn", 46.9995, 8.0005), (46.9996, 8.0004, 1.5)], client=c)
    put = [b for m, _, b in c.calls if m == "PUT"][0]
    assert put["inclusion"] == FENCE["inclusion"] and put["max_altitude_m"] == 60.0
    assert put["rally_points"] == [
        {"name": "Barn", "lat": 46.9995, "lon": 8.0005, "alt_m": 0.0},
        {"name": "R2", "lat": 46.9996, "lon": 8.0004, "alt_m": 1.5},
    ]


def test_sdk_set_cruise_floor_and_sync_wait():
    c = FenceClient(lag=2)
    droneos.set_cruise_floor(25, 35, client=c)
    assert c.fence["min_cruise_altitude_m"] == 25.0 and c.fence["rtl_return_alt_m"] == 35.0
    info = droneos.wait_geofence_synced(timeout=5, client=c, interval=0)
    assert droneos.geofence_synced(info) is True
    droneos.sync_geofence(client=c)
    assert ("POST", "/api/v1/geofence/sync", None) in c.calls


def test_sdk_update_without_fence_raises():
    with pytest.raises(droneos.DroneError):
        droneos.set_rally_points([], client=FenceClient(fence=None))


def test_cli_geofence_status_set_rally_set_floor(monkeypatch, capsys):
    c = FenceClient()
    monkeypatch.setattr(cli, "Client", lambda: c)
    cli.main(["geofence"])
    out = capsys.readouterr().out
    assert "4 corners" in out and "backup landing spots: 0" in out
    assert "drone1   Onboard PX4 synced" in out and "drone2   n/a" in out

    cli.main(["geofence", "set-rally", "R1=46.9995,8.0005"])
    out = capsys.readouterr().out
    assert c.fence["rally_points"][0]["name"] == "R1"
    assert "backup landing spots: 1" in out and "R1" in out and "1 rally" in out

    cli.main(["geofence", "set-floor", "25", "--rtl", "30"])
    out = capsys.readouterr().out
    assert "cruise floor 25 m" in out and "return-home 30 m" in out
    assert c.fence["rally_points"][0]["name"] == "R1"   # floor change kept the rally point

    cli.main(["geofence", "sync", "--json"])
    assert json.loads(capsys.readouterr().out)["drones"]["drone1"]["onboard"] is True


def test_cli_geofence_not_synced_is_shown(monkeypatch, capsys):
    c = FenceClient(lag=10**6)
    monkeypatch.setattr(cli, "Client", lambda: c)
    cli.main(["geofence", "set-rally", "clear", "--wait", "0"])
    assert "NOT synced yet" in capsys.readouterr().out


def test_cli_unsynced_wait_exits_3_and_malformed_inputs_fail_under_python_O(monkeypatch, capsys):
    import os
    import subprocess
    import sys
    from pathlib import Path

    c = FenceClient(lag=10**6)
    monkeypatch.setattr(cli, "Client", lambda: c)
    for argv in (
        ["geofence", "set-floor", "25", "--wait", "0.01"],
        ["geofence", "set-rally", "clear", "--wait", "0.01"],
        ["geofence", "sync", "--wait", "0.01"],
    ):
        with pytest.raises(SystemExit) as exc:
            cli.main(argv)
        assert exc.value.code == 3
        assert "NOT synced yet" in capsys.readouterr().out

    sdk_root = str(Path(__file__).resolve().parents[1])
    env = {**os.environ, "PYTHONPATH": sdk_root, "DRONEOS_API": "http://127.0.0.1:9", "DRONEOS_TOKEN": "tok"}
    for bad_cmd, expected_usage in (
        (["geofence", "set-rally", "R1=46.9995"], "backup spots must look like"),
        (["geofence", "set-rally", "   "], "backup spots must look like"),
        (["route", "drone1", "40"], "route must look like"),
    ):
        proc = subprocess.run(
            [sys.executable, "-O", "-m", "droneos.cli", *bad_cmd],
            capture_output=True, text=True, env=env, timeout=5,
        )
        assert proc.returncode != 0
        combined = proc.stdout + proc.stderr
        assert expected_usage in combined
        assert "Traceback" not in combined
