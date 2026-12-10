"""droneos preflight / bvlos CLI."""

import json

import pytest

from droneos import cli


class FakeClient:
    def __init__(self, ready=True):
        self.calls, self.ready = [], ready

    def request(self, method, path, body=None, **kw):
        self.calls.append((method, path, body))
        if path.endswith("/preflight"):
            return {"drone": "drone1", "ready": self.ready, "bvlos_mode": True, "failing": [] if self.ready else ["px4_params"],
                    "manifest": {"release": "frozen-abc1234", "hash": "0123456789ab"},
                    "checks": [{"id": "software", "ok": True, "detail": "PX4 1.15.4"},
                               {"id": "px4_params", "ok": self.ready, "detail": "17 pinned" if self.ready else "drifted: NAV_DLL_ACT=0 (needs 2)"}]}
        if path == "/api/v1/bvlos" and method == "GET":
            return {"enabled": False, "by": None, "updated": None, "frozen": False, "attested": [],
                    "manifest": {"release": "bvlos-dev", "hash": "aa", "px4_firmware_version": "1.15.4", "px4_params": {"A": 1}}}
        return {"ok": True, "method": method, "path": path, "body": body}


def run(monkeypatch, capsys, argv, client):
    monkeypatch.setattr(cli, "Client", lambda: client)
    code = 0
    try:
        cli.main(argv)
    except SystemExit as e:
        code = e.code
    return code, capsys.readouterr().out


def test_preflight_ready_and_blocked(monkeypatch, capsys):
    code, out = run(monkeypatch, capsys, ["preflight", "drone1"], FakeClient(True))
    assert code in (0, None) and "drone1: READY" in out and "[ok] software" in out
    code, out = run(monkeypatch, capsys, ["preflight", "drone1"], FakeClient(False))
    assert code == 3 and "BLOCKED" in out and "[FAIL] px4_params" in out and "NAV_DLL_ACT=0" in out


def test_bvlos_actions(monkeypatch, capsys):
    c = FakeClient()
    code, out = run(monkeypatch, capsys, ["bvlos"], c)
    assert "BVLOS Mode off" in out and "fleet API not pinned" in out
    run(monkeypatch, capsys, ["bvlos", "on"], c)
    run(monkeypatch, capsys, ["bvlos", "freeze"], c)
    run(monkeypatch, capsys, ["bvlos", "attest", "drone1", "Dronetag BS", "SN1"], c)
    assert ("POST", "/api/v1/bvlos", {"enabled": True}) in c.calls
    assert ("POST", "/api/v1/bvlos/freeze", None) in c.calls
    assert ("POST", "/api/v1/bvlos/remote_id/drone1", {"module": "Dronetag BS", "serial": "SN1", "faa_doc": None}) in c.calls


def test_patrol_cli_speed_help_matches_bvlos_release_pin(capsys):
    from pathlib import Path

    with pytest.raises(SystemExit) as exc:
        cli.main(["patrol", "-h"])
    assert exc.value.code == 0
    help_out = capsys.readouterr().out
    assert "1-8" in help_out
    assert "1-10" not in help_out

    release = json.loads((Path(__file__).resolve().parents[3] / "config" / "bvlos_release.json").read_text(encoding="utf-8"))
    pin = release["px4_params"]["MPC_XY_VEL_MAX"]
    want = int(pin["max"] if isinstance(pin, dict) else pin)
    assert f"1-{want}" in help_out
