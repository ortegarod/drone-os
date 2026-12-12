"""Unit tests for `droneos flights` CLI and Python SDK helpers."""

import json

import droneos
from droneos import cli


class DummyClient:
    def __init__(self, report):
        self.report = report
        self.calls = []

    def request(self, method, path, body=None, timeout=30, raw=False):
        self.calls.append((method, path, raw))
        if path.startswith("/api/v1/flights?"):
            return [{k: v for k, v in self.report.items() if k != "series"}]
        if path.endswith("/csv"):
            return b"time_utc,elapsed_s,nav_state\n2026-11-12T05:40:00.000Z,0.0,AUTO_RTL\n"
        if path.endswith("/raw"):
            return b'{"t":1000.0,"agl":0.0}\n'
        if path.startswith("/api/v1/flights/"):
            return self.report
        raise AssertionError(f"unexpected path: {path}")


SAMPLE_REPORT = {
    "id": "20261112-054000_drone1",
    "drone": "drone1",
    "operator": "pilot1",
    "version": {
        "git_sha": "f79dee082eba",
        "fleet_api_image_digest": "sha256:412c8645e420a9255def7dd77d003bfac98bb85ee8d517a8534c79a434b92228",
        "drone_core_git_sha": "b0093087adcd",
        "drone_core_build": "0.1.0",
        "onboard_modes": ["PATROL"],
        "px4_params": {"NAV_DLL_ACT": 2},
        "px4_params_sha256": "a1b2c3d4e5f6",
        "px4_params_source": "live_px4",
        "geofence_onboard_hash": "998877665544",
    },
    "start_iso": "2026-11-12T05:40:00Z",
    "end_iso": "2026-11-12T05:40:40Z",
    "duration_s": 40.0,
    "airborne_s": 35.0,
    "samples_count": 160,
    "verdict": "WARNING",
    "headline": "PX4 failsafe triggered in flight: gcs_connection_lost",
    "altitude": {
        "commanded_agl_m": 20.0,
        "reported_max_agl_m": 20.1,
        "effective_peak_agl_m": 20.1,
        "overshoot_m": 0.1,
        "start_amsl_m": 100.0,
        "peak_amsl_m": 120.1,
        "end_amsl_m": 100.1,
        "amsl_drift_m": 0.1,
    },
    "failsafes": {"triggered": True, "reasons": ["gcs_connection_lost"]},
    "findings": [
        {
            "severity": "WARNING",
            "subsystem": "Failsafe / Link & Safety Monitor",
            "title": "PX4 failsafe triggered in flight: gcs_connection_lost",
            "detail": "Recovery modes observed: AUTO_RTL.",
            "recommendation": "Verify GCS link.",
        }
    ],
}


def test_sdk_flights_and_flight_formats():
    c = DummyClient(SAMPLE_REPORT)
    listed = droneos.flights(drone="drone1", limit=5, client=c)
    assert len(listed) == 1
    assert listed[0]["id"] == SAMPLE_REPORT["id"]
    assert ("GET", "/api/v1/flights?limit=5&drone=drone1", False) in c.calls

    csv_out = droneos.flight(SAMPLE_REPORT["id"], fmt="csv", client=c)
    assert "AUTO_RTL" in csv_out

    raw_out = droneos.flight(SAMPLE_REPORT["id"], fmt="raw", client=c)
    assert '"agl":0.0' in raw_out


def test_cli_flights_list_detail_and_export(monkeypatch, capsys, tmp_path):
    c = DummyClient(SAMPLE_REPORT)
    monkeypatch.setattr(cli, "Client", lambda: c)

    cli.main(["flights", "--drone", "drone1"])
    out = capsys.readouterr().out
    assert "20261112-054000_drone1" in out
    assert "sha:f79dee08" in out
    assert "[FAILSAFE]" in out

    cli.main(["flights", SAMPLE_REPORT["id"]])
    detail = capsys.readouterr().out
    assert "git_sha=f79dee082eba" in detail
    assert "px4_params_sha256=a1b2c3d4e5f6" in detail
    assert "drone_core=b0093087adcd" in detail
    assert "px4_params_sha256=a1b2c3d4e5f6 (live_px4)" in detail
    assert "fleet_api=sha256:412c8645e420" in detail
    assert "gcs_connection_lost" in detail

    csv_file = tmp_path / "export.csv"
    cli.main(["flights", SAMPLE_REPORT["id"], "--csv", "-o", str(csv_file)])
    wrote_msg = capsys.readouterr().out
    assert "wrote" in wrote_msg
    assert "AUTO_RTL" in csv_file.read_text()

    json_file = tmp_path / "report.json"
    cli.main(["flights", SAMPLE_REPORT["id"], "--json", "-o", str(json_file)])
    capsys.readouterr()
    assert json.loads(json_file.read_text())["version"]["git_sha"] == "f79dee082eba"


def test_cli_flights_show_displays_onboard_backfill_badge_and_ulog_sha256(monkeypatch, capsys):
    backfilled_report = {
        **SAMPLE_REPORT,
        "recording": {
            "source": "onboard_backfill",
            "onboard_backfilled": True,
            "backfilled_samples": 275,
            "px4_ulog_file": "2026-11-20/05_39_47.ulg",
            "px4_ulog_sha256": "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
        },
    }
    c = DummyClient(backfilled_report)
    monkeypatch.setattr(cli, "Client", lambda: c)

    cli.main(["flights"])
    list_out = capsys.readouterr().out
    assert "[BACKFILLED]" in list_out

    cli.main(["flights", "show", SAMPLE_REPORT["id"]])
    show_out = capsys.readouterr().out
    assert "[ONBOARD BACKFILLED +275 samples]" in show_out
    assert "px4_ulog_sha256=0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef (2026-11-20/05_39_47.ulg)" in show_out


def test_cli_flights_show_displays_mavlink_log_id_mtime_and_ulog_status(monkeypatch, capsys):
    mavlink_report = {
        **SAMPLE_REPORT,
        "recording": {
            "source": "onboard_backfill",
            "onboard_backfilled": True,
            "backfilled_samples": 120,
            "px4_ulog_file": None,
            "px4_ulog_sha256": "fedcba9876543210fedcba9876543210fedcba9876543210fedcba9876543210",
            "px4_ulog_status": "ok",
            "px4_log_id": 0,
            "px4_log_mtime_utc": "2026-11-20T05:40:42Z",
        },
    }
    monkeypatch.setattr(cli, "Client", lambda: DummyClient(mavlink_report))
    cli.main(["flights", "show", SAMPLE_REPORT["id"]])
    show_out = capsys.readouterr().out
    assert "px4_ulog_sha256=fedcba9876543210fedcba9876543210fedcba9876543210fedcba9876543210" in show_out
    assert "px4_ulog_status=ok" in show_out
    assert "px4_log_id=0" in show_out
    assert "px4_log_mtime_utc=2026-11-20T05:40:42Z (last-modified)" in show_out


def test_cli_flights_show_handles_unknown_agl_and_unstamped_git_sha(monkeypatch, capsys):
    unknown_agl_report = {
        **SAMPLE_REPORT,
        "version": {**SAMPLE_REPORT["version"], "git_sha": None, "stamp_status": "not_recorded"},
        "altitude": {**SAMPLE_REPORT["altitude"], "effective_peak_agl_m": None, "amsl_drift_m": None},
    }
    monkeypatch.setattr(cli, "Client", lambda: DummyClient(unknown_agl_report))
    cli.main(["flights", "show", SAMPLE_REPORT["id"]])
    show_out = capsys.readouterr().out
    assert "git_sha=-" in show_out
    assert "peak -m above Home" in show_out
    assert "Nonem" not in show_out


def test_cli_flights_show_displays_pending_ulog_hash(monkeypatch, capsys):
    pending_report = {
        **SAMPLE_REPORT,
        "verdict": "WARNING",
        "recording": {
            "source": "onboard_backfill",
            "onboard_backfilled": False,
            "px4_ulog_file": None,
            "px4_ulog_sha256": None,
            "px4_ulog_bytes": 65536,
            "px4_ulog_status": "pending",
            "px4_log_id": 2,
        },
    }
    monkeypatch.setattr(cli, "Client", lambda: DummyClient(pending_report))
    cli.main(["flights", "show", SAMPLE_REPORT["id"]])
    show_out = capsys.readouterr().out
    assert "px4_ulog_sha256=pending (65536 B)" in show_out
    assert "px4_ulog_status=pending" in show_out
    assert "px4_log_id=2" in show_out
