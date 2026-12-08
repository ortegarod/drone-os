# Patrol reports: photo per reached point, events, final status.
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import socket
import threading
import time
from urllib.parse import parse_qs, urlsplit

import recorder as recmod


def test_report_photos_and_completion(env):
    f, rec = env
    rid = rec.start("drone2", "alice", [(10, 0), (10, 10)], 30, 2, job="j1")
    st = f.states["drone2"]
    f.status = {"mission_valid": True, "mission_running": True, "current_item": 0, "total_items": 5}
    rec.tick()
    for item, (x, y) in [(1, (10, 0)), (2, (10, 10)), (3, (10, 1)), (4, (10, 9))]:
        st.update(local_x=x, local_y=y)
        f.status["current_item"] = item
        rec.tick()
    st.update(nav_state="AUTO_RTL"); rec.tick()
    rep = rec.get(rid)
    assert rep["status"] == "running" and [p["status"] for p in rep["points"]] == ["reached"] * 4
    assert any("AUTO_RTL" in e["what"] for e in rep["events"])
    assert f.finished == []
    st.update(arming_state="DISARMED", nav_state="OFFBOARD", local_x=0.1, local_y=0.0, local_z=0.0); rec.tick()
    rep = rec.get(rid)
    assert not any("AUTO_RTL -> OFFBOARD" in e["what"] for e in rep["events"])
    assert rep["status"] == "completed" and rep["landed"]["from_home_m"] == 0.1, rep["summary"]
    assert rep["summary"].startswith("4/4 points, 4 photos")
    assert rec.photo_path(rid, 1) and rec.photo_path(rid, 9) is None
    assert rec.list("drone2")[0]["id"] == rid and rec.list("drone2")[0]["photos"] == 4
    assert [r["job"] for r in f.finished] == ["j1"] and f.finished[0]["status"] == "completed"


def test_failsafe_abort(env):
    f, rec = env
    rid = rec.start("drone2", "alice", [(10, 0), (10, 10)], 30, 2)
    st = f.states["drone2"]
    st.update(local_x=10.0, local_y=0.0)
    f.status = {"mission_valid": True, "current_item": 1}
    rec.tick()
    st.update(failsafe=True, failsafe_reasons=["battery_warning", "gcs_connection_lost"]); rec.tick()
    st.update(arming_state="DISARMED"); rec.tick()
    rep = rec.get(rid)
    assert rep["status"] == "aborted" and "battery_warning" in rep["summary"] and "gcs" not in rep["summary"]
    assert [p["status"] for p in rep["points"]] == ["reached", "missed", "missed", "missed"]


def test_http_snapshot_uses_sensor_data_qos_for_first_point(tmp_path):
    from conftest import FakeFleet
    seen = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            parts = urlsplit(self.path)
            qs = parse_qs(parts.query)
            seen.append((parts.path, qs))
            if qs.get("qos_profile") != ["sensor_data"]:
                # Default RELIABLE QoS stalls >6 s reassembling 3.69 MB frames over UDPv4.
                time.sleep(6.2)
            body = b"\xff\xd8\xff\xe0test-jpeg\xff\xd9"
            try:
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            except BrokenPipeError:
                pass

    srv = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        f = FakeFleet()
        rec = recmod.PatrolRecorder(
            f, str(tmp_path / "patrols"),
            recmod.http_snapshot(f"http://127.0.0.1:{srv.server_port}"),
        )
        rid = rec.start("drone2", "alice", [(10, 0), (10, 10)], 30, 1)
        f.status = {"mission_valid": True, "current_item": 0}
        rec.tick()
        f.states["drone2"].update(local_x=10.0, local_y=0.0)
        f.status["current_item"] = 1
        rec.tick()
        pt1 = rec.get(rid)["points"][0]
        assert pt1["status"] == "reached"
        assert pt1["photo"] is True, f"point 1 photo failed: {pt1.get('photo_error')}"
        assert "photo_error" not in pt1
        assert rec.photo_path(rid, 1) is not None
        assert seen and seen[0][0] == "/snapshot"
        assert seen[0][1].get("topic") == ["/drone2/camera"]
        assert seen[0][1].get("qos_profile") == ["sensor_data"]
    finally:
        srv.shutdown()
        srv.server_close()


def test_http_snapshot_reports_clear_photo_error_when_camera_down(tmp_path):
    from conftest import FakeFleet
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        closed_port = s.getsockname()[1]

    f = FakeFleet()
    rec = recmod.PatrolRecorder(
        f, str(tmp_path / "patrols"),
        recmod.http_snapshot(f"http://127.0.0.1:{closed_port}"),
    )
    rid = rec.start("drone2", "alice", [(10, 0), (10, 10)], 30, 1)
    f.status = {"mission_valid": True, "current_item": 0}
    rec.tick()
    f.states["drone2"].update(local_x=10.0, local_y=0.0)
    f.status["current_item"] = 1
    rec.tick()
    pt1 = rec.get(rid)["points"][0]
    assert pt1["status"] == "reached"
    assert pt1["photo"] is False
    assert pt1.get("photo_error") and "Connection refused" in pt1["photo_error"]
    assert rec.photo_path(rid, 1) is None


def test_gcs_connection_lost_failsafe_abort_names_reason(env):
    f, rec = env
    rid = rec.start("drone2", "alice", [(10, 0), (10, 10)], 20, 1)
    st = f.states["drone2"]
    f.status = {"mission_valid": True, "current_item": 0}
    rec.tick()
    st.update(failsafe=True, failsafe_reasons=["gcs_connection_lost"], nav_state="AUTO_RTL"); rec.tick()
    st.update(arming_state="DISARMED"); rec.tick()
    rep = rec.get(rid)
    assert rep["status"] == "aborted" and "gcs_connection_lost" in rep["summary"]
