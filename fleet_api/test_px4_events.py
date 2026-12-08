# PX4 feedback from drone_core: mode_completed events and PX4's own target.
from test_app import env, R  # noqa: F401
import fleet as fleetmod


def test_mode_completed_goes_to_log(env):
    f, c = env
    c.app.state.on_mode_completed("drone2", {"mode": "AUTO_TAKEOFF", "result": "SUCCESS", "result_code": 0})
    log = c.get("/api/v1/log?drone=drone2", headers=R).json()
    assert log[0]["operator"] == "px4" and log[0]["message"] == "PX4: takeoff finished" and log[0]["ok"] is True


def test_target_in_view():
    s = {"target_valid": True, "target_lat": 37.4, "target_lon": -122.0, "target_alt": 70.0,
         "target_type": "LOITER", "target_loiter_radius": 20.0, "next_valid": False}
    v = fleetmod.summarize("d", s, True, 0.0)
    assert v["target"] == {"lat": 37.4, "lon": -122.0, "alt_msl": 70.0, "type": "LOITER", "loiter_radius": 20.0}
    assert v["next"] is None
    assert fleetmod.summarize("d", {"target_valid": True, "target_type": "IDLE"}, True, 0.0)["target"] is None
    assert fleetmod.summarize("d", {}, True, 0.0)["target"] is None


def test_attitude_and_position_health():
    s = {"roll_deg": 3.14159, "pitch_deg": None, "position_trusted": False, "estimator_warnings": ["gps_glitch"]}
    v = fleetmod.summarize("d", s, True, 0.0)
    assert v["attitude"] == {"roll": 3.1, "pitch": None}
    assert v["position_health"] == {"trusted": False, "warnings": ["gps_glitch"]}
    assert fleetmod.summarize("d", {}, True, 0.0)["position_health"] == {"trusted": None, "warnings": []}


def test_pause_resume_commands(env):
    f, c = env
    calls = []
    f.mission_control = lambda name, cmd: calls.append((name, cmd)) or "ok"
    assert c.post("/api/v1/drones/drone2/patrol_pause", headers=R).status_code == 200
    assert c.post("/api/v1/drones/drone2/patrol_resume", headers=R).status_code == 200
    assert calls == [("drone2", "PAUSE"), ("drone2", "RESUME")]
def test_px4_versioned_vehicle_status_topic():
    rf = fleetmod.RosFleet("127.0.0.1", 9090)
    topics = ["/fmu/out/vehicle_status_v4", "/px4_1/fmu/out/vehicle_status_v4", "/px4_2/fmu/in/telemetry_status"]
    assert rf._px4_ns("drone1", topics) == "/fmu"
    assert rf._px4_ns("drone2", topics) == "/px4_1/fmu"
    assert rf._px4_ns("drone3", topics) == "/px4_2/fmu"
    assert rf._px4_ns("drone4", topics) is None
    assert rf._px4_ns("drone0", topics) is None
    assert rf._vehicle_status_topic("/fmu", topics) == "/fmu/out/vehicle_status_v4"
    assert rf._vehicle_status_topic("/px4_1/fmu", topics) == "/px4_1/fmu/out/vehicle_status_v4"
    assert rf._vehicle_status_topic("/px4_2/fmu", topics) is None
    # Numeric version sorting: v10 > v4 > v2
    multi = ["/fmu/out/vehicle_status_v2", "/fmu/out/vehicle_status_v10", "/fmu/out/vehicle_status_v4"]
    assert rf._vehicle_status_topic("/fmu", multi) == "/fmu/out/vehicle_status_v10"


def test_numbered_drone_gcs_heartbeat_never_falls_back_or_caches_guessed_topic(monkeypatch):
    created = []

    class FakeTopic:
        def __init__(self, ros, name, message_type, **kwargs):
            self.name = name
            self.message_type = message_type
            self.advertised = False
            self.published = []
            created.append(self)

        def advertise(self):
            self.advertised = True

        def unadvertise(self):
            self.advertised = False

        def publish(self, msg):
            self.published.append(dict(msg))

    monkeypatch.setattr(fleetmod.roslibpy, "Topic", FakeTopic)
    rf = fleetmod.RosFleet("localhost", 9090)
    rf._ros = object()

    # Only drone1 (/fmu) is up so far: drone2 must NOT fall back to /fmu or cache a publisher.
    rf._publish_gcs_heartbeat("drone2", ["/fmu/out/vehicle_status", "/fmu/in/telemetry_status"])
    assert created == [] and "drone2" not in rf._gcs_hb_pubs

    # /px4_1/fmu has vehicle_status, but /px4_1/fmu/in/telemetry_status isn't in topics yet: do not guess/cache.
    rf._publish_gcs_heartbeat("drone2", ["/fmu/in/telemetry_status", "/px4_1/fmu/out/vehicle_status"])
    assert created == [] and "drone2" not in rf._gcs_hb_pubs

    # Once /px4_1/fmu/in/telemetry_status appears, drone2 advertises and publishes only to /px4_1/fmu.
    rf._publish_gcs_heartbeat("drone2", ["/fmu/in/telemetry_status", "/px4_1/fmu/out/vehicle_status",
                                         "/px4_1/fmu/in/telemetry_status"])
    assert [t.name for t in created] == ["/px4_1/fmu/in/telemetry_status"]
    assert len(created[0].published) == 1
def test_gcs_heartbeat_uses_zero_timestamp_for_px4_hrt(monkeypatch):
    created = []

    class FakeTopic:
        def __init__(self, ros, name, message_type, **kwargs):
            self.name = name
            self.message_type = message_type
            self.advertised = False
            self.subscribed = False
            self.published = []
            created.append(self)

        def advertise(self):
            self.advertised = True

        def subscribe(self, cb):
            self.subscribed = True
            self.cb = cb

        def publish(self, msg):
            self.published.append(dict(msg))

    monkeypatch.setattr(fleetmod.roslibpy, "Topic", FakeTopic)
    rf = fleetmod.RosFleet("localhost", 9090)
    rf._ros = object()
    topics = ["/fmu/out/vehicle_status", "/fmu/in/telemetry_status"]

    rf._publish_gcs_heartbeat("drone1", topics)

    hb_topics = [t for t in created if t.name == "/fmu/in/telemetry_status"]
    assert len(hb_topics) == 1 and hb_topics[0].advertised
    for t in created:
        if t.subscribed:
            t.cb({"timestamp": 1796436781000000})
    rf._gcs_hb_sent.clear()
    rf._send_gcs_hb("drone1")
    assert all(m == {"timestamp": 0, "heartbeat_type_gcs": True} for m in hb_topics[0].published)
    assert len(hb_topics[0].published) >= 1
    assert not [t for t in created if t.subscribed]
