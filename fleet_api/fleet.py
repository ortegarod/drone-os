"""Fleet backend: the single connection to the drones.

Talks to drone_core over rosbridge. Discovers drones by their /<name>/drone_state
topic, keeps the latest state of each, and runs commands. Nothing else in the
command center should talk ROS; everything goes through this module.
"""

import json
import logging
import math
import os
import threading
import time

import roslibpy
import flights as flightsmod
import preflight as preflightmod

log = logging.getLogger("fleet")

# Seconds without a drone_state message before a drone counts as offline. drone_core publishes it at 10 Hz and the
# rosbridge subscription is throttled to 4 Hz (250 ms), over the drone's 4G link in the field.
STALE_AFTER = 3.0
DISCOVERY_INTERVAL = 5.0  # seconds between topic scans
SERVICE_TIMEOUT = 10.0
LZ_STATUS_STALE_S = 5.0   # /<name>/lz_status comes at 2 Hz: older than this, the onboard landing check is unknown


class CommandError(RuntimeError):
    """drone_core refused or failed a command."""


def _plain(o):
    if isinstance(getattr(o, "data", None), dict):  # roslibpy.Message / ServiceRequest (UserDict)
        return dict(o)
    raise TypeError(f"{type(o).__name__} is not JSON serializable")


def rosbridge_payload_ok(message):
    """True when `message` serializes to strict JSON. rosbridge parses with ujson, which rejects NaN/Infinity and
    then leaves the bad text in the connection's buffer, so every later message on it fails too (GCS heartbeat,
    service calls). A non-finite value is logged and the message dropped, never sent."""
    try:
        json.dumps(message, default=_plain, allow_nan=False)
        return True
    except (TypeError, ValueError) as e:
        op = message.get("op") if hasattr(message, "get") else None
        target = (message.get("topic") or message.get("service")) if hasattr(message, "get") else None
        log.error("not sending rosbridge %s %s: %s", op, target, e)
        return False


def guard_non_finite(ros):
    """Make a roslibpy.Ros connection refuse NaN/Infinity (see rosbridge_payload_ok): publishes are dropped, service
    calls fail without being sent."""
    send, call_sync, call_async = (getattr(ros, n, None) for n in ("send_on_ready", "call_sync_service",
                                                                  "call_async_service"))

    def send_on_ready(message):
        if rosbridge_payload_ok(message):
            send(message)

    def call_sync_service(message, timeout):
        if not rosbridge_payload_ok(message):
            raise ValueError("request has a non-finite number (NaN/Infinity); not sent")
        return call_sync(message, timeout)

    def call_async_service(message, callback, errback):
        if not rosbridge_payload_ok(message):
            if errback:
                errback("request has a non-finite number (NaN/Infinity); not sent")
            return None
        return call_async(message, callback, errback)

    if send is not None:
        ros.send_on_ready = send_on_ready
    if call_sync is not None:
        ros.call_sync_service = call_sync_service
    if call_async is not None:
        ros.call_async_service = call_async_service
    return ros


class RosFleet:
    """Live fleet over rosbridge."""

    def __init__(self, host, port, events_fn=None, flight_store=None):
        self.host, self.port = host, port
        self._events_fn = events_fn
        self._flight_store = flight_store
        self._version_fn = None
        self._ros = None
        self._lock = threading.Lock()
        self._pub_lock = threading.Lock()  # publisher/subscription setup only; never taken by roslibpy callbacks
        self._states = {}   # name -> latest DroneState dict
        self._seen = {}     # name -> monotonic time of last message
        self._topics = {}   # name -> roslibpy.Topic
        self.target_alt = {}  # name -> last commanded altitude (m above PX4 Home)
        self._event_topics = {}  # name -> /<name>/mode_completed subscription
        self.on_mode_completed = None  # callback(name, msg), set by the app
        self.on_state = None  # callback(name, msg), set by the app
        self._last_completed = {}  # name -> ((mode, result), monotonic time) of the last mode_completed
        self._cap_topics = {}    # name -> /<name>/capabilities subscription (drone_core 1e42acf+)
        self._caps = {}          # name -> {"modes": [...], "drone_core_build": ...}
        self._comp_topics = {}   # name -> /<name>/px4_companion_status subscription (mavlink_rx_age_s)
        self._comp_rx = {}       # name -> (rx_mono, mavlink_rx_age_s)
        self._onboard_flight_topics = {}  # name -> /<name>/onboard_flights subscription
        self._onboard_flights_index = {}  # name -> latest list[dict] from /<name>/onboard_flights
        self._needs_index_refresh = set()  # drone names that just reconnected from an offline gap
        self._det_topics = {}    # name -> /<name>/detections subscription (object detector)
        self._dets = {}          # name -> latest detections dict + "received"
        self._trackers = {}      # name -> DetectionTracker ("seen in N frames at the same spot")
        self._sightings = {}     # name -> Sightings (confirmed objects, one per spot)
        self._fence_pubs = {}    # name -> /<name>/geofence publisher (latched JSON for the drone's fence loader)
        self._fence_status_topics = {}  # name -> /<name>/geofence_status subscription
        self._fence_status = {}  # name -> latest /<name>/geofence_status {"hash", "error", ...}
        self._fence_pushed_hash = {}  # name -> latest configured fence hash pushed by fleet_api
        self._gcs_hb_pubs = {}   # name -> /<px4_ns>/in/telemetry_status publisher (PX4 GCS heartbeat)
        self._gcs_hb_sent = {}   # name -> monotonic time of last GCS heartbeat
        self._flight_logs = {}   # name -> active flight recording dict
        self.on_sighting = None  # callback(name, sighting dict) for each new sighting, set by the app
        self._traffic_pubs = {}  # name -> /<name>/traffic/feed publisher (drone_interfaces/msg/TrafficFeed)
        self._bvlos_pubs = {}    # name -> /<name>/bvlos_mode publisher (std_msgs/msg/Bool, latched)
        self._bvlos_enabled = False
        self._traffic_topics = {}  # name -> (onboard, status, avoidance) subscriptions
        self.on_traffic_onboard = None    # callback(name, msg dict): onboard ADS-B receiver TrafficFeed
        self.on_traffic_status = None     # callback(name, msg dict): onboard TrafficStatus
        self.on_traffic_avoidance = None  # callback(name, msg dict): onboard TrafficAvoidance
        self._lz_topics = {}     # name -> /<name>/lz_status subscription (onboard landing-spot check)
        self._lz = {}            # name -> latest LzStatus dict + "received" (unix time)
        self.on_lz_status = None  # callback(name, msg dict) for every /<name>/lz_status, set by the app
        self.on_caps = None  # callback(name) after every /<name>/capabilities, set by the app
        self._stop = threading.Event()
        self._backfill_wake = threading.Event()
        self._thread = None
        self._backfill_thread = None

    # -- lifecycle ---------------------------------------------------------

    def start(self):
        self._thread = threading.Thread(target=self._discovery_loop, name="fleet-discovery", daemon=True)
        self._thread.start()
        self._backfill_thread = threading.Thread(
            target=self._backfill_loop, name="fleet-onboard-backfill", daemon=True
        )
        self._backfill_thread.start()

    def stop(self):
        self._stop.set()
        self._backfill_wake.set()
        ros, self._ros = self._ros, None
        self._close_ros(ros)

    @property
    def connected(self):
        return self._ros is not None and self._ros.is_connected

    @staticmethod
    def _close_ros(ros):
        """Stop background retries, close any open socket, and detach its Twisted log observer."""
        if ros is None:
            return
        factory = getattr(ros, "factory", None)
        if factory is None:
            try:
                ros.close()
            except Exception:
                pass
            return
        try:
            from twisted.internet import reactor

            def _shutdown():
                try:
                    factory.stopTrying()
                except Exception:
                    pass
                proto = getattr(factory, "_proto", None)
                if proto is not None:
                    proto._manual_disconnect = True
                    try:
                        proto.sendClose()
                    except Exception:
                        pass
                conn = getattr(factory, "connector", None)
                if conn is not None:
                    try:
                        conn.disconnect()
                    except Exception:
                        pass

            if reactor.running:
                reactor.callFromThread(_shutdown)
            else:
                _shutdown()
        except Exception:
            try:
                ros.close()
            except Exception:
                pass
        try:
            factory.remove_all_listeners()
        except Exception:
            pass
        mgr = getattr(factory, "_manager", None)
        obs = getattr(mgr, "_log_observer", None)
        if obs is not None:
            try:
                obs.stop()
            except Exception:
                pass

    def _ensure_connected(self):
        if self.connected:
            return True
        if self._ros is not None:
            return False
        ros = None
        try:
            log.info("connecting to rosbridge %s:%s", self.host, self.port)
            ros = guard_non_finite(roslibpy.Ros(host=self.host, port=self.port))
            factory = getattr(ros, "factory", None)
            if factory is not None:
                factory.maxDelay = DISCOVERY_INTERVAL
                factory.noisy = False
                ros.on("ready", lambda *_: log.info("connected to rosbridge %s:%s", self.host, self.port))
            with self._lock:
                self._topics.clear()  # subscriptions died with the old connection
                self._event_topics.clear()
                self._cap_topics.clear()
                self._comp_topics.clear()
                self._comp_rx.clear()
                self._onboard_flight_topics.clear()
                self._det_topics.clear()
                self._lz_topics.clear()
                self._fence_pubs.clear()
                self._fence_status_topics.clear()
                self._traffic_pubs.clear()
                self._bvlos_pubs.clear()
                self._traffic_topics.clear()
                self._gcs_hb_pubs.clear()
            self._ros = ros
            ros.run(timeout=DISCOVERY_INTERVAL)
            self._backfill_wake.set()
            return True
        except roslibpy.core.RosTimeoutError as e:
            log.warning("rosbridge connect failed: %s (retrying in background)", e)
            return self.connected
        except Exception as e:
            log.warning("rosbridge connect failed: %s", e)
            self._ros = None
            self._close_ros(ros)
            return False

    def _reconnect(self, why):
        """Drop the rosbridge link so the next _ensure_connected builds a new one.

        After a rosbridge restart roslibpy can come back half-alive: topic messages still arrive
        but service calls (including rosapi) never get a response. Seen 2026-10-28.
        """
        log.warning("reconnecting to rosbridge: %s", why)
        ros, self._ros = self._ros, None
        self._close_ros(ros)

    def _discovery_loop(self):
        failures = 0
        while not self._stop.is_set():
            if self._ensure_connected():
                try:
                    topics = self._ros.get_topics()
                    names = sorted({t.split("/")[1] for t in topics
                                    if t.endswith("/drone_state") and t.count("/") == 2})
                    for name in names:
                        if name not in self._topics:
                            self._subscribe(name)
                        if name not in self._event_topics and f"/{name}/mode_completed" in topics:
                            self._subscribe_events(name)
                        if name not in self._cap_topics and f"/{name}/capabilities" in topics:
                            self._subscribe_caps(name)
                        if name not in self._comp_topics and f"/{name}/px4_companion_status" in topics:
                            self._subscribe_companion_status(name)
                        if name not in self._onboard_flight_topics and f"/{name}/onboard_flights" in topics:
                            self._subscribe_onboard_flights(name)
                        if name not in self._fence_status_topics and f"/{name}/geofence_status" in topics:
                            self._subscribe_fence_status(name)
                        if name not in self._traffic_topics and (
                            f"/{name}/traffic/onboard" in topics
                            or f"/{name}/traffic/status" in topics
                            or f"/{name}/traffic/avoidance" in topics
                        ):
                            self._subscribe_traffic(name)
                        if name not in self._traffic_pubs:
                            self._advertise_traffic(name)
                        if name not in self._bvlos_pubs:
                            self._publish_bvlos_to(name, self._bvlos_enabled)
                        if name not in self._det_topics and f"/{name}/detections" in topics:
                            self._subscribe_detections(name)
                        if name not in self._lz_topics and f"/{name}/lz_status" in topics:
                            self._subscribe_lz_status(name)
                        if hasattr(self._ros, "is_connected"):
                            self._publish_gcs_heartbeat(name, topics)
                    failures = 0
                except Exception as e:
                    failures += 1
                    log.warning("discovery failed (%d in a row): %s", failures, e)
                    if failures >= 3:
                        failures = 0
                        self._reconnect("rosapi calls keep failing")
            self._stop.wait(DISCOVERY_INTERVAL)

    @staticmethod
    def _versioned_topic(base, topics):
        """Return the highest numerically versioned `<base>_v<N>` topic in `topics`, else `<base>` if present."""
        prefix = f"{base}_v"
        versioned = sorted(
            (t for t in topics if t.startswith(prefix) and t[len(prefix):].isdigit()),
            key=lambda t: int(t[len(prefix):]),
        )
        if versioned:
            return versioned[-1]
        return base if base in topics else None

    @classmethod
    def _vehicle_status_topic(cls, ns, topics):
        """Return the active PX4 VehicleStatus topic in `ns` (v1.18: vehicle_status_v4; unversioned fallback)."""
        return cls._versioned_topic(f"{ns}/out/vehicle_status", topics)

    @classmethod
    def _telemetry_status_topic(cls, ns, topics):
        """Return the active PX4 TelemetryStatus input topic in `ns`, or None if not present in `topics`."""
        return cls._versioned_topic(f"{ns}/in/telemetry_status", topics)

    def _px4_ns(self, name, topics):
        if name.startswith("drone") and name[5:].isdigit():
            num = int(name[5:])
            if num < 1:
                return None
            cand = "/fmu" if num == 1 else f"/px4_{num - 1}/fmu"
        elif any(t.startswith("/px4_") for t in topics):
            return None
        else:
            cand = "/fmu"
        if self._telemetry_status_topic(cand, topics) is not None or self._vehicle_status_topic(cand, topics) is not None:
            return cand
        return None

    def _publish_gcs_heartbeat(self, name, topics):
        ns = self._px4_ns(name, topics)
        if not ns:
            return
        hb_topic = self._telemetry_status_topic(ns, topics)
        if not hb_topic:
            return
        ros = self._ros
        if ros is None:
            return
        with self._pub_lock:
            with self._lock:
                pub = self._gcs_hb_pubs.get(name)
            if pub is None or getattr(pub, "name", None) != hb_topic or getattr(pub, "ros", None) is not ros:
                if pub is not None and getattr(pub, "ros", None) is ros:
                    try:
                        pub.unadvertise()
                    except Exception:
                        pass
                pub = roslibpy.Topic(ros, hb_topic, "px4_msgs/msg/TelemetryStatus")
                pub.advertise()
                with self._lock:
                    if self._ros is ros:
                        self._gcs_hb_pubs[name] = pub
        self._send_gcs_hb(name)

    def _subscribe(self, name):
        # 4 Hz per drone. The cloud-to-sim link carries only ~50 KB/s; at 10 Hz the (now larger) DroneState of
        # 3 drones filled it and service replies queued behind it for seconds (measured with ss -tni).
        topic = roslibpy.Topic(self._ros, f"/{name}/drone_state", "drone_interfaces/msg/DroneState",
                               throttle_rate=250, queue_length=1)
        topic.subscribe(lambda msg, n=name: self._on_state(n, msg))
        with self._lock:
            self._topics[name] = topic
            bvlos_en = self._bvlos_enabled
        self._advertise_traffic(name)
        self._publish_bvlos_to(name, bvlos_en)
        log.info("tracking %s", name)

    def _subscribe_events(self, name):
        # PX4 publishes mode_completed when Takeoff, Land, RTL or Mission finish on their own; not on a user mode
        # switch or a failsafe (px4_msgs ModeCompleted.msg). On PX4 v1.18 an RTL that lands also reports it
        # (AUTO_RTL, SUCCESS) once landed, every navigator cycle until disarm (src/modules/navigator/rtl_direct.cpp:
        # 199-201, 119-121; navigator_main.cpp:926-929), like Land; v1.15.4 sent nothing for it.
        topic = roslibpy.Topic(self._ros, f"/{name}/mode_completed", "drone_interfaces/msg/ModeCompleted", queue_length=10)
        topic.subscribe(lambda msg, n=name: self._on_mode_completed(n, msg))
        with self._lock:
            self._event_topics[name] = topic
        log.info("tracking %s mode_completed", name)

    def _subscribe_caps(self, name):
        # Which onboard modes (job plugins) the drone has: retained JSON, ~230 bytes every 5 s.
        topic = roslibpy.Topic(self._ros, f"/{name}/capabilities", "std_msgs/String", queue_length=1)
        topic.subscribe(lambda msg, n=name: self._on_caps(n, msg))
        with self._lock:
            self._cap_topics[name] = topic
        log.info("tracking %s capabilities", name)

    def _subscribe_companion_status(self, name):
        topic = roslibpy.Topic(self._ros, f"/{name}/px4_companion_status", "std_msgs/String", queue_length=1)
        topic.subscribe(lambda msg, n=name: self._on_companion_status(n, msg))
        with self._lock:
            self._comp_topics[name] = topic
        log.info("tracking %s px4_companion_status", name)

    def _on_companion_status(self, name, msg):
        try:
            d = json.loads(msg.get("data") or "{}")
        except ValueError:
            return
        if not isinstance(d, dict) or "mavlink_rx_age_s" not in d:
            return
        raw = d.get("mavlink_rx_age_s")
        age = float(raw) if isinstance(raw, (int, float)) and not isinstance(raw, bool) and math.isfinite(float(raw)) else None
        with self._lock:
            self._comp_rx[name] = (time.monotonic(), age)

    def _subscribe_onboard_flights(self, name):
        topic = roslibpy.Topic(self._ros, f"/{name}/onboard_flights", "std_msgs/String", queue_length=1)
        topic.subscribe(lambda msg, n=name: self._on_onboard_flights(n, msg))
        with self._lock:
            self._onboard_flight_topics[name] = topic
            self._needs_index_refresh.add(name)
        self._backfill_wake.set()
        log.info("tracking %s onboard_flights", name)

    def _on_onboard_flights(self, name, msg):
        try:
            payload = json.loads(msg.get("data") or "{}")
        except ValueError:
            return
        flights_list = payload.get("flights") if isinstance(payload, dict) else None
        if not isinstance(flights_list, list):
            return
        with self._lock:
            self._onboard_flights_index[name] = [f for f in flights_list if isinstance(f, dict)]
        self._backfill_wake.set()

    def _subscribe_traffic(self, name):
        """Drone side typed topics: /<name>/traffic/onboard (TrafficFeed), /<name>/traffic/status (TrafficStatus),
        and /<name>/traffic/avoidance (TrafficAvoidance)."""
        ros = self._ros
        if ros is None:
            return
        with self._pub_lock:
            with self._lock:
                existing = self._traffic_topics.get(name)
            if existing is not None and getattr(existing[0], "ros", None) is ros:
                return

            def cb(kind, n, msg):
                if not isinstance(msg, dict):
                    return
                fn = (
                    self.on_traffic_onboard if kind == "onboard"
                    else self.on_traffic_status if kind == "status"
                    else self.on_traffic_avoidance
                )
                if fn:
                    try:
                        fn(n, msg)
                    except Exception:
                        log.exception("traffic/%s handler failed", kind)

            tonb = roslibpy.Topic(ros, f"/{name}/traffic/onboard", "drone_interfaces/msg/TrafficFeed", queue_length=1)
            tonb.subscribe(lambda m, n=name: cb("onboard", n, m))
            tst = roslibpy.Topic(ros, f"/{name}/traffic/status", "drone_interfaces/msg/TrafficStatus",
                                 throttle_rate=500, queue_length=1)
            tst.subscribe(lambda m, n=name: cb("status", n, m))
            tav = roslibpy.Topic(ros, f"/{name}/traffic/avoidance", "drone_interfaces/msg/TrafficAvoidance", queue_length=10)
            tav.subscribe(lambda m, n=name: cb("avoidance", n, m))
            with self._lock:
                if self._ros is ros:
                    self._traffic_topics[name] = (tonb, tst, tav)
            log.info("tracking %s traffic/{onboard,status,avoidance}", name)

    def _advertise_traffic(self, name):
        ros = self._ros
        if ros is None:
            return None
        with self._pub_lock:
            with self._lock:
                pub = self._traffic_pubs.get(name)
            if pub is not None and getattr(pub, "ros", None) is ros:
                return pub
            pub = roslibpy.Topic(ros, f"/{name}/traffic/feed", "drone_interfaces/msg/TrafficFeed", queue_length=1)
            pub.advertise()
            with self._lock:
                if self._ros is ros:
                    self._traffic_pubs[name] = pub
            return pub

    def publish_traffic(self, name, msg):
        """Nearby aircraft for the drone's onboard traffic_bridge: typed /<name>/traffic/feed, ~1 Hz."""
        if not self.connected:
            return
        with self._lock:
            pub = self._traffic_pubs.get(name)
            subscribed = name in self._traffic_topics
        if not subscribed:
            self._subscribe_traffic(name)
        if pub is None:
            pub = self._advertise_traffic(name)
        if pub is not None:
            pub.publish(roslibpy.Message(msg))

    def _publish_bvlos_to(self, name, enabled):
        ros = self._ros
        if ros is None or not self.connected:
            return
        with self._pub_lock:
            with self._lock:
                pub = self._bvlos_pubs.get(name)
            if pub is None or getattr(pub, "ros", None) is not ros:
                pub = roslibpy.Topic(ros, f"/{name}/bvlos_mode", "std_msgs/msg/Bool", latch=True)
                pub.advertise()
                with self._lock:
                    if self._ros is ros:
                        self._bvlos_pubs[name] = pub
        try:
            pub.publish(roslibpy.Message({"data": bool(enabled)}))
        except Exception:
            log.exception("bvlos_mode publish failed for %s", name)

    def publish_bvlos_mode(self, enabled):
        with self._lock:
            self._bvlos_enabled = bool(enabled)
            names = sorted(set(self._states) | set(self._topics))
        if not self.connected:
            return
        for name in names:
            self._publish_bvlos_to(name, enabled)

    def _subscribe_detections(self, name):
        # Object detector output: std_msgs/String JSON {"stamp", "model", "fps", "objects": [...]}, ~1 KB,
        # published at <=5 Hz on the drone side; 2 Hz is plenty here and keeps the link budget (~50 KB/s).
        topic = roslibpy.Topic(self._ros, f"/{name}/detections", "std_msgs/String", throttle_rate=500, queue_length=1)
        topic.subscribe(lambda msg, n=name: self._on_detections(n, msg))
        with self._lock:
            self._det_topics[name] = topic
        log.info("tracking %s detections", name)

    def _on_detections(self, name, msg):
        try:
            d = json.loads(msg.get("data") or "{}")
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        objs = []
        for o in (d.get("objects") or [])[:20]:
            try:
                box = [min(1.0, max(0.0, float(v))) for v in o.get("box", [])][:4]
                if len(box) == 4:
                    objs.append({"label": str(o.get("label", "?"))[:40], "score": round(float(o.get("score", 0)), 3), "box": box})
            except (TypeError, ValueError, AttributeError):
                continue
        cam = d.get("camera") if isinstance(d.get("camera"), dict) else None
        pose = d.get("pose") if isinstance(d.get("pose"), dict) else None
        now = time.time()
        with self._lock:
            state = self._states.get(name)
            tracker = self._trackers.setdefault(name, DetectionTracker())
        s = state or {}
        home = home_of_state(s)
        # The detector's pose is in PX4's local frame (from the EKF origin); everything here is from PX4 Home.
        pose = home_relative_pose(pose, home)
        here = home_ne(s, home)
        # Ground spot of each object, with the drone's position at the time the message arrived:
        # N/E/heading from the detector's time-matched pose when it sends one, height always ours
        # (above PX4 Home). No Home: no height and no N/E, so no ground spot.
        if cam:
            p = pose or {}
            s_hdg = s.get("compass_heading") if s.get("compass_heading_valid") is not False else None
            gpose = {"north": p.get("north", here[0] if here else None),
                     "east": p.get("east", here[1] if here else None),
                     "alt": height_above_home(s), "heading_deg": p.get("heading_deg", s_hdg),
                     # tilt: the detector's time-matched one if it sends it, else our latest telemetry
                     "roll_deg": p.get("roll_deg", s.get("roll_deg")), "pitch_deg": p.get("pitch_deg", s.get("pitch_deg"))}
            for o in objs:
                g = ground_point(o["box"], cam, gpose)
                o["ground"] = {"north": g[0], "east": g[1]} if g else None
            origin = (gpose["north"], gpose["east"])
        else:
            origin = (None, None)
        new = tracker.update(objs, now, origin)
        with self._lock:
            sightings = self._sightings.setdefault(name, Sightings(name))
        fresh = sightings.update(tracker, new, now, s.get("latitude"), s.get("longitude"),
                                 here[0] if here else None, here[1] if here else None, objs)
        for sighting in fresh:
            if self.on_sighting:
                try:
                    self.on_sighting(name, sighting)
                except Exception:
                    log.exception("sighting handler failed")
        with self._lock:
            self._dets[name] = {"objects": objs, "tracks": tracker.tracks(now), "model": d.get("model"),
                                "fps": d.get("fps"), "stamp": d.get("stamp"), "camera": cam, "pose": pose,
                                "received": now}

    def _subscribe_lz_status(self, name):
        # Onboard landing-spot check (drone_landing): ~400 bytes at 2 Hz and on every event. Not throttled, so no
        # event (occupied, diverting, not checked) is dropped between two status messages.
        topic = roslibpy.Topic(self._ros, f"/{name}/lz_status", "drone_interfaces/msg/LzStatus", queue_length=10)
        topic.subscribe(lambda msg, n=name: self._on_lz_status(n, msg))
        with self._lock:
            self._lz_topics[name] = topic
        log.info("tracking %s lz_status", name)

    def _on_lz_status(self, name, msg):
        if not isinstance(msg, dict):
            return
        with self._lock:
            self._lz[name] = {**msg, "received": time.time()}
        if self.on_lz_status:
            try:
                self.on_lz_status(name, msg)
            except Exception:
                log.exception("lz_status handler failed")

    def lz_status(self, name, max_age=LZ_STATUS_STALE_S):
        """Latest onboard landing-check status for the drone if fresher than max_age seconds, else None."""
        with self._lock:
            d = self._lz.get(name)
        if not d or time.time() - d["received"] > max_age:
            return None
        return {**d, "age": round(time.time() - d["received"], 2)}

    def _subscribe_fence_status(self, name):
        ros = self._ros
        if ros is None:
            return
        with self._pub_lock:
            with self._lock:
                existing = self._fence_status_topics.get(name)
            if existing is not None and getattr(existing, "ros", None) is ros:
                return
            st = roslibpy.Topic(ros, f"/{name}/geofence_status", "std_msgs/String", queue_length=1)
            st.subscribe(lambda m, n=name: self._on_fence_status(n, m))
            with self._lock:
                if self._ros is ros:
                    self._fence_status_topics[name] = st
            log.info("tracking %s geofence_status", name)

    def publish_geofence(self, name, msg):
        """The fence for the drone's onboard loader (drone side: MAVLink FENCE upload to PX4).
        {"fence": {"inclusion", "exclusions", "max_altitude_m"} | null, "hash"}; it answers on
        /<name>/geofence_status with the hash it loaded (or an error)."""
        if not self.connected:
            return
        ros = self._ros
        if ros is None:
            return
        with self._lock:
            pub = self._fence_pubs.get(name)
            has_st = name in self._fence_status_topics
        if not has_st:
            self._subscribe_fence_status(name)
        if pub is None:
            with self._pub_lock:
                with self._lock:
                    pub = self._fence_pubs.get(name)
                if pub is None or getattr(pub, "ros", None) is not ros:
                    pub = roslibpy.Topic(ros, f"/{name}/geofence", "std_msgs/String", latch=True)
                    pub.advertise()
                    with self._lock:
                        if self._ros is ros:
                            self._fence_pubs[name] = pub
        if isinstance(msg, dict) and msg.get("hash"):
            with self._lock:
                self._fence_pushed_hash[name] = msg.get("hash")
        pub.publish(roslibpy.Message({"data": json.dumps(msg)}))

    def _on_fence_status(self, name, msg):
        try:
            s = json.loads(msg.get("data") or "{}")
        except ValueError:
            return
        if isinstance(s, dict):
            with self._lock:
                self._fence_status[name] = s

    def geofence_status(self, name):
        with self._lock:
            return self._fence_status.get(name)

    def geofence_configured_hash(self, name):
        with self._lock:
            return self._fence_pushed_hash.get(name)

    def sightings(self, name, since=0.0):
        """Sightings for the drone (newest last), optionally only those seen since a unix time."""
        with self._lock:
            s = self._sightings.get(name)
        return s.list(since) if s else []

    def detections(self, name, max_age=3.0):
        """Latest detections for the drone if fresher than max_age seconds, else None."""
        with self._lock:
            d = self._dets.get(name)
        if not d or time.time() - d["received"] > max_age:
            return None
        return {**d, "age": round(time.time() - d["received"], 2)}

    def _on_caps(self, name, msg):
        try:
            c = json.loads(msg.get("data") or "{}")
        except ValueError:
            return
        entry = {
            "modes": c.get("modes") or [],
            "drone_core_git_sha": c.get("drone_core_git_sha"),
            "drone_core_image_digest": c.get("drone_core_image_digest"),
            "drone_core_build": c.get("drone_core_build"),
            "px4_params": c.get("px4_params") if isinstance(c.get("px4_params"), dict) else None,
            # PX4 firmware/Remote ID/logger health for the pre-flight gate.
            # px4_firmware_version goes null when the drone's MAVLink link to PX4 is stale.
            "px4_firmware_version": c.get("px4_firmware_version"),
            "px4_git_sha": c.get("px4_git_sha"),
            "remote_id": c.get("remote_id") if isinstance(c.get("remote_id"), dict) else None,
            "onboard_logger_ok": c.get("onboard_logger_ok"),
            "onboard_disk_free_mb": c.get("onboard_disk_free_mb"),
            "px4_link_ok": c.get("px4_link_ok"),
            "px4_link_age_s": c.get("px4_link_age_s"),
            # drone_patrol / drone_landing silent in flight (drone_core onboard_node_watch)
            "onboard_nodes_lost": [str(x) for x in c.get("onboard_nodes_lost") or [] if x],
            # drone_landing's freshness judged onboard ({"heartbeat_fresh"}; null until it reported once)
            "landing": c.get("landing") if isinstance(c.get("landing"), dict) else None,
            "received": time.time(),
        }
        if "mavlink_rx_age_s" in c:
            entry["mavlink_rx_age_s"] = c.get("mavlink_rx_age_s")
        with self._lock:
            self._caps[name] = entry
        if getattr(self, "on_caps", None):
            try:
                self.on_caps(name)
            except Exception:
                log.exception("capabilities handler failed")

    def capabilities(self, name):
        """{"modes": [{"name", "nav_state", "registered", "heartbeat_fresh", "version"}], ...} or None."""
        with self._lock:
            c = self._caps.get(name)
            if not c:
                return None
            out = dict(c)
            comp = (getattr(self, "_comp_rx", None) or {}).get(name)
        if comp is not None and ("mavlink_rx_age_s" not in out or out["mavlink_rx_age_s"] is None):
            rx_mono, raw_age = comp
            since_rx = max(0.0, time.monotonic() - rx_mono)
            if raw_age is None:
                out["mavlink_rx_age_s"] = None
            elif since_rx > 2.5:
                out["mavlink_rx_age_s"] = round(raw_age + since_rx, 1)
            else:
                out["mavlink_rx_age_s"] = raw_age
        if "mavlink_rx_age_s" in out:
            # Same freshness as the pre-flight check. drone_core's own px4_link_ok comes from a slower file the
            # spooler rewrites, and stayed true through seconds of MAVLink loss.
            age = out["mavlink_rx_age_s"]
            fresh = isinstance(age, (int, float)) and not isinstance(age, bool) and math.isfinite(age)
            out["px4_link_age_s"] = age if fresh else None
            out["px4_link_ok"] = fresh and age <= preflightmod.MAVLINK_MAX_AGE_S
        return out

    def _on_mode_completed(self, name, msg):
        # drone_core can repeat the same completion for a couple of seconds (AUTO_LAND: ~40 copies
        # in 2 s after touchdown, 2026-10-29); one is the event, the rest would flood the log.
        key, now = (msg.get("mode"), msg.get("result")), time.monotonic()
        with self._lock:
            last = self._last_completed.get(name)
            self._last_completed[name] = (key, now)
        if last and last[0] == key and now - last[1] < MODE_COMPLETED_REPEAT_S:
            return
        log.info("%s mode_completed %s", name, msg)
        if self.on_mode_completed:
            try:
                self.on_mode_completed(name, msg)
            except Exception:
                log.exception("mode_completed handler failed")

    def _send_gcs_hb(self, name):
        now = time.monotonic()
        with self._lock:
            pub = self._gcs_hb_pubs.get(name)
            last = self._gcs_hb_sent.get(name, 0.0)
            if not pub or now - last < 0.9:
                return
            self._gcs_hb_sent[name] = now
        try:
            pub.publish(roslibpy.Message({"timestamp": 0, "heartbeat_type_gcs": True}))
        except Exception:
            pass

    def _get_flight_store(self):
        if self._flight_store is None:
            fdir = os.environ.get("FLEET_API_FLIGHTS", "~/.local/state/droneos/flights")
            self._flight_store = flightsmod.FlightStore(fdir)
        return self._flight_store

    def _fetch_onboard_flight_samples(self, name, flight_id, chunk_limit=200):
        return self._fetch_onboard_flight(name, flight_id, chunk_limit)[0]

    def _fetch_onboard_flight(self, name, flight_id, chunk_limit=200):
        """-> (samples, meta): the spooled telemetry and the flight's onboard metadata (incl. onboard events)."""
        samples = []
        meta = {}
        offset = 0
        for _ in range(250):
            res = self.call(
                name,
                "get_onboard_flight",
                "drone_interfaces/srv/GetOnboardFlight",
                {"flight_id": str(flight_id), "offset": int(offset), "limit": int(chunk_limit)},
            )
            lines = res.get("samples_jsonl") or []
            if not meta:
                try:
                    meta = json.loads(res.get("metadata_json") or "{}")
                except ValueError:
                    meta = {}
            for line in lines:
                if not line:
                    continue
                row = json.loads(line)
                if isinstance(row, dict):
                    samples.append(row)
            if not res.get("has_more") or not lines:
                break
            offset += len(lines)
        return samples, (meta if isinstance(meta, dict) else {})

    def _refresh_onboard_index(self, name):
        try:
            res = self.call(
                name,
                "get_onboard_flight",
                "drone_interfaces/srv/GetOnboardFlight",
                {"flight_id": "", "offset": 0, "limit": 1},
            )
            meta = json.loads(res.get("metadata_json") or "{}")
            flights_list = meta.get("flights") if isinstance(meta, dict) else None
            if isinstance(flights_list, list):
                with self._lock:
                    self._onboard_flights_index[name] = [f for f in flights_list if isinstance(f, dict)]
        except Exception as e:
            log.debug("onboard index refresh skipped for %s: %s", name, e)

    def _sync_onboard_flights_once(self):
        if not self.connected:
            return
        store = self._get_flight_store()
        with self._lock:
            refresh_names = list(self._needs_index_refresh)
            self._needs_index_refresh.clear()
        for name in refresh_names:
            if not self.connected:
                return
            self._refresh_onboard_index(name)
        with self._lock:
            snapshot = {k: list(v) for k, v in self._onboard_flights_index.items()}
        for name, entries in snapshot.items():
            ids = {e.get("id") for e in entries}
            for entry in reversed(entries):
                if self._stop.is_set() or not self.connected:
                    return
                claimed = ids - {entry.get("id")}   # the drone's other flights (FlightStore.find_matching_flight_id)
                try:
                    needs_samples, needs_ulog_only, target_id = store.needs_onboard_sync(name, entry, claimed)
                    if not needs_samples and not needs_ulog_only:
                        continue
                    if needs_samples:
                        open_rec = None
                        t0 = flightsmod._f(entry.get("start_time"), 0.0)
                        t1 = flightsmod._f(entry.get("end_time"), 0.0)
                        with self._lock:
                            cur_rec = self._flight_logs.get(name)
                            # The ground's still-open record of this flight (link lost before the disarm) started
                            # before the drone disarmed. One that started after is the next flight, re-armed
                            # within seconds: merging it would end that flight and copy this one into its id.
                            if (
                                cur_rec is not None
                                and entry.get("complete")
                                and (t0 - 15.0) <= cur_rec.get("start_t", 0.0) < t1
                            ):
                                open_rec = self._flight_logs.pop(name, None)
                        onboard_samples, onboard_meta = self._fetch_onboard_flight(name, entry["id"])
                        if isinstance(onboard_meta.get("events"), list):
                            entry = {**entry, "events": onboard_meta["events"]}
                        sync_vstamp = flightsmod.build_version_stamp(
                            caps=self.capabilities(name),
                            fence_st=self.geofence_status(name),
                            fence_configured_hash=self.geofence_configured_hash(name),
                        )
                        vstamp = (
                            flightsmod._merge_sync_version(open_rec.get("version"), sync_vstamp)
                            if (open_rec and open_rec.get("version"))
                            else sync_vstamp
                        )
                        rep = store.sync_onboard_flight(
                            name,
                            entry,
                            onboard_samples=onboard_samples,
                            extra_cloud_samples=(open_rec or {}).get("rows"),
                            events_fn=self._events_fn,
                            version=vstamp,
                            preferred_id=(open_rec or {}).get("id"),
                            claimed_ids=claimed,
                        )
                        if rep:
                            rec_info = rep.get("recording") or {}
                            log.info(
                                "onboard flight synced: %s (backfilled=%s, +%d samples, ulog=%s)",
                                rep["id"],
                                rec_info.get("onboard_backfilled"),
                                rec_info.get("backfilled_samples", 0),
                                rec_info.get("px4_ulog_sha256"),
                            )
                    elif needs_ulog_only:
                        rep = store.sync_onboard_flight(name, entry, onboard_samples=None, claimed_ids=claimed)
                        rec_info = (rep or {}).get("recording") or {}
                        if rep and entry.get("px4_ulog_sha256"):
                            log.info("onboard flight ulog digest stamped: %s (%s)", target_id,
                                     entry.get("px4_ulog_sha256"))
                        elif rep and rec_info.get("px4_ulog_status") == "pending":
                            log.debug("onboard flight ulog download: %s at %s B", target_id,
                                      rec_info.get("px4_ulog_bytes"))
                        elif rep:
                            log.info("onboard flight ulog status: %s (%s%s)", target_id,
                                     rec_info.get("px4_ulog_status"),
                                     f": {rec_info['px4_ulog_error']}" if rec_info.get("px4_ulog_error") else "")
                except Exception as e:
                    log.warning("onboard flight sync failed for %s/%s: %s", name, entry.get("id"), e)

    def _backfill_loop(self):
        while not self._stop.is_set():
            self._backfill_wake.wait(DISCOVERY_INTERVAL)
            self._backfill_wake.clear()
            if self._stop.is_set():
                break
            try:
                self._sync_onboard_flights_once()
            except Exception:
                log.exception("onboard flight backfill loop error")

    def _record_flight_sample(self, name, msg):
        armed = msg.get("arming_state") == "ARMED"
        now = time.time()
        fdir = str(self._get_flight_store().dir)
        with self._lock:
            rec = self._flight_logs.get(name)
        # Height above PX4 Home as drone_core reports it; null while Home is unknown.
        row = {"t": round(now, 3), **msg, "height_above_home": _r(height_above_home(msg), 2)}
        if armed:
            if rec is None:
                try:
                    os.makedirs(fdir, exist_ok=True)
                    ts_str = time.strftime("%Y%m%d-%H%M%S", time.gmtime(now))
                    fid = f"{ts_str}_{name}"
                    path = os.path.join(fdir, f"{fid}.jsonl")
                    vfn = getattr(self, "_version_fn", None)
                    init_vstamp = vfn(name) if callable(vfn) else flightsmod.build_version_stamp(
                        caps=self.capabilities(name),
                        fence_st=self.geofence_status(name),
                        fence_configured_hash=self.geofence_configured_hash(name),
                    )
                    rec = {
                        "id": fid,
                        "path": path,
                        "start_t": now,
                        "version": init_vstamp,
                        "rows": [],
                    }
                    with self._lock:
                        self._flight_logs[name] = rec
                    log.info("flight log started: %s", path)
                except Exception as e:
                    log.warning("flight log init failed: %s", e)
                    return
            rec["rows"].append(row)
            try:
                with open(rec["path"], "a") as fp:
                    fp.write(json.dumps(row) + "\n")
            except Exception:
                pass
        elif rec is not None:
            with self._lock:
                self._flight_logs.pop(name, None)
            rec["rows"].append(row)
            try:
                with open(rec["path"], "a") as fp:
                    fp.write(json.dumps(row) + "\n")
                evs = self._events_fn(name, rec["start_t"] - 5.0, now + 5.0) if self._events_fn else []
                end_vstamp = flightsmod.build_version_stamp(
                    caps=self.capabilities(name),
                    fence_st=self.geofence_status(name),
                    fence_configured_hash=self.geofence_configured_hash(name),
                )
                vstamp = dict(rec.get("version") or end_vstamp)
                if vstamp.get("px4_params") is None and end_vstamp.get("px4_params") is not None:
                    vstamp["px4_params"] = end_vstamp["px4_params"]
                    vstamp["px4_params_sha256"] = end_vstamp.get("px4_params_sha256")
                    vstamp["px4_params_source"] = end_vstamp.get("px4_params_source")
                if isinstance(end_vstamp.get("container_digests"), dict):
                    cd = dict(vstamp.get("container_digests") or {})
                    for ck, cv in end_vstamp["container_digests"].items():
                        if cd.get(ck) is None and cv is not None:
                            cd[ck] = cv
                    vstamp["container_digests"] = cd
                for k, v in end_vstamp.items():
                    if vstamp.get(k) is None and v is not None:
                        vstamp[k] = v
                with self._lock:
                    has_spooler = name in self._onboard_flights_index
                # Ground link dropped mid-flight and this drone spools onboard: the report is incomplete until
                # the backfill merges the drone's own log; say so instead of passing off a gapped report as final.
                pending = has_spooler and flightsmod.FlightStore.max_sample_gap(rec["rows"]) > flightsmod.BACKFILL_GAP_S
                report = flightsmod.build_report(rec["id"], name, rec["start_t"], now, rec["rows"], evs,
                                                 version=vstamp, recording={"backfill_pending": pending})
                # by a rename, like every report write: FlightStore.needs_onboard_sync keys on the store's file list
                self._get_flight_store()._atomic_write_text(
                    os.path.basename(rec["path"]).replace(".jsonl", ".report.json"), json.dumps(report, indent=2))
                log.info("flight report generated: %s (%s)", rec["id"], report.get("verdict"))
                self._backfill_wake.set()
            except Exception:
                log.exception("flight report generation failed")

    def _on_state(self, name, msg):
        now_mono = time.monotonic()
        reconnected_gap = False
        with self._lock:
            prev_seen = self._seen.get(name)
            if prev_seen is not None and (now_mono - prev_seen) >= STALE_AFTER:
                reconnected_gap = True
                if name in self._onboard_flight_topics:
                    self._needs_index_refresh.add(name)
            self._states[name] = msg
            self._seen[name] = now_mono
        self._send_gcs_hb(name)
        self._record_flight_sample(name, msg)
        if reconnected_gap:
            self._backfill_wake.set()
        if self.on_state:
            try:
                self.on_state(name, msg)
            except Exception:
                log.exception("state handler failed")

    # -- reads -------------------------------------------------------------

    def names(self):
        with self._lock:
            return sorted(self._states)

    def seen_age(self, name):
        """Seconds since the last drone_state from this drone, or None if never seen."""
        with self._lock:
            seen = self._seen.get(name)
        return None if seen is None else time.monotonic() - seen

    def snapshot(self, name):
        """(raw_state, online, home) or None if never seen; home = home_of_state(raw_state)."""
        with self._lock:
            if name not in self._states:
                return None
            online = time.monotonic() - self._seen[name] < STALE_AFTER
            state = dict(self._states[name])
        return state, online, home_of_state(state)

    # -- commands ----------------------------------------------------------

    def _call(self, name, service, service_type, args=None):
        if not self.connected:
            raise CommandError("not connected to the drones")
        svc = roslibpy.Service(self._ros, f"/{name}/{service}", service_type)
        try:
            result = dict(svc.call(roslibpy.ServiceRequest(args or {}), timeout=SERVICE_TIMEOUT))
        except Exception as e:
            raise CommandError(f"{service}: {e}") from e
        if result.get("success") is False:
            raise CommandError(f"{service}: {result.get('message') or 'failed'}")
        return result.get("message", "")

    def call(self, name, service, service_type, args=None):
        """Like _call, but returns the whole response."""
        if not self.connected:
            raise CommandError("not connected to the drones")
        svc = roslibpy.Service(self._ros, f"/{name}/{service}", service_type)
        try:
            result = dict(svc.call(roslibpy.ServiceRequest(args or {}), timeout=SERVICE_TIMEOUT))
        except Exception as e:
            raise CommandError(f"{service}: {e}") from e
        if result.get("success") is False:
            raise CommandError(f"{service}: {result.get('message') or 'failed'}")
        return result

    def trigger(self, name, service):
        return self._call(name, service, "std_srvs/srv/Trigger")

    def set_position(self, name, x, y, z, yaw):
        return self._call(name, "set_position", "drone_interfaces/srv/SetPosition",
                          {"x": float(x), "y": float(y), "z": float(z), "yaw": float(yaw)})

    def upload_mission(self, name, items, cruise_speed=None):
        req = {"waypoints": items}
        if cruise_speed is not None:  # older drone_core builds don't have the field
            req["cruise_speed"] = cruise_speed
        return self._call(name, "upload_mission", "drone_interfaces/srv/UploadMission", req)

    def mission_control(self, name, command):
        return self._call(name, "mission_control", "drone_interfaces/srv/MissionControl",
                          {"command": command, "item_index": 0})

    def mission_status(self, name):
        if not self.connected:
            raise CommandError("not connected to the drones")
        svc = roslibpy.Service(self._ros, f"/{name}/get_mission_status", "drone_interfaces/srv/GetMissionStatus")
        try:
            return dict(svc.call(roslibpy.ServiceRequest({}), timeout=SERVICE_TIMEOUT))
        except Exception as e:
            raise CommandError(f"get_mission_status: {e}") from e


# ---------------------------------------------------------------------------
# Operator-level commands, written once against any backend with trigger/set_position/snapshot
# ---------------------------------------------------------------------------

def _need(fleet, name):
    """(state, home) of an online drone; home is None while PX4 Home is unknown."""
    snap = fleet.snapshot(name)
    if snap is None:
        raise CommandError(f"unknown drone {name}")
    state, online, home = snap
    if not online:
        raise CommandError(f"{name} is offline")
    return state, home


def _need_home(name, home):
    if home is None:
        raise CommandError(f"{name}: PX4 Home is not known, so positions from Home and heights above Home "
                           "can't be used; wait for Home (GPS fix) and try again")
    return home


def cmd_arm(fleet, name, args):
    _need(fleet, name)
    return fleet.trigger(name, "arm")


def cmd_disarm(fleet, name, args):
    _need(fleet, name)
    return fleet.trigger(name, "disarm")


def cmd_land(fleet, name, args):
    _need(fleet, name)
    fleet.target_alt.pop(name, None)
    return fleet.trigger(name, "land")


def cmd_return_home(fleet, name, args):
    _need(fleet, name)
    fleet.target_alt.pop(name, None)
    return fleet.trigger(name, "return_to_launch")


def cmd_kill(fleet, name, args):
    """Emergency stop: PX4 force-disarm via drone_core; the result is drone_core's PX4-confirmed reply."""
    _need(fleet, name)
    fleet.target_alt.pop(name, None)
    return fleet.trigger(name, "kill")


MIN_ALTITUDE_M = 2.0
# DroneOS's own bounds, not PX4 values: an absolute height above Home (the common 120 m / 400 ft rule) and an
# orbit radius sanity bound. PX4's own limits (live GF_MAX_VER_DIST / GF_MAX_HOR_DIST) are checked as well.
DRONEOS_MAX_HEIGHT_M = 120.0
DRONEOS_MAX_ORBIT_RADIUS_M = 300.0


def _live_param(fleet, name, param):
    """A live PX4 param from the drone's capabilities, or None when not reported (or stale)."""
    caps = getattr(fleet, "capabilities", lambda n: None)(name)
    params = caps.get("px4_params") if isinstance(caps, dict) else None
    return _finite(params.get(param)) if isinstance(params, dict) else None


def _check_altitude(fleet, name, altitude):
    """Refuse (never clamp) a height above Home outside DroneOS's bounds or above PX4's GF_MAX_VER_DIST."""
    if not MIN_ALTITUDE_M <= altitude <= DRONEOS_MAX_HEIGHT_M:
        raise CommandError(f"altitude must be between {MIN_ALTITUDE_M:g} and {DRONEOS_MAX_HEIGHT_M:g} m "
                           f"({DRONEOS_MAX_HEIGHT_M:g} m is DroneOS's height limit)")
    ver = _live_param(fleet, name, "GF_MAX_VER_DIST")
    if ver is not None and ver > 0 and altitude > ver:
        raise CommandError(f"altitude {altitude:g} m is above {name}'s PX4 height limit "
                           f"GF_MAX_VER_DIST={ver:g} m above Home")
    return altitude


def _check_distance(fleet, name, dist_m, what):
    """Refuse (never clamp) a point `dist_m` from Home beyond PX4's GF_MAX_HOR_DIST (when that is > 0)."""
    hor = _live_param(fleet, name, "GF_MAX_HOR_DIST")
    if hor is not None and hor > 0 and dist_m > hor:
        raise CommandError(f"{what} is {dist_m:.0f} m from Home, beyond {name}'s PX4 limit "
                           f"GF_MAX_HOR_DIST={hor:g} m")


def _alt_arg(fleet, name, args, default=None):
    if args.get("altitude") is None:
        return default
    return _check_altitude(fleet, name, float(args["altitude"]))


def cmd_takeoff(fleet, name, args):
    """Take off in place to `altitude` m above PX4 Home (PX4 Takeoff mode; drone_core arms).
    Refused while Home is unknown: the height couldn't be shown or checked against the fence."""
    altitude = _alt_arg(fleet, name, args, 10.0)
    _, home = _need(fleet, name)
    _need_home(name, home)
    fleet.call(name, "takeoff_to", "drone_interfaces/srv/Takeoff", {"altitude": altitude})
    fleet.target_alt[name] = altitude
    return f"taking off to {altitude:g} m"


def _check_speed(speed, min_speed):
    max_speed = preflightmod.max_speed_mps()
    max_s = f"{max_speed:g}"
    if speed < min_speed:
        raise CommandError(f"speed must be {min_speed:g}-{max_s} m/s")
    if speed > max_speed:
        speed_s = f"{speed:g}"
        if speed_s == max_s:
            speed_s = repr(speed)
        raise CommandError(
            f"speed {speed_s} m/s is above the {max_s} m/s limit the fence margin is built for (MPC_XY_VEL_MAX)"
        )


def cmd_goto(fleet, name, args):
    """Fly to `north`/`east` m from home (PX4 reposition; holds there).
    Optional: `altitude` m above home (default: keep), `speed` m/s (1 to release `MPC_XY_VEL_MAX`), `heading` degrees."""
    try:
        north, east = float(args["north"]), float(args["east"])
    except (KeyError, TypeError, ValueError):
        raise CommandError("goto needs numeric north and east")
    state, home = _need(fleet, name)
    if state.get("arming_state") != "ARMED":
        raise CommandError(f"{name} is not flying; take off first")
    _need_home(name, home)
    altitude = _alt_arg(fleet, name, args, fleet.target_alt.get(name))
    _check_distance(fleet, name, math.hypot(north, east), "the target")
    raw_speed = args.get("speed")
    try:
        if isinstance(raw_speed, bool):
            raise TypeError("bool speed")
        speed = float(raw_speed) if raw_speed is not None else 0.0
    except (TypeError, ValueError):
        raise CommandError("goto needs numeric speed")
    if not math.isfinite(speed):
        raise CommandError("goto needs numeric speed")
    if speed:
        _check_speed(speed, 1.0)
    heading = float(args["heading"]) % 360 if args.get("heading") is not None else -1.0
    # drone_core's local frame is PX4's (from the EKF origin); it turns `altitude` above Home into AMSL itself.
    r = fleet.call(name, "goto_location", "drone_interfaces/srv/GotoLocation",
                   {"frame": 1, "latitude": 0.0, "longitude": 0.0,
                    "north": north + home["x"], "east": east + home["y"],
                    "altitude": altitude or 0.0, "speed": speed, "heading_deg": heading})
    if altitude:
        fleet.target_alt[name] = altitude
    dist = r.get("distance_m")
    return f"going to N{north:g} E{east:g}" + (f" at {altitude:g} m" if altitude else "") + \
        (f", {dist:.0f} m away" if isinstance(dist, (int, float)) else "")


def cmd_hold(fleet, name, args):
    """Stop and hover in place (PX4 Hold). Also ends a go-to, orbit or patrol."""
    _need(fleet, name)
    return fleet.trigger(name, "hold") or "holding position"


def cmd_orbit(fleet, name, args):
    """Circle `north`/`east` (m from home) at `radius` m and `speed` m/s (0.5 to release `MPC_XY_VEL_MAX`), nose to the centre.
    Optional: `altitude`, `clockwise` (default true), `face_center` (default true). Stop with hold/home/land."""
    try:
        if any(isinstance(args.get(k), bool) for k in ("north", "east", "radius", "speed")):
            raise TypeError("bool")
        north, east = float(args["north"]), float(args["east"])
        radius = float(args.get("radius", 20.0))
        speed = float(args.get("speed", 3.0))
    except (KeyError, TypeError, ValueError):
        raise CommandError("orbit needs numeric north, east, radius and speed")
    if not all(math.isfinite(x) for x in (north, east, radius, speed)):
        raise CommandError("orbit needs numeric north, east, radius and speed")
    if not 2.0 <= radius <= DRONEOS_MAX_ORBIT_RADIUS_M:
        raise CommandError(f"radius must be 2-{DRONEOS_MAX_ORBIT_RADIUS_M:g} m (DroneOS's orbit limit)")
    _check_speed(speed, 0.5)
    state, home = _need(fleet, name)
    if state.get("arming_state") != "ARMED":
        raise CommandError(f"{name} is not flying; take off first")
    _need_home(name, home)
    altitude = _alt_arg(fleet, name, args, fleet.target_alt.get(name))
    _check_distance(fleet, name, math.hypot(north, east) + radius, "the far side of the orbit")
    r = fleet.call(name, "orbit", "drone_interfaces/srv/Orbit",
                   {"frame": 1, "latitude": 0.0, "longitude": 0.0,
                    "north": north + home["x"], "east": east + home["y"],
                    "radius": radius, "speed": speed, "clockwise": bool(args.get("clockwise", True)),
                    "altitude": altitude or 0.0, "face_center": bool(args.get("face_center", True))})
    used = r.get("speed_used")
    note = f" (PX4 limits this radius to {used:.1f} m/s)" if isinstance(used, (int, float)) and used < speed - 0.05 else ""
    return f"orbiting N{north:g} E{east:g}, radius {radius:g} m{note}"


def _wait_for(fleet, name, done, timeout, what):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        snap = fleet.snapshot(name)
        if snap and snap[1] and done(snap[0]):
            return
        time.sleep(0.5)
    raise CommandError(f"{name}: timed out waiting to {what}")


def cmd_patrol(fleet, name, args):
    """Fly `route` ([[north, east], ...]) `loops` times at `altitude` (optional `speed` m/s, 1 to release `MPC_XY_VEL_MAX`), then return home and land.

    Runs ONBOARD in drone_core: once started it finishes even if this API, the VPS or the
    link goes away. Takes off first if needed. Abort with land or return_home.
    """
    route = args.get("route")
    try:
        route = [(float(n), float(e)) for n, e in route]
    except (TypeError, ValueError):
        raise CommandError("route must be a list of [north, east] points")
    if not 1 <= len(route) <= 100:
        raise CommandError("route needs 1 to 100 points")
    try:
        if isinstance(args.get("speed"), bool):
            raise TypeError("bool")
        altitude = float(args.get("altitude", 15.0))
        loops = int(args.get("loops", 1))
        hold = float(args.get("hold", 0.0))
        radius = float(args.get("radius", 2.0))
        speed = float(args["speed"]) if args.get("speed") is not None else None
    except (TypeError, ValueError):
        raise CommandError("altitude, loops, hold, radius and speed must be numbers")
    if speed is not None and not math.isfinite(speed):
        raise CommandError("altitude, loops, hold, radius and speed must be numbers")
    # Top speed comes from MPC_XY_VEL_MAX in the release manifest (PX4 truncates MPC_XY_CRUISE above it).
    if speed is not None:
        _check_speed(speed, 1.0)
    _check_altitude(fleet, name, altitude)
    far = max(math.hypot(n, e) for n, e in route)
    _check_distance(fleet, name, far, "a route point")
    if not 1 <= loops <= 50 or len(route) * loops > 500:
        raise CommandError("loops must be 1-50 (and at most 500 waypoints total)")
    if not 0 <= hold <= 300 or not 0.5 <= radius <= 20:
        raise CommandError("hold must be 0-300 s and radius 0.5-20 m")
    state, home = _need(fleet, name)
    _need_home(name, home)
    # drone_core refuses a new mission while one is running or paused (one job per drone).
    # Running: refuse here too. Paused: it's a leftover (whoever paused it no longer has a job), so stop it.
    try:
        ms = fleet.mission_status(name)
    except CommandError:
        ms = {}
    if ms.get("mission_running") and not ms.get("mission_paused"):
        raise CommandError(f"a patrol is already running on {name}; hold, land or return home first")
    if ms.get("mission_paused"):
        fleet.mission_control(name, "STOP")
    if state.get("arming_state") != "ARMED":
        cmd_takeoff(fleet, name, {"altitude": altitude})
        def at_altitude(s):
            h = height_above_home(s)
            return s.get("arming_state") == "ARMED" and h is not None and abs(h - altitude) <= 1.0
        _wait_for(fleet, name, at_altitude, 60, f"reach {altitude:g} m above Home")
        state, home = _need(fleet, name)
        _need_home(name, home)
    # drone_core flies every mission in its PATROL external mode on START; if PATROL is not
    # running and registered with PX4, START is refused rather than flying a fallback mode.
    # Mission items are PX4 local NED (from the EKF origin): route points and altitude are from/above Home.
    z = home["z"] - altitude
    items = [{"command": 16, "frame": 1, "latitude": n + home["x"], "longitude": e + home["y"], "altitude": z, "yaw": 0.0,
              "acceptance_radius": radius, "hold_time": hold, "autocontinue": True}
             for _ in range(loops) for n, e in route]
    items.append({"command": 20, "frame": 1, "latitude": 0.0, "longitude": 0.0, "altitude": 0.0, "yaw": 0.0,
                  "acceptance_radius": 0.0, "hold_time": 0.0, "autocontinue": True})  # return home and land
    fleet.upload_mission(name, items, speed)
    fleet.mission_control(name, "START")
    fleet.target_alt[name] = altitude
    pace = f" at {speed:g} m/s" if speed is not None else ""
    return f"patrol started: {len(route)} points x {loops} at {altitude:g} m{pace}, then home"


def cmd_patrol_pause(fleet, name, args):
    """Hold where the drone is; the patrol keeps its place and RESUME continues it."""
    fleet.mission_control(name, "PAUSE")
    return "patrol paused: holding here"


def cmd_patrol_resume(fleet, name, args):
    fleet.mission_control(name, "RESUME")
    return "patrol resumed"


def cmd_traffic_override(fleet, name, args):
    """Pilot override of an active onboard traffic-avoidance lockout episode."""
    _need(fleet, name)
    return fleet.trigger(name, "traffic_override") or "traffic avoidance override accepted"


COMMANDS = {
    "arm": cmd_arm,
    "disarm": cmd_disarm,
    "takeoff": cmd_takeoff,
    "goto": cmd_goto,
    "hold": cmd_hold,
    "orbit": cmd_orbit,
    "land": cmd_land,
    "return_home": cmd_return_home,
    "kill": cmd_kill,
    "patrol": cmd_patrol,
    "patrol_pause": cmd_patrol_pause,
    "patrol_resume": cmd_patrol_resume,
    "traffic_override": cmd_traffic_override,
}

# Anyone logged in may send these, even if another operator holds the drone.
SAFETY_COMMANDS = {"land", "return_home", "kill", "hold", "patrol_pause", "traffic_override"}


def _r(v, n):
    """Round a number; None for missing or non-numeric values (rosbridge sends NaN as null)."""
    return round(v, n) if isinstance(v, (int, float)) and v == v else None


def _finite(v):
    """v as a float if it is a finite number, else None."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    v = float(v)
    return v if math.isfinite(v) else None


# PX4 Home is the one reference for positions "from home" and heights "above Home" (it's what PX4 RTL,
# GF_MAX_HOR_DIST / GF_MAX_VER_DIST and relative-altitude commands use). drone_core publishes it in
# DroneState; while it's unknown, nothing here falls back to the EKF origin or a remembered height.
def home_of_state(state):
    """PX4 Home from a DroneState dict, or None while drone_core has no valid Home.

    {"lat", "lon", "alt_amsl", "x", "y", "z", "update_count"}: x/y/z is Home in PX4's local NED frame (m from
    the EKF origin), lat/lon/alt_amsl its WGS84 position (None if missing)."""
    if not state or state.get("home_valid") is not True:
        return None
    x, y, z = (_finite(state.get(k)) for k in ("home_x", "home_y", "home_z"))
    if None in (x, y, z):
        return None
    lat, lon = _finite(state.get("home_lat")), _finite(state.get("home_lon"))
    if lat is None or lon is None or abs(lat) > 90 or abs(lon) > 180:
        lat = lon = None   # drone_core sends them with a valid Home; without them no fence check can use it
    return {"lat": lat, "lon": lon, "alt_amsl": _finite(state.get("home_alt_amsl")), "x": x, "y": y, "z": z,
            "update_count": state.get("home_update_count")}


def home_ne(state, home=None):
    """The drone's (north, east) in m from PX4 Home, or None (Home or local position unknown)."""
    home = home_of_state(state) if home is None else home
    lx, ly = _finite((state or {}).get("local_x")), _finite((state or {}).get("local_y"))
    if home is None or lx is None or ly is None:
        return None
    return lx - home["x"], ly - home["y"]


def height_above_home(state):
    """The drone's height above PX4 Home in m (drone_core's height_above_home), or None while unknown."""
    if home_of_state(state) is None:
        return None
    return _finite(state.get("height_above_home"))


def home_relative_pose(pose, home):
    """A detector pose ({"north", "east", ...} in PX4's local frame) with north/east from PX4 Home instead.
    Without Home its north/east are dropped (None)."""
    if not isinstance(pose, dict):
        return pose
    out = dict(pose)
    for k, axis in (("north", "x"), ("east", "y")):
        if k in out:
            v = _finite(out[k])
            out[k] = v - home[axis] if v is not None and home is not None else None
    return out



def _cam_pose(cam, pose):
    """Parsed (th, tan_h, tan_v, n0, e0, alt, psi, phi, theta) for flat-ground projection, or None."""
    try:
        w, h = float(cam.get("width") or 640), float(cam.get("height") or 480)
        pitch = abs(float(cam["pitch_deg"]))   # degrees down; either sign accepted (no upward cameras)
        hfov = float(cam["hfov_deg"])
        alt, psi = float(pose["alt"]), math.radians(float(pose["heading_deg"]))
        n0, e0 = float(pose["north"]), float(pose["east"])
    except (KeyError, TypeError, ValueError, AttributeError):
        return None
    if not (w > 0 and h > 0 and 0 <= pitch <= 90 and 0 < hfov < 180):
        return None
    if not (math.isfinite(alt) and math.isfinite(psi) and math.isfinite(n0) and math.isfinite(e0)) or alt < 1:
        return None
    th = math.radians(pitch)
    tan_h = math.tan(math.radians(hfov) / 2)
    tan_v = tan_h * h / w
    if not (tan_h > 0 and tan_v > 0):
        return None
    try:
        phi = math.radians(float(pose.get("roll_deg") or 0.0))
        theta = math.radians(float(pose.get("pitch_deg") or 0.0))
    except (TypeError, ValueError):
        phi = theta = 0.0
    if not (math.isfinite(phi) and math.isfinite(theta)):
        phi = theta = 0.0
    return th, tan_h, tan_v, n0, e0, alt, psi, phi, theta


def ground_point(box, cam, pose):
    """Where a detection stands: the bottom-centre of its box projected onto flat ground.

    box [x1,y1,x2,y2] normalized to the frame; cam {"pitch_deg" (down), "hfov_deg", "width", "height"};
    pose {"north", "east", "alt" (m above home), "heading_deg", optional "roll_deg"/"pitch_deg" (PX4 FRD:
    roll + = right side down, pitch + = nose up)}. Without roll/pitch the drone is taken as level: fine
    hovering, but a moving drone tilts a few degrees and at 45 degrees down from 30 m each degree moves
    the spot ~1 m. Ground at home height. Returns (north, east) or None (ray above the horizon / too far).
    """
    cp = _cam_pose(cam, pose)
    if cp is None:
        return None
    th, tan_h, tan_v, n0, e0, alt, psi, phi, theta = cp
    u, v = (box[0] + box[2]) / 2, box[3]
    right, down = (u - 0.5) * 2 * tan_h, (v - 0.5) * 2 * tan_v   # ray in the camera frame, forward = 1
    x = math.cos(th) - math.sin(th) * down                       # body frame (FRD), camera pitched down by th
    y = right
    z = math.sin(th) + math.cos(th) * down
    y, z = y * math.cos(phi) - z * math.sin(phi), y * math.sin(phi) + z * math.cos(phi)          # roll
    x, z = x * math.cos(theta) + z * math.sin(theta), -x * math.sin(theta) + z * math.cos(theta)  # pitch
    if z <= 0.02:
        return None
    t = alt / z
    f, r = t * x, t * y
    if math.hypot(f, r) > 400:
        return None
    return (round(n0 + f * math.cos(psi) - r * math.sin(psi), 1), round(e0 + f * math.sin(psi) + r * math.cos(psi), 1))


def in_footprint(spot, cam, pose):
    """True when flat-ground `spot` (north, east) lies inside the camera ground footprint [0, 1] x [0, 1]
    under the same FRD attitude + camera mount geometry as `ground_point`."""
    cp = _cam_pose(cam, pose)
    if cp is None:
        return False
    try:
        sn, se = float(spot[0]), float(spot[1])
    except (IndexError, TypeError, ValueError):
        return False
    if not (math.isfinite(sn) and math.isfinite(se)):
        return False
    th, tan_h, tan_v, n0, e0, alt, psi, phi, theta = cp
    dn, de = sn - n0, se - e0
    f = dn * math.cos(psi) + de * math.sin(psi)
    r = -dn * math.sin(psi) + de * math.cos(psi)
    if math.hypot(f, r) > 400:
        return False
    z = alt
    x, z = f * math.cos(theta) - z * math.sin(theta), f * math.sin(theta) + z * math.cos(theta)  # inverse pitch
    y, z = r * math.cos(phi) + z * math.sin(phi), -r * math.sin(phi) + z * math.cos(phi)          # inverse roll
    fwd = x * math.cos(th) + z * math.sin(th)                                                     # camera frame
    if fwd <= 1e-6 or alt / fwd <= 0.02:
        return False
    u = 0.5 + (y / fwd) / (2 * tan_h)
    v = 0.5 + ((-x * math.sin(th) + z * math.cos(th)) / fwd) / (2 * tan_v)
    return 0.0 <= u <= 1.0 and 0.0 <= v <= 1.0


# Detector false positives (mostly trees as "person") flicker: one frame here, one there. Real
# objects keep showing up at the same ground spot. An object is only "confirmed" once it was
# seen CONFIRM_HITS times within CONFIRM_WINDOW seconds at (about) the same spot; its track lives
# on until it hasn't been seen for TRACK_TTL seconds. Messages arrive at ~2 Hz (our throttle).
CONFIRM_HITS = 3
MODE_COMPLETED_REPEAT_S = 5.0   # same mode_completed again within this: a repeat, ignored
CONFIRM_WINDOW = 4.0
TRACK_TTL = 3.0
_GROUPS = {"car": "vehicle", "truck": "vehicle", "bus": "vehicle", "motorcycle": "vehicle"}


class DetectionTracker:
    """Ties one drone's detections together across frames, by ground spot (or, with no ground
    position, e.g. landed, by box centre in the image). Not thread-safe; one per drone, fed from the
    detections subscription."""

    def __init__(self):
        self._tracks = []
        self._next = 1
        self._new = []

    @staticmethod
    def _gate(t, o, origin):
        """Distance from track t to object o, or None if o can't belong to t."""
        if _GROUPS.get(o["label"], o["label"]) != t["group"]:
            return None
        g = o.get("ground")
        if g and t["space"] == "ground":
            d = math.hypot(g["north"] - t["north"], g["east"] - t["east"])
            # projection error grows with range (flat-ground + level-drone assumptions): 3 m + 10 %
            try:
                rng = math.hypot(g["north"] - float(origin[0]), g["east"] - float(origin[1]))
            except (TypeError, ValueError):
                rng = 0.0
            return d if d <= 3.0 + 0.1 * rng else None
        if not g and t["space"] == "image":
            b = o["box"]
            d = math.hypot((b[0] + b[2]) / 2 - t["u"], (b[1] + b[3]) / 2 - t["v"])
            return d if d <= 0.06 else None
        return None

    def update(self, objs, now, origin=(None, None)):
        """Match this frame's objects to tracks (nearest first, one object per track); sets
        o["track"] and o["confirmed"] on each object. Returns the tracks confirmed by this frame."""
        self._new = []
        self._tracks = [t for t in self._tracks if now - t["last"] <= TRACK_TTL]
        pairs = []
        for i, o in enumerate(objs):
            for j, t in enumerate(self._tracks):
                d = self._gate(t, o, origin)
                if d is not None:
                    pairs.append((d, i, j))
        used_o, used_t = set(), set()
        for d, i, j in sorted(pairs):
            if i in used_o or j in used_t:
                continue
            used_o.add(i); used_t.add(j)
            self._hit(self._tracks[j], objs[i], now)
        for i, o in enumerate(objs):
            if i not in used_o:
                g = o.get("ground")
                b = o["box"]
                t = {"id": self._next, "group": _GROUPS.get(o["label"], o["label"]), "labels": {},
                     "space": "ground" if g else "image", "north": g["north"] if g else None,
                     "east": g["east"] if g else None, "u": (b[0] + b[2]) / 2, "v": (b[1] + b[3]) / 2,
                     "hits": [], "first": now, "last": now, "score": 0.0, "confirmed": False}
                self._next += 1
                self._tracks.append(t)
                self._hit(t, o, now, first=True)
        return self._new

    def track(self, tid):
        return next((t for t in self._tracks if t["id"] == tid), None)

    def _hit(self, t, o, now, first=False):
        g, b = o.get("ground"), o["box"]
        if not first:   # smooth the spot (the projection jitters by a metre or two)
            a = 0.3
            if g and t["space"] == "ground":
                t["north"] += a * (g["north"] - t["north"]); t["east"] += a * (g["east"] - t["east"])
            t["u"] += a * ((b[0] + b[2]) / 2 - t["u"]); t["v"] += a * ((b[1] + b[3]) / 2 - t["v"])
        t["hits"] = [h for h in t["hits"] if now - h <= CONFIRM_WINDOW] + [now]
        t["last"] = now
        t["score"] = max(t["score"], o["score"])
        t["labels"][o["label"]] = t["labels"].get(o["label"], 0) + 1
        t["seen"] = t.get("seen", 0) + 1
        t["box"] = b
        if len(t["hits"]) >= CONFIRM_HITS and not t["confirmed"]:
            t["confirmed"] = True
            self._new.append(t)
        o["track"], o["confirmed"] = t["id"], t["confirmed"]

    def tracks(self, now):
        """Confirmed tracks still alive: what the map shows."""
        out = []
        for t in self._tracks:
            if t["confirmed"] and now - t["last"] <= TRACK_TTL:
                out.append({"id": t["id"], "label": max(t["labels"], key=t["labels"].get),
                            "score": round(t["score"], 3), "seen": t["seen"],
                            "ground": {"north": round(t["north"], 1), "east": round(t["east"], 1)}
                            if t["space"] == "ground" else None,
                            "since": round(now - t["first"], 1), "last_seen": round(now - t["last"], 1)})
        return out


# A sighting is one confirmed object at one spot: what a job wants to hear about ("a person at
# N-33 E-15"). Tracks come and go (the object drops out for a few frames, the drone turns away
# and back); a newly confirmed track within SIGHTING_RADIUS of a sighting of the same kind seen in
# the last SIGHTING_MEMORY seconds is that sighting again, not a new one.
SIGHTING_RADIUS = 8.0
SIGHTING_MEMORY = 600.0
M_PER_DEG = 111320.0


class Sightings:
    """One drone's sightings (not thread-safe; fed from the detections subscription)."""

    def __init__(self, drone):
        self.drone = drone
        self._list = []
        self._by_track = {}   # track id -> sighting
        self._next = 1

    def update(self, tracker, new_tracks, now, lat, lon, x, y, objs):
        """Returns the sightings that are new with this frame."""
        fresh = []
        for t in new_tracks:
            if t["space"] != "ground":
                continue   # no ground spot (drone on the ground, ray above the horizon): not a place
            group = t["group"]
            near = [s for s in self._list if s["group"] == group and now - s["last_seen"] <= SIGHTING_MEMORY
                    and math.hypot(s["north"] - t["north"], s["east"] - t["east"]) <= SIGHTING_RADIUS]
            if near:
                self._by_track[t["id"]] = near[0]
                continue
            label = max(t["labels"], key=t["labels"].get)
            s = {"id": f"{self.drone}-{self._next}", "drone": self.drone, "label": label, "group": group,
                 "score": round(t["score"], 3), "north": round(t["north"], 1), "east": round(t["east"], 1),
                 "lat": None, "lon": None, "box": [round(v, 3) for v in t.get("box", [])],
                 "first_seen": round(now, 2), "last_seen": round(now, 2), "frames": t.get("seen", 0)}
            try:   # the spot in lat/lon, from where the drone is (GPS) and its local position
                lat0, lon0 = float(lat), float(lon)
                dn, de = t["north"] - float(x), t["east"] - float(y)
                s["lat"] = round(lat0 + dn / M_PER_DEG, 7)
                s["lon"] = round(lon0 + de / (M_PER_DEG * math.cos(math.radians(lat0))), 7)
            except (TypeError, ValueError):
                pass
            self._next += 1
            self._list.append(s)
            self._by_track[t["id"]] = s
            fresh.append(dict(s))
        # confirmed objects in this frame keep their sighting fresh
        for o in objs:
            s = self._by_track.get(o.get("track"))
            if s and o.get("confirmed"):
                s["last_seen"] = round(now, 2)
                s["frames"] += 1
                s["score"] = max(s["score"], o["score"])
        self._list = [s for s in self._list if now - s["last_seen"] <= SIGHTING_MEMORY][-200:]
        live = {id(s) for s in self._list}
        self._by_track = {k: v for k, v in self._by_track.items() if id(v) in live and tracker.track(k)}
        return fresh

    def list(self, since=0.0):
        return [dict(s) for s in self._list if s["last_seen"] >= since]


def place_detections(det, view):
    """Add "ground": {"north","east"} to each detected object when the camera geometry is known.
    The pose comes from the detector's message if it sent one, else from the drone's telemetry."""
    if not det or not det.get("camera"):
        return det
    if "tracks" in det:   # already placed (and tracked) when the message arrived
        return det
    p = det.get("pose") or {}
    pos = view.get("position") or {}
    # N/E/heading from the detector's time-matched pose if it sent one (already from PX4 Home); height
    # always ours (above PX4 Home), since the detector's is above the PX4 local origin.
    att = view.get("attitude") or {}
    pose = {"north": p.get("north", pos.get("north")), "east": p.get("east", pos.get("east")),
            "alt": pos.get("altitude"), "heading_deg": p.get("heading_deg", pos.get("heading")),
            "roll_deg": p.get("roll_deg", att.get("roll")), "pitch_deg": p.get("pitch_deg", att.get("pitch"))}
    objs = []
    for o in det.get("objects", []):
        g = ground_point(o["box"], det["camera"], pose)
        objs.append({**o, "ground": {"north": g[0], "east": g[1]} if g else None})
    return {**det, "objects": objs}

# -- PX4's own failsafe actions and limits, from the live params drone_core reports in /<drone>/capabilities --------
# PX4 v1.18.0 semantics (src/modules/commander/): failsafe/failsafe.cpp (fromNavDllOrRclActParam :50-92,
# fromGfActParam :94-133, fromBatteryWarningActParam :171-250, isFailsafeIgnored :502-539, checkStateAndMode
# :541-705) and failsafe/framework.cpp:350-366 (the Hold before an action lasts COM_FAIL_ACT_T when that is > 0.1 s;
# Terminate and Disarm never wait). Param enums: commander_params.yaml (NAV_RCL_ACT :416-436, COM_RCL_EXCEPT /
# COM_DLL_EXCEPT :437-467, COM_LOW_BAT_ACT :156-171).

_NAV_LOSS_ACTIONS = {0: "None", 1: "Hold", 2: "Return", 3: "Land", 5: "Terminate", 6: "Disarm"}   # NAV_DLL_ACT / NAV_RCL_ACT
_GF_ACTIONS = {0: "None", 1: "Warning", 2: "Hold", 3: "Return", 4: "Terminate", 5: "Land"}         # GF_ACTION
# COM_LOW_BAT_ACT (failsafe.h:64-71): 1 is deprecated but still acted on; 3 also returns when the remaining flight
# time is only just enough to return (distance-aware return, failsafe.cpp:666-668; v1.15's COM_FLTT_LOW_ACT, removed
# in v1.18); 5 is 3 without it (that case only warns).
_LOW_BAT_ACTIONS = {0: ("Warning", "Warning only"), 1: ("Return", "Return at critical and emergency"),
                    2: ("Land", "Land at critical"),
                    3: ("Return", "Return at critical, land at emergency"),
                    5: ("Return", "Return at critical, land at emergency")}
_LOW_BAT_REMAINING_TIME = {3: "Return"}   # COM_LOW_BAT_ACT values that act on a low remaining flight time
# COM_RCL_EXCEPT / COM_DLL_EXCEPT bits (failsafe.h:56-62, failsafe.cpp:502-539). Auto modes = Hold, Takeoff, Land,
# Return, Descend, Follow Target, Precision Land, Orbit (v1.15's bit 1 was Hold only).
_LINK_EXCEPT_BITS = ((1, "Mission"), (2, "Auto modes"), (4, "Offboard"), (8, "External modes"), (16, "Altitude Cruise"))
_FAILSAFE_PARAMS = {
    "link_loss": ("NAV_DLL_ACT", "COM_DL_LOSS_T", "COM_FAIL_ACT_T", "COM_DLL_EXCEPT"),
    "rc_loss": ("COM_RC_IN_MODE", "NAV_RCL_ACT", "COM_RCL_EXCEPT", "COM_FAIL_ACT_T"),
    "low_battery": ("COM_LOW_BAT_ACT", "BAT_LOW_THR", "BAT_CRIT_THR", "BAT_EMERGEN_THR"),
    "geofence": ("GF_ACTION", "GF_MAX_HOR_DIST", "GF_MAX_VER_DIST", "COM_FAIL_ACT_T"),
    "flight_time": ("COM_FLT_TIME_MAX", "COM_LOW_BAT_ACT"),
}


def _except_modes(mask):
    return [m for bit, m in _LINK_EXCEPT_BITS if mask is not None and int(mask) & bit]


def _g(v):
    return f"{v:g}"


def _pct(v):
    return f"{round(v * 100, 1):g}%"


def _action_steps(action, value_label, fail_act_t):
    """'→ Hold 5 s (COM_FAIL_ACT_T) → Return (NAV_DLL_ACT=2)': PX4 holds COM_FAIL_ACT_T before the action,
    except for Hold itself and for Terminate / Disarm (no user takeover, no delay)."""
    what = {"Terminate": "Terminate: motors off, vehicle falls"}.get(action, action)
    hold = ""
    if action not in ("Hold", "Terminate", "Disarm") and fail_act_t > 0.1:
        hold = f" → Hold {_g(fail_act_t)} s (COM_FAIL_ACT_T)"
    return f"{hold} → {what} ({value_label})"


def px4_failsafe_summary(params):
    """What PX4 will do on link loss, RC loss, low battery, a fence breach and flight time, from its live params.

    -> [{"trigger", "known", "action", "text", "params": {NAME: number|null}}] for the five triggers, always in
    this order. known=false when a param the sentence needs is not reported (text names it). This describes
    PX4's configuration; what PX4 is doing now is nav_state + failsafe_reasons."""
    p = params if isinstance(params, dict) else {}

    def val(name):
        return _finite(p.get(name))

    out = []

    def add(trigger, action, text, needed):
        missing = [n for n in needed if val(n) is None]
        if missing:
            text = "PX4 parameter not reported: " + ", ".join(missing)
        out.append({"trigger": trigger, "known": not missing, "action": action, "text": text,
                    "params": {n: val(n) for n in _FAILSAFE_PARAMS[trigger]}})

    # Link loss: PX4 declares the GCS link lost after COM_DL_LOSS_T without a heartbeat (Commander.cpp:3031-3037);
    # ignored in Land / Precision Land, while disarmed and in the COM_DLL_EXCEPT modes (failsafe.cpp:565-574).
    act = val("NAV_DLL_ACT")
    if act is None:
        add("link_loss", None, "", ["NAV_DLL_ACT"])
    elif int(act) == 0 or int(act) not in _NAV_LOSS_ACTIONS:
        add("link_loss", "None", f"Disabled: PX4 does nothing on link loss (NAV_DLL_ACT={_g(act)})", [])
    else:
        a = _NAV_LOSS_ACTIONS[int(act)]
        loss_t, fail_t = val("COM_DL_LOSS_T"), val("COM_FAIL_ACT_T")
        text = ""
        if loss_t is not None and fail_t is not None:
            text = (f"No GCS heartbeat for {_g(loss_t)} s (COM_DL_LOSS_T)"
                    f"{_action_steps(a, f'NAV_DLL_ACT={_g(act)}', fail_t)}; not while landing")
            modes = _except_modes(val("COM_DLL_EXCEPT"))
            if modes:
                text += f"; not in {', '.join(modes)} (COM_DLL_EXCEPT={_g(val('COM_DLL_EXCEPT'))})"
        add("link_loss", a, text, ["COM_DL_LOSS_T"] + ([] if a in ("Hold", "Terminate", "Disarm") else ["COM_FAIL_ACT_T"]))

    # RC loss: never a failsafe with COM_RC_IN_MODE 4 (failsafe.cpp:557-562); COM_RCL_EXCEPT exempts modes
    # (:502-539). NAV_RCL_ACT 7 is no failsafe: Commander switches a manual mode to Hold (Commander.cpp:3154-3179).
    mode, act = val("COM_RC_IN_MODE"), val("NAV_RCL_ACT")
    if mode is None:
        add("rc_loss", None, "", ["COM_RC_IN_MODE"] + (["NAV_RCL_ACT"] if act is None else []))
    elif int(mode) == 4:
        add("rc_loss", "None", "No RC configured (COM_RC_IN_MODE=4)", [])
    elif act is None:
        add("rc_loss", None, "", ["NAV_RCL_ACT"])
    elif int(act) == 7:
        add("rc_loss", "Hold", f"RC signal lost in a manual mode (COM_RC_IN_MODE={_g(mode)}) → switch to Hold, "
            f"no failsafe (NAV_RCL_ACT=7)", [])
    elif int(act) == 0 or int(act) not in _NAV_LOSS_ACTIONS:
        add("rc_loss", "None", f"Disabled: PX4 does nothing on RC loss (NAV_RCL_ACT={_g(act)})", [])
    else:
        a = _NAV_LOSS_ACTIONS[int(act)]
        fail_t = val("COM_FAIL_ACT_T")
        text = ""
        if fail_t is not None:
            text = f"RC signal lost (COM_RC_IN_MODE={_g(mode)}){_action_steps(a, f'NAV_RCL_ACT={_g(act)}', fail_t)}"
            exc = val("COM_RCL_EXCEPT")
            modes = _except_modes(exc)
            if modes:
                text += f"; not in {', '.join(modes)} (COM_RCL_EXCEPT={_g(exc)})"
        add("rc_loss", a, text, [] if a in ("Hold", "Terminate", "Disarm") else ["COM_FAIL_ACT_T"])

    # Low battery: PX4 compares the charge with BAT_*_THR and reports battery_status.warning (lib/battery/battery.cpp);
    # PX4 acts on a warning only when it is worse than at arming (failsafe.cpp:640-663).
    act = val("COM_LOW_BAT_ACT")
    a, what = _LOW_BAT_ACTIONS.get(int(act), ("Warning", f"Warning only (COM_LOW_BAT_ACT={_g(act)} is not a PX4 action)")) \
        if act is not None else (None, "")
    lo, cr, em = val("BAT_LOW_THR"), val("BAT_CRIT_THR"), val("BAT_EMERGEN_THR")
    text = ""
    if None not in (act, lo, cr, em):
        text = (f"{what} (COM_LOW_BAT_ACT={_g(act)}); PX4 low {_pct(lo)} / critical {_pct(cr)} / emergency {_pct(em)} "
                "(BAT_LOW_THR/BAT_CRIT_THR/BAT_EMERGEN_THR)")
    add("low_battery", a, text, ["COM_LOW_BAT_ACT", "BAT_LOW_THR", "BAT_CRIT_THR", "BAT_EMERGEN_THR"])

    # Geofence breach (unknown GF_ACTION values act as Warning, failsafe.cpp:118-120).
    act = val("GF_ACTION")
    if act is None:
        add("geofence", None, "", ["GF_ACTION"])
    else:
        a = _GF_ACTIONS.get(int(act), "Warning")
        what = {"None": "no action", "Warning": "warning only"}.get(a)
        fail_t = val("COM_FAIL_ACT_T")
        if what is not None:
            text = f"Fence breach → {what} (GF_ACTION={_g(act)})"
        else:   # Return / Land hold COM_FAIL_ACT_T first, like the link-loss actions (fromGfActParam :84-124)
            text = f"Fence breach{_action_steps(a, f'GF_ACTION={_g(act)}', fail_t if fail_t is not None else 0.0)}"
        hor, ver = val("GF_MAX_HOR_DIST"), val("GF_MAX_VER_DIST")
        lims = ([f"{_g(hor)} m from Home (GF_MAX_HOR_DIST)"] if hor is not None and hor > 0 else []) + \
               ([f"{_g(ver)} m above Home (GF_MAX_VER_DIST)"] if ver is not None and ver > 0 else [])
        if lims:
            text += "; PX4 limits " + ", ".join(lims)
        add("geofence", a, text, ["COM_FAIL_ACT_T"] if a in ("Return", "Land") else [])

    # Flight time: Return COM_FLT_TIME_MAX s after takeoff (flightTimeCheck.cpp:38-40, failsafe.cpp:601). The
    # remaining-flight-time Return (distance-aware return, batteryCheck.cpp:310-321, failsafe.cpp:666-668) is
    # COM_LOW_BAT_ACT=3 on v1.18 (fromBatteryWarningActParam :226-247); other values only warn.
    tmax, low = val("COM_FLT_TIME_MAX"), val("COM_LOW_BAT_ACT")
    if tmax is None or low is None:
        add("flight_time", None, "", [n for n in ("COM_FLT_TIME_MAX", "COM_LOW_BAT_ACT") if val(n) is None])
    else:
        a = "Return" if tmax > 0 else "None"
        text = (f"Return after {_g(round(tmax / 60, 1))} min of flight (COM_FLT_TIME_MAX)" if tmax > 0
                else f"No PX4 flight-time limit (COM_FLT_TIME_MAX={_g(tmax)})")
        text += (f"; remaining flight time low → {_LOW_BAT_REMAINING_TIME.get(int(low), 'Warning')} "
                 f"(COM_LOW_BAT_ACT={_g(low)})")
        add("flight_time", a, text, [])
    return out


def px4_limits(params):
    """Live PX4 limits: {"gf_max_hor_dist", "gf_max_ver_dist", "mpc_xy_cruise"}; null = not reported, and 0 (or
    less) for a GF_* value means PX4 doesn't enforce that limit."""
    p = params if isinstance(params, dict) else {}
    return {"gf_max_hor_dist": _finite(p.get("GF_MAX_HOR_DIST")), "gf_max_ver_dist": _finite(p.get("GF_MAX_VER_DIST")),
            "mpc_xy_cruise": _finite(p.get("MPC_XY_CRUISE"))}


def battery_thresholds(params):
    """PX4's battery warning thresholds (fractions 0..1) from live BAT_LOW_THR / BAT_CRIT_THR / BAT_EMERGEN_THR."""
    p = params if isinstance(params, dict) else {}
    return {"low": _finite(p.get("BAT_LOW_THR")), "crit": _finite(p.get("BAT_CRIT_THR")),
            "emergency": _finite(p.get("BAT_EMERGEN_THR"))}


def stale_reason(name, state, online, seen_age_s=None):
    """Why this drone's status is not current, or None. Offline: drone_state stopped (onboard node or its link down),
    so nothing in it is current. Online with px4_data_problem: drone_core runs but PX4 data stopped arriving (it has
    already marked the PX4-derived fields unknown and can_arm false)."""
    if not online:
        if isinstance(seen_age_s, (int, float)) and math.isfinite(seen_age_s):
            return f"no status from {name}'s onboard node for {seen_age_s:.0f} s (last values are not current)"
        return f"no status from {name}'s onboard node (last values are not current)"
    problem = state.get("px4_data_problem")
    return problem if isinstance(problem, str) and problem else None


def _mark_offline(view, reason):
    """An offline drone's last drone_state is history: keep it only as the last known position, never as current."""
    # armed stays the last known value (stale): a drone that was flying keeps its in-flight alerts and emergency stop
    view["mode"] = "UNKNOWN"
    view["landed_state"] = "UNKNOWN"
    view["landed_state_valid"] = False
    view["failsafe"] = False
    view["failsafe_reasons"] = []
    view["traffic_state"] = ""
    view["position"]["valid"] = False
    view["gps"].update({"valid": False, "fix": "UNKNOWN", "fix_type": "UNKNOWN", "satellites": None,
                        "satellites_used": None, "hdop": None, "vdop": None, "eph": None, "epv": None,
                        "jamming_detected": False, "spoofing_detected": False})
    view["velocity"] = {"north": None, "east": None, "down": None}
    view["battery"].update({"percent": None, "voltage": None, "warning": "UNKNOWN", "low_remaining_time": False,
                            "time_remaining_s": None})
    view["home_valid"] = None
    view["target"] = None
    view["next"] = None
    view["attitude"] = {"roll": None, "pitch": None}
    view["position_health"] = {"trusted": None, "warnings": []}
    view["health"] = {"score": None, "warnings": [], "failures": [reason], "can_arm": None}


def summarize(name, state, online, controller=None, px4_params=None, seen_age_s=None):
    """Operator view of a drone: what the map and fleet list need. Position north/east are m from PX4
    Home and altitude m above it; all null while Home is unknown. px4_params: the live PX4 params from the
    drone's capabilities (None when not reported) for the battery thresholds, limits and failsafe actions.
    stale/stale_reason say when the status is not current (see stale_reason); an offline drone's fields are
    unknown, its gps lat/lon and position are only where it was last seen."""
    s = state
    home = home_of_state(s)
    ne = home_ne(s, home)
    bat = s.get("battery_remaining")
    lsv = s.get("landed_state_valid")
    reason = stale_reason(name, s, online, seen_age_s)
    age = s.get("px4_data_age_s")
    view = {
        "name": name,
        "online": online,
        "stale": reason is not None,
        "stale_reason": reason,
        "last_seen_s": _r(seen_age_s, 1) if isinstance(seen_age_s, (int, float)) else None,
        # seconds since drone_core's last PX4 vehicle_status (-1: none yet); null from drone_core builds without it
        "px4_data_age_s": _r(age, 1) if _finite(age) is not None else None,
        "armed": s.get("arming_state") == "ARMED",
        "mode": s.get("nav_state"),
        # PX4 land detector via drone_core: UNKNOWN (armed, no fresh land detector data), ON_GROUND (armed, not
        # yet taken off), AIRBORNE, LANDED (disarmed, or touched down and waiting for PX4's auto-disarm)
        "landed_state": s.get("landing_state"),
        "landed_state_valid": lsv if isinstance(lsv, bool) else None,
        # PX4 disarmed while its land detector said "in air"; latched by drone_core until the next arm
        "disarmed_in_air": s.get("disarmed_in_air") is True,
        "last_disarm_reason": s.get("last_disarm_reason") or None,
        "failsafe": bool(s.get("failsafe", False)),
        "failsafe_reasons": s.get("failsafe_reasons") or [],
        "traffic_state": s.get("traffic_state") or "",
        "position": {
            "north": _r(ne[0], 2) if ne else None,
            "east": _r(ne[1], 2) if ne else None,
            "altitude": _r(height_above_home(s), 2) if home else None,
            "heading": _r(s.get("compass_heading"), 1) if s.get("compass_heading_valid") is not False else None,
            "valid": s.get("position_valid", False),
        },
        "gps": {
            "lat": s.get("latitude"),
            "lon": s.get("longitude"),
            "alt_msl": s.get("altitude"),
            "alt_hae": _r(s.get("altitude_ellipsoid"), 2),
            "valid": s.get("global_position_valid", False),
            "fix": s.get("gps_fix_type"),
            "fix_type": s.get("gps_fix_type"),
            "satellites": s.get("gps_satellites_used"),
            "satellites_used": s.get("gps_satellites_used"),
            "hdop": _r(s.get("gps_hdop"), 2),
            "vdop": _r(s.get("gps_vdop"), 2),
            "eph": _r(s.get("gps_accuracy_horizontal"), 2),
            "epv": _r(s.get("gps_accuracy_vertical"), 2),
            "jamming_detected": bool(s.get("gps_jamming_detected", False)),
            "spoofing_detected": bool(s.get("gps_spoofing_detected", False)),
        },
        "velocity": {"north": s.get("velocity_x"), "east": s.get("velocity_y"), "down": s.get("velocity_z")},
        "battery": {
            "percent": _r(100 * bat, 0) if _r(bat, 3) is not None else None,
            "voltage": s.get("battery_voltage"),
            "warning": s.get("battery_warning"),
            "low_remaining_time": bool(s.get("battery_low_remaining_time", False)),
            # PX4's flight-time estimate (battery_status.time_remaining_s); null without BAT1_CAPACITY
            "time_remaining_s": _r(s.get("battery_time_remaining"), 0)
            if _finite(s.get("battery_time_remaining")) and s.get("battery_time_remaining") > 0 else None,
            "thresholds": battery_thresholds(px4_params),
        },
        "limits": px4_limits(px4_params),
        "px4_failsafes": px4_failsafe_summary(px4_params),
        "home_valid": s.get("home_position_valid"),   # PX4's failsafe flag (home_position_invalid)
        "home": {"lat": home["lat"] if home else None, "lon": home["lon"] if home else None,
                 "alt_amsl": _r(home["alt_amsl"], 2) if home else None, "valid": home is not None},
        # Where PX4 itself is flying to (position_setpoint_triplet). None in OFFBOARD (patrol) and in
        # modes without a target.
        "target": ({"lat": s.get("target_lat"), "lon": s.get("target_lon"), "alt_msl": s.get("target_alt"),
                    "type": s.get("target_type"), "loiter_radius": s.get("target_loiter_radius")}
                   if s.get("target_valid") and s.get("target_type") != "IDLE" else None),
        "next": ({"lat": s.get("next_lat"), "lon": s.get("next_lon")} if s.get("next_valid") else None),
        # attitude (vehicle_attitude) and PX4's own trust in its position
        # (estimator_status_flags). None/[] on older builds.
        "attitude": {"roll": _r(s.get("roll_deg"), 1), "pitch": _r(s.get("pitch_deg"), 1)},
        "position_health": {"trusted": s.get("position_trusted"), "warnings": s.get("estimator_warnings") or []},
        "health": {
            "score": s.get("system_health_score"),
            "warnings": s.get("active_warnings", []),
            "failures": s.get("critical_failures", []),
            "can_arm": s.get("can_arm"),
        },
        "controller": controller,
    }
    if not online:
        _mark_offline(view, reason)
    return view
