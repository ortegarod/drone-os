#!/usr/bin/env python3
"""PX4 Home (MAVLink HOME_POSITION) -> ROS 2 <px4_namespace>out/home_position (px4_msgs/HomePosition).

Written for PX4 v1.15.4, which did not bridge home_position over uXRCE-DDS. PX4 v1.18 bridges it itself as
<ns>out/home_position_v1 (px4_msgs/HomePosition v1; src/modules/uxrce_dds_client/dds_topics.yaml:103-105, versioned
name from utilities.hpp:26-45, rate-limited to 5 Hz), published only when Home changes (commander/HomePosition.cpp:
136-137, 208, 227, 247, 288, 325, 400) with no history for late joiners (utilities.hpp:78-83), so a restarted
drone_core / drone_landing has no Home from PX4 until Home next changes. This node keeps publishing the unversioned
<ns>out/home_position from the periodic MAVLink stream: drone_core and drone_landing read it until PX4's own
home_position_v1 speaks, then only PX4's. Renaming it to _v1 would double-publish next to PX4's own bridge.

PX4 v1.18.0 references (src/modules/mavlink/):
  - streams/HOME_POSITION.hpp:60-91: sent only while home.valid_hpos; latitude/longitude = deg*1e7, altitude = m*1e3
    (mm AMSL), x/y/z = home.x/y/z (local NED at the time Home was set), q = Eulerf(roll, pitch, yaw) (:78).
  - mavlink_main.cpp:1785 HOME_POSITION streams at 0.5 Hz in MAVLINK_MODE_ONBOARD (the SITL/companion link).
  - commander/HomePosition.cpp: Home is set on arming / while landed and disarmed, so it moves with the vehicle.

  MAV: HOME_POSITION (#242) from <sysid>/1 only; MAV_CMD_REQUEST_MESSAGE(242) at start and every REQUEST_PERIOD_S
       while no HOME_POSITION arrived for STALE_S. Never sends HEARTBEAT.
  Pub: <ns>out/home_position at 1 Hz (re-publishes the last Home; valid_* all false when older than STALE_S).
"""

import argparse
import math
import os
import threading
import time

STALE_S = 5.0
PUBLISH_PERIOD_S = 1.0
REQUEST_PERIOD_S = 5.0
MAV_COMP_ID_AUTOPILOT1 = 1
MAV_CMD_REQUEST_MESSAGE = 512
MAVLINK_MSG_ID_HOME_POSITION = 242

# HomePosition.msg fields copied from MAVLink (update_count counts changes of these)
POSITION_KEYS = ("lat", "lon", "alt", "x", "y", "z")


def quat_to_yaw(q):
    """Yaw (rad, NED, ZYX Euler) of a Hamilton quaternion [w, x, y, z], as matrix::Eulerf does."""
    w, x, y, z = (float(v) for v in q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def home_from_mavlink(m):
    """MAVLink HOME_POSITION (pymavlink msg or dict) -> HomePosition field dict (deg, m AMSL, m NED, rad)."""
    g = (lambda k: m[k]) if isinstance(m, dict) else (lambda k: getattr(m, k))
    return {
        "lat": int(g("latitude")) * 1e-7,
        "lon": int(g("longitude")) * 1e-7,
        "alt": int(g("altitude")) / 1000.0,
        "x": float(g("x")),
        "y": float(g("y")),
        "z": float(g("z")),
        "yaw": quat_to_yaw(g("q")),
    }


class HomeTracker:
    """Transport-free core: last PX4 Home, its age, update_count and the HOME_POSITION request cadence."""

    def __init__(self, sysid):
        self.sysid = int(sysid)
        self.lock = threading.Lock()
        self.home = None          # field dict of the last accepted HOME_POSITION
        self.rx = None            # monotonic time it arrived
        self.update_count = 0
        self.last_request = None  # monotonic time of the last MAV_CMD_REQUEST_MESSAGE

    def on_message(self, m, src_system, src_component, now=None):
        """Accept a HOME_POSITION from PX4 (sysid, component 1). Returns True if accepted."""
        if int(src_system) != self.sysid or int(src_component) != MAV_COMP_ID_AUTOPILOT1:
            return False
        now = time.monotonic() if now is None else now
        home = home_from_mavlink(m)
        with self.lock:
            if self.home is None or any(home[k] != self.home[k] for k in POSITION_KEYS):
                self.update_count += 1
            self.home = home
            self.rx = now
        return True

    def fresh(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            return self.rx is not None and now - self.rx <= STALE_S

    def snapshot(self, now=None):
        """HomePosition fields (without timestamp); valid_* false when no HOME_POSITION within STALE_S."""
        ok = self.fresh(now)
        with self.lock:
            out = dict(self.home) if self.home else {k: 0.0 for k in POSITION_KEYS + ("yaw",)}
            out["update_count"] = self.update_count
        out["valid_hpos"] = out["valid_alt"] = out["valid_lpos"] = ok
        out["manual_home"] = False
        return out

    def request_due(self, now=None):
        """True (and records the request) when a MAV_CMD_REQUEST_MESSAGE should be sent now."""
        now = time.monotonic() if now is None else now
        if self.fresh(now):
            return False
        with self.lock:
            if self.last_request is not None and now - self.last_request < REQUEST_PERIOD_S:
                return False
            self.last_request = now
        return True


def run_ros_node(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from px4_msgs.msg import HomePosition
    from pymavlink import mavutil

    class HomePublisherNode(Node):
        def __init__(self, a):
            super().__init__(f"home_publisher_{a.sysid}")
            self.a = a
            self.core = HomeTracker(a.sysid)
            self.mav = mavutil.mavlink_connection(a.mavlink, source_system=a.source_system,
                                                  source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER)
            self.mav_lock = threading.Lock()
            # PX4 out-topic QoS (uxrce_dds_client publishes best effort, volatile)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
            ns = a.px4_namespace if a.px4_namespace.endswith("/") else a.px4_namespace + "/"
            self.topic = f"{ns}out/home_position"
            self.pub = self.create_publisher(HomePosition, self.topic, qos)
            self.was_valid = None
            self.create_timer(PUBLISH_PERIOD_S, self._tick)
            self._stop = threading.Event()
            self._rx = threading.Thread(target=self._rx_loop, daemon=True)
            self._rx.start()
            self._request()
            self.get_logger().info(f"home publisher on {a.mavlink} (PX4 sysid {a.sysid}) -> {self.topic}; no HEARTBEAT")

        def _request(self):
            if not self.core.request_due():
                return
            try:
                with self.mav_lock:
                    self.mav.mav.command_long_send(self.a.sysid, MAV_COMP_ID_AUTOPILOT1, MAV_CMD_REQUEST_MESSAGE, 0,
                                                   MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)
            except Exception as exc:
                self.get_logger().warning(f"HOME_POSITION request failed: {type(exc).__name__}")

        def _rx_loop(self):
            while not self._stop.is_set():
                try:
                    m = self.mav.recv_match(type=["HOME_POSITION"], blocking=True, timeout=0.5)
                except Exception:
                    time.sleep(0.5)
                    continue
                if m is not None:
                    self.core.on_message(m, m.get_srcSystem(), m.get_srcComponent())

        def _tick(self):
            self._request()
            s = self.core.snapshot()
            msg = HomePosition()
            msg.timestamp = self.get_clock().now().nanoseconds // 1000
            for k, v in s.items():
                setattr(msg, k, v)
            self.pub.publish(msg)
            if s["valid_hpos"] != self.was_valid:
                self.was_valid = s["valid_hpos"]
                if self.was_valid:
                    self.get_logger().info(f"PX4 Home: {s['lat']:.7f}, {s['lon']:.7f}, {s['alt']:.2f} m AMSL, "
                                           f"local {s['x']:.2f}, {s['y']:.2f}, {s['z']:.2f}")
                elif s["update_count"] == 0:
                    self.get_logger().warning("no HOME_POSITION from PX4 yet (Home not set?): Home invalid")
                else:
                    self.get_logger().warning(f"no HOME_POSITION from PX4 for > {STALE_S:.0f} s: Home invalid")

    rclpy.init()
    node = HomePublisherNode(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        # rclpy's SIGINT/SIGTERM handler shuts the context down from its own thread, so spin or a callback can hit
        # the invalid context ("context is not valid") instead of raising ExternalShutdownException: a clean stop
        if rclpy.ok():
            raise
    finally:
        node._stop.set()
        node._rx.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()  # no-op if the signal handler already shut the context down


def parse_args(argv=None):
    import sys
    p = argparse.ArgumentParser(description="DroneOS PX4 Home (MAVLink HOME_POSITION) -> ROS 2 home_position")
    p.add_argument("--mavlink", default=os.environ.get("HOME_MAVLINK_URL", "udpin:127.0.0.1:14543"),
                   help="mavlink_hub peer endpoint (SITL 14603+i*10, prod 14543)")
    p.add_argument("--sysid", type=int, default=int(os.environ.get("MAV_SYS_ID", "1")), help="PX4 MAV_SYS_ID")
    p.add_argument("--px4-namespace", default=os.environ.get("PX4_NAMESPACE", "/fmu/"),
                   help="PX4 topic prefix, as drone_core's px4_namespace parameter")
    p.add_argument("--source-system", type=int, default=247, help="our MAVLink source system id")
    raw = list(sys.argv[1:] if argv is None else argv)
    if "--ros-args" in raw:
        raw = raw[: raw.index("--ros-args")]
    return p.parse_args(raw)


def main(argv=None):
    run_ros_node(parse_args(argv))


if __name__ == "__main__":
    main()
