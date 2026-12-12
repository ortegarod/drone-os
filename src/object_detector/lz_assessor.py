#!/usr/bin/env python3
"""DroneOS landing-zone assessor: is anyone on a landing pad? Runs onboard next to the object detector.

In : /<drone>/detections    (std_msgs/String JSON from camera_object_detector.py: objects, camera, pose)
     /<drone>/drone_state   (drone_interfaces/DroneState: PX4 Home, to put the detector's pose in Home's frame)
     /<drone>/landing_pads  (drone_interfaces/LandingPads from the fence loader, latched)
Out: /<drone>/lz_assessment (drone_interfaces/LzAssessment), one per pad on every detector frame and at 1 Hz, so a
     dead detector shows up as UNKNOWN within DETECTOR_STALE_S.

The rule (lz_rules.py): boxes are projected onto each pad's own ground height; a confirmed person or vehicle within
8 m of the pad now or in the last 10 s makes it occupied; no fresh detector output is UNKNOWN, never clear.
"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from drone_interfaces.msg import DroneState, LandingPads, LzAssessment

import lz_rules


class LzAssessor(Node):
    def __init__(self):
        super().__init__('lz_assessor')
        self.declare_parameter('drone_name', 'drone1')
        self.declare_parameter('radius_m', lz_rules.RADIUS_M)
        self.drone = self.get_parameter('drone_name').value
        self.rules = lz_rules.PadAssessor(float(self.get_parameter('radius_m').value))
        self.pads_msg = None
        self.home = None          # (lat, lon, local x, local y) of PX4 Home from drone_core

        best_effort = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, f'/{self.drone}/detections', self.on_detections, 10)
        self.create_subscription(DroneState, f'/{self.drone}/drone_state', self.on_state, best_effort)
        self.create_subscription(LandingPads, f'/{self.drone}/landing_pads', self.on_pads, latched)
        self.pub = self.create_publisher(LzAssessment, f'/{self.drone}/lz_assessment', 10)
        self.create_timer(1.0, self.publish)
        self.get_logger().info(f'{self.drone}: /detections + /landing_pads -> /{self.drone}/lz_assessment')

    def on_state(self, msg):
        if msg.home_valid and all(math.isfinite(v) for v in (msg.home_lat, msg.home_lon, msg.home_x, msg.home_y)):
            home = (msg.home_lat, msg.home_lon, msg.home_x, msg.home_y)
            moved = self.home is None or abs(home[0] - self.home[0]) > 1e-7 or abs(home[1] - self.home[1]) > 1e-7
            self.home = home
            if moved:
                self.update_pads()
        else:
            self.home = None

    def on_pads(self, msg):
        self.pads_msg = msg
        self.update_pads()

    def update_pads(self):
        """Pad N/E from the live PX4 Home (it moves with the landed vehicle), heights from the fence loader."""
        if self.pads_msg is None or self.home is None:
            return
        pads = []
        for p in self.pads_msg.pads:
            n, e = (0.0, 0.0) if p.is_home else lz_rules.to_ne(self.home[:2], p.lat, p.lon)
            pads.append({'id': p.id, 'north': n, 'east': e, 'alt_m': float(p.alt_m)})
        self.rules.set_pads(pads)

    def on_detections(self, msg):
        try:
            det = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(det, dict):
            return
        home_xy = self.home[2:] if self.home is not None else None
        self.rules.add_frame(det, time.monotonic(), home_xy)
        self.publish()

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        for a in self.rules.assess(time.monotonic()):
            m = LzAssessment()
            m.stamp = stamp
            m.drone = self.drone
            m.pad_id = a['pad_id']
            m.occupied = a['occupied']
            m.occupant_labels = [o[0] for o in a['occupants']]
            m.occupant_distances_m = [float(o[1]) for o in a['occupants']]
            m.frame_saw_spot = bool(a['frame_saw_spot'])
            m.age_s = float(a['age_s'])
            m.radius_m = float(self.rules.radius_m)
            m.height_above_pad_m = float(a['height_above_pad_m'])
            self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = LzAssessor()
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
        node.destroy_node()
        rclpy.try_shutdown()  # no-op if the signal handler already shut the context down


if __name__ == '__main__':
    main()
