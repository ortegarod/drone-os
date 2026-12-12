"""Pose sent with /detections: alt is drone_core's height above PX4 Home, or null while unknown.

Runs without ROS or tflite: the node's imports are stubbed.
"""
import math
import os
import sys
import types
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(__file__))
for name in ("rclpy", "rclpy.node", "rclpy.qos", "sensor_msgs", "sensor_msgs.msg", "std_msgs", "std_msgs.msg",
             "visualization_msgs", "visualization_msgs.msg", "tflite_runtime", "tflite_runtime.interpreter"):
    sys.modules.setdefault(name, types.ModuleType(name))
for mod, attrs in (("rclpy.node", ["Node"]), ("rclpy.qos", ["QoSProfile", "ReliabilityPolicy", "HistoryPolicy"]),
                   ("sensor_msgs.msg", ["Image"]), ("std_msgs.msg", ["String"]),
                   ("visualization_msgs.msg", ["Marker", "MarkerArray"]),
                   ("tflite_runtime.interpreter", ["Interpreter", "load_delegate"])):
    for a in attrs:
        setattr(sys.modules[mod], a, getattr(sys.modules[mod], a, object))

import camera_object_detector as cod  # noqa: E402


def _state(**kw):
    s = dict(local_x=3.456, local_y=-1.234, local_z=-40.0, local_yaw=math.pi / 2, height_above_home=15.017)
    s.update(kw)
    return SimpleNamespace(**s)


def test_alt_is_height_above_home_not_local_z():
    pose = cod.state_pose(_state())
    assert pose == {"north": 3.46, "east": -1.23, "alt": 15.02, "heading_deg": 90.0}


def test_alt_null_when_height_above_home_unknown():
    for unknown in (float("nan"), float("inf")):
        assert cod.state_pose(_state(height_above_home=unknown))["alt"] is None
    assert cod.state_pose(SimpleNamespace(local_x=0.0, local_y=0.0, local_z=-5.0, local_yaw=0.0))["alt"] is None
