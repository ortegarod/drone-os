"""Onboard landing-zone occupancy rule: projection onto each pad's own ground, confirmation, memory, UNKNOWN."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
import lz_rules as lz  # noqa: E402

CAM = {"pitch_deg": 45.0, "hfov_deg": 99.7, "width": 1280, "height": 960}


def image_point(spot, cam, pose):
    """(u, v) where ground point `spot`, pose["alt"] m below the camera, appears (level drone)."""
    th = math.radians(cam["pitch_deg"])
    tan_h = math.tan(math.radians(cam["hfov_deg"]) / 2)
    tan_v = tan_h * cam["height"] / cam["width"]
    psi = math.radians(pose["heading_deg"])
    dn, de = spot[0] - pose["north"], spot[1] - pose["east"]
    f = dn * math.cos(psi) + de * math.sin(psi)
    r = -dn * math.sin(psi) + de * math.cos(psi)
    z = pose["alt"]
    fwd = f * math.cos(th) + z * math.sin(th)
    return 0.5 + (r / fwd) / (2 * tan_h), 0.5 + ((-f * math.sin(th) + z * math.cos(th)) / fwd) / (2 * tan_v)


def box_at(spot, pose, label="person"):
    u, v = image_point(spot, CAM, pose)
    return {"label": label, "score": 0.8, "box": [u - 0.01, v - 0.04, u + 0.01, v]}


def frame(objects, north=-25.0, east=0.0, alt=25.0, heading=0.0, home_xy=(0.0, 0.0)):
    """A /detections message; north/east in PX4's local frame (Home at home_xy), alt above Home."""
    return {"camera": CAM, "objects": objects,
            "pose": {"north": north + home_xy[0], "east": east + home_xy[1], "alt": alt, "heading_deg": heading}}


HOME_PAD = {"id": "home", "north": 0.0, "east": 0.0, "alt_m": 0.0}


def assessor(*pads):
    a = lz.PadAssessor()
    a.set_pads(list(pads) or [HOME_PAD])
    return a


def by_id(a, now):
    return {x["pad_id"]: x for x in a.assess(now)}


def test_person_on_the_pad_is_occupied_once_confirmed_and_remembered_for_10_s():
    a = assessor()
    pose = {"north": -25.0, "east": 0.0, "alt": 25.0, "heading_deg": 0.0}
    for k in range(2):
        a.add_frame(frame([box_at((2.0, 1.0), pose)]), 100.0 + 0.5 * k, (0.0, 0.0))
    r = by_id(a, 100.5)["home"]
    assert r["occupied"] == lz.NO and r["occupants"] == []            # two frames: not confirmed yet
    a.add_frame(frame([box_at((2.0, 1.0), pose)]), 101.0, (0.0, 0.0))
    r = by_id(a, 101.0)["home"]
    assert r["occupied"] == lz.YES and r["occupants"][0][0] == "person"
    assert r["occupants"][0][1] == pytest.approx(math.hypot(2, 1), abs=0.3)
    a.add_frame(frame([]), 105.0, (0.0, 0.0))                          # walked out of the frame: still counts
    assert by_id(a, 105.0)["home"]["occupied"] == lz.YES
    a.add_frame(frame([]), 111.5, (0.0, 0.0))                          # > 10 s since last seen
    assert by_id(a, 111.5)["home"]["occupied"] == lz.NO


def test_outside_the_radius_and_non_blocking_labels_are_clear_vehicles_block():
    a = assessor()
    pose = {"north": -25.0, "east": 0.0, "alt": 25.0, "heading_deg": 0.0}
    for k in range(3):
        a.add_frame(frame([box_at((0.0, 9.5), pose), {"label": "dog", "score": 0.9, "box": [0.4, 0.4, 0.45, 0.5]}]),
                    200.0 + 0.5 * k, (0.0, 0.0))
    assert by_id(a, 201.0)["home"]["occupied"] == lz.NO
    for k in range(3):
        a.add_frame(frame([box_at((-3.0, 0.0), pose, "truck")]), 202.0 + 0.5 * k, (0.0, 0.0))
    r = by_id(a, 203.0)["home"]
    assert r["occupied"] == lz.YES and r["occupants"][0][0] == "vehicle"


def test_unknown_without_fresh_frames_or_without_a_pose_never_clear():
    a = assessor()
    r = by_id(a, 10.0)["home"]
    assert r["occupied"] == lz.UNKNOWN and math.isnan(r["age_s"]) and r["frame_saw_spot"] is False
    a.add_frame(frame([]), 10.0, (0.0, 0.0))
    assert by_id(a, 12.9)["home"]["occupied"] == lz.NO
    r = by_id(a, 13.5)["home"]                                          # detector died 3.5 s ago
    assert r["occupied"] == lz.UNKNOWN and r["age_s"] == 3.5
    a.add_frame({"camera": CAM, "objects": []}, 14.0, (0.0, 0.0))     # frame without a pose
    assert by_id(a, 14.0)["home"]["occupied"] == lz.UNKNOWN
    a.add_frame(frame([]), 15.0, None)                                 # no PX4 Home
    assert by_id(a, 15.0)["home"]["occupied"] == lz.UNKNOWN


def test_projection_uses_the_pads_own_ground_not_home_height():
    # Pad 20 m above Home ground; drone 45 m above Home = 25 m above the pad, 25 m south of it, looking north.
    hill = {"id": "rally-1", "north": 100.0, "east": 50.0, "alt_m": 20.0}
    pose_pad = {"north": 75.0, "east": 50.0, "alt": 25.0, "heading_deg": 0.0}
    det = box_at((101.0, 50.0), pose_pad)
    g = lz.ground_point(det["box"], CAM, pose_pad)
    assert g == pytest.approx((101.0, 50.0), abs=0.05)
    g_home = lz.ground_point(det["box"], CAM, dict(pose_pad, alt=45.0))   # Home-height ground: the old cloud rule
    assert math.hypot(g_home[0] - 100.0, g_home[1] - 50.0) > lz.RADIUS_M  # would have called this pad clear
    a = assessor(HOME_PAD, hill)
    for k in range(3):
        a.add_frame(frame([det], north=75.0, east=50.0, alt=45.0), 300.0 + 0.5 * k, (0.0, 0.0))
    r = by_id(a, 301.0)
    assert r["rally-1"]["occupied"] == lz.YES and r["rally-1"]["height_above_pad_m"] == 25.0
    assert r["home"]["occupied"] == lz.NO and r["home"]["height_above_pad_m"] == 45.0


def test_pose_is_moved_from_the_ekf_origin_to_home():
    a = assessor()
    home_xy = (12.0, -7.0)                                             # PX4 Home is not the EKF origin
    pose = {"north": -25.0, "east": 0.0, "alt": 25.0, "heading_deg": 0.0}
    for k in range(3):
        a.add_frame(frame([box_at((1.0, 0.0), pose)], home_xy=home_xy), 400.0 + 0.5 * k, home_xy)
    assert by_id(a, 401.0)["home"]["occupied"] == lz.YES


def test_frame_saw_spot_only_when_the_pad_is_in_the_camera_footprint():
    a = assessor()
    a.add_frame(frame([], north=-25.0, heading=0.0), 500.0, (0.0, 0.0))    # standoff, facing the pad
    assert by_id(a, 500.0)["home"]["frame_saw_spot"] is True
    a.add_frame(frame([], north=-25.0, heading=180.0), 501.0, (0.0, 0.0))  # facing away
    assert by_id(a, 501.0)["home"]["frame_saw_spot"] is False
    a.add_frame(frame([], north=0.0, heading=0.0), 502.0, (0.0, 0.0))      # right above it: 45 deg camera can't see it
    assert by_id(a, 502.0)["home"]["frame_saw_spot"] is False


def test_to_ne_matches_the_fence_loader():
    n, e = lz.to_ne((0.0, 0.0), 0.0002, 0.0004)
    assert n == pytest.approx(22.264) and e == pytest.approx(44.528)


REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def sim_camera():
    """The sim drone's camera as Gazebo renders it: x500_mono_cam_hd mounts mono_cam_hd pitched down."""
    import re
    import xml.etree.ElementTree as ET

    models = os.path.join(REPO, "config", "sim", "models")
    cam = ET.parse(os.path.join(models, "mono_cam_hd", "model.sdf")).getroot().find(".//sensor[@type='camera']/camera")
    mount = ET.parse(os.path.join(models, "x500_mono_cam_hd", "model.sdf")).getroot()
    pose = [float(x) for x in mount.find(".//joint[@name='CameraJoint']/pose").text.split()]
    det = open(os.path.join(os.path.dirname(__file__), "camera_object_detector.py")).read()
    defaults = {k: float(v) for k, v in re.findall(r"declare_parameter\('(camera_\w+_deg)', ([0-9.]+)\)", det)}
    return {
        "pitch_deg": math.degrees(pose[4]),              # SDF +pitch about +Y = nose down
        "hfov_deg": math.degrees(float(cam.find("horizontal_fov").text)),
        "width": int(cam.find("image/width").text),
        "height": int(cam.find("image/height").text),
    }, defaults


def test_detector_defaults_match_the_sim_camera():
    cam, defaults = sim_camera()
    assert defaults["camera_pitch_deg"] == pytest.approx(cam["pitch_deg"], abs=0.1)
    assert defaults["camera_hfov_deg"] == pytest.approx(cam["hfov_deg"], abs=0.1)


@pytest.mark.parametrize("look_h", [25.0, 40.0, 60.0])
@pytest.mark.parametrize("bearing", [0.0, 90.0, 180.0, 225.0])
def test_standoff_look_puts_the_pad_in_the_sim_cameras_view(look_h, bearing):
    """drone_landing's standoff (lz_logic beginPad): look_h / tan(pitch) from the pad, facing it. The pad must be in
    the sim camera's image at the heading tolerance the look waits for (15 deg) and while the drone still brakes;
    facing away (SITL R1: PX4 kept the previous heading) it isn't."""
    cam, _ = sim_camera()
    pad = (40.0, 0.0)
    d = look_h / math.tan(math.radians(cam["pitch_deg"]))
    n = pad[0] + d * math.cos(math.radians(bearing))
    e = pad[1] + d * math.sin(math.radians(bearing))
    facing = math.degrees(math.atan2(pad[1] - e, pad[0] - n))
    for dh in (-15.0, 0.0, 15.0):
        for tilt in (-10.0, 0.0, 10.0):
            pose = {"north": n, "east": e, "alt": look_h, "heading_deg": facing + dh, "pitch_deg": tilt}
            assert lz.in_footprint(pad, cam, pose), (dh, tilt)
    away = {"north": n, "east": e, "alt": look_h, "heading_deg": facing + 180.0}
    assert not lz.in_footprint(pad, cam, away)
