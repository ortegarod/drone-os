"""Is anyone on a landing pad? The occupancy rule of the onboard landing-spot check (no ROS here: unit-tested).

The detector's boxes are projected onto each pad's own ground (the pad's height relative to Home, as PX4 RTL uses
it), tracked across frames, and a pad counts as occupied when a confirmed person or vehicle is within RADIUS_M of
its centre now or was in the last APPROACH_MEMORY_S seconds. Without fresh detector output with a usable pose the
answer is UNKNOWN, never clear.

Frames: north/east in metres from PX4 Home; heights up from Home ground. The detector's pose is in PX4's local frame
(north/east from the EKF origin, alt = height above Home), so callers pass PX4 Home's local x/y to convert it.
"""

import math

RADIUS_M = 8.0              # a person / vehicle this close to the pad centre blocks the landing
APPROACH_MEMORY_S = 10.0    # confirmed occupants seen within this window still count (they may have left the frame)
DETECTOR_STALE_S = 3.0      # no detector frame for this long: UNKNOWN
MIN_HEIGHT_M = 1.0          # no ground projection below this height above the pad's ground
GROUPS = {"person": "person", "bicycle": "person", "car": "vehicle", "truck": "vehicle", "bus": "vehicle",
          "motorcycle": "vehicle", "vehicle": "vehicle"}

# Detector false positives (mostly trees as "person") flicker: one frame here, one there. Real objects keep showing
# up at the same ground spot. A track is confirmed once seen CONFIRM_HITS times within CONFIRM_WINDOW seconds and
# lives until it hasn't been seen for TRACK_TTL seconds (same rule the fleet API's map uses).
CONFIRM_HITS = 3
CONFIRM_WINDOW = 4.0
TRACK_TTL = 3.0

UNKNOWN, NO, YES = 0, 1, 2   # LzAssessment.OCCUPIED_*
M_PER_DEG = 111320.0


def to_ne(home, lat, lon):
    """(north, east) m of (lat, lon) from home (lat, lon), equirectangular (same as the fence loader)."""
    return ((lat - home[0]) * M_PER_DEG, (lon - home[1]) * M_PER_DEG * math.cos(math.radians(home[0])))


def _finite(v):
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    v = float(v)
    return v if math.isfinite(v) else None


def _cam_pose(cam, pose):
    """Parsed (th, tan_h, tan_v, n0, e0, h, psi, phi, theta) for flat-ground projection, or None.
    pose["alt"] is the height above the ground plane used (here: the pad's ground)."""
    try:
        w, h = float(cam.get("width") or 640), float(cam.get("height") or 480)
        pitch = abs(float(cam["pitch_deg"]))
        hfov = float(cam["hfov_deg"])
        alt, psi = float(pose["alt"]), math.radians(float(pose["heading_deg"]))
        n0, e0 = float(pose["north"]), float(pose["east"])
    except (KeyError, TypeError, ValueError, AttributeError):
        return None
    if not (w > 0 and h > 0 and 0 <= pitch <= 90 and 0 < hfov < 180):
        return None
    if not all(math.isfinite(v) for v in (alt, psi, n0, e0)) or alt < MIN_HEIGHT_M:
        return None
    th = math.radians(pitch)
    tan_h = math.tan(math.radians(hfov) / 2)
    tan_v = tan_h * h / w
    try:
        phi = math.radians(float(pose.get("roll_deg") or 0.0))
        theta = math.radians(float(pose.get("pitch_deg") or 0.0))
    except (TypeError, ValueError):
        phi = theta = 0.0
    if not (math.isfinite(phi) and math.isfinite(theta)):
        phi = theta = 0.0
    return th, tan_h, tan_v, n0, e0, alt, psi, phi, theta


def ground_point(box, cam, pose):
    """Where a detection stands: the bottom-centre of its box projected onto flat ground pose["alt"] m below the
    camera. box [x1, y1, x2, y2] normalized; cam {"pitch_deg" (down), "hfov_deg", "width", "height"}; pose
    {"north", "east", "alt", "heading_deg", optional "roll_deg"/"pitch_deg" (PX4 FRD)}. (north, east) or None."""
    cp = _cam_pose(cam, pose)
    if cp is None:
        return None
    th, tan_h, tan_v, n0, e0, alt, psi, phi, theta = cp
    u, v = (box[0] + box[2]) / 2, box[3]
    right, down = (u - 0.5) * 2 * tan_h, (v - 0.5) * 2 * tan_v
    x = math.cos(th) - math.sin(th) * down
    y = right
    z = math.sin(th) + math.cos(th) * down
    y, z = y * math.cos(phi) - z * math.sin(phi), y * math.sin(phi) + z * math.cos(phi)
    x, z = x * math.cos(theta) + z * math.sin(theta), -x * math.sin(theta) + z * math.cos(theta)
    if z <= 0.02:
        return None
    t = alt / z
    f, r = t * x, t * y
    if math.hypot(f, r) > 400:
        return None
    return (n0 + f * math.cos(psi) - r * math.sin(psi), e0 + f * math.sin(psi) + r * math.cos(psi))


def in_footprint(spot, cam, pose):
    """True when the ground point `spot` (north, east), pose["alt"] m below the camera, is inside the image."""
    cp = _cam_pose(cam, pose)
    if cp is None:
        return False
    th, tan_h, tan_v, n0, e0, alt, psi, phi, theta = cp
    dn, de = spot[0] - n0, spot[1] - e0
    f = dn * math.cos(psi) + de * math.sin(psi)
    r = -dn * math.sin(psi) + de * math.cos(psi)
    if math.hypot(f, r) > 400:
        return False
    z = alt
    x, z = f * math.cos(theta) - z * math.sin(theta), f * math.sin(theta) + z * math.cos(theta)
    y, z = r * math.cos(phi) + z * math.sin(phi), -r * math.sin(phi) + z * math.cos(phi)
    fwd = x * math.cos(th) + z * math.sin(th)
    if fwd <= 1e-6 or alt / fwd <= 0.02:
        return False
    u = 0.5 + (y / fwd) / (2 * tan_h)
    v = 0.5 + ((-x * math.sin(th) + z * math.cos(th)) / fwd) / (2 * tan_v)
    return 0.0 <= u <= 1.0 and 0.0 <= v <= 1.0


class GroundTracker:
    """Ties detections on one ground plane together across frames by ground spot (gate 3 m + 10 % of range)."""

    def __init__(self):
        self._tracks = []
        self._next = 1

    def update(self, objs, now, origin):
        """objs: [{"group", "label", "ground": (n, e)}]. Returns the confirmed tracks seen in this frame."""
        self._tracks = [t for t in self._tracks if now - t["last"] <= TRACK_TTL]
        pairs = []
        for i, o in enumerate(objs):
            rng = math.hypot(o["ground"][0] - origin[0], o["ground"][1] - origin[1])
            for j, t in enumerate(self._tracks):
                if t["group"] != o["group"]:
                    continue
                d = math.hypot(o["ground"][0] - t["north"], o["ground"][1] - t["east"])
                if d <= 3.0 + 0.1 * rng:
                    pairs.append((d, i, j))
        used_o, used_t, seen = set(), set(), []
        for _d, i, j in sorted(pairs):
            if i in used_o or j in used_t:
                continue
            used_o.add(i)
            used_t.add(j)
            t, o = self._tracks[j], objs[i]
            t["north"] += 0.3 * (o["ground"][0] - t["north"])   # smooth: the projection jitters by a metre or two
            t["east"] += 0.3 * (o["ground"][1] - t["east"])
            self._hit(t, o, now)
            seen.append(t)
        for i, o in enumerate(objs):
            if i not in used_o:
                t = {"id": self._next, "group": o["group"], "label": o["label"], "north": o["ground"][0],
                     "east": o["ground"][1], "hits": [], "last": now}
                self._next += 1
                self._tracks.append(t)
                self._hit(t, o, now)
                seen.append(t)
        return [t for t in seen if len(t["hits"]) >= CONFIRM_HITS]

    @staticmethod
    def _hit(t, o, now):
        t["hits"] = [h for h in t["hits"] if now - h <= CONFIRM_WINDOW] + [now]
        t["last"] = now
        t["label"] = o["label"]


class PadAssessor:
    """Occupancy of every landing pad from the detector's frames. Not thread-safe; feed it from one thread."""

    def __init__(self, radius_m=RADIUS_M):
        self.radius_m = float(radius_m)
        self._pads = []          # [{"id", "north", "east", "alt_m"}]
        self._trackers = {}      # pad id -> GroundTracker (one ground plane per pad)
        self._memory = {}        # pad id -> {track id: {"group", "north", "east", "seen_at"}}
        self._last = None        # latest frame: {"rx", "cam", "pose" (home-relative N/E, alt above Home) | None}

    def set_pads(self, pads):
        """pads: [{"id", "north", "east", "alt_m"}] with N/E from PX4 Home and alt_m = ground relative to Home."""
        ids = {p["id"] for p in pads}
        self._pads = [dict(p) for p in pads]
        self._trackers = {k: v for k, v in self._trackers.items() if k in ids}
        self._memory = {k: v for k, v in self._memory.items() if k in ids}

    @staticmethod
    def frame_pose(det, home_xy):
        """The detector pose with north/east from PX4 Home; None without Home or a full pose."""
        p = det.get("pose") if isinstance(det.get("pose"), dict) else None
        if p is None or home_xy is None:
            return None
        n, e, alt, hdg = (_finite(p.get(k)) for k in ("north", "east", "alt", "heading_deg"))
        if None in (n, e, alt, hdg):
            return None
        out = {"north": n - home_xy[0], "east": e - home_xy[1], "alt": alt, "heading_deg": hdg}
        for k in ("roll_deg", "pitch_deg"):
            if _finite(p.get(k)) is not None:
                out[k] = float(p[k])
        return out

    def add_frame(self, det, now, home_xy):
        """One /detections message (dict) received at `now`; home_xy = PX4 Home's local (x, y) or None."""
        cam = det.get("camera") if isinstance(det.get("camera"), dict) else None
        pose = self.frame_pose(det, home_xy) if cam else None
        self._last = {"rx": now, "cam": cam, "pose": pose}
        if pose is None:
            return
        for pad in self._pads:
            ppose = dict(pose, alt=pose["alt"] - pad["alt_m"])
            objs = []
            for o in det.get("objects") or []:
                group = GROUPS.get(str(o.get("label") or ""))
                box = o.get("box")
                if group is None or not isinstance(box, (list, tuple)) or len(box) != 4:
                    continue
                g = ground_point(box, cam, ppose)
                if g is not None:
                    objs.append({"group": group, "label": group, "ground": g})
            confirmed = self._trackers.setdefault(pad["id"], GroundTracker()).update(
                objs, now, (ppose["north"], ppose["east"]))
            mem = self._memory.setdefault(pad["id"], {})
            for t in confirmed:
                mem[t["id"]] = {"group": t["group"], "north": t["north"], "east": t["east"], "seen_at": now}

    def assess(self, now):
        """[{"pad_id", "occupied", "occupants": [(label, distance_m)], "frame_saw_spot", "age_s",
        "height_above_pad_m"}] for every pad."""
        last = self._last
        age = (now - last["rx"]) if last else float("nan")
        fresh = last is not None and last["pose"] is not None and age <= DETECTOR_STALE_S
        out = []
        for pad in self._pads:
            mem = self._memory.get(pad["id"], {})
            for k in [k for k, m in mem.items() if now - m["seen_at"] > APPROACH_MEMORY_S]:
                del mem[k]
            occ = sorted(((m["group"], round(math.hypot(m["north"] - pad["north"], m["east"] - pad["east"]), 1))
                          for m in mem.values()), key=lambda x: x[1])
            occ = [o for o in occ if o[1] <= self.radius_m]
            h = float("nan")
            saw = False
            if fresh:
                h = last["pose"]["alt"] - pad["alt_m"]
                saw = in_footprint((pad["north"], pad["east"]), last["cam"], dict(last["pose"], alt=h))
            out.append({
                "pad_id": pad["id"],
                "occupied": YES if occ else (NO if fresh else UNKNOWN),
                "occupants": occ,
                "frame_saw_spot": saw,
                "age_s": round(age, 2) if math.isfinite(age) else float("nan"),
                "height_above_pad_m": round(h, 2) if math.isfinite(h) else float("nan"),
            })
        return out
