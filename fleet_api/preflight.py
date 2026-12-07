"""BVLOS Mode pre-flight readiness gate.

evaluate() runs 8 checks for one drone against the frozen waiver manifest (config/bvlos_release.json,
or the runtime copy written by POST /api/v1/bvlos/freeze):
  software   PX4 firmware version, fleet API + drone_core git SHA (prefix match), PX4 link fresh
  px4_params every pinned PX4 parameter matches live PX4 (exact, or {"min", "max"})
  geofence   fence onboard (hash match), >= min Rally Points that PX4 will use (>= 10 m from Home),
             above-tree cruise floor set, and the fence inside the site's operating band when the
             release config sets one (min_cruise_floor_m / max_ceiling_m)
  gps        3D fix or better, satellites >= min, HDOP <= max
  battery    >= min percent
  airspace   ADS-B feed healthy, no caution/warning traffic for this drone
  logger     onboard flight logger running
  remote_id  PX4 Open Drone ID healthy with COM_ARM_ODID >= min, or an operator attestation of a
             standalone FAA DoC-listed broadcast module made within remote_id_attestation_max_age_h
In BVLOS Mode the fleet API refuses takeoff and job start (HTTP 409) with the failing checks, and
stamps a signed receipt (HMAC-SHA256) into the command log, which the flight report picks up.
"""

import calendar
import hashlib
import hmac
import json
import math
import os
import secrets
import time
from pathlib import Path

_LOCAL_BUNDLED = Path(__file__).resolve().parent / "config" / "bvlos_release.json"
BUNDLED = _LOCAL_BUNDLED if _LOCAL_BUNDLED.parent.is_dir() else Path(__file__).resolve().parent.parent / "config" / "bvlos_release.json"
AIRSPACE_MAX_AGE_S = 15.0   # same limit as an armed drone: older traffic data counts as no feed
GOOD_FIX = ("3D", "DGPS", "RTK_FLOAT", "RTK_FIXED")
CHECK_IDS = ("software", "px4_params", "geofence", "gps", "battery", "airspace", "logger", "remote_id")
_NUM_MANIFEST_KEYS = ("min_battery_percent", "max_hdop", "min_satellites", "min_rally_points", "remote_id_min_com_arm_odid")
_BOOL_MANIFEST_KEYS = ("require_cruise_floor", "require_adsb_feed")
# Optional (number or null): the site's operating band and how long a Remote ID attestation lasts.
_OPT_NUM_MANIFEST_KEYS = ("min_cruise_floor_m", "max_ceiling_m", "remote_id_attestation_max_age_h")
RALLY_MIN_FROM_HOME_M = 10.0   # PX4 RTL ignores rally points closer than this to Home (rtl.cpp findRtlDestination)


def _is_finite_number(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))


def _valid_param_spec(spec):
    if _is_finite_number(spec):
        return True
    if not isinstance(spec, dict) or not spec:
        return False
    lo, hi = spec.get("min"), spec.get("max")
    if lo is None and hi is None:
        return False
    if lo is not None and not _is_finite_number(lo):
        return False
    if hi is not None and not _is_finite_number(hi):
        return False
    return True


def manifest_error(m):
    """Empty string if `m` is a valid BVLOS release manifest dict, else a clear fail-closed reason."""
    if not isinstance(m, dict) or not m:
        return "release manifest missing/unreadable"
    if m.get("_error"):
        return str(m["_error"])
    for k in ("release", "px4_firmware_version"):
        if not isinstance(m.get(k), str) or not m[k].strip():
            return f"release manifest missing/unreadable: invalid {k}"
    params = m.get("px4_params")
    if not isinstance(params, dict) or not params or not all(_valid_param_spec(v) for v in params.values()):
        return "release manifest missing/unreadable: invalid px4_params"
    for k in _NUM_MANIFEST_KEYS:
        if not _is_finite_number(m.get(k)):
            return f"release manifest missing/unreadable: invalid {k}"
    for k in _BOOL_MANIFEST_KEYS:
        if not isinstance(m.get(k), bool):
            return f"release manifest missing/unreadable: invalid {k}"
    for k in _OPT_NUM_MANIFEST_KEYS:
        if m.get(k) is not None and not _is_finite_number(m.get(k)):
            return f"release manifest missing/unreadable: invalid {k}"
    return ""


def _load_manifest_file(path, label):
    p = Path(path)
    try:
        raw = p.read_text(encoding="utf-8")
    except OSError:
        return {"_error": f"release manifest missing/unreadable ({label} not found)"}
    try:
        obj = json.loads(raw)
    except ValueError:
        return {"_error": f"release manifest missing/unreadable ({label} invalid JSON)"}
    err = manifest_error(obj)
    if err:
        return {"_error": f"{err} ({label})"}
    return obj


def _canon(obj):
    return json.dumps(obj, sort_keys=True, separators=(",", ":"))


def manifest_hash(m):
    if manifest_error(m):
        return None
    return hashlib.sha256(_canon({k: v for k, v in m.items() if not k.startswith("_")}).encode()).hexdigest()[:12]


def _param_ok(spec, live):
    if live is None:
        return False
    try:
        live = float(live)
    except (TypeError, ValueError):
        return False
    if isinstance(spec, dict):
        return (spec.get("min") is None or live >= float(spec["min"]) - 1e-6) and \
               (spec.get("max") is None or live <= float(spec["max"]) + 1e-6)
    return abs(live - float(spec)) <= max(1e-3, abs(float(spec)) * 1e-6)


_HEX = set("0123456789abcdef")


def _sha_ok(pin, live):
    if not pin or not live:
        return False
    pin, live = str(pin).lower(), str(live).lower()
    if not set(pin) <= _HEX or not set(live) <= _HEX:   # "unknown" or a tag is not a commit id
        return False
    n = min(len(pin), len(live))
    return n >= 7 and pin[:n].lower() == live[:n].lower()


def _attestation_fresh(att, max_age_h, now=None):
    """An attestation counts only for max_age_h hours (null = no expiry); the operator re-confirms the module."""
    if max_age_h is None:
        return True
    try:
        t = calendar.timegm(time.strptime(att.get("time") or "", "%Y-%m-%dT%H:%M:%SZ"))
    except (TypeError, ValueError):
        return False
    return -60.0 <= (now if now is not None else time.time()) - t <= float(max_age_h) * 3600.0


def evaluate(drone, view, caps, fence_drone, fence, traffic, manifest, attestation=None, fleet_api_sha=None):
    """-> {"drone", "ready", "checks": [{"id", "ok", "detail"}], "manifest": {...}}"""
    m = manifest if isinstance(manifest, dict) else {}
    m_err = manifest_error(m)
    caps = caps or {}
    checks = []

    def add(cid, ok, detail):
        checks.append({"id": cid, "ok": bool(ok), "detail": detail})

    if m_err:
        for cid in CHECK_IDS:
            if cid == "logger":
                add("logger", caps.get("onboard_logger_ok") is True,
                    "onboard flight logger running" if caps.get("onboard_logger_ok") else f"onboard logger not ok ({caps.get('onboard_logger_ok')})")
            else:
                add(cid, False, m_err)
        return {"drone": drone, "ready": False, "checks": checks,
                "failing": [c["id"] for c in checks if not c["ok"]],
                "manifest": {"release": None, "hash": None}, "time": round(time.time(), 2)}

    # 1 software
    fw, want_fw = caps.get("px4_firmware_version"), m.get("px4_firmware_version")
    problems = []
    if not view.get("online"):
        problems.append("drone offline")
    if fw is None:
        problems.append("PX4 link stale (no firmware version)")
    elif want_fw and fw != want_fw:
        problems.append(f"PX4 {fw}, waiver requires {want_fw}")
    for key, live, label in (("git_sha", fleet_api_sha, "fleet API"), ("drone_core_git_sha", caps.get("drone_core_git_sha"), "drone_core")):
        pin = m.get(key)
        if not pin:
            problems.append(f"{label} version not pinned (freeze a release)")
        elif not _sha_ok(pin, live):
            problems.append(f"{label} {str(live or 'unknown')[:12]} is not the frozen {pin[:12]}")
    add("software", not problems, "; ".join(problems) or
        f"PX4 {fw}, fleet API {str(fleet_api_sha)[:12]}, drone_core {str(caps.get('drone_core_git_sha'))[:12]} = frozen release")

    # 2 px4_params
    live = caps.get("px4_params") or {}
    bad = []
    for k, spec in (m.get("px4_params") or {}).items():
        if not _param_ok(spec, live.get(k)):
            bad.append(f"{k}={live.get(k)!r} (needs {spec})")
    add("px4_params", not bad, ("drifted: " + ", ".join(bad)) if bad else f"{len(m.get('px4_params') or {})} pinned PX4 params match live PX4")

    # 3 geofence
    fd, f = fence_drone or {}, fence or {}
    problems = []
    if not f:
        problems.append("no property fence")
    if not fd.get("applies"):
        problems.append("Home is not inside the fence")
    if not fd.get("onboard"):
        problems.append("fence not confirmed onboard PX4")
    onboard_rally = int(fd.get("rally_points") or 0)
    usable = fd.get("rally_points_usable")
    rally = min(onboard_rally, int(usable)) if usable is not None else 0
    if rally < int(m.get("min_rally_points") or 0):
        why = ("Home unknown" if usable is None else
               f"{onboard_rally - rally} closer than {RALLY_MIN_FROM_HOME_M:g} m to Home, PX4 ignores those" if rally < onboard_rally else "")
        problems.append(f"{rally} usable backup landing spot(s) onboard, needs {m.get('min_rally_points')}"
                        + (f" ({why})" if why else ""))
    floor_m = float(f.get("min_cruise_altitude_m") or 0)
    if m.get("require_cruise_floor") and not floor_m > 0:
        problems.append("no above-tree cruise floor set")
    if m.get("min_cruise_floor_m") is not None and f and floor_m < float(m["min_cruise_floor_m"]):
        problems.append(f"cruise floor {floor_m:g} m is below the release's {float(m['min_cruise_floor_m']):g} m")
    ceil_m = f.get("max_altitude_m")
    if m.get("max_ceiling_m") is not None and f and (ceil_m is None or float(ceil_m) > float(m["max_ceiling_m"])):
        problems.append(f"fence ceiling {ceil_m} m is above the release's {float(m['max_ceiling_m']):g} m")
    add("geofence", not problems, "; ".join(problems) or
        f"onboard hash {fd.get('hash')}, {rally} usable backup spot(s), floor {floor_m:g} m"
        + (f", ceiling {float(ceil_m):g} m" if ceil_m is not None else ""))

    # 4 gps
    g = view.get("gps") or {}
    problems = []
    if g.get("fix") not in GOOD_FIX:
        problems.append(f"fix {g.get('fix')}")
    if (g.get("satellites") or 0) < m.get("min_satellites", 0):
        problems.append(f"{g.get('satellites')} satellites < {m.get('min_satellites')}")
    hd = g.get("hdop")
    if hd is None or hd > m.get("max_hdop", 99):
        problems.append(f"HDOP {hd} > {m.get('max_hdop')}")
    if g.get("jamming_detected"):
        problems.append("GPS jamming detected")
    if g.get("spoofing_detected"):
        problems.append("GPS spoofing detected")
    add("gps", not problems, "; ".join(problems) or f"{g.get('fix')} fix, {g.get('satellites')} sats, HDOP {hd}")

    # 5 battery
    pct = (view.get("battery") or {}).get("percent")
    add("battery", pct is not None and pct >= m.get("min_battery_percent", 0),
        f"{pct}% (needs >= {m.get('min_battery_percent')}%)")

    # 6 airspace
    t = traffic or {}
    feed = t.get("feed") or {}
    near = [c for c in (t.get("conflicts") or {}).get(drone, []) if c.get("tier") in ("caution", "warning")]
    problems = []
    if m.get("require_adsb_feed") and not feed.get("ok"):
        problems.append(f"ADS-B feed not healthy ({feed.get('error') or 'stale'})")
    elif m.get("require_adsb_feed") and (feed.get("age_s") is None or feed["age_s"] > AIRSPACE_MAX_AGE_S):
        problems.append(f"ADS-B data {feed.get('age_s')} s old (needs <= {AIRSPACE_MAX_AGE_S:g} s)")
    if near:
        problems.append("traffic: " + ", ".join(f"{c.get('callsign') or c['icao']} {c['tier']} {c['range_m']:.0f} m" for c in near))
    add("airspace", not problems, "; ".join(problems) or
        f"{feed.get('source')} feed {feed.get('age_s')} s old, no caution/warning traffic")

    # 7 logger
    add("logger", caps.get("onboard_logger_ok") is True,
        "onboard flight logger running" if caps.get("onboard_logger_ok") else f"onboard logger not ok ({caps.get('onboard_logger_ok')})")

    # 8 remote_id
    rid = caps.get("remote_id") or {}
    odid = int(rid.get("com_arm_odid") or 0)
    need = int(m.get("remote_id_min_com_arm_odid") or 1)
    if rid.get("status_ok") and odid >= need:
        add("remote_id", True, f"PX4 Open Drone ID healthy, COM_ARM_ODID={odid}")
    elif attestation and _attestation_fresh(attestation, m.get("remote_id_attestation_max_age_h")):
        add("remote_id", True, f"operator attests standalone broadcast module {attestation.get('module')} "
                               f"serial {attestation.get('serial')} ({attestation.get('by')}, {attestation.get('time')}); "
                               f"not monitored by PX4")
    elif attestation:
        add("remote_id", False, f"Remote ID attestation for {attestation.get('module')} serial {attestation.get('serial')} "
                                f"from {attestation.get('time')} is older than {m.get('remote_id_attestation_max_age_h'):g} h: "
                                f"check the module is fitted and broadcasting, then attest again")
    else:
        add("remote_id", False, f"no Remote ID: PX4 says {rid.get('error') or 'unknown'}, COM_ARM_ODID={odid}; "
                                f"needs COM_ARM_ODID >= {need} with a healthy module, or an attested broadcast module")

    return {"drone": drone, "ready": all(c["ok"] for c in checks), "checks": checks,
            "failing": [c["id"] for c in checks if not c["ok"]],
            "manifest": {"release": m.get("release"), "hash": manifest_hash(m)}, "time": round(time.time(), 2)}


class Gate:
    """BVLOS Mode on/off, the active manifest (runtime freeze over bundled), attestations, receipt signing."""

    def __init__(self, state_dir):
        self.dir = Path(state_dir).expanduser()
        self.dir.mkdir(parents=True, exist_ok=True)
        self.mode_path = self.dir / "fleet_api_bvlos.json"
        self.frozen_path = self.dir / "fleet_api_bvlos_release.json"
        self.key_path = self.dir / "fleet_api_bvlos.key"

    def _read(self, p, default):
        try:
            return json.loads(p.read_text())
        except (OSError, ValueError):
            return default

    def _write(self, p, obj, mode=0o600):
        tmp = p.with_suffix(".tmp")
        tmp.write_text(json.dumps(obj, indent=2) + "\n")
        os.chmod(tmp, mode)
        tmp.replace(p)

    def state(self):
        s = self._read(self.mode_path, {})
        return {"enabled": bool(s.get("enabled", os.environ.get("FLEET_API_BVLOS_MODE", "off") == "on")),
                "by": s.get("by"), "updated": s.get("updated"), "attestations": s.get("attestations") or {}}

    def set_enabled(self, enabled, by):
        s = self._read(self.mode_path, {})
        s.update(enabled=bool(enabled), by=by, updated=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()))
        self._write(self.mode_path, s)
        return self.state()

    def attest(self, drone, body, by):
        s = self._read(self.mode_path, {})
        att = s.setdefault("attestations", {})
        if body is None:
            att.pop(drone, None)
        else:
            att[drone] = {"module": str(body.get("module") or "")[:80], "serial": str(body.get("serial") or "")[:80],
                          "faa_doc": str(body.get("faa_doc") or "")[:80], "by": by,
                          "time": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
        self._write(self.mode_path, s)
        return att.get(drone)

    def manifest(self):
        bundled = _load_manifest_file(BUNDLED, "config/bvlos_release.json")
        if manifest_error(bundled):
            return bundled
        if self.frozen_path.exists():
            return _load_manifest_file(self.frozen_path, self.frozen_path.name)
        return bundled

    def freeze(self, fleet_api_sha, drone_core_sha, by):
        bundled = _load_manifest_file(BUNDLED, "config/bvlos_release.json")
        err = manifest_error(bundled)
        if err:
            raise ValueError(err)
        m = dict(bundled)
        m.update(git_sha=fleet_api_sha, drone_core_git_sha=drone_core_sha, release=f"frozen-{fleet_api_sha[:7] if fleet_api_sha else 'unknown'}",
                 frozen_at=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), frozen_by=by)
        self._write(self.frozen_path, m, 0o644)
        return m

    def unfreeze(self):
        try:
            self.frozen_path.unlink()
        except FileNotFoundError:
            pass

    def _key(self):
        if not self.key_path.exists():
            self._write(self.key_path, {"key": secrets.token_hex(32)})
        return bytes.fromhex(self._read(self.key_path, {})["key"])

    def receipt(self, result, operator, command):
        body = {"drone": result["drone"], "operator": operator, "command": command, "time": result["time"],
                "manifest": result["manifest"], "checks": {c["id"]: c["ok"] for c in result["checks"]}}
        body["signature"] = hmac.new(self._key(), _canon(body).encode(), hashlib.sha256).hexdigest()
        return body

    def verify(self, receipt):
        r = {k: v for k, v in receipt.items() if k != "signature"}
        return hmac.compare_digest(receipt.get("signature", ""), hmac.new(self._key(), _canon(r).encode(), hashlib.sha256).hexdigest())
