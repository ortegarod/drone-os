"""Write a DroneOS plugin (a job type) as one Python function. Guide: docs/plugins.md.

    from droneos.plugin import Plugin, arg

    plugin = Plugin("inspect")

    @plugin.job
    def inspect(job, north: float, east: float, radius: float = arg(20, min=5, max=100)):
        job.climb(50)
        job.drone.orbit(north, east, radius)
        for _ in range(6):
            job.photo()
            job.sleep(10)
        job.home()
        return f"{len(job.report['photos'])} photos"

    app = plugin.app          # uvicorn service:app --host 127.0.0.1 --port 8092

The SDK does the rest: the three calls the fleet API makes (POST /jobs, GET /jobs/{id},
POST /jobs/{id}/stopped), checking the arguments against the function's signature (a bad start
is refused with 422 and why), running each job in its own thread, ending it (return = completed,
an exception = failed, and a drone still flying is sent home), the report (report.json + photos)
and the routes operators read it from (/reports, /reports/{id}, /reports/{id}/photos/{n}.jpg),
and serving ui/job.js next to the plugin's file.

When an operator steps in (land, return home, kill, takes control), the job's next job.* call
or command through job.drone raises Stopped. The function unwinds and the job is recorded as
stopped; the fleet API has already ended it. Stopped is not an Exception, so a broad
`except Exception` doesn't swallow it. Catch it only to clean up, never to keep flying.

Configuration (env): <ID>_CONFIG (json {"api", "token"}, default ~/.config/droneos/<id>_plugin.json;
falls back to DRONEOS_API/DRONEOS_TOKEN), <ID>_REPORTS (default ~/.local/state/droneos/<id>),
CAMERA_URL (snapshots, default http://127.0.0.1:8080).
"""

import inspect as _inspect
import json
import logging
import math
import os
import sys
import threading
import time
import typing
import urllib.parse
import urllib.request
from pathlib import Path

from .client import Client, DroneError
from .drone import Drone

__all__ = ["Plugin", "Job", "Stopped", "arg", "DroneError", "altitude_band", "CEILING_MARGIN_M", "MIN_NO_FLOOR_ALT_M"]
log = logging.getLogger("droneos.plugin")
_REQUIRED = object()
_M_PER_DEG = 111320.0
_SAFETY_COMMANDS = {"land", "return_home", "kill", "hold", "patrol_pause"}
_FAILSAFE_MODES = ("AUTO_RTL", "AUTO_LAND", "AUTO_DESCEND")
CEILING_MARGIN_M = 5.0      # headroom below fence ceiling (matches fleet_api/geofence.py RTL_CEILING_MARGIN_M)
MIN_NO_FLOOR_ALT_M = 2.0    # minimum operating altitude when no fence cruise floor is configured
DEFAULT_ALT_CAP_M = 40.0    # preferred default operating altitude before clamping into [min, max]
# DroneOS's own absolute height bound above Home (the fleet API refuses higher), not a PX4 value. The ceiling is
# the lowest of this, live PX4 GF_MAX_VER_DIST, its release pin and the fence's.
DRONEOS_MAX_HEIGHT_M = 120.0


def _positive(v):
    """v as a float if it is a finite number > 0 (a PX4 GF_* limit that is set), else None."""
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
        return None
    return float(v)


def altitude_band(fence, default_cap=DEFAULT_ALT_CAP_M):
    """(min_m, max_m, default_m) from fence_for(); raises ValueError if floor exceeds ceiling - margin."""
    f = fence or {}
    applies = f.get("applies", bool(f.get("inclusion") or f.get("min_cruise_altitude_m")))
    floor = float(f.get("min_cruise_altitude_m") or 0.0) if applies else 0.0
    min_m = round(floor if floor > 0 else MIN_NO_FLOOR_ALT_M, 2)
    fa = f.get("flight_area") if isinstance(f.get("flight_area"), dict) else {}
    ceil_raw = fa.get("max_altitude_m")
    if ceil_raw is None:
        ceil_raw = f.get("max_altitude_m") if f.get("max_altitude_m") is not None else f.get("max_altitude")
    ceil_m = float(ceil_raw) if ceil_raw is not None else DRONEOS_MAX_HEIGHT_M
    max_m = round(ceil_m - CEILING_MARGIN_M, 2)
    if min_m > max_m:
        raise ValueError(
            f"fence leaves no valid altitude band: floor {min_m:g} m > ceiling margin {max_m:g} m "
            f"(max_altitude_m {ceil_m:g} m - {CEILING_MARGIN_M:g} m)"
        )
    default_m = round(max(min_m, min(float(default_cap), max_m)), 2)
    return min_m, max_m, default_m


def _in_failsafe_or_return(s, *, include_return=True):
    if not isinstance(s, dict):
        return False
    if s.get("failsafe"):
        return True
    if not include_return:
        return False
    mode = s.get("mode") or s.get("nav_state") or (s.get("raw") or {}).get("nav_state")
    return mode in _FAILSAFE_MODES


def _failsafe_reason(s):
    if isinstance(s, dict) and s.get("failsafe"):
        reasons = ", ".join(s.get("failsafe_reasons") or []) or "failsafe"
        return f"PX4 failsafe ({reasons})"
    mode = (s or {}).get("mode") or (s or {}).get("nav_state") or ((s or {}).get("raw") or {}).get("nav_state")
    return f"PX4 {mode or 'failsafe/return'} active"


def _now():
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


class Stopped(BaseException):
    """An operator stepped in; the job is over. Raised by job.* calls and job.drone commands."""


class arg:
    """A job argument's default and limits: `radius: float = arg(20, min=5, max=100)`.
    No default = required. The annotation converts the value (float, int, bool, str, list, or any
    function that takes the raw value and returns it parsed, raising ValueError if it's wrong)."""

    def __init__(self, default=_REQUIRED, min=None, max=None, help=""):
        self.default, self.min, self.max, self.help = default, min, max, help

    def limits(self):
        if self.min is None and self.max is None:
            return ""
        lo = "" if self.min is None else f"{self.min:g}"
        hi = "" if self.max is None else f"{self.max:g}"
        return f"{lo}-{hi}"

    def describe(self, name):
        s = f"{name} {self.limits()}".strip()
        return s + ("" if self.default is _REQUIRED else f" (default {self.default})")


def _convert(kind, v):
    if kind is None or kind is typing.Any:
        return v
    if kind is bool:
        if isinstance(v, bool):
            return v
        if str(v).lower() in ("1", "true", "yes", "on"):
            return True
        if str(v).lower() in ("0", "false", "no", "off"):
            return False
        raise ValueError("must be true or false")
    if kind is float:
        f = float(v)
        if not math.isfinite(f):
            raise ValueError("must be a number")
        return f
    if kind is int:
        f = float(v)
        if f != int(f):
            raise ValueError("must be a whole number")
        return int(f)
    if kind in (list, dict):
        if not isinstance(v, kind):
            raise ValueError(f"must be a {kind.__name__}")
        return v
    return kind(v)


class _Spec:
    """The job function's arguments, read from its signature."""

    def __init__(self, fn):
        hints = typing.get_type_hints(fn)
        params = list(_inspect.signature(fn).parameters.values())[1:]   # the first one is the job
        self.args = {}
        for p in params:
            a = p.default if isinstance(p.default, arg) else arg(_REQUIRED if p.default is p.empty else p.default)
            self.args[p.name] = (hints.get(p.name), a)

    def usage(self):
        return ", ".join(a.describe(n) for n, (_, a) in self.args.items())

    def parse(self, raw):
        out, bad = {}, [f"unknown argument {k}" for k in raw if k not in self.args]
        for name, (kind, a) in self.args.items():
            if raw.get(name) is None:
                if a.default is _REQUIRED:
                    bad.append(f"{name} is required")
                else:
                    out[name] = a.default
                continue
            try:
                v = _convert(kind, raw[name])
                if (a.min is not None and v < a.min) or (a.max is not None and v > a.max):
                    raise ValueError(f"must be {a.limits()}")
                out[name] = v
            except (TypeError, ValueError) as e:
                bad.append(f"{name} {e}" if str(e) else f"{name}: bad value {raw[name]!r}")
        return out, bad


class _JobClient:
    """The plugin's fleet API client as one job sees it: no commands once the job is stopped."""

    def __init__(self, client, job):
        self._c, self._job = client, job
        self.api, self._token = client.api, getattr(client, "_token", None)

    def request(self, method, path, body=None, timeout=30, raw=False):
        if method != "GET":
            self._job._check()
        try:
            out = self._c.request(method, path, body, timeout=timeout, raw=raw)
        except DroneError as e:
            if e.status == 409 and "PX4 failsafe/return active" in str(e):
                self._job._stop(str(e))
                raise Stopped(self._job.stop_reason) from None
            raise
        if method == "GET" and not raw and isinstance(out, dict) and path.split("?", 1)[0] == f"/api/v1/drones/{self._job.drone.name}":
            self._job._last_state = out
        return out


class _JobDrone(Drone):
    """A Drone whose waits end when the job is stopped. Control stays with the job."""

    def __init__(self, name, client, job):
        self.name, self._c, self._job = name, client, job
        self._own_landing = False

    def _require_not_failsafe(self):
        s = self._job._last_state
        if _in_failsafe_or_return(s):
            self._job._stop(_failsafe_reason(s))
            raise Stopped(self._job.stop_reason)

    def _cmd(self, command, **args):
        if command not in _SAFETY_COMMANDS:
            self._require_not_failsafe()
        elif command in ("land", "return_home"):
            self._own_landing = True
        return super()._cmd(command, **args)

    def patrol(self, *args, **kwargs):
        self._require_not_failsafe()
        return super().patrol(*args, **kwargs)

    def dispatch(self, *args, **kwargs):
        self._require_not_failsafe()
        return super().dispatch(*args, **kwargs)

    def take_control(self, *args, **kwargs):
        self._require_not_failsafe()
        return super().take_control(*args, **kwargs)

    def _wait(self, done, timeout, what, interval=0.5):
        s = self._job.wait_until(done, timeout, every=interval)
        if s is None:
            raise DroneError(f"{self.name}: timed out waiting to {what}")
        return s

    def close(self):
        pass


class Job:
    """One running job. `job.drone` flies it (a droneos.Drone); the rest is below."""

    def __init__(self, plugin, info, args):
        self.plugin, self.id, self.args = plugin, info["id"], args
        self.operator = info.get("operator")
        self.stopped = threading.Event()
        self.stop_reason = ""
        self._last_state = None
        self._lock = threading.RLock()
        self._listeners = []
        self._c = plugin.client
        self.client = _JobClient(self._c, self)   # for any other fleet API call
        self.drone = _JobDrone(info["drone"], self.client, self)
        self.started = time.time()
        self.dir = plugin.reports / Path(self.id).name
        self.dir.mkdir(parents=True, exist_ok=True)
        self.report = {"id": self.id, "plugin": plugin.id, "drone": self.drone.name, "operator": self.operator,
                       "started": _now(), "ended": None, "status": "running", "summary": "", "args": args,
                       "photos": [], "events": []}
        self.save()

    # -- the report ------------------------------------------------------------------------------
    def save(self):
        """Write the report (job.report: add your own keys, then save)."""
        with self._lock:
            tmp = self.dir / "report.json.tmp"
            tmp.write_text(json.dumps(self.report, indent=1))
            tmp.replace(self.dir / "report.json")

    def event(self, what):
        """A line in the report's event list."""
        with self._lock:
            self.report["events"].append({"time": _now(), "what": str(what)})
            self.save()

    def photo(self, **extra):
        """Take a photo now and add it to the report with where the drone was (+ `extra`).
        Returns the photo's entry ({"n", "time", "north", "east", "altitude", "lat", "lon", "alt_msl",
        "heading", "hdop", ...}), or None if the camera failed (noted in the events; the job goes on).
        lat/lon are None when the drone has no valid GPS position at that moment."""
        self._check()
        try:
            data = self.plugin.fetch_photo(self.drone.name)
            s = self.state()
        except Exception as e:
            self.event(f"photo failed: {e}")
            return None
        p, g = s.get("position") or {}, s.get("gps") or {}
        ok = bool(g.get("valid")) and g.get("lat") is not None and g.get("lon") is not None \
            and not (g.get("lat") == 0 and g.get("lon") == 0)
        with self._lock:
            n = len(self.report["photos"]) + 1
            (self.dir / f"{n}.jpg").write_bytes(data)
            entry = {"n": n, "time": _now(), "north": p.get("north"), "east": p.get("east"),
                     "altitude": p.get("altitude"), "heading": p.get("heading"),
                     "lat": g.get("lat") if ok else None, "lon": g.get("lon") if ok else None,
                     "alt_msl": g.get("alt_msl") if ok else None, "hdop": g.get("hdop") if ok else None,
                     **extra}
            self.report["photos"].append(entry)
            self.save()
        return entry

    def finding(self, what, severity="note", photo=None, **extra):
        """Add a finding to the report (e.g. "missing shingles, NE corner"). severity: "note", "minor",
        "major" or "urgent"; photo: the photo number it shows (job.photo()["n"]). Returns the entry."""
        if severity not in ("note", "minor", "major", "urgent"):
            raise ValueError(f"severity must be note, minor, major or urgent, not {severity!r}")
        with self._lock:
            f = {"n": len(self.report.setdefault("findings", [])) + 1, "time": _now(), "what": str(what),
                 "severity": severity, "photo": photo, **extra}
            self.report["findings"].append(f)
            self.save()
        return f

    def status(self, text):
        """The short text operators see for this job (fleet list, Job tab). Sent only when it changes."""
        self._check()
        if text == getattr(self, "_status", None):
            return
        self._status = text
        try:
            self._c.request("PATCH", f"/api/v1/drones/{self.drone.name}/job", {"text": text}, timeout=5)
        except DroneError:
            pass

    # -- the drone -------------------------------------------------------------------------------
    def state(self):
        """The drone's state from the fleet API: position, armed, battery, heading, detections..."""
        s = self._c.request("GET", f"/api/v1/drones/{self.drone.name}", timeout=5)
        if isinstance(s, dict):
            self._last_state = s
        return s

    def sleep(self, seconds):
        """Wait; raises Stopped as soon as an operator steps in."""
        self._check()
        self.plugin.sleep(self, seconds)
        self._check()

    def wait_until(self, pred, timeout, every=1.0):
        """Poll the drone's state until pred(state) is true: returns that state, or None after
        `timeout` s. A failed read is retried. Raises Stopped."""
        t0 = self.plugin.clock()
        while True:
            self._check()
            try:
                s = self.state()
                if _in_failsafe_or_return(s, include_return=not self.drone._own_landing):
                    self._stop(_failsafe_reason(s))
                    raise Stopped(self.stop_reason)
                if pred(s):
                    return s
            except DroneError:
                pass
            if self.plugin.clock() - t0 >= timeout:
                return None
            self.sleep(every)

    def climb(self, altitude, timeout=120):
        """Take off (or climb) to `altitude` m above PX4 Home and wait until it's there. Reach cruise
        altitude before moving sideways so obstacles stay below the flight path (no obstacle sensors).
        The height is unknown (None) while PX4 Home is unknown: that never counts as reached."""
        s = self.state()
        self.drone._require_not_failsafe()
        h = s["position"]["altitude"]
        if s["armed"] and h is not None and h >= altitude - 5:
            return s
        self.event(self.drone._cmd("takeoff", altitude=altitude))
        s = self.wait_until(lambda s: s["position"]["altitude"] is not None
                            and s["position"]["altitude"] >= altitude - 2, timeout)
        if s is None:
            raise DroneError(f"didn't reach {altitude:g} m above Home within {timeout:g} s"
                             + (" (PX4 Home is not known)" if self.state()["position"]["altitude"] is None else ""))
        return s

    def home(self):
        """Send the drone home (it lands there). Doesn't wait."""
        self.drone._require_not_failsafe()
        self.event(self.drone._cmd("return_home"))

    def fence(self):
        """Where this drone may fly, in meters north/east of its PX4 Home: {"inclusion": [[n, e], ...],
        "exclusions": [[[n, e], ...], ...], "max_altitude": m, "radius": m}. inclusion is the
        property fence (None if no fence applies to this drone); radius / max_altitude are PX4's own
        limits from and above Home (GF_MAX_HOR_DIST / GF_MAX_VER_DIST; None when the release doesn't pin
        them). Goto/orbit/takeoff outside these are refused, so plan inside them."""
        s = self.state()
        g = self._c.request("GET", "/api/v1/geofence", timeout=5)
        px4 = (self._c.request("GET", "/api/v1/config", timeout=5) or {}).get("geofence") or {}
        out = {"inclusion": None, "exclusions": [], "max_altitude": px4.get("max_altitude_m"), "radius": px4.get("radius_m")}
        f = g.get("fence")
        d_info = (g.get("drones") or {}).get(self.drone.name) or {}
        if g.get("error") and d_info.get("applies"):
            raise DroneError(f"cannot verify geofence: {g['error']}")
        if not f or not d_info.get("applies"):
            return out
        h = s.get("home") or {}
        if not h.get("valid") or h.get("lat") is None or h.get("lon") is None:
            raise DroneError("cannot place the geofence: PX4 Home is not known")
        home = (h["lat"], h["lon"])
        k = math.cos(math.radians(home[0]))

        def ne(poly):
            return [[round((a - home[0]) * _M_PER_DEG, 1), round((b - home[1]) * _M_PER_DEG * k, 1)] for a, b in poly]
        has_fa = isinstance(f.get("flight_area"), dict)
        fa = f["flight_area"] if has_fa else f
        if has_fa and f.get("inclusion") and not fa.get("inclusion"):
            raise DroneError("cannot verify geofence: empty flight_area inclusion")
        inc_src = fa.get("inclusion") if has_fa else f.get("inclusion")
        exc_src = fa.get("exclusions") if has_fa else (f.get("exclusions") or [])
        out.update(inclusion=ne(inc_src) if inc_src else None, exclusions=[ne(x) for x in exc_src or []])
        fa_alt = fa.get("max_altitude_m") if fa.get("max_altitude_m") is not None else f.get("max_altitude_m")
        if fa_alt is not None:
            out["max_altitude"] = min(out["max_altitude"] or 1e9, fa_alt)
        return out

    def detections(self):
        """What the drone's object detector sees right now (~2 Hz): objects with `label`, `score`,
        `confirmed` (seen in 3+ frames there) and `ground` ({north, east} from PX4 Home, if known)."""
        return ((self.state().get("detections") or {}).get("objects")) or []

    def clock(self):
        """Seconds, for timing a job (monotonic; tests replace it)."""
        return self.plugin.clock()

    def sightings(self, since=None):
        """Objects the drone has seen since `since` (unix time, default the job's start): id, label,
        score, north, east, lat, lon, box, first_seen, last_seen. Includes ones first seen before the
        job (an object seen again within 10 min is the same sighting, and on_sighting isn't called
        for it again), so a job that wants everything it saw should check this at the end."""
        t = self.started if since is None else since
        return self._c.request("GET", f"/api/v1/drones/{self.drone.name}/sightings?since={t:.0f}", timeout=5)

    def on_sighting(self, fn):
        """Call fn(sighting) for every new object the detector confirms while the job runs (the fleet
        API's "detected" events; same fields as sightings()). Runs in its own thread until the job
        ends. Objects the drone saw in the 10 min before the job don't come again, and a dropped
        socket can miss some: check sightings() at the end."""
        listener = self.plugin.listen(self, fn)
        self._listeners.append(listener)
        listener.start()
        return listener

    # -- internals -------------------------------------------------------------------------------
    def _check(self):
        if self.stopped.is_set():
            raise Stopped(self.stop_reason or "stopped")

    def _stop(self, reason):
        if self.stopped.is_set():
            return
        self.stop_reason = reason or "stopped by an operator"
        self.event(f"stopped: {self.stop_reason}")
        self.stopped.set()


class EventStream(threading.Thread):
    """The fleet API's event stream for one drone; calls fn(sighting) for each "detected" event.
    Reconnects until .stop is set."""

    def __init__(self, job, fn, connect=None):
        super().__init__(daemon=True, name=f"events-{job.id}")
        q = urllib.parse.urlencode({"drone": job.drone.name})
        self.url = job._c.api.replace("https://", "wss://").replace("http://", "ws://") + "/api/v1/events?" + q
        # The token goes in a header: a query string ends up in access logs.
        self.headers = {"Authorization": f"Bearer {job._c._token}"}
        self.fn, self.stop, self._connect = fn, threading.Event(), connect

    def run(self):
        if self._connect is None:
            from websockets.sync.client import connect
            self._connect = connect
        while not self.stop.is_set():
            try:
                with self._connect(self.url, open_timeout=5, additional_headers=self.headers) as ws:
                    while not self.stop.is_set():
                        try:
                            e = json.loads(ws.recv(timeout=1))
                        except TimeoutError:
                            continue
                        if e.get("command") == "detected" and e.get("sighting"):
                            try:
                                self.fn(e["sighting"])
                            except Stopped:
                                return
                            except Exception:
                                log.exception("on_sighting")
            except Exception as e:   # socket dropped or the fleet API restarting: try again
                if not self.stop.is_set():
                    log.warning("event stream: %s; reconnecting", e)
                    self.stop.wait(2)


def camera_snapshot(base):
    def fetch(drone):
        url = f"{base}/snapshot?topic=/{drone}/camera&width=640&height=480&quality=75"
        with urllib.request.urlopen(url, timeout=12) as r:   # HD frames: ~2 s per snapshot
            data = r.read()
        if not data.startswith(b"\xff\xd8"):
            raise ValueError("not a JPEG")
        return data
    return fetch


class Plugin:
    """A plugin: its id (as in droneos-plugin.json), one job function, and the service around it."""

    def __init__(self, id, root=None):
        self.id = id
        self.root = Path(root) if root else Path(sys._getframe(1).f_globals.get("__file__", "x")).resolve().parent
        self._fn = self._spec = self._text = self._check = None
        self._app = None
        self.configure()
        logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")

    def configure(self, client=None, reports=None, fetch_photo=None, sleep=None, clock=None, listen=None):
        """Defaults come from the environment; tests pass fakes. Forgets running jobs."""
        env = os.environ.get
        self._client = client
        self.reports = Path(reports or env(f"{self.id.upper()}_REPORTS") or f"~/.local/state/droneos/{self.id}").expanduser()
        self.fetch_photo = fetch_photo or camera_snapshot(env("CAMERA_URL", "http://127.0.0.1:8080"))
        self.sleep = sleep or (lambda job, s: job.stopped.wait(s))
        self.clock = clock or time.monotonic
        self.listen = listen or EventStream
        self.running = {}   # job id -> (Job, thread)
        return self

    @property
    def client(self):
        if self._client is None:
            p = Path(os.environ.get(f"{self.id.upper()}_CONFIG", f"~/.config/droneos/{self.id}_plugin.json")).expanduser()
            if p.is_file():
                cfg = json.loads(p.read_text())
                self._client = Client(cfg.get("api", "http://127.0.0.1:8090"), cfg["token"])
            else:
                self._client = Client()
        return self._client

    def job(self, fn=None, *, text=None, check=None):
        """Decorator for the job function: fn(job, **args). Its return value is the job's summary.
        text(args): the short status shown when it starts. check(args): raise ValueError(why) to
        refuse a start (for rules across arguments; single ones go in arg(...))."""
        def register(fn):
            self._fn, self._spec, self._text, self._check = fn, _Spec(fn), text, check
            return fn
        return register(fn) if fn else register

    # -- running a job ---------------------------------------------------------------------------
    def start(self, info, raw_args):
        args, bad = self._spec.parse(raw_args or {})
        if not bad:
            floor_bad = self._floor_violations(info, args)
            cannot_verify = any(msg.startswith("cannot verify") for msg in floor_bad)
            if not cannot_verify and self._check:
                try:
                    if len(_inspect.signature(self._check).parameters) >= 2:
                        self._check(args, info)
                    else:
                        self._check(args)
                except (TypeError, ValueError) as e:
                    bad.append(str(e))
                floor_bad = self._floor_violations(info, args)
            bad = floor_bad + bad
        if bad:
            raise ValueError("; ".join(bad) + f". Arguments: {self._spec.usage()}")
        job = Job(self, info, args)
        t = threading.Thread(target=self._run, args=(job,), daemon=True, name=f"{self.id}-{job.id}")
        self.running[job.id] = (job, t)
        t.start()
        return job

    def fence_for(self, drone):
        """Where `drone` may fly (metres north/east of Home) plus floor, ceiling and cylinder radius.
        Ceiling and radius are the tightest of the drone's live PX4 limits (GF_MAX_VER_DIST / GF_MAX_HOR_DIST
        from its state, when set), the release pins and the fence; the ceiling falls back to DroneOS's
        DRONEOS_MAX_HEIGHT_M. Raises ValueError (fail closed) if the geofence state cannot be fetched or verified."""
        if not drone:
            raise ValueError("cannot verify geofence: missing drone name")
        try:
            g = self.client.request("GET", "/api/v1/geofence", timeout=5)
        except Exception as e:
            raise ValueError(f"cannot verify geofence: {e or type(e).__name__}") from None
        if not isinstance(g, dict) or not isinstance(g.get("drones"), dict):
            raise ValueError("cannot verify geofence: invalid geofence response")
        d_info = g["drones"].get(drone)
        if g.get("error") and (d_info is None or d_info.get("applies")):
            raise ValueError(f"cannot verify geofence: {g['error']}")
        if d_info is None and g.get("fence") is not None:
            raise ValueError(f"cannot verify geofence: unknown geofence status for {drone}")
        try:
            cfg = self.client.request("GET", "/api/v1/config", timeout=5)
        except Exception:
            cfg = None
        cfg = cfg if isinstance(cfg, dict) else {}
        px4 = cfg.get("pinned") or cfg.get("geofence") or {}
        try:
            view = self.client.request("GET", f"/api/v1/drones/{drone}", timeout=5)
        except Exception:
            view = None
        live = (view if isinstance(view, dict) else {}).get("limits") or {}
        if not isinstance(live, dict):
            live = {}
        ceilings = [c for c in (_positive(live.get("gf_max_ver_dist")), _positive(px4.get("max_altitude_m")))
                    if c is not None]
        radii = [r for r in (_positive(live.get("gf_max_hor_dist")), _positive(px4.get("radius_m"))) if r is not None]
        out = {
            "applies": False,
            "inclusion": None,
            "exclusions": [],
            "min_cruise_altitude_m": 0.0,
            "max_altitude_m": min(ceilings + [DRONEOS_MAX_HEIGHT_M]),
            "radius": min(radii) if radii else None,
        }
        if not (d_info or {}).get("applies"):
            return out
        f = g.get("fence")
        if not isinstance(f, dict):
            raise ValueError("cannot verify geofence: missing fence definition")
        has_fa = isinstance(f.get("flight_area"), dict)
        fa = f["flight_area"] if has_fa else f
        if has_fa and "max_altitude_m" not in fa:
            raise ValueError("cannot verify geofence: missing flight_area ceiling")
        raw_ceil = fa.get("max_altitude_m")
        try:
            floor = 0.0 if f.get("min_cruise_altitude_m") is None else _convert(float, f["min_cruise_altitude_m"])
            ceil_m = out["max_altitude_m"] if raw_ceil is None else min(_convert(float, raw_ceil), out["max_altitude_m"])
            if isinstance(f.get("min_cruise_altitude_m"), bool) or isinstance(raw_ceil, bool):
                raise ValueError("bool")
        except (TypeError, ValueError):
            raise ValueError("cannot verify geofence: invalid fence altitude limits") from None
        out.update(applies=True, min_cruise_altitude_m=floor, max_altitude_m=ceil_m)
        if has_fa and f.get("inclusion") and not fa.get("inclusion"):
            raise ValueError("cannot verify geofence: empty flight_area inclusion")
        inc_src = fa.get("inclusion") if has_fa else f.get("inclusion")
        exc_src = fa.get("exclusions") if has_fa else (f.get("exclusions") or [])
        if inc_src:
            try:
                s = self.client.request("GET", f"/api/v1/drones/{drone}", timeout=5)
            except Exception as e:
                raise ValueError(f"cannot verify geofence: {e or type(e).__name__}") from None
            gps = (s if isinstance(s, dict) else {}).get("gps") or {}
            pos = (s if isinstance(s, dict) else {}).get("position") or {}
            lat, lon = gps.get("lat"), gps.get("lon")
            if (gps.get("valid") is False or not isinstance(lat, (int, float)) or not isinstance(lon, (int, float))
                    or isinstance(lat, bool) or isinstance(lon, bool)
                    or not (math.isfinite(lat) and math.isfinite(lon)) or (lat == 0 and lon == 0)):
                raise ValueError(f"cannot verify geofence: {drone} has no valid GPS position")
            n_raw, e_raw = pos.get("north"), pos.get("east")
            if (n_raw is None or e_raw is None or isinstance(n_raw, bool) or isinstance(e_raw, bool)
                    or not isinstance(n_raw, (int, float)) or not isinstance(e_raw, (int, float))
                    or not (math.isfinite(float(n_raw)) and math.isfinite(float(e_raw)))):
                raise ValueError(f"cannot verify geofence: {drone} has no valid local position")
            n0, e0 = float(n_raw), float(e_raw)
            home = (lat - n0 / _M_PER_DEG, lon - e0 / (_M_PER_DEG * math.cos(math.radians(lat))))
            kh = math.cos(math.radians(home[0]))

            def ne(poly):
                return [[round((a - home[0]) * _M_PER_DEG, 2), round((b - home[1]) * _M_PER_DEG * kh, 2)] for a, b in poly]

            out.update(here=[round(n0, 2), round(e0, 2)], inclusion=ne(inc_src),
                       exclusions=[ne(x) for x in exc_src or []])
        return out

    def _floor_violations(self, info, args):
        """Every *altitude argument (defaults included) must be at or above the site's cruise floor
        (min_cruise_altitude_m above the trees) when the fence applies to this drone."""
        try:
            g = self.client.request("GET", "/api/v1/geofence")
        except Exception as e:
            return [f"cannot verify cruise floor: {e or type(e).__name__}"]
        if not isinstance(g, dict) or not isinstance(g.get("drones"), dict):
            return ["cannot verify cruise floor: invalid geofence response"]
        drone = (info or {}).get("drone")
        if not drone:
            return ["cannot verify cruise floor: missing drone name"]
        d_info = g["drones"].get(drone)
        if g.get("error") and (d_info is None or d_info.get("applies")):
            return [f"cannot verify cruise floor: {g['error']}"]
        if d_info is None and g.get("fence") is not None:
            return [f"cannot verify cruise floor: unknown geofence status for {drone}"]
        if not (d_info or {}).get("applies"):
            return []
        f = g.get("fence")
        if not isinstance(f, dict):
            return ["cannot verify cruise floor: missing fence definition"]
        raw_floor = f.get("min_cruise_altitude_m")
        if raw_floor is None:
            floor = 0.0
        else:
            try:
                if isinstance(raw_floor, bool):
                    raise ValueError("bool")
                floor = float(raw_floor)
                if not math.isfinite(floor):
                    raise ValueError("non-finite")
            except (TypeError, ValueError):
                return ["cannot verify cruise floor: invalid min_cruise_altitude_m"]
        return [f"{k} {v:g} m is below the site's {floor:g} m minimum safe cruise altitude (above the trees)"
                for k, v in args.items() if k.endswith("altitude") and isinstance(v, (int, float))
                and not isinstance(v, bool) and v < floor]

    def _run(self, job):
        result, reason = "completed", ""
        try:
            out = self._fn(job, **job.args)
            reason = "" if out is None else str(out)
            job._check()
        except Stopped:
            result, reason = "stopped", job.stop_reason
        except Exception as e:
            result, reason = "failed", str(e) or type(e).__name__
            log.exception("%s job %s failed", self.id, job.id)
            job.event(f"failed: {reason}")
            if self._send_home(job):
                reason += "; sent home"
        finally:
            for listener in job._listeners:
                listener.stop.set()
        with job._lock:
            job.report.update(status=result, ended=_now(), summary=reason)
            job.save()
        if result != "stopped" and not job.stopped.is_set():   # a stopped job was ended by the fleet API
            try:
                self.client.request("DELETE", f"/api/v1/drones/{job.drone.name}/job",
                                    {"id": job.id, "result": result, "reason": reason, "links": {"report": job.id}})
            except DroneError as e:
                log.warning("ending job %s: %s", job.id, e)

    def _send_home(self, job):
        """A failed job must not leave the drone hovering with nobody flying it. Only when it's in
        the air and not already coming down (on the ground there's nothing to do)."""
        try:
            s = job.state()
            if job.stopped.is_set() or not s.get("armed") or s.get("landed_state") != "AIRBORNE" \
                    or _in_failsafe_or_return(s):
                return False
            job.event(job.client.request("POST", f"/api/v1/drones/{job.drone.name}/return_home", {}).get("message"))
            return True
        except (Exception, Stopped) as e:
            job.event(f"couldn't send it home: {e}")
            return False

    # -- the HTTP service ------------------------------------------------------------------------
    @property
    def app(self):
        if self._app is None:
            self._app = self._make_app()
        return self._app

    def _make_app(self):
        from fastapi import Body, FastAPI, Header, HTTPException
        from fastapi.responses import FileResponse, HTMLResponse

        from .report import render_html

        app = FastAPI(title=f"DroneOS {self.id} plugin")
        app.state.plugin = self

        def load(rid):
            p = self.reports / Path(rid).name / "report.json"
            return json.loads(p.read_text()) if p.is_file() else None

        @app.post("/jobs")
        def start(job: dict = Body(...), args: dict = Body(default={}), x_droneos_caller: str = Header(default="")):
            if x_droneos_caller != "fleet-api":
                raise HTTPException(403, "jobs are started through the fleet API")
            if self._fn is None:
                raise HTTPException(500, "plugin has no @plugin.job function")
            if job.get("id") in self.running:
                return {"text": "already running", "links": {"report": job["id"]}}
            try:
                j = self.start(job, args)
            except ValueError as e:
                raise HTTPException(422, str(e))
            if self._text:
                text = self._text(j.args, job) if len(_inspect.signature(self._text).parameters) >= 2 else self._text(j.args)
            else:
                text = f"{self.id} started"
            return {"text": text, "links": {"report": j.id}}

        @app.get("/jobs/{jid}")
        def alive(jid: str):
            """The fleet API checks running jobs here: 200 while we run it, 404 if we don't know it."""
            if jid not in self.running:
                raise HTTPException(404, f"no job {jid}")
            j, t = self.running[jid]
            return {"id": jid, "running": t.is_alive(), "photos": len(j.report["photos"])}

        @app.post("/jobs/{jid}/stopped")
        def stopped(jid: str, reason: str = Body("", embed=True), x_droneos_caller: str = Header(default="")):
            if x_droneos_caller != "fleet-api":
                raise HTTPException(403, "fleet API only")
            j = self.running.get(jid)
            if j:
                j[0]._stop(reason)
            return {"ok": bool(j)}

        @app.get("/args")
        def args():
            """What a job takes (for help texts)."""
            spec = self._spec.args.items() if self._spec else []
            return {n: {"type": getattr(k, "__name__", None), "required": a.default is _REQUIRED,
                        "default": None if a.default is _REQUIRED else a.default,
                        "min": a.min, "max": a.max, "help": a.help} for n, (k, a) in spec}

        @app.get("/reports")
        def reports(drone: str | None = None, limit: int = 10):
            if not self.reports.is_dir():
                return []
            out = [r for r in (load(d.name) for d in self.reports.iterdir() if d.is_dir())
                   if r and (drone is None or r["drone"] == drone)]
            out.sort(key=lambda r: r["started"], reverse=True)
            return out[:limit]

        @app.get("/reports/{rid}")
        def report(rid: str):
            r = load(rid)
            if r is None:
                raise HTTPException(404, "no such report")
            return r

        @app.get("/reports/{rid}/photos/{n}.jpg")
        def photo(rid: str, n: int):
            p = self.reports / Path(rid).name / f"{n}.jpg"
            if not p.is_file():
                raise HTTPException(404, "no such photo")
            return FileResponse(p, media_type="image/jpeg")

        @app.get("/reports/{rid}/report.html")
        def report_html(rid: str, download: bool = False):
            """The report as a page a customer can read. ?download=1: one file with the photos inside."""
            r = load(rid)
            if r is None:
                raise HTTPException(404, "no such report")
            if not download:
                return HTMLResponse(render_html(r))
            name = Path(rid).name
            return HTMLResponse(render_html(r, photos_dir=self.reports / name),
                                headers={"Content-Disposition": f'attachment; filename="report-{name}.html"'})

        @app.get("/ui/job.js")
        def ui():
            p = self.root / "ui" / "job.js"
            if not p.is_file():
                raise HTTPException(404, "this plugin has no UI")
            return FileResponse(p, media_type="text/javascript")

        @app.get("/health")
        def health():
            return {"ok": True, "running": sum(1 for _, t in self.running.values() if t.is_alive())}

        return app
