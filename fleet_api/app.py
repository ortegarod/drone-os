"""DroneOS fleet API: the one door into the drones.

The web UI, the CLI, SDK scripts and the AI all use this. It is the only
thing in the command center that talks to drone_core.

Run:  uvicorn app:app --host 127.0.0.1 --port 8090
Env:  ROSBRIDGE_HOST / ROSBRIDGE_PORT   where drone_core's rosbridge is
      FLEET_API_TOKENS                  JSON file {"<token>": "<operator name>"}
      FLEET_API_LOG                     JSONL command log path
      FLEET_API_JOBS                    jobs state (active + history) JSON
      FLEET_API_PLUGINS                 dir of bundled plugins (<id>/droneos-plugin.json), re-read live
      FLEET_API_INSTALLED_PLUGINS       plugins installed through the API (manifests + token hashes)
      FLEET_API_ADMINS                  operators from the tokens file who are admins (comma list); the rest are pilots
      FLEET_API_OPERATORS               operator accounts added through the API (role + token hash)
      FLEET_API_GEOFENCE                the property geofence (polygons in lat/lon; private: mode 600)
      FLEET_API_ADSB_URL                air traffic feed: https://api.adsb.lol (default, ODbL), a local readsb
                                        http://<box>:8080/data/aircraft.json, or "off" (injected tracks only)
      FLEET_API_ADSB_API_KEY            optional adsb.lol API key (sent as x-api-key)
"""

import asyncio
import calendar
import contextvars
import hashlib
import json
import math
import logging
import os
import re
import threading
import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import Body, Depends, FastAPI, Header, HTTPException, Query, Request, Response, WebSocket, WebSocketDisconnect
from fastapi.concurrency import run_in_threadpool

import accounts as accountsmod
import fleet as fleetmod
import flights as flightsmod
import geofence as geomod
import jobs as jobsmod
import preflight as preflightmod
import traffic as trafficmod

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")
log = logging.getLogger("fleet_api")

_QUERY_SECRET = re.compile(r"([?&](?:token|access_token|api_key)=)[^&\s\"']*", re.IGNORECASE)


class RedactQueryTokens(logging.Filter):
    """Blank ?token= (and similar) in uvicorn's access lines. Browsers can't put a header on a WebSocket, so
    /api/v1/events, /telemetry and /traffic/stream still accept the token in the query string; the log must not
    keep it."""

    def filter(self, record):
        if isinstance(record.msg, str):
            record.msg = _QUERY_SECRET.sub(r"\1<redacted>", record.msg)
        if isinstance(record.args, tuple):
            record.args = tuple(_QUERY_SECRET.sub(r"\1<redacted>", a) if isinstance(a, str) else a for a in record.args)
        return True


for _name in ("uvicorn.access", "uvicorn.error"):  # HTTP access lines; WebSocket "[accepted]" lines
    logging.getLogger(_name).addFilter(RedactQueryTokens())

CONTROL_TIMEOUT = 15 * 60  # an idle hold expires after 15 minutes without commands
JOB_ORPHAN_S = 120          # a job whose drone has been landed this long, unended, is ended as failed
HOME_SETTLE_S = 10.0       # PX4 sets Home itself right after arming and takeoff: not an in-flight change
HOME_MOVED_M = 0.5         # a Home "change" that moves it less than this is the same Home
PLUGIN_LOST_S = 15          # a job whose plugin hasn't answered for this long is ended and the drone sent home
WATCH_EVERY_S = 5
FENCE_RESEND_MIN_S = 5      # a fence the loader hasn't confirmed is re-sent after this, doubling each time...
FENCE_RESEND_MAX_S = 60     # ...up to this (the topic is latched, so a re-send is only a nudge)
FAILSAFE_RETURN_MODES = ("AUTO_RTL", "AUTO_LAND", "AUTO_DESCEND")


def in_failsafe_or_return(state, *, include_return=True):
    """True when PX4 is in a failsafe, or (when include_return) in its own Return / Land / Descend."""
    if not state:
        return False
    return bool(state.get("failsafe") or (include_return and state.get("nav_state") in FAILSAFE_RETURN_MODES))


# ---------------------------------------------------------------------------
# Operators (auth)
# ---------------------------------------------------------------------------

# Which client (and plugin UI) sent the HTTP request being handled: {"client", "plugin"} from the
# X-DroneOS-Client / X-DroneOS-UI-Plugin headers. Recorded in the command log for audit only;
# it never decides what an operator may do.
VIA_HEADERS = {b"x-droneos-client": "client", b"x-droneos-ui-plugin": "plugin"}
_via = contextvars.ContextVar("via", default=None)


def via_of(headers):
    """{"client", "plugin"} from raw ASGI headers, values cut to 64 safe characters; None when neither is sent."""
    via = {}
    for k, v in headers:
        key = VIA_HEADERS.get(k.lower())
        if key:
            clean = re.sub(r"[^A-Za-z0-9._-]", "_", v.decode("latin-1"))[:64]
            if clean:
                via[key] = clean
    return via or None


class ViaMiddleware:
    """Makes the request's via available to CommandLog.write while the request runs."""
    def __init__(self, app):
        self.app = app

    async def __call__(self, scope, receive, send):
        if scope["type"] != "http":
            return await self.app(scope, receive, send)
        reset = _via.set(via_of(scope["headers"]))
        try:
            await self.app(scope, receive, send)
        finally:
            _via.reset(reset)


def load_tokens(path):
    p = Path(path).expanduser()
    tokens = json.loads(p.read_text())
    if not isinstance(tokens, dict) or not tokens:
        raise RuntimeError(f"{p}: expected a non-empty JSON object of token -> operator name")
    return tokens


# ---------------------------------------------------------------------------
# Control: one pilot per drone
# ---------------------------------------------------------------------------

class Control:
    """Who flies which drone. Saved to `path` (if given) so an API restart keeps the holds."""

    def __init__(self, path=None):
        self._lock = threading.Lock()
        self._holders = {}  # drone -> {"operator", "since", "last"}
        self.path = Path(path).expanduser() if path else None
        if self.path and self.path.exists():
            try:
                self._holders = json.loads(self.path.read_text())
            except (OSError, ValueError) as e:
                log.warning("ignoring unreadable control state %s: %s", self.path, e)

    def _save(self):
        """Call with the lock held."""
        if not self.path:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self._holders))
        tmp.replace(self.path)

    def holder(self, drone):
        with self._lock:
            h = self._holders.get(drone)
            if h and time.time() - h["last"] > CONTROL_TIMEOUT:
                del self._holders[drone]
                self._save()
                h = None
            return h["operator"] if h else None

    def claim(self, drone, operator, force=False):
        """Returns the previous holder (if taken over). Raises PermissionError if held by someone else."""
        current = self.holder(drone)
        with self._lock:
            if current and current != operator and not force:
                raise PermissionError(current)
            now = time.time()
            prev = self._holders.get(drone)
            since = prev["since"] if prev and current == operator else now
            self._holders[drone] = {"operator": operator, "since": since, "last": now}
            self._save()
            return current if current != operator else None

    def release(self, drone, operator, force=False):
        current = self.holder(drone)
        with self._lock:
            if current is None:
                return
            if current != operator and not force:
                raise PermissionError(current)
            self._holders.pop(drone, None)
            self._save()


# ---------------------------------------------------------------------------
# Command log
# ---------------------------------------------------------------------------

class EventHub:
    """Fan-out of events (every command-log entry: commands, job start/end, PX4 mode_completed)
    to WebSocket subscribers, so plugins react instead of polling. Thread-safe publish."""

    def __init__(self):
        self._lock = threading.Lock()
        self._subs = set()   # (loop, asyncio.Queue)

    def subscribe(self, loop):
        q = asyncio.Queue(maxsize=500)
        with self._lock:
            self._subs.add((loop, q))
        return q

    def unsubscribe(self, loop, q):
        with self._lock:
            self._subs.discard((loop, q))

    def publish(self, event):
        with self._lock:
            subs = list(self._subs)
        for loop, q in subs:
            def put(q=q):
                if not q.full():   # a slow subscriber misses events rather than blocking everyone
                    q.put_nowait(event)
            try:
                loop.call_soon_threadsafe(put)
            except RuntimeError:
                pass


class CommandLog:
    def __init__(self, path, hub=None):
        self.path = Path(path).expanduser()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self.hub = hub

    def write(self, **entry):
        entry = {"time": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), **entry}
        via = _via.get()
        if via and "via" not in entry:
            entry["via"] = via
        with self._lock, self.path.open("a") as f:
            f.write(json.dumps(entry) + "\n")
        log.info("%s", entry)
        if self.hub:
            self.hub.publish(entry)
        return entry

    def tail(self, limit=100, drone=None):
        if not self.path.exists():
            return []
        with self._lock:
            lines = self.path.read_text().splitlines()
        entries = [json.loads(l) for l in lines if l.strip()]
        if drone:
            entries = [e for e in entries if e.get("drone") == drone]
        return entries[-limit:][::-1]


# ---------------------------------------------------------------------------
# App
# ---------------------------------------------------------------------------

def create_app(fleet=None, tokens=None, log_path=None, control_path=None, jobs_path=None, plugins=None, plugin_call=None,
               installed_plugins_path=None, admins=None, operators_path=None, geofence_path=None, traffic=None):
    """Build the API. Tests inject a fake fleet; production uses rosbridge."""
    own_fleet = fleet is None
    if fleet is None:
        fleet = fleetmod.RosFleet(os.environ.get("ROSBRIDGE_HOST", "localhost"),
                                  int(os.environ.get("ROSBRIDGE_PORT", "9090")))
    if tokens is None:
        tokens = load_tokens(os.environ.get("FLEET_API_TOKENS", "~/.config/droneos/fleet_api_tokens.json"))
    hub = EventHub()
    commands_log = CommandLog(log_path or os.environ.get("FLEET_API_LOG", "~/.local/state/droneos/fleet_api_log.jsonl"), hub)
    control = Control(control_path or os.environ.get("FLEET_API_CONTROL", "~/.local/state/droneos/fleet_api_control.json"))
    jobs = jobsmod.JobStore(jobs_path or os.environ.get("FLEET_API_JOBS", "~/.local/state/droneos/fleet_api_jobs.json"))
    if plugins is None:
        plugins = jobsmod.PluginRegistry(
            os.environ.get("FLEET_API_PLUGINS", ""),
            installed_plugins_path or os.environ.get("FLEET_API_INSTALLED_PLUGINS", "~/.local/state/droneos/fleet_api_plugins.json"))
    elif isinstance(plugins, dict):
        plugins = jobsmod.PluginRegistry(static=plugins, state_path=installed_plugins_path)
    if admins is None:
        admins = os.environ.get("FLEET_API_ADMINS", "admin")
    if isinstance(admins, str):
        admins = {a.strip() for a in admins.split(",") if a.strip()}
    plugin_call = plugin_call or jobsmod.call_plugin
    log.info("plugins: %s; admins: %s", sorted(plugins), sorted(admins))

    accounts = accountsmod.Accounts(operators_path or os.environ.get("FLEET_API_OPERATORS", "~/.local/state/droneos/fleet_api_operators.json"))

    def who(token):
        """Operator name for a token: from the tokens file, or an installed plugin's own token."""
        return tokens.get(token) or accounts.lookup(token) or plugins.operator_for_token(token)

    def role_of(name):
        """admin / pilot / viewer. File operators: admin if in FLEET_API_ADMINS, else pilot (plugins fly)."""
        if name in admins:
            return "admin"
        return accounts.role(name) or "pilot"

    def taken_names():
        """Operator names in use: people, services and plugins."""
        return set(tokens.values()) | accounts.names() | {m["operator"] for m in plugins.values()}

    stop_watch = threading.Event()

    gate = preflightmod.Gate(Path(log_path).parent if log_path else
                             Path(os.environ.get("FLEET_API_LOG", "~/.local/state/droneos/fleet_api_log.jsonl")).expanduser().parent)
    fence = geomod.Geofence(
        geofence_path or os.environ.get("FLEET_API_GEOFENCE", "~/.local/state/droneos/fleet_api_geofence.json"),
        manifest_fn=gate.manifest,
    )

    def fence_home(name):
        """The drone's PX4 Home (lat, lon) from drone_core, or None while it's unknown or PX4 flags it invalid.
        Fence, flight-area and rally points are checked in N/E metres from it (geofence.home_of)."""
        snap = fleet.snapshot(name)
        if not snap or snap[0].get("home_position_valid") is False:
            return None
        return geomod.home_of(snap[0])

    def home_known(name):
        """PX4 has a valid Home and we have it. False when drone_core says home_position_valid is false
        or has no valid Home, or when there's no snapshot yet."""
        return fence_home(name) is not None

    FENCE_WIRE_KEYS = (
        "inclusion",
        "exclusions",
        "max_altitude_m",
        "min_cruise_altitude_m",
        "rtl_return_alt_m",
        "rally_points",
    )

    def fence_message(name):
        """What the drone's fence loader gets on /<drone>/geofence: the flight area if it's this drone's
        site, else null (PX4 keeps only its cylinder). "px4": GF_ACTION / RTL_TYPE / cleared ceiling from the
        release manifest (geofence.px4_block). hash = what /<drone>/geofence_status echoes; it covers the px4
        block too, so a manifest change re-sends and the loader re-applies."""
        f = fence.get()
        applies = bool(f) and fence.applies(fence_home(name))
        if applies:
            fa = f["flight_area"]
            body = {k: (fa[k] if k in fa else f[k]) for k in FENCE_WIRE_KEYS}
        else:
            body = None
        px4 = geomod.px4_block(gate.manifest())
        h = hashlib.sha256(json.dumps({"fence": body, "px4": px4}, sort_keys=True).encode()).hexdigest()[:12]
        return {"fence": body, "hash": h, "px4": px4}

    fence_sent = {}  # name -> (hash, sent_at, wait_s): the last fence message sent to the drone and its re-send backoff

    def push_fences(force=False, now=None):
        """Send each drone its fence message when it changed, when asked (force), or, with backoff, when the
        loader still hasn't confirmed it. Not while the loader holds it as deferred (armed) or refused (misses
        Home, no Home): it re-checks those itself on disarm / Home change, and a re-send restarts its upload."""
        pub = getattr(fleet, "publish_geofence", None)
        if not pub or fence.error:
            return
        now = time.time() if now is None else now
        for n in fleet.names():
            if not home_known(n):
                # No valid Home (boot, GPS loss, telemetry not in yet): we can't tell whether the fence applies,
                # and a null push would clear the fence PX4 holds. Leave the onboard fence alone until Home is back.
                continue
            msg = fence_message(n)
            h = msg["hash"]
            st = (getattr(fleet, "geofence_status", lambda n: None)(n) or {})
            last = fence_sent.get(n)
            if force or last is None or last[0] != h:
                if not force and st.get("hash") == h:
                    fence_sent[n] = (h, now, FENCE_RESEND_MIN_S)  # already onboard (e.g. after a fleet_api restart)
                    continue
                wait = FENCE_RESEND_MIN_S
            elif st.get("hash") == h or h in (st.get("pending_hash"), st.get("rejected_hash")):
                continue
            elif now - last[1] < last[2]:
                continue
            else:
                wait = min(last[2] * 2, FENCE_RESEND_MAX_S)
            fence_sent[n] = (h, now, wait)
            pub(n, msg)

    def watch_jobs():
        """A job whose drone sits landed and disarmed for JOB_ORPHAN_S, with nobody ending it
        (plugin down, or it forgot), is ended as failed so the drone isn't stuck.
        Also keeps each drone's onboard fence in step with the fleet API's."""
        landed_since, lost_since = {}, {}
        if not stop_watch.wait(1.5):
            try:
                push_fences()
            except Exception:
                log.exception("initial geofence push failed")
        while not stop_watch.wait(WATCH_EVERY_S):
            try:
                push_fences()
            except Exception:
                log.exception("geofence push failed")
            for check, state in ((check_orphans, landed_since), (check_plugins, lost_since), (check_failsafe, {})):
                try:
                    check(state, time.time())
                except Exception:
                    log.exception("job watchdog failed")

    def check_failsafe(_state, now):
        """PX4 went into a failsafe (link lost, fence, GPS, traffic...): end the drone's job so its plugin
        loses control and can't pull the drone out of PX4's own Return / Land. The pilot takes it from there."""
        for drone, j in jobs.all_active().items():
            snap = fleet.snapshot(drone)
            if not snap or not in_failsafe_or_return(snap[0], include_return=False):
                continue
            reasons = ", ".join(snap[0].get("failsafe_reasons") or []) or "failsafe"
            stop_job(drone, "fleet-api", f"PX4 failsafe ({reasons}); PX4 keeps control until the pilot changes mode")

    def check_orphans(landed_since, now):
        for drone, j in jobs.all_active().items():
            snap = fleet.snapshot(drone)
            started = calendar.timegm(time.strptime(j["started"], "%Y-%m-%dT%H:%M:%SZ"))
            if snap is None or snap[0].get("arming_state") == "ARMED" or now - started < JOB_ORPHAN_S:
                landed_since.pop(j["id"], None)
                continue
            t0 = landed_since.setdefault(j["id"], now)
            if now - t0 >= JOB_ORPHAN_S:
                landed_since.pop(j["id"], None)
                m = plugins.get(j["plugin"])
                jobs.end(drone, "failed", f"drone landed and the {j['plugin']} plugin never ended the job")
                if m and control.holder(drone) == m["operator"]:
                    control.release(drone, m["operator"], force=True)
                commands_log.write(operator="fleet-api", drone=drone, command="job_end", args={"plugin": j["plugin"]},
                                   ok=False, message=f"{j['plugin']} job failed: drone landed, plugin never ended it")

    starting = set()   # job ids whose plugin hasn't answered POST /jobs yet (takeoff can take a while)
    told_onboard = set()

    def plugin_alive(m, j):
        """(True, "") if the plugin answers GET /jobs/{id} with 2xx, else (False, why)."""
        if m is None:
            return False, "the plugin is gone"
        try:
            status, _, _ = plugin_call(m, "GET", f"/jobs/{j['id']}", timeout=3)
        except jobsmod.PluginError:
            return False, "its service doesn't answer"
        if status == 404:
            return False, "it doesn't know the job any more (restarted?)"
        if status >= 500:
            return False, f"its service fails (HTTP {status})"
        return True, ""

    def onboard_flying(m, drone):
        """True if the plugin's onboard part is flying the drone right now (it doesn't need the cloud part)."""
        mode = (m or {}).get("onboard_mode")
        if not mode:
            return False
        snap = fleet.snapshot(drone)
        cur = str(snap[0].get("nav_state")) if snap else ""
        # drone_core names an external mode by its name ("PATROL"); right after a drone_core restart,
        # until the mode's status arrives (200 ms), it reports "EXTERNALn".
        if cur.upper() == mode.upper():
            return True
        caps = getattr(fleet, "capabilities", lambda n: None)(drone) or {}
        nav = next((x.get("nav_state") for x in caps.get("modes", []) if x.get("name") == mode), None)
        if nav is not None and cur in {str(nav), f"EXTERNAL{int(nav) - 22}"}:
            return True
        # drone_core's own mission state. Not "paused": that's PX4 Hold, and nothing onboard ends it,
        # so with the cloud part gone the drone would hover until the battery failsafe.
        try:
            ms = fleet.mission_status(drone) or {}
            return bool(ms.get("mission_running"))
        except Exception:
            return False

    def check_plugins(lost_since, now):
        """Every running job's plugin must keep answering. One that stops for PLUGIN_LOST_S loses its
        job and the drone goes home, unless the plugin's onboard part is flying it (it finishes on its own)."""
        active = jobs.all_active()
        for jid in list(lost_since):
            if jid not in {j["id"] for j in active.values()}:
                lost_since.pop(jid)
        for drone, j in active.items():
            if j["id"] in starting:
                continue
            m = plugins.get(j["plugin"])
            ok, why = plugin_alive(m, j)
            if ok:
                if lost_since.pop(j["id"], None) is not None:
                    log.info("%s plugin answers again (job %s)", j["plugin"], j["id"])
                told_onboard.discard(j["id"])
                continue
            t0 = lost_since.setdefault(j["id"], (now, why))[0]
            if now - t0 < PLUGIN_LOST_S:
                continue
            if onboard_flying(m, drone):
                if j["id"] not in told_onboard:
                    told_onboard.add(j["id"])
                    commands_log.write(operator="fleet-api", drone=drone, command="plugin_lost", args={"plugin": j["plugin"]}, ok=False,
                                       message=f"{j['plugin']} plugin not answering ({why}); its onboard part keeps flying the job")
                continue
            lost_since.pop(j["id"], None)
            snap = fleet.snapshot(drone)
            armed = bool(snap and snap[0].get("arming_state") == "ARMED")
            reason = f"{j['plugin']} plugin stopped answering ({why})" + ("; drone sent home" if armed else "")
            if jobs.end(drone, "failed", reason, job_id=j["id"]) is None:
                continue
            if m and control.holder(drone) == m["operator"]:
                control.release(drone, m["operator"], force=True)
            commands_log.write(operator="fleet-api", drone=drone, command="job_end", args={"plugin": j["plugin"]}, ok=False,
                               message=f"{j['plugin']} job failed: {reason}")
            if armed:
                try:
                    msg = fleetmod.COMMANDS["return_home"](fleet, drone, {})
                    commands_log.write(operator="fleet-api", drone=drone, command="return_home", args={}, ok=True,
                                       message=f"{msg} (its {j['plugin']} job's plugin stopped answering)")
                except fleetmod.CommandError as e:
                    commands_log.write(operator="fleet-api", drone=drone, command="return_home", args={}, ok=False, message=str(e))
            if m:
                try:   # if it's alive but lost the job, it should know
                    plugin_call(m, "POST", f"/jobs/{j['id']}/stopped", {"reason": reason}, timeout=3)
                except jobsmod.PluginError:
                    pass

    app_check_orphans = check_orphans

    @asynccontextmanager
    async def lifespan(app):
        if own_fleet:
            fleet.start()
        threading.Thread(target=watch_jobs, name="job-watchdog", daemon=True).start()
        threading.Thread(target=traffic.run, name="traffic", daemon=True).start()
        threading.Thread(target=run_alert_ticks, name="alert-ticks", daemon=True).start()
        yield
        stop_watch.set()
        traffic.stop()
        if own_fleet:
            fleet.stop()

    app = FastAPI(title="DroneOS Fleet API", version="1.0", lifespan=lifespan)
    app.add_middleware(ViaMiddleware)
    app.state.fleet, app.state.control, app.state.log = fleet, control, commands_log
    app.state.check_orphans = app_check_orphans
    app.state.check_plugins = check_plugins
    app.state.check_failsafe = check_failsafe
    app.state.push_fences = push_fences

    MODE_WORDS = {"AUTO_TAKEOFF": "takeoff", "AUTO_LAND": "landing", "AUTO_RTL": "return home", "AUTO_MISSION": "mission"}

    def on_mode_completed(name, msg):
        """PX4 says a mode finished on its own: goes in the activity log (plugins read it from there)."""
        mode, result = msg.get("mode") or "?", msg.get("result") or "?"
        ok = result == "SUCCESS"
        text = f"PX4: {MODE_WORDS.get(mode, mode)} " + ("finished" if ok else f"failed ({result})")
        commands_log.write(operator="px4", drone=name, command="mode_completed", args={"mode": mode}, ok=ok, message=text)

    app.state.on_mode_completed = on_mode_completed
    fleet.on_mode_completed = on_mode_completed

    failsafe_seen = {}      # drone -> bool
    failsafe_lock = threading.Lock()
    failsafe_pending = {}   # drone -> latest triggering state dict
    failsafe_running = set()

    def _failsafe_worker(drone):
        cleared = False
        try:
            while not stop_watch.is_set():
                with failsafe_lock:
                    if drone not in failsafe_pending:
                        failsafe_running.discard(drone)
                        cleared = True
                        return
                    st = failsafe_pending.pop(drone)
                try:
                    snap = fleet.snapshot(drone)
                    cur = snap[0] if snap and in_failsafe_or_return(snap[0], include_return=False) else st
                    reasons = ", ".join((cur or {}).get("failsafe_reasons") or []) or "failsafe"
                    stop_job(drone, "fleet-api", f"PX4 failsafe ({reasons}); PX4 keeps control until the pilot changes mode")
                except Exception:
                    log.exception("failsafe job stop failed for %s", drone)
        finally:
            if not cleared:
                with failsafe_lock:
                    failsafe_running.discard(drone)

    home_seen = {}   # name -> (Home, armed since, airborne since) for in-flight Home changes

    def note_home_change(name, state, now=None):
        """Log once when PX4 moves Home while the drone flies (COM_HOME_IN_AIR, DO_SET_HOME): heights and N/E
        from Home follow it from then on. A change = a new update_count with Home somewhere else (the count
        alone restarts with the MAVLink Home source). PX4 itself sets Home at arming and at takeoff detection
        (PX4 v1.18 Commander.cpp:728-735 when landed and not mid-mission, :2325-2335), so changes within
        HOME_SETTLE_S of either are not reported."""
        now = time.monotonic() if now is None else now
        home = fleetmod.home_of_state(state)
        armed = state.get("arming_state") == "ARMED"
        airborne = state.get("landing_state") == "AIRBORNE"
        with failsafe_lock:
            prev, armed_t, air_t = home_seen.get(name, (None, None, None))
            armed_t = (armed_t or now) if armed else None
            air_t = (air_t or now) if airborne else None
            home_seen[name] = (home or prev, armed_t, air_t)
        if (home is None or prev is None or home["update_count"] == prev["update_count"] or not armed
                or now - armed_t < HOME_SETTLE_S or air_t is None or now - air_t < HOME_SETTLE_S):
            return
        moved = math.dist((home["x"], home["y"], home["z"]), (prev["x"], prev["y"], prev["z"]))
        if moved < HOME_MOVED_M:
            return
        msg = (f"PX4 Home changed in flight: now {home['lat']:.7f}, {home['lon']:.7f}"
               + (f", {home['alt_amsl']:.1f} m AMSL" if home["alt_amsl"] is not None else "")
               + "; heights and positions are now relative to the new Home")
        commands_log.write(operator="px4", drone=name, command="home_changed",
                           args={"lat": home["lat"], "lon": home["lon"], "alt_amsl": home["alt_amsl"],
                                 "update_count": home["update_count"], "moved_m": round(moved, 2)}, ok=True, message=msg)

    def on_state(name, state=None):
        """Stop an active job as soon as its drone enters a PX4 failsafe, off the rosbridge receive thread."""
        if state is None:
            snap = fleet.snapshot(name)
            state = snap[0] if snap else {}
        try:
            note_home_change(name, state)
        except Exception:
            log.exception("home change check failed for %s", name)
        fs = in_failsafe_or_return(state, include_return=False)
        with failsafe_lock:
            prev = failsafe_seen.get(name, False)
            failsafe_seen[name] = fs
            if not (fs and (not prev or jobs.active(name))):
                return
            failsafe_pending[name] = dict(state)
            if name in failsafe_running:
                return
            failsafe_running.add(name)
        try:
            threading.Thread(target=_failsafe_worker, args=(name,), name=f"failsafe-stop-{name}", daemon=True).start()
        except Exception:
            with failsafe_lock:
                failsafe_running.discard(name)
            log.exception("starting failsafe worker for %s failed", name)

    app.state.on_state = on_state
    fleet.on_state = on_state

    def on_sighting(name, s):
        """The drone's object detector confirmed something at a new spot: an event for plugins (WS
        /api/v1/events, command "detected"). Not in the command log: it isn't a command, and a
        search finds many."""
        hub.publish({"time": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "operator": "detector",
                     "drone": name, "command": "detected", "ok": True,
                     "message": f"{s['label']} at N{s['north']:g} E{s['east']:g} ({round(100 * s['score'])}%)",
                     "sighting": s})

    app.state.on_sighting = on_sighting
    if hasattr(fleet, "on_sighting"):
        fleet.on_sighting = on_sighting

    def operator(authorization: str = Header(default="")):
        token = authorization.removeprefix("Bearer ").strip()
        name = who(token) if token else None
        if not token or name is None:
            raise HTTPException(401, "missing or invalid token")
        return name

    def ws_operator(ws, token):
        """Operator for a WebSocket: an Authorization: Bearer header first, else ?token= (kept for older
        clients). Other schemes (e.g. Basic added by a proxy) are not ours and are ignored."""
        scheme, _, value = ws.headers.get("authorization", "").partition(" ")
        if scheme.lower() == "bearer":
            token = value.strip()
        return who(token) if token else None

    def drone_view(name):
        snap = fleet.snapshot(name)
        if snap is None:
            raise HTTPException(404, f"unknown drone {name}")
        state, online, _ = snap
        caps = getattr(fleet, "capabilities", None)
        cap = caps(name) if caps else None
        seen_age = getattr(fleet, "seen_age", None)
        view = fleetmod.summarize(name, state, online, control.holder(name),
                                  px4_params=cap.get("px4_params") if isinstance(cap, dict) else None,
                                  seen_age_s=seen_age(name) if seen_age else None)
        view["capabilities"] = cap
        dets = getattr(fleet, "detections", None)
        # object detector, if one runs for this drone; objects get a ground position when the camera geometry is known
        view["detections"] = fleetmod.place_detections(dets(name), view) if dets else None
        view["job"] = (jobs.active(name) or {}).get("plugin")
        view["landing_check"] = landing_check_view(name)
        return view, state

    def all_drones(raw=False):
        out = []
        for n in fleet.names():
            view, state = drone_view(n)
            if raw:
                view["raw"] = state
            out.append(view)
        return out

    # -- reads -------------------------------------------------------------

    @app.get("/api/v1/health")
    def health():
        return {"ok": True, "connected": fleet.connected, "drones": len(fleet.names())}

    @app.get("/api/v1/config")
    def config(op: str = Depends(operator)):
        # PX4's fence limits: GF_MAX_HOR_DIST = horizontal distance from PX4 Home, GF_MAX_VER_DIST = height above
        # PX4 Home. "pinned" (and "geofence", kept for older clients): the release manifest pins, which preflight
        # makes the drones match; null when not pinned. "live": what each drone's PX4 reports (fleet.px4_limits;
        # null = not reported, <= 0 = limit disabled). max_speed_mps comes from the MPC_XY_VEL_MAX pin.
        m = gate.manifest()
        pinned = {"radius_m": preflightmod.pinned_max(m, "GF_MAX_HOR_DIST"),
                  "max_altitude_m": preflightmod.pinned_max(m, "GF_MAX_VER_DIST")}
        caps = getattr(fleet, "capabilities", None)
        live = {}
        for n in fleet.names():
            cap = caps(n) if caps else None
            live[n] = fleetmod.px4_limits(cap.get("px4_params") if isinstance(cap, dict) else None)
        return {"geofence": dict(pinned), "pinned": pinned, "live": live,
                "max_speed_mps": preflightmod.max_speed_mps()}

    def pilot(op: str = Depends(operator)):
        """Anyone who may fly: admins and pilots (viewers only watch)."""
        if role_of(op) not in ("admin", "pilot"):
            raise HTTPException(403, f"{op} is a viewer: read-only")
        return op

    def admin(op: str = Depends(operator)):
        if role_of(op) != "admin":
            raise HTTPException(403, f"{op} is not an admin")
        return op

    @app.get("/api/v1/geofence")
    def get_geofence(op: str = Depends(operator)):
        """The property fence (or null) and, per drone: does it apply (home inside), is it loaded onboard."""
        f = fence.get()
        f_err = fence.error
        drones = {}
        for n in fleet.names():
            st = getattr(fleet, "geofence_status", lambda n: None)(n)
            home = fence_home(n)
            if f_err:
                applies = fence.would_apply(home)
                conf_hash = None
                onboard = False if applies else None
                usable = None
                d_entry = {"applies": applies,
                           "onboard": onboard,
                           "hash": (st or {}).get("hash"),
                           "configured_hash": conf_hash,
                           "points": (st or {}).get("points"),
                           "rally_points": (st or {}).get("rally_points"),
                           "rally_points_usable": usable,
                           "rtl_return_alt_m": (st or {}).get("rtl_return_alt_m"),
                           "verified_at": (st or {}).get("verified_at"),
                           "onboard_error": (st or {}).get("error"),
                           "fence_error": f"stored fence invalid: {f_err}" if applies else None}
            else:
                msg = fence_message(n)
                usable = None
                if f and home is not None:
                    # PX4 RTL skips rally points < 10 m from Home (rtl.cpp findRtlDestination): they are no backup.
                    usable = sum(1 for rp in f.get("rally_points") or []
                                 if math.hypot(*geomod.to_ne(home, rp["lat"], rp["lon"])) >= preflightmod.RALLY_MIN_FROM_HOME_M)
                d_entry = {"applies": msg["fence"] is not None,
                           "onboard": None if st is None else (st.get("hash") == msg["hash"] and not st.get("error")),
                           "hash": (st or {}).get("hash"),
                           "configured_hash": msg["hash"],
                           "points": (st or {}).get("points"),
                           "rally_points": (st or {}).get("rally_points"),
                           "rally_points_usable": usable,
                           "rtl_return_alt_m": (st or {}).get("rtl_return_alt_m"),
                           "verified_at": (st or {}).get("verified_at"),
                           "onboard_error": (st or {}).get("error")}
            drones[n] = d_entry
        out = {"fence": f, "drones": drones}
        if f_err:
            out["error"] = f"stored fence invalid: {f_err}"
        return out

    @app.put("/api/v1/geofence")
    def put_geofence(body: dict = Body(...), op: str = Depends(admin)):
        # PX4 (v1.18 navigator/geofence.cpp:309-320, 334-371) silently drops a polygon that doesn't contain Home (or,
        # in flight, the drone) and then enforces no polygon at all. So: change fences on the ground only,
        # and never with a drone's Home outside the flight area or inside a grown exclusion.
        try:
            inc_preview = geomod._poly((body or {}).get("inclusion") if isinstance(body, dict) else None, "inclusion")
        except geomod.FenceError as e:
            raise HTTPException(422, str(e))
        homes = [(n, fence_home(n)) for n in fleet.names()]
        for n, home in homes:
            if home is None:
                continue
            inc = [geomod.to_ne(home, a, b) for a, b in inc_preview]
            if not geomod.inside((0.0, 0.0), inc):
                continue          # not this drone's site
            snap = fleet.snapshot(n)
            if snap and snap[0].get("arming_state") == "ARMED":
                raise HTTPException(409, f"{n} is flying; change the geofence only with every drone on the ground "
                                         "(PX4 drops a fence change that doesn't contain the drone)")
        m_cur = gate.manifest()
        bvlos_on = gate.state()["enabled"]
        if bvlos_on:
            m_err = preflightmod.manifest_error(m_cur)
            if m_err:
                raise HTTPException(503, m_err)
        try:
            new = geomod.validate(body, manifest=m_cur, homes=homes)
        except geomod.FenceError as e:
            raise HTTPException(422, str(e))
        # The loader writes flight_area.max_altitude_m to GF_MAX_VER_DIST and rtl_return_alt_m to RTL_RETURN_ALT. In
        # BVLOS Mode a fence outside the frozen manifest would ground every drone at pre-flight, so refuse it here.
        if bvlos_on:
            want = m_cur.get("px4_params") or {}
            checks = (
                ("flight_area.max_altitude_m", "GF_MAX_VER_DIST", new["flight_area"]["max_altitude_m"]),
                ("rtl_return_alt_m", "RTL_RETURN_ALT", new["rtl_return_alt_m"]),
            )
            for key, param, val in checks:
                spec = want.get(param)
                if spec is not None and not preflightmod._param_ok(spec, val):
                    raise HTTPException(422, f"{key} {val:g} m sets {param} outside the BVLOS release ({spec}); "
                                             "turn BVLOS Mode off or keep it within the release")
        try:
            f = fence.set(body, op, manifest=m_cur, homes=homes)
        except geomod.FenceError as e:
            raise HTTPException(422, str(e))
        applies = [n for n in fleet.names() if fence.applies(fence_home(n))]
        commands_log.write(
            operator=op,
            drone=None,
            command="geofence_set",
            args={
                "points": len(f["inclusion"]),
                "exclusions": len(f["exclusions"]),
                "rally_points": len(f["rally_points"]),
                "min_cruise_altitude_m": f["min_cruise_altitude_m"],
                "rtl_return_alt_m": f["rtl_return_alt_m"],
                "max_altitude_m": f["max_altitude_m"],
            },
            ok=True,
            message=(
                f"geofence set: {len(f['inclusion'])} corners, {len(f['exclusions'])} no-fly areas, "
                f"{len(f['rally_points'])} backup spots, floor {f['min_cruise_altitude_m']:g} m, "
                f"RTL {f['rtl_return_alt_m']:g} m, max {f['max_altitude_m']:g} m; "
                f"applies to {', '.join(applies) or 'no drone yet'}"
            ),
        )
        try:
            push_fences(force=True)
        except Exception:
            log.exception("geofence push failed")
        return get_geofence(op)

    @app.post("/api/v1/geofence/sync")
    def sync_geofence(op: str = Depends(pilot)):
        try:
            push_fences(force=True)
        except Exception:
            log.exception("geofence sync push failed")
        trig = getattr(fleet, "trigger", None)
        if trig:
            for n in fleet.names():
                try:
                    trig(n, "sync_geofence")
                except Exception:
                    pass
        return get_geofence(op)

    @app.delete("/api/v1/geofence")
    def delete_geofence(op: str = Depends(admin)):
        fence.clear()
        commands_log.write(operator=op, drone=None, command="geofence_clear", args={}, ok=True,
                           message="geofence removed: drones keep only PX4's cylinder")
        try:
            push_fences(force=True)
        except Exception:
            log.exception("geofence push failed")
        return get_geofence(op)

    @app.get("/api/v1/me")
    def me(op: str = Depends(operator)):
        return {"operator": op, "role": role_of(op)}

    # -- operators -----------------------------------------------------------

    @app.get("/api/v1/operators")
    def list_operators(op: str = Depends(admin)):
        """Everyone with access: accounts (managed here) plus the tokens file and plugins (read-only here)."""
        out = [{**a, "source": "account"} for a in accounts.list()]
        out += [{"name": n, "role": role_of(n), "source": "file"} for n in sorted(set(tokens.values()))]
        out += [{"name": m["operator"], "role": "pilot", "source": "plugin", "plugin": m["id"]}
                for m in plugins.values() if plugins.source(m["id"]) == "installed"]
        return out

    @app.post("/api/v1/operators")
    def add_operator(name: str = Body(...), role: str = Body("pilot"), op: str = Depends(admin)):
        """New operator account. Its token is in this reply only; hand it to the person."""
        try:
            token = accounts.create(name, role, op, taken=taken_names())
        except ValueError as e:
            raise HTTPException(422, str(e))
        commands_log.write(operator=op, drone="", command="operator_add", args={"name": name, "role": role}, ok=True,
                           message=f"added operator {name} ({role})")
        return {"name": name, "role": role, "token": token}

    @app.patch("/api/v1/operators/{name}")
    def change_operator(name: str, role: str = Body(..., embed=True), op: str = Depends(admin)):
        if name == op and role != "admin":
            raise HTTPException(409, "you can't take admin away from yourself")
        try:
            accounts.set_role(name, role)
        except KeyError:
            raise HTTPException(404, f"no account {name} (file operators change in the tokens file)")
        except ValueError as e:
            raise HTTPException(422, str(e))
        if role == "viewer":
            release_all(name, op)
        commands_log.write(operator=op, drone="", command="operator_role", args={"name": name, "role": role}, ok=True,
                           message=f"{name} is now {role}")
        return {"name": name, "role": role}

    @app.post("/api/v1/operators/{name}/token")
    def new_operator_token(name: str, op: str = Depends(admin)):
        """New token for an account (lost or leaked); the old one stops working now."""
        try:
            token = accounts.new_token(name)
        except KeyError:
            raise HTTPException(404, f"no account {name}")
        commands_log.write(operator=op, drone="", command="operator_token", args={"name": name}, ok=True,
                           message=f"new token for {name}; the old one no longer works")
        return {"name": name, "token": token}

    @app.delete("/api/v1/operators/{name}")
    def remove_operator(name: str, op: str = Depends(admin)):
        if name == op:
            raise HTTPException(409, "you can't remove yourself")
        try:
            accounts.remove(name)
        except KeyError:
            raise HTTPException(404, f"no account {name} (file operators are removed from the tokens file)")
        release_all(name, op)
        commands_log.write(operator=op, drone="", command="operator_remove", args={"name": name}, ok=True,
                           message=f"removed operator {name}; their token no longer works")
        return {"removed": name}

    def release_all(name, by):
        """Drop every drone control hold `name` has (removed, or made a viewer)."""
        for d in fleet.names():
            if control.holder(d) == name:
                control.release(d, name, force=True)
                commands_log.write(operator=by, drone=d, command="release_control", args={"of": name}, ok=True,
                                   message=f"released {name}'s control")

    @app.get("/api/v1/drones")
    def list_drones(op: str = Depends(operator)):
        return all_drones()

    @app.get("/api/v1/drones/{name}")
    def get_drone(name: str, raw: bool = False, op: str = Depends(operator)):
        view, state = drone_view(name)
        if raw:
            view["raw"] = state
        return view

    @app.get("/api/v1/drones/{name}/sightings")
    def get_sightings(name: str, since: float = 0.0, op: str = Depends(operator)):
        """What the drone's object detector confirmed, one entry per object and spot (last 10 min):
        id, label, score, north/east (m from home), lat/lon, box (in the frame that confirmed it),
        first_seen/last_seen (unix time), frames. since: only those seen since that unix time."""
        drone_view(name)
        fn = getattr(fleet, "sightings", None)
        return fn(name, since) if fn else []

    @app.get("/api/v1/drones/{name}/patrol")
    async def patrol_status(name: str, raw: bool = False, op: str = Depends(operator)):
        """The onboard mission (patrol) state, straight from drone_core."""
        drone_view(name)
        try:
            s = await run_in_threadpool(fleet.mission_status, name)
        except fleetmod.CommandError as e:
            raise HTTPException(422, str(e))
        if raw:
            return s
        return {"drone": name, "loaded": s.get("mission_valid", False), "running": s.get("mission_running", False),
                "finished": s.get("mission_finished", False), "item": s.get("current_item", 0),
                "items": s.get("total_items", 0), "progress": round(s.get("mission_progress", 0.0), 3),
                "failed": s.get("mission_failed", False), "failure_reason": s.get("failure_reason", ""),
                "paused": s.get("mission_paused", False)}

    default_state_dir = (
        Path(log_path).parent
        if log_path
        else Path(os.environ.get("FLEET_API_LOG", "~/.local/state/droneos/fleet_api_log.jsonl")).expanduser().parent
    )
    default_flights_dir = os.environ.get("FLEET_API_FLIGHTS") or str(default_state_dir / "flights")
    flight_store = flightsmod.FlightStore(default_flights_dir)
    app.state.flight_store = flight_store

    def _flight_events(drone_name, t0, t1):
        out = []
        for entry in reversed(commands_log.tail(10**9, drone_name)):   # the whole flight, however many entries
            try:
                ts = calendar.timegm(time.strptime(entry["time"], "%Y-%m-%dT%H:%M:%SZ"))
                if t0 <= ts <= t1:
                    out.append(entry)
            except Exception:
                continue
        return out

    if hasattr(fleet, "_events_fn"):
        fleet._events_fn = _flight_events

    # -- air traffic --------------------------------------------------
    _AVOID_PHASES = {0: "START", 1: "ESCALATED", 2: "CLEARED", 3: "ALERT_ONLY"}
    _AVOID_ACTIONS = {0: "NONE", 1: "HOLD", 2: "DESCEND_HOLD", 3: "LAND", 4: "RTL"}
    _AVOID_RESULTS = {0: "accepted", 1: "rejected", 2: "no_ack", 3: "not_sent"}
    _AVOID_DATUMS = {0: "unknown", 1: "pressure", 2: "hae"}
    traffic_ref = [traffic]

    def traffic_drones():
        """Online drones with a valid GPS position: own HAE from DroneState and own pressure alt from TrafficStatus."""
        out = {}
        svc = traffic_ref[0]
        for n in fleet.names():
            snap = fleet.snapshot(n)
            if not snap or not snap[1]:
                continue
            s = snap[0]
            lat, lon = s.get("latitude"), s.get("longitude")
            if not s.get("global_position_valid") or lat is None or lon is None or (lat == 0 and lon == 0):
                continue
            caps = getattr(fleet, "capabilities", lambda n: None)(n) or {}
            params = caps.get("px4_params") or {}
            hae = fleetmod._finite(s.get("altitude_ellipsoid"))
            st = svc.status_for(n) if (svc is not None and hasattr(svc, "status_for")) else None
            own_p_ok = bool(st and st.get("fresh") and st.get("own_pressure_valid") and st.get("own_alt_pressure_m") is not None)
            own_p = float(st["own_alt_pressure_m"]) if own_p_ok else None
            if hae is None and st and st.get("fresh") and st.get("own_hae_valid") and st.get("own_alt_hae_m") is not None:
                hae = float(st["own_alt_hae_m"])
            out[n] = {
                "lat": float(lat),
                "lon": float(lon),
                "own_pressure_valid": own_p_ok,
                "own_alt_pressure_m": own_p,
                "own_hae_valid": hae is not None,
                "own_alt_hae_m": hae,
                "vn": float(s.get("velocity_x") or 0.0),
                "ve": float(s.get("velocity_y") or 0.0),
                "vd": float(s.get("velocity_z") or 0.0),
                "armed": s.get("arming_state") == "ARMED",
                "limits": {k: params.get(k) for k in trafficmod.DEFAULT_LIMITS if params.get(k) is not None},
            }
        return out

    def traffic_alert(name, c):
        """Pilot/log alert only: onboard drone_core is the single authority that commands traffic manoeuvres."""
        rel_alt = c.get("rel_alt_m")
        datum = c.get("alt_datum") or "unknown"
        if rel_alt is not None and datum != "unknown":
            alt_part = f", {rel_alt:+.0f} m relative altitude ({datum})"
        else:
            alt_part = ", co-altitude (datum unknown)"
        t_lowc = c.get("time_to_loss_of_wc_s")
        if t_lowc is None:
            t_lowc = c.get("ttc_s")
        time_part = f", {t_lowc:.0f} s to loss of well clear" if t_lowc is not None else ""
        commands_log.write(
            operator="traffic",
            drone=name,
            command="traffic_alert",
            args={
                k: c.get(k)
                for k in (
                    "icao",
                    "callsign",
                    "tier",
                    "alt_datum",
                    "stale",
                    "kinematics_assumed",
                    "range_m",
                    "rel_alt_m",
                    "time_to_loss_of_wc_s",
                    "ttc_s",
                    "t_cpa_s",
                    "hmd_m",
                    "cpa_m",
                    "closing_mps",
                )
            },
            ok=c["tier"] != "warning",
            message=f"{c['tier']}: aircraft {c.get('callsign') or c['icao']} {c['range_m']:.0f} m away"
            + alt_part
            + time_part,
        )

    def _norm_avoid_enum(raw, table, default):
        if isinstance(raw, int) and not isinstance(raw, bool):
            return table.get(raw, default)
        if isinstance(raw, str) and raw.strip():
            s = raw.strip()
            for v in table.values():
                if v.lower() == s.lower():
                    return v
            if s.lower() == "failed":
                return "rejected"
            return s
        return default

    def traffic_avoidance(name, msg):
        """Handle typed /<drone>/traffic/avoidance (drone_interfaces/TrafficAvoidance) from onboard drone_core."""
        if not isinstance(msg, dict):
            return
        icao_addr = msg.get("icao_address")
        if isinstance(icao_addr, int) and not isinstance(icao_addr, bool):
            icao = f"{icao_addr & 0xFFFFFF:06x}" if (icao_addr & 0xFFFFFF) != 0 else None
        else:
            icao = str(msg.get("icao") or "").strip().lower() or None
        callsign = str(msg.get("callsign") or "").strip() or None
        phase = _norm_avoid_enum(msg.get("phase", 0), _AVOID_PHASES, "START")
        act = _norm_avoid_enum(msg.get("action", 0), _AVOID_ACTIONS, "NONE").upper()
        res = _norm_avoid_enum(msg.get("result", 0), _AVOID_RESULTS, "accepted").lower()
        datum = _norm_avoid_enum(msg.get("alt_datum", 0), _AVOID_DATUMS, "unknown").lower()
        prev_mode = str(msg.get("prev_nav_state") or msg.get("prev_mode") or "").strip() or None
        reason = str(msg.get("reason") or "").strip()
        range_m = fleetmod._r(msg.get("range_m"), 1)
        rel_alt_m = fleetmod._r(msg.get("rel_alt_m"), 1) if datum != "unknown" else None
        target_alt = fleetmod._r(msg.get("target_alt_amsl_m"), 2)
        who = callsign or icao or "surveillance"

        ev_args = {
            "icao": icao,
            "callsign": callsign,
            "phase": phase,
            "action": act,
            "result": res,
            "alt_datum": datum,
            "prev_mode": prev_mode,
            "range_m": range_m,
            "rel_alt_m": rel_alt_m,
            "target_alt_amsl_m": target_alt,
            "by": "drone_core",
        }
        if reason:
            ev_args["reason"] = reason

        if phase == "CLEARED":
            ok = res == "accepted"
            detail = f" ({reason})" if reason else ""
            commands_log.write(
                operator="drone_core",
                drone=name,
                command="traffic_avoidance_cleared",
                args=ev_args,
                ok=ok,
                message=f"traffic clear: recovery {act} ({res}){detail}",
            )
            return

        if phase == "ALERT_ONLY":
            is_surv_loss = icao is None or any(w in reason.lower() for w in ("stale", "old", "missing", "unavailable", "feed"))
            commands_log.write(
                operator="drone_core",
                drone=name,
                command="traffic_avoidance_alert",
                args=ev_args,
                ok=not is_surv_loss,
                message=f"traffic alert only ({reason or 'no manoeuvre commanded'})"
                + (f": aircraft {who}" if icao or callsign else ""),
            )
            return

        # PHASE_START or PHASE_ESCALATED: onboard drone_core took or attempted an action; end any active job.
        if jobs.active(name):
            try:
                dist_txt = f" {range_m:.0f} m away" if range_m is not None and range_m > 0 else ""
                stop_msg = (
                    f"traffic avoidance ({act}): {who}{dist_txt}"
                    + (f" ({reason})" if reason and not icao else "")
                )
                stop_job(name, "drone_core", stop_msg, async_notify=True)
            except Exception:
                log.exception("stopping the job after traffic avoidance failed")

        if res == "accepted" and act != "NONE":
            floor_txt = f" to {target_alt:.1f} m AMSL" if act == "DESCEND_HOLD" and target_alt is not None else ""
            subject = f"aircraft {who}" if (icao or callsign) else (reason or "surveillance lost")
            commands_log.write(
                operator="drone_core",
                drone=name,
                command="traffic_avoidance_triggered",
                args=ev_args,
                ok=True,
                message=f"drone left {prev_mode or 'its mode'} for {act}{floor_txt}: {subject}",
            )
            return

        # Non-terminal refusal (DESCEND_HOLD or HOLD rejected/no-ack while drone_core escalates to next step):
        if act in ("DESCEND_HOLD", "HOLD") and res in ("rejected", "no_ack"):
            detail = f" ({reason})" if reason else ""
            commands_log.write(
                operator="drone_core",
                drone=name,
                command="traffic_avoidance_escalating",
                args=ev_args,
                ok=False,
                message=f"onboard traffic avoidance {act} {res} from {prev_mode or 'its mode'}{detail}; escalating",
            )
            return

        # Terminal failure (LAND/RTL/NONE failed or not_sent):
        detail = f": {reason}" if reason else ""
        commands_log.write(
            operator="drone_core",
            drone=name,
            command="traffic_avoidance_triggered",
            args=ev_args,
            ok=False,
            message=f"traffic avoidance failed from {prev_mode or 'its mode'} for aircraft {who}{detail}",
        )
        commands_log.write(
            operator="drone_core",
            drone=name,
            command="traffic_avoidance_failed",
            args=ev_args,
            ok=False,
            message=f"ALERT: onboard traffic avoidance failed from {prev_mode or 'its mode'} "
            f"for aircraft {who}{detail}; pilot action required",
        )

    if traffic is None:
        traffic = trafficmod.TrafficService(
            traffic_drones,
            publish_fn=getattr(fleet, "publish_traffic", None),
            alert_fn=traffic_alert,
            bvlos_fn=lambda: gate.state()["enabled"],
        )
    traffic_ref[0] = traffic
    if hasattr(fleet, "on_traffic_onboard"):
        fleet.on_traffic_onboard = traffic.on_traffic_onboard
    if hasattr(fleet, "on_traffic_status"):
        fleet.on_traffic_status = traffic.on_traffic_status
    if hasattr(fleet, "on_traffic_avoidance"):
        fleet.on_traffic_avoidance = traffic_avoidance
    if hasattr(fleet, "publish_bvlos_mode"):
        fleet.publish_bvlos_mode(gate.state()["enabled"])
    app.state.traffic = traffic

    # -- onboard landing-spot check + job cruise floor -----------------------
    # The check runs on the drone (drone_landing's LZ_CHECK mode takes over during Return's pause above a pad), so it
    # works with no ground link. Here: its status, pilot alerts from its events, the pilot overrides (sent to the
    # drone), and the pilot `land` advice from its onboard assessment.
    LZ_COMMANDS = {"land_now": 0, "divert_to": 1, "cancel_check": 2}   # drone_interfaces/srv/LzCommand
    lz_logged = {}   # name -> event_seq of the last landing-check event written to the log

    def site_of(name):
        """(fence dict, [rally (n, e)]) in this drone's home frame, or (None, [])."""
        snap = fleet.snapshot(name)
        loc = fence._local(geomod.home_of(snap[0])) if snap else None
        return (loc[0], loc[3]) if loc else (None, [])

    def pads_of(name):
        """Home and the backup spots PX4 RTL can land at, with the ids the onboard fence loader gives them
        ("home", "rally-<k>" = k-th rally point; rally points within PAD_RADIUS_M of Home are skipped, as PX4 does)."""
        f, rallies = site_of(name)
        names = [str(rp.get("name") or "") for rp in ((f or {}).get("rally_points") or [])]
        out = [{"id": "home", "name": "Home", "north": 0.0, "east": 0.0}]
        for k, (n, e) in enumerate(rallies, start=1):
            if math.hypot(n, e) <= geomod.PAD_RADIUS_M:
                continue
            out.append({"id": f"rally-{k}", "name": names[k - 1] if k - 1 < len(names) and names[k - 1] else f"Spot {k}",
                        "north": round(n, 1), "east": round(e, 1)})
        return out

    def landing_check_view(name):
        """The onboard landing-spot check as the API shows it, or None when the drone doesn't report one."""
        st = getattr(fleet, "lz_status", lambda n: None)(name)
        if not isinstance(st, dict):
            return None
        state = st.get("state") or "IDLE"
        active = state != "IDLE"
        look = st.get("look_height_m")
        return {
            "state": state, "active": active, "registered": bool(st.get("registered")),
            "pads_valid": bool(st.get("pads_valid")), "pad_id": st.get("pad_id") or None,
            "pad_name": st.get("pad_name") or None, "outcome": st.get("outcome") or None,
            "message": st.get("message") or "", "alert": bool(st.get("alert")),
            "occupants": list(st.get("occupants") or []), "tried_pads": list(st.get("tried_pads") or []),
            "look_height_m": round(float(look), 1) if isinstance(look, (int, float)) and math.isfinite(look) else None,
            "occupied_pads": list(st.get("occupied_pads") or []), "occupied_text": list(st.get("occupied_text") or []),
            "detector_ok": bool(st.get("detector_ok")), "age_s": st.get("age"),
            "overrides": list(LZ_COMMANDS) if active else [],
            # where the pilot can divert to (only while a check runs: the drone view goes out at up to 5 Hz)
            "pads": [{"id": p["id"], "name": p["name"]} for p in pads_of(name)] if active else [],
        }

    def on_lz_status(name, msg):
        """Every new onboard landing-check event goes to the activity log, where the pilot's alerts read it:
        an occupied pad as landing_zone_occupied, the rest as landing_zone_check (landing_zone clear/not_checked)."""
        seq, text = msg.get("event_seq"), str(msg.get("message") or "")
        if not isinstance(seq, int) or isinstance(seq, bool) or not text:
            return
        prev = lz_logged.get(name)
        lz_logged[name] = seq
        if seq == prev:
            return
        alert = bool(msg.get("alert"))
        if prev is None and not (alert and msg.get("state") not in (None, "", "IDLE")):
            return   # first status since this API started: only a check that needs the pilot right now is news
        outcome = msg.get("outcome") or ""
        args = {"pad": msg.get("pad_id") or None, "state": msg.get("state") or None, "outcome": outcome or None,
                "occupants": list(msg.get("occupants") or []), "tried": list(msg.get("tried_pads") or [])}
        if outcome == "occupied" and alert:
            command = "landing_zone_occupied"
            args["action"] = text.split(": ", 1)[1] if ": " in text else text
        else:
            command = "landing_zone_check"
            if outcome in ("clear", "not_checked"):
                args["landing_zone"] = outcome
        commands_log.write(operator="landing-check", drone=name, command=command, args=args, ok=not alert, message=text)

    app.state.on_lz_status = on_lz_status
    if hasattr(fleet, "on_lz_status"):
        fleet.on_lz_status = on_lz_status

    def occupied_pad_here(name, state):
        """'<pad>: <who>' when the drone is above a pad the onboard assessment sees occupied right now, else None."""
        v = landing_check_view(name)
        here = fleetmod.home_ne(state) if state else None
        if not v or here is None:
            return None
        busy = dict(zip(v["occupied_pads"], v["occupied_text"]))
        for p in pads_of(name):
            if p["id"] in busy and math.hypot(here[0] - p["north"], here[1] - p["east"]) <= geomod.PAD_RADIUS_M:
                return busy[p["id"]] or p["name"]
        return None

    @app.get("/api/v1/drones/{name}/landing_check")
    def get_landing_check(name: str, op: str = Depends(operator)):
        """The onboard landing-spot check: state, pad, outcome, latest event, occupied pads, available overrides."""
        drone_view(name)
        v = landing_check_view(name)
        return {"drone": name, "reporting": v is not None, **(v or {"state": "UNKNOWN", "active": False, "overrides": []}),
                "pads": pads_of(name)}   # all pads with their N/E, also while idle

    @app.post("/api/v1/drones/{name}/landing_check")
    async def landing_check_override(name: str, command: str = Body(..., embed=True), pad_id: str = Body("", embed=True),
                                     op: str = Depends(pilot)):
        """Pilot override of the running onboard check: land_now (land here, unchecked), divert_to (fly to pad_id
        and check it there), cancel_check (stop and Hold). The drone refuses them when no check is running."""
        drone_view(name)
        if command not in LZ_COMMANDS:
            raise HTTPException(422, f"unknown landing-check command {command}; valid: {sorted(LZ_COMMANDS)}")
        if is_plugin_operator(op, jobs.active(name)):
            raise HTTPException(403, "plugins cannot override the landing-spot check")
        if command == "divert_to" and not (pad_id or "").strip():
            raise HTTPException(422, "divert_to needs a pad_id")
        args = {"command": command, **({"pad_id": pad_id} if command == "divert_to" else {})}
        try:
            res = await run_in_threadpool(fleet.call, name, "lz_command", "drone_interfaces/srv/LzCommand",
                                          {"command": LZ_COMMANDS[command], "pad_id": pad_id if command == "divert_to" else ""})
        except fleetmod.CommandError as e:
            commands_log.write(operator=op, drone=name, command="landing_check_override", args=args, ok=False,
                               message=f"refused: {e}")
            raise HTTPException(409, str(e))
        message = (res or {}).get("message") or "ok"
        if control.holder(name) is None:
            control.claim(name, op)
        commands_log.write(operator=op, drone=name, command="landing_check_override", args=args, ok=True, message=message)
        return {"drone": name, "command": command, "ok": True, "message": message}

    gps_alerted = {}   # drone -> the GPS problems last announced (empty = healthy)
    GPS_FAILSAFES = ("global_position_invalid", "local_position_invalid", "position_accuracy_low", "gnss_lost")

    def gps_problems(s):
        p = []
        if s.get("gps_fix_type") not in preflightmod.GOOD_FIX:
            p.append(f"GPS fix {s.get('gps_fix_type') or 'none'}")
        if s.get("gps_jamming_detected"):
            p.append("GPS jamming")
        if s.get("gps_spoofing_detected"):
            p.append("GPS spoofing")
        p += [f"PX4 {r}" for r in s.get("failsafe_reasons") or [] if r in GPS_FAILSAFES]
        if s.get("nav_state") == "AUTO_DESCEND":
            p.append("PX4 descending to land without a position (AUTO_DESCEND)")
        return p

    def gps_alert_tick():
        """FR-006: tell the pilot (activity log + /api/v1/events) within ~1 s when a flying drone's GPS degrades,
        and again when it recovers. Every change in the problem list is announced; nothing is held back."""
        for name in fleet.names():
            snap = fleet.snapshot(name)
            if not snap:
                continue
            s, online, _ = snap
            prev = gps_alerted.get(name, [])
            now_p = gps_problems(s) if online and s.get("arming_state") == "ARMED" else []
            if now_p == prev:
                continue
            gps_alerted[name] = now_p
            if now_p:
                commands_log.write(operator="px4", drone=name, command="gps_alert", args={"problems": now_p}, ok=False,
                                   message=f"GPS degraded: {', '.join(now_p)}")
            elif online and s.get("arming_state") == "ARMED":
                commands_log.write(operator="px4", drone=name, command="gps_recovered", args={}, ok=True,
                                   message="GPS healthy again")
            # landed / disarmed / offline: the alert episode just ends; the flight report keeps the GPS record

    app.state.gps_alert_tick = gps_alert_tick

    onboard_alerted = {}   # drone -> onboard registration problems last announced (empty = all in force)
    onboard_lock = threading.Lock()   # the 1 Hz tick and every capabilities message both run the check

    def onboard_check_tick():
        """PX4 dropped an onboard registration (DAA arming check, PATROL, LZ_CHECK) while the drone is armed, or the
        node holding it died: the nodes can't register again until it disarms, so tell the pilot (critical alert), and
        again when it is back. Also run on every capabilities message, where drone_core reports a dead node at once."""
        with onboard_lock:
            _onboard_check()

    def _onboard_check():
        for name in fleet.names():
            snap = fleet.snapshot(name)
            if not snap:
                continue
            s, online, _ = snap
            armed = online and s.get("arming_state") == "ARMED"
            caps = getattr(fleet, "capabilities", lambda n: None)(name) or {}
            lz = getattr(fleet, "lz_status", lambda n: None)(name)
            # What the nodes say PX4 dropped, and (onboard_nodes_lost) the nodes drone_core saw die in flight.
            now_p = []
            for m in caps.get("modes") or []:
                if isinstance(m, dict) and m.get("heartbeat_fresh") and (
                        m.get("registered") is False or m.get("daa_check_registered") is False):
                    now_p.append(m.get("problem") or f"{m.get('name')} not in force in PX4")
            if isinstance(lz, dict) and lz.get("registered") is False:
                now_p.append(lz.get("registration_problem") or "LZ_CHECK mode not in force in PX4")
            if isinstance(lz, dict) and lz.get("daa_check_registered") is False:
                now_p.append(lz.get("daa_check_problem") or "DAA_LANDING DAA arming check not in force in PX4")
            now_p += [p for p in caps.get("onboard_nodes_lost") or [] if p not in now_p]
            now_p = now_p if armed else []
            prev = onboard_alerted.get(name, [])
            if now_p == prev:
                continue
            onboard_alerted[name] = now_p
            if now_p:
                commands_log.write(operator="onboard", drone=name, command="onboard_check_lost",
                                   args={"problems": now_p}, ok=False, message="; ".join(now_p))
            elif armed:
                commands_log.write(operator="onboard", drone=name, command="onboard_check_restored", args={}, ok=True,
                                   message="onboard checks in force again")

    app.state.onboard_check_tick = onboard_check_tick
    if hasattr(fleet, "on_caps"):
        fleet.on_caps = lambda name: onboard_check_tick()

    def run_alert_ticks():
        while not stop_watch.wait(1.0):
            try:
                gps_alert_tick()
            except Exception:
                log.exception("gps_alert_tick failed")
            try:
                onboard_check_tick()
            except Exception:
                log.exception("onboard_check_tick failed")

    def floor_violations(name, args):
        """Job / patrol arguments named *altitude below this site's cruise floor (plain-English reasons)."""
        if fence.error and fence.would_apply(fence_home(name)):
            return [f"stored fence invalid: {fence.error}"]
        f, _ = site_of(name)
        floor = float((f or {}).get("min_cruise_altitude_m") or 0.0)
        bad = []
        for k, v in (args or {}).items():
            if k.endswith("altitude") and isinstance(v, (int, float)) and not isinstance(v, bool) and v < floor:
                bad.append(f"{k} {v:g} m is below the site's {floor:g} m minimum safe cruise altitude (above the trees)")
        return bad

    # -- BVLOS Mode pre-flight gate -------------------------------------
    app.state.gate = gate
    GATED = {"takeoff", "arm", "patrol"}

    def preflight_for(name, op="fleet-api", wait_for_feed=True):
        """wait_for_feed: the takeoff/arm/patrol gate may wait (at most traffic.FETCH_TIMEOUT_S) for a fresh ADS-B fetch;
        GET /preflight never waits for the network, it shows the cached feed with its age and refreshes it behind."""
        view, _ = drone_view(name)
        try:
            if wait_for_feed:
                traffic.ensure_fresh(preflightmod.AIRSPACE_MAX_AGE_S)
            else:
                traffic.refresh_async(preflightmod.AIRSPACE_MAX_AGE_S)
        except Exception:
            log.exception("ADS-B refresh for the pre-flight check failed")
        caps = getattr(fleet, "capabilities", lambda n: None)(name) or {}
        g = get_geofence(op)
        return preflightmod.evaluate(name, view, caps, g["drones"].get(name), g["fence"], traffic.snapshot(),
                                     gate.manifest(), gate.state()["attestations"].get(name), flightsmod.resolve_git_sha(),
                                     landing=getattr(fleet, "lz_status", lambda n: None)(name))

    last_preflight_stamp = {}   # drone -> (unix_t, flight-time version stamp dict)

    def _flight_version_snapshot(name):
        caps = getattr(fleet, "capabilities", lambda n: None)(name)
        fence_st = getattr(fleet, "geofence_status", lambda n: None)(name)
        home = fence_home(name)
        if fence.error:
            conf_hash = None
            rallies = None if fence.would_apply(home) else []
        else:
            msg = fence_message(name)
            conf_hash = msg["hash"]
            f_body = msg["fence"]
            rallies = []
            if f_body:
                for rp in f_body.get("rally_points") or []:
                    item = {"name": rp["name"], "lat": rp["lat"], "lon": rp["lon"], "alt_m": rp.get("alt_m", 0.0)}
                    if home is not None:
                        n_m, e_m = geomod.to_ne(home, rp["lat"], rp["lon"])
                        item["north_m"], item["east_m"] = round(n_m, 2), round(e_m, 2)
                    rallies.append(item)
        m = gate.manifest()
        m_snap = (
            {k: v for k, v in m.items() if not str(k).startswith("_")} | {"hash": preflightmod.manifest_hash(m)}
            if not preflightmod.manifest_error(m)
            else None
        )
        return flightsmod.build_version_stamp(
            caps=caps,
            fence_st=fence_st,
            fence_configured_hash=conf_hash,
            rally_points=rallies,
            manifest=m_snap,
        )

    def _flight_start_version(name):
        live = _flight_version_snapshot(name)
        prev = last_preflight_stamp.pop(name, None)
        if prev and (time.time() - prev[0]) <= 60.0:
            # Keep the exact manifest & rally snapshot signed at pre-flight receipt time if recording starts right after
            kept = dict(prev[1])
            for k, v in live.items():
                if kept.get(k) is None and v is not None:
                    kept[k] = v
            return kept
        return live

    def enforce_gate(name, op, what):
        """In BVLOS Mode: refuse (409 + failing checks) unless every check passes; else log a signed receipt."""
        if not gate.state()["enabled"]:
            return None
        res = preflight_for(name, op)
        if not res["ready"]:
            msg = "BVLOS pre-flight BLOCKED: " + "; ".join(f"{c['id']}: {c['detail']}" for c in res["checks"] if not c["ok"])
            commands_log.write(operator=op, drone=name, command=what, args={"failing": res["failing"]}, ok=False,
                               message=f"refused: {msg}")
            raise HTTPException(409, {"message": msg, "failing": res["failing"], "checks": res["checks"]})
        receipt = gate.receipt(res, op, what)
        vsnap = _flight_version_snapshot(name)
        last_preflight_stamp[name] = (time.time(), vsnap)
        commands_log.write(operator=op, drone=name, command="preflight_receipt", args=receipt, ok=True,
                           manifest_snapshot=vsnap.get("manifest"),
                           rally_points=vsnap.get("rally_points"),
                           geofence_configured_hash=vsnap.get("geofence_configured_hash"),
                           message=f"BVLOS pre-flight passed {len(res['checks'])}/{len(res['checks'])} checks "
                                   f"(release {res['manifest']['release']}, manifest {res['manifest']['hash']})")
        return receipt
    if hasattr(fleet, "_flight_store"):
        fleet._flight_store = flight_store
    if hasattr(fleet, "_version_fn"):
        fleet._version_fn = _flight_start_version

    @app.get("/api/v1/flights")
    def list_flights(drone: str | None = None, limit: int = Query(50, ge=1, le=200), op: str = Depends(operator)):
        return flight_store.list_reports(drone=drone, limit=limit)

    @app.get("/api/v1/flights/{flight_id}")
    def get_flight(flight_id: str, download: bool = False, op: str = Depends(operator)):
        r = flight_store.get_report(flight_id)
        if not r:
            raise HTTPException(404, f"no flight log {flight_id}")
        if download:
            return Response(
                content=json.dumps(r, indent=2) + "\n",
                media_type="application/json",
                headers={"Content-Disposition": f'attachment; filename="{flight_id}.report.json"'},
            )
        return r

    @app.get("/api/v1/flights/{flight_id}/csv")
    def get_flight_csv(flight_id: str, op: str = Depends(operator)):
        csv_text = flight_store.get_csv(flight_id)
        if csv_text is None:
            raise HTTPException(404, f"no raw flight log {flight_id}")
        return Response(
            content=csv_text,
            media_type="text/csv; charset=utf-8",
            headers={"Content-Disposition": f'attachment; filename="{flight_id}.csv"'},
        )

    @app.get("/api/v1/flights/{flight_id}/bundle.zip")
    def get_flight_bundle(flight_id: str, op: str = Depends(operator)):
        """FAA waiver evidence bundle: report, CSV, JSONL, waiver manifest, SUMMARY.md, SHA256SUMS.txt."""
        rep = flight_store.get_report(flight_id)
        if rep and (rep.get("recording") or {}).get("backfill_pending"):
            raise HTTPException(409, f"flight {flight_id} is incomplete: waiting for the drone's onboard log "
                                     f"(ground link was lost); export once it has been backfilled")
        data = flightsmod.build_bundle(flight_store, flight_id, gate.manifest())
        if data is None:
            raise HTTPException(404, f"no flight {flight_id}")
        return Response(content=data, media_type="application/zip",
                        headers={"Content-Disposition": f'attachment; filename="{flight_id}.bundle.zip"'})

    @app.get("/api/v1/flights/{flight_id}/raw")
    def get_flight_raw(flight_id: str, op: str = Depends(operator)):
        p = flight_store.get_raw_path(flight_id)
        if not p:
            raise HTTPException(404, f"no raw flight log {flight_id}")
        return Response(content=p.read_text(), media_type="application/x-ndjson",
                        headers={"Content-Disposition": f'attachment; filename="{flight_id}.jsonl"'})

    @app.get("/api/v1/log")
    def get_log(limit: int = Query(100, ge=1, le=1000), drone: str | None = None, op: str = Depends(operator)):
        return commands_log.tail(limit, drone)

    # -- control -----------------------------------------------------------

    @app.post("/api/v1/drones/{name}/control")
    def take_control(name: str, force: bool = Body(False, embed=True), op: str = Depends(pilot)):
        drone_view(name)
        try:
            previous = control.claim(name, op, force)
        except PermissionError as e:
            raise HTTPException(409, f"{name} is controlled by {e}; use force to take over")
        if previous:
            j = jobs.active(name)
            snap = fleet.snapshot(name)
            s = snap[0] if snap else {}
            if j and s.get("arming_state") == "ARMED" and not in_failsafe_or_return(s):
                # the job may be flying onboard (PATROL, ORBIT): stop the drone, not just the bookkeeping
                fleetmod.COMMANDS["hold"](fleet, name, {})
            stop_job(name, op, f"{op} took control")
        commands_log.write(operator=op, drone=name, command="take_control", ok=True,
                           message=f"took over from {previous}" if previous else "")
        return {"drone": name, "controller": op}

    @app.delete("/api/v1/drones/{name}/control")
    def release_control(name: str, force: bool = False, op: str = Depends(pilot)):
        try:
            control.release(name, op, force)
        except PermissionError as e:
            raise HTTPException(409, f"{name} is controlled by {e}")
        commands_log.write(operator=op, drone=name, command="release_control", ok=True)
        return {"drone": name, "controller": None}

    # -- plugins and jobs --------------------------------------------------
    # One job per drone. A job is started here, run by its plugin (which flies as its own
    # operator and holds control), and ended by the plugin with a result, or by the fleet API
    # when someone else lands it, sends it home, kills it or takes control.

    JOB_ENDING = {"land", "return_home", "kill"}   # hold pauses a job, it doesn't end it

    def plugin_of(pid):
        m = plugins.get(pid)
        if m is None:
            raise HTTPException(404, f"no plugin {pid}; installed: {sorted(plugins)}")
        return m

    def _notify_job_stopped(m, job_id, plugin_id, reason):
        try:
            plugin_call(m, "POST", f"/jobs/{job_id}/stopped", {"reason": reason}, timeout=3)
        except Exception as e:
            log.warning("telling %s its job stopped failed: %s", plugin_id, e)

    def stop_job(drone, op, reason, *, async_notify=False):
        """Someone other than the job's plugin stepped in: end the job as stopped, tell the plugin."""
        j = jobs.active(drone)
        if not j:
            return
        m = plugins.get(j["plugin"])
        if m and op == m["operator"]:
            return
        if jobs.end(drone, "stopped", reason, job_id=j["id"]) is None:
            return
        if m and control.holder(drone) == m["operator"]:
            control.release(drone, m["operator"], force=True)   # the drone is free again
        commands_log.write(operator=op, drone=drone, command="job_end", args={"plugin": j["plugin"]}, ok=True,
                           message=f"{j['plugin']} job stopped: {reason}")
        if m:
            if async_notify:
                threading.Thread(
                    target=_notify_job_stopped,
                    args=(m, j["id"], j["plugin"], reason),
                    name=f"job-stop-notify-{drone}",
                    daemon=True,
                ).start()
            else:
                _notify_job_stopped(m, j["id"], j["plugin"], reason)

    def plugin_info(m):
        return {**{k: m.get(k) for k in ("id", "name", "version", "description", "onboard_mode", "ui", "operator")},
                "source": plugins.source(m["id"])}

    @app.get("/api/v1/plugins")
    def list_plugins(op: str = Depends(operator)):
        return [plugin_info(m) for m in plugins.values()]

    @app.post("/api/v1/plugins")
    def install_plugin(manifest: dict = Body(...), rotate_token: bool = False, op: str = Depends(admin)):
        """Install (or update) a plugin while everything runs. A new plugin gets its own operator
        token: it's in this reply only (only a hash is kept). Give it to the plugin's service."""
        try:
            m, token, created = plugins.install(manifest, op, taken_operators=set(tokens.values()) | accounts.names(), rotate_token=rotate_token)
        except ValueError as e:
            raise HTTPException(422, str(e))
        try:   # is the service there? Any HTTP answer counts; a plugin may also start after this.
            status, _, _ = plugin_call(m, "GET", m["ui"] if m.get("ui", "").startswith("/") else "/", caller=False, timeout=3)
            reachable = True
        except jobsmod.PluginError:
            reachable = False
        commands_log.write(operator=op, drone="", command="plugin_install", args={"plugin": m["id"], "version": m.get("version")},
                           ok=True, message=f"{'installed' if created else 'updated'} plugin {m['name']} ({m['id']})"
                           + ("" if reachable else "; its service isn't answering yet"))
        return {"plugin": plugin_info(m), "created": created, "reachable": reachable, "token": token}

    @app.delete("/api/v1/plugins/{pid}")
    def remove_plugin(pid: str, op: str = Depends(admin)):
        """Remove an installed plugin. Refused while one of its jobs runs (end it first)."""
        busy = [d for d, j in jobs.all_active().items() if j["plugin"] == pid]
        if busy:
            raise HTTPException(409, f"{pid} has a job running on {', '.join(busy)}; end it first")
        try:
            m = plugins.remove(pid)
        except KeyError:
            raise HTTPException(404, f"no installed plugin {pid}")
        except ValueError as e:
            raise HTTPException(409, str(e))
        commands_log.write(operator=op, drone="", command="plugin_remove", args={"plugin": pid}, ok=True,
                           message=f"removed plugin {m['name']} ({pid})")
        return {"removed": pid}

    @app.get("/api/v1/jobs")
    def job_history(drone: str | None = None, plugin: str | None = None, limit: int = Query(50, ge=1, le=500), op: str = Depends(operator)):
        return jobs.history(drone, plugin, limit)

    @app.get("/api/v1/jobs/active")
    def active_jobs(op: str = Depends(operator)):
        return jobs.all_active()

    @app.get("/api/v1/drones/{name}/job")
    def get_job(name: str, op: str = Depends(operator)):
        drone_view(name)
        return jobs.active(name)

    @app.post("/api/v1/drones/{name}/job")
    def start_job(name: str, plugin: str = Body(...), args: dict = Body(default={}), op: str = Depends(pilot)):
        """Start a job: the plugin takes the drone's control and flies it."""
        drone_view(name)
        m = plugin_of(plugin)
        bad = floor_violations(name, args)
        if bad:
            commands_log.write(operator=op, drone=name, command="job_start", args={"plugin": plugin, **args}, ok=False,
                               message="refused: " + "; ".join(bad))
            raise HTTPException(422, "refused: " + "; ".join(bad))
        enforce_gate(name, op, f"job_start:{plugin}")
        holder = control.holder(name)
        if holder not in (None, op, m["operator"]):
            raise HTTPException(409, f"{name} is controlled by {holder}; take control first")
        try:
            job = jobs.begin(name, plugin, op, args)
        except ValueError as e:
            raise HTTPException(409, str(e))
        control.claim(name, m["operator"], force=True)
        starting.add(job["id"])
        try:
            status, _, body = plugin_call(m, "POST", "/jobs", {"job": job, "args": args}, timeout=180)
        except jobsmod.PluginError as e:
            status, body = e.status, json.dumps({"detail": str(e)}).encode()
        finally:
            starting.discard(job["id"])
        try:
            res = json.loads(body or b"{}")
        except ValueError:
            res = {"detail": body[:200].decode(errors="replace")}
        if status >= 300:
            jobs.end(name, "failed", str(res.get("detail", status)))
            control.release(name, m["operator"], force=True)
            commands_log.write(operator=op, drone=name, command="job_start", args={"plugin": plugin, **args}, ok=False,
                               message=str(res.get("detail", status)))
            raise HTTPException(status if status in (409, 422, 503) else 502, str(res.get("detail", status)))
        job = jobs.update(name, text=res.get("text", ""), links=res.get("links")) or job
        commands_log.write(operator=op, drone=name, command="job_start", args={"plugin": plugin, **args}, ok=True,
                           message=f"{m['name']} job started" + (f": {res['text']}" if res.get("text") else ""))
        return job

    @app.patch("/api/v1/drones/{name}/job")
    def update_job(name: str, body: dict = Body(...), op: str = Depends(pilot)):
        j = jobs.active(name)
        if not j:
            raise HTTPException(404, f"{name} has no job")
        if op != plugin_of(j["plugin"])["operator"]:
            raise HTTPException(403, "only the job's plugin updates it")
        return jobs.update(name, text=body.get("text", j.get("text", "")), links=body.get("links"))

    @app.delete("/api/v1/drones/{name}/job")
    def end_job(name: str, body: dict = Body(default={}), op: str = Depends(pilot)):
        """The plugin ends its job with a result; anyone else ending it means 'stopped'."""
        j = jobs.active(name)
        if not j or (body.get("id") and body["id"] != j["id"]):
            raise HTTPException(404, f"{name} has no such job")
        m = plugins.get(j["plugin"])
        if m and op == m["operator"]:
            ended = jobs.end(name, body.get("result") or "completed", body.get("reason", ""), body.get("links"))
            if control.holder(name) == m["operator"]:
                control.release(name, m["operator"])
            commands_log.write(operator=op, drone=name, command="job_end", args={"plugin": j["plugin"]}, ok=ended["result"] == "completed",
                               message=f"{j['plugin']} job {ended['result']}" + (f": {ended['reason']}" if ended["reason"] else ""))
            return ended
        stop_job(name, op, body.get("reason") or f"stopped by {op}")
        return jobs.history(name, limit=1)[0]

    @app.api_route("/api/v1/plugins/{pid}/{path:path}", methods=["GET", "POST", "PUT", "PATCH", "DELETE"])
    async def plugin_proxy(pid: str, path: str, request: Request, op: str = Depends(operator)):
        """Operators reach a plugin's own endpoints through here; the plugin sees who they are."""
        m = plugin_of(pid)
        if path.split("/")[0] == "jobs":
            raise HTTPException(403, "jobs are started and ended through /api/v1/drones/{name}/job")
        if request.method != "GET" and role_of(op) not in ("admin", "pilot"):
            raise HTTPException(403, f"{op} is a viewer: read-only")
        body = await request.body()
        q = ("?" + request.url.query) if request.url.query else ""
        try:
            status, ctype, data = await run_in_threadpool(
                plugin_call, m, request.method, "/" + path + q, None, op, False, body or None,
                request.headers.get("content-type", "application/json"))
        except jobsmod.PluginError as e:
            raise HTTPException(e.status, str(e))
        return Response(content=data, status_code=status, media_type=ctype or None)

    # -- commands ----------------------------------------------------------

    def is_plugin_operator(op, job=None):
        if any(m.get("operator") == op for m in plugins.values()):
            return True
        if job:
            m = plugins.get(job["plugin"])
            return op == (m["operator"] if m else job["plugin"])
        return False

    @app.post("/api/v1/drones/{name}/{command}")
    async def run_command(name: str, command: str, args: dict = Body(default={}), op: str = Depends(pilot)):
        fn = fleetmod.COMMANDS.get(command)
        if fn is None:
            raise HTTPException(404, f"unknown command {command}; valid: {sorted(fleetmod.COMMANDS)}")
        drone_view(name)
        snap = fleet.snapshot(name)
        st0 = snap[0] if snap else {}
        active_job = jobs.active(name)
        plugin_op = is_plugin_operator(op, active_job)
        if command == "traffic_override" and plugin_op:
            commands_log.write(operator=op, drone=name, command=command, args=args, ok=False,
                               message="refused: plugins cannot override traffic avoidance")
            raise HTTPException(403, "plugins cannot override traffic avoidance")
        if plugin_op and command not in fleetmod.SAFETY_COMMANDS and in_failsafe_or_return(st0):
            if active_job:
                reasons = ", ".join(st0.get("failsafe_reasons") or [])
                why = (f"PX4 failsafe ({reasons})" if st0.get("failsafe") and reasons
                       else f"PX4 {st0.get('nav_state') or 'failsafe/return'}")
                stop_job(name, "fleet-api", f"{why}; job stopped")
            if control.holder(name) == op:
                control.release(name, op, force=True)
            commands_log.write(operator=op, drone=name, command=command, args=args, ok=False,
                               message="refused: PX4 failsafe/return active; job stopped")
            raise HTTPException(409, "PX4 failsafe/return active; job stopped")
        if command in GATED:
            enforce_gate(name, op, command)
        forced_land = False
        if command == "land":
            raw_force = (args or {}).get("force", False)
            if raw_force is not None and not isinstance(raw_force, bool):
                raise HTTPException(422, "force must be true or false")
            forced_land = bool(raw_force)
            if forced_land and plugin_op:
                commands_log.write(operator=op, drone=name, command=command, args=args, ok=False,
                                   message="refused: plugins cannot override the landing-spot check")
                raise HTTPException(403, "plugins cannot override the landing-spot check")
            busy = None if forced_land else occupied_pad_here(name, st0)
            if busy:
                # Advice only: nothing is flown. The onboard assessment sees someone on the pad below the drone.
                why = f"landing zone occupied per the onboard check ({busy})"
                commands_log.write(operator=op, drone=name, command=command, args=args, ok=False,
                                   message=f"refused: {why}; land with force to land anyway")
                raise HTTPException(409, why + ("; the pilot decides" if plugin_op else "; land with force to land anyway"))
        if command not in fleetmod.SAFETY_COMMANDS and command != "disarm":
            snap = fleet.snapshot(name)
            st = snap[0] if snap else {}
            eff_home = fence_home(name)
            if fence.error and fence.would_apply(eff_home):
                reason = f"stored fence invalid: {fence.error}"
                commands_log.write(operator=op, drone=name, command=command, args=args, ok=False, message=f"refused: {reason}")
                raise HTTPException(422, f"refused: {reason}")
            if command in ("takeoff", "goto", "orbit", "patrol"):
                shape_ok = False
                try:
                    here = fleetmod.home_ne(st)   # from PX4 Home, like the args and the fence's to_ne()
                    if here is None:
                        if fence.applies(eff_home):
                            raise geomod.FenceError("position unknown: cannot check geofence")
                        here = (0.0, 0.0)
                    pts, legs, alt = geomod.command_shape(command, args, here)
                    shape_ok = True
                except geomod.FenceError as e:
                    commands_log.write(operator=op, drone=name, command=command, args=args, ok=False, message=f"refused: {e}")
                    raise HTTPException(422, f"refused: {e}")
                except (KeyError, TypeError, ValueError):
                    pass   # malformed args: the command itself says what's wrong
                if shape_ok:
                    curr_alt = None
                    t_alt = getattr(fleet, "target_alt", {}).get(name)
                    if isinstance(t_alt, (int, float)) and not isinstance(t_alt, bool) and math.isfinite(float(t_alt)):
                        curr_alt = float(t_alt)
                    elif fleetmod.height_above_home(st) is not None:
                        curr_alt = round(fleetmod.height_above_home(st), 2)
                    try:
                        fence.check(eff_home, pts, legs, alt, current_alt=curr_alt)
                    except geomod.FenceError as e:
                        commands_log.write(operator=op, drone=name, command=command, args=args, ok=False, message=f"refused: {e}")
                        raise HTTPException(422, f"refused: {e}")
        holder = control.holder(name)
        if command in fleetmod.SAFETY_COMMANDS:
            if holder in (None, op):
                control.claim(name, op)
        else:
            try:
                control.claim(name, op)
            except PermissionError:
                commands_log.write(operator=op, drone=name, command=command, args=args, ok=False,
                                   message=f"refused: controlled by {holder}")
                raise HTTPException(409, f"{name} is controlled by {holder}; take control first")
        try:
            message = await run_in_threadpool(fn, fleet, name, args)
        except fleetmod.CommandError as e:
            commands_log.write(operator=op, drone=name, command=command, args=args, ok=False, message=str(e))
            raise HTTPException(422, str(e))
        if forced_land:
            message = "pilot forced landing: landing-zone advice overridden"
        commands_log.write(operator=op, drone=name, command=command, args=args, ok=True, message=message)
        if command in JOB_ENDING:
            stop_job(name, op, f"{op}: {command.replace('_', ' ')}")
            if forced_land and control.holder(name) is None and not plugin_op:
                control.claim(name, op)
        return {"drone": name, "command": command, "ok": True, "message": message}

    # -- events --------------------------------------------------------------

    @app.websocket("/api/v1/events")
    async def events(ws: WebSocket, token: str = Query(""), drone: str | None = None):
        """Every command-log entry as it happens: {"time", "operator", "drone", "command", "ok", "message", ...}.
        Job start/end are commands "job_start"/"job_end"; PX4 events are operator "px4"."""
        if ws_operator(ws, token) is None:
            await ws.close(code=4401)
            return
        await ws.accept()
        loop = asyncio.get_running_loop()
        q = hub.subscribe(loop)
        try:
            while True:
                e = await q.get()
                if drone is None or e.get("drone") == drone:
                    await ws.send_json(e)
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            hub.unsubscribe(loop, q)

    # -- live telemetry ----------------------------------------------------

    # -- BVLOS pre-flight ------------------------------------------------------
    @app.get("/api/v1/drones/{name}/preflight")
    def get_preflight(name: str, op: str = Depends(operator)):
        """The BVLOS readiness checks (preflight.CHECK_IDS) for this drone, live. ready=false lists what fails."""
        return {**preflight_for(name, op, wait_for_feed=False), "bvlos_mode": gate.state()["enabled"]}

    @app.get("/api/v1/bvlos")
    def get_bvlos(op: str = Depends(operator)):
        m = gate.manifest()
        st = gate.state()
        out = {"enabled": st["enabled"], "by": st["by"], "updated": st["updated"],
               "manifest": {**{k: v for k, v in m.items() if not k.startswith("_")}, "hash": preflightmod.manifest_hash(m)},
               "frozen": gate.frozen_path.exists(), "attested": sorted(st["attestations"])}
        if st.get("error"):
            out["error"] = st["error"]
        return out

    @app.post("/api/v1/bvlos")
    def set_bvlos(enabled: bool = Body(..., embed=True), op: str = Depends(admin)):
        st = gate.set_enabled(enabled, op)
        if hasattr(fleet, "publish_bvlos_mode"):
            fleet.publish_bvlos_mode(enabled)
        commands_log.write(operator=op, drone=None, command="bvlos_mode", args={"enabled": enabled}, ok=True,
                           message=f"BVLOS Mode {'ON: takeoff and job start need all pre-flight checks green' if enabled else 'off'}")
        return st

    @app.post("/api/v1/bvlos/freeze")
    def freeze_bvlos(op: str = Depends(admin)):
        """Pin the running fleet API and drone_core versions into the active waiver manifest."""
        shas = {}
        for n in fleet.names():
            snap = fleet.snapshot(n)
            sha = (getattr(fleet, "capabilities", lambda n: None)(n) or {}).get("drone_core_git_sha")
            if snap and snap[1] and sha:
                shas[n] = sha
        if len(set(shas.values())) != 1:
            raise HTTPException(409, f"online drones must run one drone_core version to freeze; have {shas or 'none'}")
        try:
            m = gate.freeze(flightsmod.resolve_git_sha(), next(iter(shas.values())), op)
        except ValueError as e:
            raise HTTPException(503, str(e))
        commands_log.write(operator=op, drone=None, command="bvlos_freeze",
                           args={"git_sha": m["git_sha"], "drone_core_git_sha": m["drone_core_git_sha"]}, ok=True,
                           message=f"froze release {m['release']} (manifest {preflightmod.manifest_hash(m)})")
        return {k: v for k, v in m.items() if not k.startswith("_")} | {"hash": preflightmod.manifest_hash(m)}

    @app.delete("/api/v1/bvlos/freeze")
    def unfreeze_bvlos(op: str = Depends(admin)):
        gate.unfreeze()
        commands_log.write(operator=op, drone=None, command="bvlos_unfreeze", args={}, ok=True,
                           message="back to the bundled waiver manifest")
        return {"frozen": False}

    @app.post("/api/v1/bvlos/remote_id/{name}")
    def attest_remote_id(name: str, body: dict = Body(...), op: str = Depends(admin)):
        """Operator attests a standalone FAA DoC-listed Remote ID broadcast module on this drone."""
        drone_view(name)
        if not body.get("module") or not body.get("serial"):
            raise HTTPException(422, "module and serial are required")
        a = gate.attest(name, body, op)
        commands_log.write(operator=op, drone=name, command="remote_id_attest", args=a, ok=True,
                           message=f"attested Remote ID module {a['module']} serial {a['serial']}")
        return a

    @app.delete("/api/v1/bvlos/remote_id/{name}")
    def unattest_remote_id(name: str, op: str = Depends(admin)):
        gate.attest(name, None, op)
        commands_log.write(operator=op, drone=name, command="remote_id_attest", args={}, ok=True, message="attestation removed")
        return {"drone": name, "attested": False}

    # -- traffic -------------------------------------------------------------
    @app.get("/api/v1/traffic")
    def get_traffic(op: str = Depends(operator)):
        """Aircraft near the active drones (merged feed / onboard / injected), feed health, and per-drone
        conflicts {icao, tier: advisory|caution|warning, range_m, rel_alt_m, ttc_s, cpa_m, ...}."""
        return traffic.snapshot()

    @app.post("/api/v1/traffic/inject")
    def inject_traffic(body: dict = Body(...), op: str = Depends(admin)):
        """Add a simulated aircraft (SITL / field drills). Relative to a drone: {drone, north_m, east_m,
        rel_alt_m, course_deg, speed_mps, vertical_rate_mps, callsign}; or absolute {lat, lon, alt_pressure_m, alt_hae_m, ...}."""
        try:
            ac = traffic.inject(body, traffic_drones())
        except (ValueError, TypeError) as e:
            raise HTTPException(422, str(e))
        commands_log.write(operator=op, drone=body.get("drone"), command="traffic_inject",
                           args={k: body.get(k) for k in ("north_m", "east_m", "rel_alt_m", "alt_pressure_m",
                                                          "alt_hae_m", "course_deg", "heading_deg", "speed_mps",
                                                          "vertical_rate_mps", "callsign")},
                           ok=True, message=f"simulated aircraft {ac['icao']} ({ac['callsign']}) added")
        traffic.tick(poll=False)  # the ADS-B fetch runs on the traffic loop, never in a request
        return {k: v for k, v in ac.items() if k not in ("lat", "lon")} | {"injected": True}

    @app.delete("/api/v1/traffic/inject")
    def clear_traffic(icao: str | None = None, op: str = Depends(admin)):
        n = traffic.clear_inject(icao)
        commands_log.write(operator=op, drone=None, command="traffic_clear", args={"icao": icao}, ok=True,
                           message=f"removed {n} simulated aircraft")
        traffic.tick(poll=False)  # the ADS-B fetch runs on the traffic loop, never in a request
        return {"removed": n}

    @app.websocket("/api/v1/traffic/stream")
    async def traffic_stream(ws: WebSocket, token: str = Query(""), hz: float = Query(1.0, gt=0, le=2)):
        """GET /api/v1/traffic pushed at hz. Alerts (caution/warning) also arrive on /api/v1/events
        as command "traffic_alert"."""
        if ws_operator(ws, token) is None:
            await ws.close(code=4401)
            return
        await ws.accept()
        try:
            while True:
                await ws.send_json({"type": "traffic", "time": time.time(), **traffic.snapshot()})
                await asyncio.sleep(1.0 / hz)
        except (WebSocketDisconnect, RuntimeError):
            pass

    @app.websocket("/api/v1/telemetry")
    async def telemetry(ws: WebSocket, token: str = Query(""), hz: float = Query(5.0, gt=0, le=10), raw: bool = False):
        if ws_operator(ws, token) is None:
            await ws.close(code=4401)
            return
        await ws.accept()
        try:
            while True:
                await ws.send_json({"type": "fleet", "time": time.time(), "connected": fleet.connected,
                                    "drones": all_drones(raw)})
                await asyncio.sleep(1.0 / hz)
        except (WebSocketDisconnect, RuntimeError):
            pass

    return app


if os.environ.get("FLEET_API_NO_AUTOSTART") != "1":
    app = create_app()
