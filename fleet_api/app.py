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
      FLEET_API_ADSB_API_KEY            optional adsb.lol feeder key (sent as api-auth)
"""

import asyncio
import calendar
import hashlib
import json
import math
import logging
import os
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

CONTROL_TIMEOUT = 15 * 60  # an idle hold expires after 15 minutes without commands
JOB_ORPHAN_S = 120          # a job whose drone has been landed this long, unended, is ended as failed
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
        snap = fleet.snapshot(name)
        if not snap or snap[0].get("home_position_valid") is False:
            return None
        return geomod.home_of(snap[0])

    def home_known(name):
        """PX4 has a valid Home and we have it. False when drone_core says home_position_valid is false
        (lat/lon can be a stale last fix then), or when there's no snapshot or position yet."""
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
        site, else null (PX4 keeps only its cylinder). hash = what /<drone>/geofence_status echoes."""
        f = fence.get()
        applies = bool(f) and fence.applies(fence_home(name))
        if applies:
            fa = f["flight_area"]
            body = {k: (fa[k] if k in fa else f[k]) for k in FENCE_WIRE_KEYS}
        else:
            body = None
        h = hashlib.sha256(json.dumps(body, sort_keys=True).encode()).hexdigest()[:12]
        return {"fence": body, "hash": h}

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
        threading.Thread(target=run_landing_guard, name="landing-guard", daemon=True).start()
        yield
        stop_watch.set()
        traffic.stop()
        if own_fleet:
            fleet.stop()

    app = FastAPI(title="DroneOS Fleet API", version="1.0", lifespan=lifespan)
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

    def on_state(name, state=None):
        """Stop an active job as soon as its drone enters a PX4 failsafe, off the rosbridge receive thread."""
        if state is None:
            snap = fleet.snapshot(name)
            state = snap[0] if snap else {}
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

    def drone_view(name):
        snap = fleet.snapshot(name)
        if snap is None:
            raise HTTPException(404, f"unknown drone {name}")
        state, online, home_z = snap
        view = fleetmod.summarize(name, state, online, home_z, control.holder(name))
        caps = getattr(fleet, "capabilities", None)
        view["capabilities"] = caps(name) if caps else None
        dets = getattr(fleet, "detections", None)
        # object detector, if one runs for this drone; objects get a ground position when the camera geometry is known
        view["detections"] = fleetmod.place_detections(dets(name), view) if dets else None
        view["job"] = (jobs.active(name) or {}).get("plugin")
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
        # Mirrors the PX4 geofence params set on the drones (GF_MAX_HOR_DIST / GF_MAX_VER_DIST);
        # max_speed_mps comes from the release manifest's MPC_XY_VEL_MAX pin.
        return {"geofence": {"radius_m": float(os.environ.get("FLEET_GEOFENCE_RADIUS_M", "300")),
                             "max_altitude_m": float(os.environ.get("FLEET_GEOFENCE_MAX_ALT_M", "120"))},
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
        # PX4 v1.15.4 silently drops a polygon that doesn't contain Home (or, in flight, the drone) and then
        # enforces no polygon at all (navigator/geofence.cpp _updateFence). So: change fences on the ground only,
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
            view["home_z"] = fleet.snapshot(name)[2]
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

    default_flights_dir = os.environ.get("FLEET_API_FLIGHTS") or (str(Path(log_path).parent / "flights") if log_path else "/var/lib/droneos/flights")
    flight_store = flightsmod.FlightStore(default_flights_dir)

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
    def traffic_drones():
        """Online drones with a valid GPS position: what the traffic engine checks against."""
        out = {}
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
            out[n] = {"lat": float(lat), "lon": float(lon), "alt_m": float(s.get("altitude") or 0.0),
                      "vn": float(s.get("velocity_x") or 0.0), "ve": float(s.get("velocity_y") or 0.0),
                      "vd": float(s.get("velocity_z") or 0.0), "armed": s.get("arming_state") == "ARMED",
                      "limits": {k: params.get(k) for k in trafficmod.DEFAULT_LIMITS if params.get(k) is not None}}
        return out

    # Modes where traffic must not be answered by switching the drone to Return: already returning or landing,
    # or a pilot flying it by hand (PX4's own NAV_TRAFF_AVOID still acts there).
    NO_TRAFFIC_ABORT = {"AUTO_RTL", "AUTO_LAND", "AUTO_PRECLAND", "AUTO_DESCEND", "TERMINATION", "MANUAL", "ALTCTL",
                        "POSCTL", "POSITION_SLOW", "ACRO", "STAB"}
    avoid_lock = threading.Lock()
    last_avoid = {}   # (drone, icao) -> monotonic time the fleet API aborted for it

    def traffic_abort(name, c):
        """NFR-003: a warning-tier conflict (DroneOS's own conflict test, or PX4 parity flag px4_acts) ends the
        drone's job and sends it home right away — or lands it if Return is refused — in any mode a job flies
        (OFFBOARD, PATROL, AUTO_LOITER goto, ORBIT...), so no plugin can steer it back into traffic. PX4 may also
        act on its own via NAV_TRAFF_AVOID (including receding traffic); drone_core does the same onboard."""
        snap = fleet.snapshot(name)
        if not snap or not snap[1] or snap[0].get("arming_state") != "ARMED":
            return
        mode = snap[0].get("nav_state") or "UNKNOWN"
        who = c.get("callsign") or c.get("icao")
        if jobs.active(name):
            stop_job(name, "traffic", f"traffic conflict: aircraft {who} {c['range_m']:.0f} m away")
        if mode in NO_TRAFFIC_ABORT:
            return
        base_args = {"icao": c.get("icao"), "callsign": c.get("callsign"), "range_m": c.get("range_m"),
                     "rel_alt_m": c.get("rel_alt_m"), "prev_mode": mode, "by": "fleet_api"}
        try:
            fleetmod.COMMANDS["return_home"](fleet, name, {})
            with avoid_lock:
                last_avoid[(name, c.get("icao"))] = time.monotonic()
            commands_log.write(operator="traffic", drone=name, command="traffic_avoidance_triggered",
                               args={**base_args, "action": "AUTO_RTL", "result": "accepted"},
                               ok=True, message=f"drone left {mode} for AUTO_RTL: aircraft {who}")
            return
        except Exception as rtl_err:
            try:
                fleetmod.COMMANDS["land"](fleet, name, {})
                with avoid_lock:
                    last_avoid[(name, c.get("icao"))] = time.monotonic()
                commands_log.write(
                    operator="traffic", drone=name, command="traffic_avoidance_triggered",
                    args={**base_args, "action": "LAND", "result": "accepted", "rtl_error": str(rtl_err)},
                    ok=True, message=f"drone left {mode} for LAND (return_home refused: {rtl_err}): aircraft {who}",
                )
                return
            except Exception as land_err:
                reason = f"RTL: {rtl_err}; LAND: {land_err}"
                commands_log.write(
                    operator="traffic", drone=name, command="traffic_avoidance_triggered",
                    args={**base_args, "action": "NONE", "result": "failed", "reason": reason},
                    ok=False, message=f"could not abort {mode} for aircraft {who}: {reason}",
                )
                commands_log.write(
                    operator="traffic", drone=name, command="traffic_avoidance_failed",
                    args={**base_args, "action": "NONE", "result": "failed", "reason": reason},
                    ok=False, message=f"ALERT: traffic avoidance failed on {name} for aircraft {who} ({reason}); pilot action required",
                )

    def traffic_alert(name, c):
        rel_alt = c.get("rel_alt_m")
        alt_part = f", {rel_alt:+.0f} m relative altitude" if rel_alt is not None else ", co-altitude (altitude unknown)"
        commands_log.write(operator="traffic", drone=name, command="traffic_alert",
                           args={k: c.get(k) for k in ("icao", "callsign", "tier", "px4_acts", "stale", "range_m",
                                                       "rel_alt_m", "ttc_s", "cpa_m", "closing_mps")},
                           ok=c["tier"] != "warning",
                           message=f"{c['tier']}: aircraft {c.get('callsign') or c['icao']} {c['range_m']:.0f} m away"
                                   + alt_part
                                   + (f", {c['ttc_s']:.0f} s to collision" if c.get("ttc_s") is not None else ""))
        if c["tier"] == "warning":
            traffic_abort(name, c)

    def traffic_avoidance(name, msg):
        res = str(msg.get("result") or "").strip().lower()
        act = str(msg.get("action") or "").strip()
        failed = res == "failed" or (bool(res) and res != "accepted") or act.upper() == "NONE"
        reason = str(msg.get("reason") or "").strip()
        who = msg.get("callsign") or msg.get("icao")
        if jobs.active(name):
            try:
                stop_msg = (
                    f"traffic avoidance failed ({reason or 'PX4 refused RTL/LAND'}): {who} {msg.get('range_m')} m away"
                    if failed else
                    f"traffic avoidance: {who} {msg.get('range_m')} m away; the drone left {msg.get('prev_mode') or 'its mission'} "
                    f"for {act or 'RTL'}"
                )
                stop_job(name, "px4", stop_msg, async_notify=True)
            except Exception:
                log.exception("stopping the job after traffic avoidance failed")
        if not failed:
            with avoid_lock:
                if time.monotonic() - last_avoid.get((name, msg.get("icao")), -1e9) < 15.0:
                    return   # the fleet API already sent it home/land for this aircraft and logged it: one avoidance, not two
        ev_args = {k: msg.get(k) for k in ("icao", "callsign", "range_m", "rel_alt_m", "prev_mode", "action")}
        if msg.get("result") is not None:
            ev_args["result"] = msg.get("result")
        if reason:
            ev_args["reason"] = reason
        if failed:
            detail = f": {reason}" if reason else ""
            commands_log.write(
                operator="px4", drone=name, command="traffic_avoidance_triggered", args=ev_args, ok=False,
                message=f"traffic avoidance failed from {msg.get('prev_mode') or 'its mode'} for aircraft {who}{detail}",
            )
            commands_log.write(
                operator="px4", drone=name, command="traffic_avoidance_failed", args=ev_args, ok=False,
                message=f"ALERT: onboard traffic avoidance failed from {msg.get('prev_mode') or 'its mode'} "
                        f"for aircraft {who}{detail}; pilot action required",
            )
            return
        commands_log.write(operator="px4", drone=name, command="traffic_avoidance_triggered",
                           args=ev_args,
                           ok=True, message=f"drone left {msg.get('prev_mode') or 'its mode'} for "
                                            f"{act or 'RTL'}: aircraft {who}")

    if traffic is None:
        traffic = trafficmod.TrafficService(traffic_drones, publish_fn=getattr(fleet, "publish_traffic", None),
                                            alert_fn=traffic_alert)
    if hasattr(fleet, "on_traffic_in"):
        fleet.on_traffic_in = traffic.on_traffic_in
    if hasattr(fleet, "on_traffic_avoidance"):
        fleet.on_traffic_avoidance = traffic_avoidance
    app.state.traffic = traffic

    # -- landing-zone guard + job cruise floor ----------------------------
    LZ_RADIUS_M = 8.0
    LZ_LOOK_S = 5.0               # pause this long at the vantage point to confirm the pad is clear
    LZ_APPROACH_MEMORY_S = 10.0   # confirmed occupants seen on the approach within this window count immediately
    LZ_ARRIVE_M = 2.5
    COMPASS_BEARINGS_DEG = (0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0)
    LZ_GROUPS = {"person": "person", "car": "vehicle", "truck": "vehicle", "bus": "vehicle", "motorcycle": "vehicle",
                 "bicycle": "person", "vehicle": "vehicle"}
    lz_state = {}           # name -> {"phase": "looking"|"diverting"|"holding"|"cleared"|"forced", ...}
    lz_failsafe_logged = set()
    lz_recent = {}          # name -> [{"id", "label", "north", "east", "seen_at"}]
    lz_approach_from = {}   # name -> (north, east) outside the pad cylinder on approach
    lz_reset_at = {}        # name -> unix time when operator / guard reset approach memory

    def _lz_clear_memory(name, now=None):
        lz_recent.pop(name, None)
        lz_reset_at[name] = time.time() if now is None else now

    def _agl_phrase(agl, floor):
        if agl is None:
            return ""
        return f"at {agl:.0f} m above the trees" if floor > 0 and agl >= floor else f"at {agl:.0f} m"

    def site_of(name):
        """(fence dict, [rally (n, e)]) in this drone's home frame, or (None, [])."""
        snap = fleet.snapshot(name)
        loc = fence._local(geomod.home_of(snap[0])) if snap else None
        return (loc[0], loc[3]) if loc else (None, [])

    def _track_age_s(t, dets, now):
        ls = t.get("last_seen")
        det_age = float((dets or {}).get("age") or 0.0) if isinstance(dets, dict) else 0.0
        if isinstance(ls, (int, float)) and not isinstance(ls, bool) and math.isfinite(float(ls)):
            ls_f = float(ls)
            return max(0.0, now - ls_f) if ls_f > 1e8 else max(0.0, ls_f) + det_age
        return det_age

    def _record_lz_tracks(name, dets, now):
        cutoff = max(now - LZ_APPROACH_MEMORY_S, lz_reset_at.get(name, 0.0))
        kept = [r for r in lz_recent.get(name, []) if r["seen_at"] >= cutoff]
        if dets is not None:
            for t in dets.get("tracks") or []:
                g = t.get("ground")
                label = str(t.get("label") or "")
                if not g or LZ_GROUPS.get(label) is None:
                    continue
                try:
                    gn, ge = float(g["north"]), float(g["east"])
                except (KeyError, TypeError, ValueError):
                    continue
                if not (math.isfinite(gn) and math.isfinite(ge)):
                    continue
                age = _track_age_s(t, dets, now)
                if age > LZ_APPROACH_MEMORY_S:
                    continue
                seen_at = now - age
                if seen_at < cutoff:
                    continue
                tid = t.get("id")
                kept = [
                    r for r in kept
                    if not ((tid is not None and r.get("id") == tid)
                            or (LZ_GROUPS.get(r["label"]) == LZ_GROUPS.get(label)
                                and math.hypot(r["north"] - gn, r["east"] - ge) <= 3.0))
                ]
                kept.append({"id": tid, "label": label, "north": gn, "east": ge, "seen_at": seen_at})
        if kept:
            lz_recent[name] = kept
        else:
            lz_recent.pop(name, None)

    def lz_occupants(name, spot, now=None):
        """Confirmed people / vehicles seen within LZ_RADIUS_M of spot (n, e) right now or in the last 10 s.
        None when there is no fresh detector output and no recent occupant, so 'not checked' is never 'clear'."""
        now = time.time() if now is None else now
        dets = getattr(fleet, "detections", lambda n: None)(name)
        _record_lz_tracks(name, dets, now)
        cutoff = max(now - LZ_APPROACH_MEMORY_S, lz_reset_at.get(name, 0.0))
        candidates = list(lz_recent.get(name, []))
        s_fn = getattr(fleet, "sightings", None)
        if callable(s_fn):
            for sg in s_fn(name, cutoff) or []:
                label = str(sg.get("label") or "")
                if LZ_GROUPS.get(label) is None:
                    continue
                try:
                    gn, ge = float(sg["north"]), float(sg["east"])
                    ls = float(sg.get("last_seen") or 0.0)
                except (KeyError, TypeError, ValueError):
                    continue
                if ls >= cutoff and not any(
                    LZ_GROUPS.get(c["label"]) == LZ_GROUPS.get(label) and math.hypot(c["north"] - gn, c["east"] - ge) <= 3.0
                    for c in candidates
                ):
                    candidates.append({"id": sg.get("id"), "label": label, "north": gn, "east": ge, "seen_at": ls})
        out = []
        for c in candidates:
            if c["seen_at"] < cutoff:
                continue
            d = math.hypot(c["north"] - spot[0], c["east"] - spot[1])
            if d <= LZ_RADIUS_M:
                out.append({"label": c["label"], "distance_m": round(d, 1), "track": c.get("id")})
        if out:
            return out
        return None if dets is None else []

    def lz_text(who):
        return ", ".join("%s %g m" % (o["label"], o["distance_m"]) for o in who)

    def lz_alert(name, spot, who, action):
        commands_log.write(operator="fleet-api", drone=name, command="landing_zone_occupied",
                           args={"spot": [round(spot[0], 1), round(spot[1], 1)], "occupants": who, "action": action}, ok=False,
                           message=f"landing zone occupied: {lz_text(who)} from the landing spot; {action}")

    def _auto_rtl_pad_spot(s, here, rallies):
        """Destination (n, e) when PX4 AUTO_RTL is descending onto Home or a rally point; else None.
        In PX4 v1.15.4 rtl_direct.cpp, LOITER_DOWN descends to RTL_DESCEND_ALT with a LOITER setpoint before
        LAND appears, while CLIMBING / MOVE_TO_LOITER stay excluded by vz > 0.1 and the pad cylinder check."""
        if not s.get("target_valid") or s.get("target_type") in (None, "", "IDLE", "TAKEOFF"):
            return None
        try:
            vz = float(s.get("velocity_z") or 0.0)
            tlat, tlon = float(s["target_lat"]), float(s["target_lon"])
        except (KeyError, TypeError, ValueError):
            return None
        if not (math.isfinite(vz) and vz > 0.1 and math.isfinite(tlat) and math.isfinite(tlon)):
            return None
        home = None if s.get("home_position_valid") is False else geomod.home_of(s)
        if home is None:
            return None
        target_ne = geomod.to_ne(home, tlat, tlon)
        for p in ((0.0, 0.0), *rallies):
            if (math.hypot(here[0] - p[0], here[1] - p[1]) <= geomod.PAD_RADIUS_M
                    and math.hypot(target_ne[0] - p[0], target_ne[1] - p[1]) <= geomod.PAD_RADIUS_M):
                return target_ne
        return None

    def _auto_rtl_landing_at_pad(s, here, rallies):
        return _auto_rtl_pad_spot(s, here, rallies) is not None

    def _standoff_candidates(name, s, here, spot, alt, cam, approach_from=None):
        """Valid (north, east, heading_deg) vantage points at alt / tan(pitch) from `spot`, starting with
        the side the drone came from and falling back to the 8 compass bearings."""
        try:
            pitch = abs(float(cam["pitch_deg"]))
        except (KeyError, TypeError, ValueError):
            return []
        if not math.isfinite(pitch) or pitch < 1.0 or pitch > 90.0:
            return []
        dist = 0.0 if pitch > 89.5 else alt / math.tan(math.radians(pitch))
        home = fence_home(name)
        if home is None or (fence.error and fence.would_apply(home)):
            return []
        loc = fence._local(home)
        exc_polys = loc[2] if loc else []

        pref_deg = None
        if approach_from is not None and math.hypot(approach_from[0] - spot[0], approach_from[1] - spot[1]) >= 1.0:
            pref_deg = math.degrees(math.atan2(approach_from[1] - spot[1], approach_from[0] - spot[0])) % 360.0
        elif math.hypot(here[0] - spot[0], here[1] - spot[1]) >= 1.0:
            pref_deg = math.degrees(math.atan2(here[1] - spot[1], here[0] - spot[0])) % 360.0
        else:
            try:
                vx, vy = float(s.get("velocity_x") or 0.0), float(s.get("velocity_y") or 0.0)
            except (TypeError, ValueError):
                vx = vy = 0.0
            if math.isfinite(vx) and math.isfinite(vy) and math.hypot(vx, vy) >= 0.5:
                pref_deg = math.degrees(math.atan2(-vy, -vx)) % 360.0
            elif s.get("compass_heading_valid") is not False and s.get("compass_heading") is not None:
                try:
                    hdg = float(s["compass_heading"])
                    if math.isfinite(hdg):
                        pref_deg = (hdg + 180.0) % 360.0
                except (TypeError, ValueError):
                    pass

        bearings = []
        if pref_deg is not None:
            bearings.append(pref_deg)
            compass = sorted(COMPASS_BEARINGS_DEG, key=lambda b: abs((b - pref_deg + 180.0) % 360.0 - 180.0))
        else:
            compass = list(COMPASS_BEARINGS_DEG)
        for b in compass:
            if all(abs((b - prev + 180.0) % 360.0 - 180.0) > 1.0 for prev in bearings):
                bearings.append(b)

        out = []
        for brg in bearings:
            rad = math.radians(brg)
            cand = (round(spot[0] + dist * math.cos(rad), 2), round(spot[1] + dist * math.sin(rad), 2))
            try:
                fence.check(home, points=[cand], path=[(here, cand), (cand, spot)], altitude=alt, current_alt=alt)
            except geomod.FenceError:
                continue
            if any(geomod.edge_distance(cand, x) < geomod.MARGIN_M for x in exc_polys):
                continue
            hdg_to_spot = (round(math.degrees(math.atan2(spot[1] - cand[1], spot[0] - cand[0])) % 360.0, 1)
                           if dist > 0.1 else 0.0)
            out.append((cand[0], cand[1], hdg_to_spot))
        return out

    def _frame_sees_spot(s, agl, dets, spot, since_t):
        if not isinstance(dets, dict):
            return False
        cam = dets.get("camera")
        if not isinstance(cam, dict):
            return False
        rec = dets.get("received")
        if isinstance(rec, (int, float)) and rec < since_t:
            return False
        p = dets.get("pose") if isinstance(dets.get("pose"), dict) else {}
        s_hdg = s.get("compass_heading") if s.get("compass_heading_valid") is not False else None
        alt = agl if agl is not None else p.get("alt")
        gpose = {
            "north": p.get("north", s.get("local_x")),
            "east": p.get("east", s.get("local_y")),
            "alt": alt,
            "heading_deg": p.get("heading_deg", s_hdg),
            "roll_deg": p.get("roll_deg", s.get("roll_deg")),
            "pitch_deg": p.get("pitch_deg", s.get("pitch_deg")),
        }
        return fleetmod.in_footprint(spot, cam, gpose)

    def _guard_still_in_control(s, here, st):
        """True while PX4 remains in the guard's AUTO_LOITER and heads to the guard's own target."""
        if in_failsafe_or_return(s):
            return False
        if s.get("nav_state") != "AUTO_LOITER":
            return False
        goal = st.get("goal")
        if goal is None:
            goal = st["rally"] if st.get("rally") is not None else st.get("spot")
        if st["phase"] == "looking" and st.get("step", "look") == "look" and goal is not None:
            if math.hypot(here[0] - goal[0], here[1] - goal[1]) > geomod.PAD_RADIUS_M:
                return False
        if "target_valid" in s:
            if not s.get("target_valid") or s.get("target_type") not in (None, "LOITER", "POSITION"):
                return False
            home = None if s.get("home_position_valid") is False else geomod.home_of(s)
            if goal is not None:
                if home is None:
                    return False
                try:
                    tne = geomod.to_ne(home, float(s["target_lat"]), float(s["target_lon"]))
                except (KeyError, TypeError, ValueError):
                    return False
                if math.hypot(tne[0] - goal[0], tne[1] - goal[1]) > LZ_RADIUS_M:
                    return False
        return True

    def _divert_or_hold(name, spot, here, agl, floor, rallies, who, tried, now):
        fleetmod.COMMANDS["hold"](fleet, name, {})
        tried = set(tried or ()) | {(round(spot[0], 1), round(spot[1], 1))}
        clear = [
            r for r in rallies
            if math.hypot(r[0] - spot[0], r[1] - spot[1]) > LZ_RADIUS_M
            and all(math.hypot(r[0] - tp[0], r[1] - tp[1]) > LZ_RADIUS_M for tp in tried)
            and not lz_occupants(name, r, now)
        ]
        _lz_clear_memory(name, now)
        where_agl = _agl_phrase(agl, floor)
        if clear:
            rally = min(clear, key=lambda r: math.hypot(r[0] - here[0], r[1] - here[1]))
            alt = max(floor, round(agl, 1))
            fleetmod.COMMANDS["goto"](fleet, name, {"north": rally[0], "east": rally[1], "altitude": alt})
            lz_state[name] = {
                "phase": "diverting", "spot": spot, "rally": rally, "goal": rally,
                "tried": tried, "approach_from": here, "t": now,
            }
            lz_alert(name, spot, who, f"holding {where_agl} and diverting to the backup spot N{rally[0]:.0f} E{rally[1]:.0f} at {alt:g} m")
        else:
            lz_state[name] = {"phase": "holding", "spot": spot, "rally": None, "tried": tried, "t": now}
            lz_alert(name, spot, who, f"holding {where_agl}: no clear backup spot, waiting for the pilot")

    def _start_spot_check(name, s, spot, here, agl, floor, rallies, *, rally, tried, approach_from, now, hold_first, log_pause):
        who = lz_occupants(name, spot, now)
        if who:
            _divert_or_hold(name, spot, here, agl, floor, rallies, who, tried, now)
            return
        if hold_first:
            fleetmod.COMMANDS["hold"](fleet, name, {})
        dets = getattr(fleet, "detections", lambda n: None)(name)
        cam = dets.get("camera") if isinstance(dets, dict) else None
        alt = max(floor, round(agl, 1))
        if isinstance(cam, dict):
            chosen = None
            for sn, se, hdg in _standoff_candidates(name, s, here, spot, alt, cam, approach_from):
                try:
                    fleetmod.COMMANDS["goto"](fleet, name, {"north": sn, "east": se, "altitude": alt, "heading": hdg})
                    chosen = (sn, se, hdg)
                    break
                except fleetmod.CommandError:
                    continue
            if chosen is None:
                fleetmod.COMMANDS["land"](fleet, name, {})
                lz_state[name] = {"phase": "cleared", "spot": spot, "rally": rally, "tried": tried, "t": now}
                commands_log.write(operator="fleet-api", drone=name, command="land",
                                   args={"landing_zone": "not_checked", "reason": "no_vantage_point"}, ok=False,
                                   message="landing zone NOT checked: no vantage point inside the fence")
                return
            sn, se, hdg = chosen
            standoff = (sn, se)
            lz_state[name] = {
                "phase": "looking", "step": "standoff", "spot": spot, "standoff": standoff, "goal": standoff,
                "alt": alt, "heading": hdg, "rally": rally, "tried": tried, "t": now,
                "saw_footprint": False, "look_agl": agl, "went_standoff": True,
            }
            if log_pause:
                commands_log.write(operator="fleet-api", drone=name, command="landing_zone_check",
                                   args={"agl_m": round(agl, 1), "standoff": [round(sn, 1), round(se, 1)], "heading_deg": hdg},
                                   ok=True, message=f"pausing {_agl_phrase(agl, floor)} to check the landing zone")
            return
        lz_state[name] = {
            "phase": "looking", "step": "look", "spot": spot, "standoff": None, "goal": here,
            "alt": alt, "heading": None, "rally": rally, "tried": tried, "t": now,
            "saw_footprint": False, "look_agl": agl, "went_standoff": False,
        }
        if log_pause:
            commands_log.write(operator="fleet-api", drone=name, command="landing_zone_check",
                               args={"agl_m": round(agl, 1)}, ok=True,
                               message=f"pausing {_agl_phrase(agl, floor)} to check the landing zone")

    def landing_guard_tick():
        """1 Hz: before descending below the cruise floor onto Home or a backup spot, fly to a standoff vantage
        point where the pitched-down camera actually sees the pad, confirm it is clear, then return over the pad
        and land — or hold and divert if occupied."""
        now = time.time()
        for name in fleet.names():
            snap = fleet.snapshot(name)
            if not snap or not snap[1]:
                continue
            s, _, home_z = snap
            f, rallies = site_of(name)
            floor = float((f or {}).get("min_cruise_altitude_m") or 0.0)
            st = lz_state.get(name)
            if s.get("arming_state") != "ARMED":
                lz_state.pop(name, None)
                lz_failsafe_logged.discard(name)
                lz_recent.pop(name, None)
                lz_approach_from.pop(name, None)
                lz_reset_at.pop(name, None)
                continue
            try:
                here = (float(s.get("local_x") or 0.0), float(s.get("local_y") or 0.0))
                agl = float(home_z) - float(s.get("local_z")) if home_z is not None and s.get("local_z") is not None else None
            except (TypeError, ValueError):
                continue
            _record_lz_tracks(name, getattr(fleet, "detections", lambda n: None)(name), now)
            if st is None and all(math.hypot(here[0] - p[0], here[1] - p[1]) > geomod.PAD_RADIUS_M for p in ((0.0, 0.0), *rallies)):
                lz_approach_from[name] = here
            if st and st["phase"] in ("diverting", "looking"):
                if not _guard_still_in_control(s, here, st):
                    lz_state.pop(name, None)
                    _lz_clear_memory(name, now)
                    st = None
                    commands_log.write(operator="fleet-api", drone=name, command="landing_zone_guard",
                                       args={"nav_state": s.get("nav_state")}, ok=True,
                                       message="landing-zone guard stood down: pilot/PX4 took over")
                    if not in_failsafe_or_return(s, include_return=False):
                        continue
            if st and st["phase"] == "forced":
                if s.get("nav_state") == "AUTO_LAND":
                    continue
                lz_state.pop(name, None)
                st = None
            if st and st["phase"] == "cleared":
                if s.get("nav_state") not in ("AUTO_LAND", "AUTO_LOITER", "AUTO_DESCEND", "AUTO_PRECLAND"):
                    lz_state.pop(name, None)
                    st = None
                elif s.get("nav_state") == "AUTO_LOITER":
                    continue
            if st and st["phase"] == "holding" and s.get("nav_state") != "AUTO_LOITER":
                lz_state.pop(name, None)
                st = None
            if st and st["phase"] == "diverting":
                who_r = lz_occupants(name, st["rally"], now)
                if who_r:
                    _divert_or_hold(name, st["rally"], here, agl, floor, rallies, who_r, st.get("tried"), now)
                    continue
                if math.hypot(here[0] - st["rally"][0], here[1] - st["rally"][1]) <= LZ_ARRIVE_M:
                    _start_spot_check(
                        name, s, st["rally"], here, agl, floor, rallies,
                        rally=st["rally"], tried=st.get("tried") or set(),
                        approach_from=st.get("approach_from"), now=now,
                        hold_first=False, log_pause=False,
                    )
                continue
            if st and st["phase"] == "looking":
                spot = st["spot"]
                who = lz_occupants(name, spot, now)
                if who:
                    _divert_or_hold(name, spot, here, agl, floor, rallies, who, st.get("tried"), now)
                    continue
                step = st.get("step", "look")
                if step == "standoff":
                    if math.hypot(here[0] - st["standoff"][0], here[1] - st["standoff"][1]) <= LZ_ARRIVE_M:
                        st["step"] = "look"
                        st["t"] = now
                        st["look_agl"] = agl
                        dets = getattr(fleet, "detections", lambda n: None)(name)
                        if _frame_sees_spot(s, agl, dets, spot, now - 1.0):
                            st["saw_footprint"] = True
                    continue
                if step == "return":
                    if math.hypot(here[0] - spot[0], here[1] - spot[1]) <= LZ_ARRIVE_M:
                        fleetmod.COMMANDS["land"](fleet, name, {})
                        if st.get("outcome") == "clear":
                            look_agl = st.get("look_agl") if st.get("look_agl") is not None else (agl or 0.0)
                            tree_note = " above the trees" if floor > 0 and look_agl >= floor else ""
                            commands_log.write(operator="fleet-api", drone=name, command="land",
                                               args={"landing_zone": "clear"}, ok=True,
                                               message=f"landing zone clear after a {LZ_LOOK_S:g} s look from {look_agl:.0f} m{tree_note}: landing")
                        else:
                            commands_log.write(operator="fleet-api", drone=name, command="land",
                                               args={"landing_zone": "not_checked"}, ok=False,
                                               message=st.get("not_checked_msg")
                                               or "landing zone NOT checked: landing spot never entered the camera footprint; landing anyway")
                        st["phase"] = "cleared"
                    continue
                dets = getattr(fleet, "detections", lambda n: None)(name)
                if (not st.get("went_standoff") and isinstance((dets or {}).get("camera"), dict)
                        and not _frame_sees_spot(s, agl, dets, spot, st["t"])):
                    _start_spot_check(
                        name, s, spot, here, agl, floor, rallies,
                        rally=st.get("rally"), tried=st.get("tried") or set(),
                        approach_from=lz_approach_from.get(name), now=now,
                        hold_first=False, log_pause=False,
                    )
                    continue
                if _frame_sees_spot(s, agl, dets, spot, st["t"]):
                    st["saw_footprint"] = True
                    st["look_agl"] = agl
                if now - st["t"] < LZ_LOOK_S:
                    continue
                outcome = "clear" if st.get("saw_footprint") else "not_checked"
                not_chk_msg = (
                    "landing zone NOT checked: no camera detections from this drone; landing anyway"
                    if dets is None else
                    "landing zone NOT checked: landing spot never entered the camera footprint; landing anyway"
                )
                if st.get("went_standoff") and math.hypot(here[0] - spot[0], here[1] - spot[1]) > LZ_ARRIVE_M:
                    fleetmod.COMMANDS["goto"](fleet, name, {"north": round(spot[0], 2), "east": round(spot[1], 2), "altitude": st["alt"]})
                    st["step"] = "return"
                    st["goal"] = spot
                    st["outcome"] = outcome
                    st["not_checked_msg"] = not_chk_msg
                    continue
                fleetmod.COMMANDS["land"](fleet, name, {})
                if outcome == "clear":
                    look_agl = st.get("look_agl") if st.get("look_agl") is not None else (agl or 0.0)
                    tree_note = " above the trees" if floor > 0 and look_agl >= floor else ""
                    commands_log.write(operator="fleet-api", drone=name, command="land", args={"landing_zone": "clear"}, ok=True,
                                       message=f"landing zone clear after a {LZ_LOOK_S:g} s look from {look_agl:.0f} m{tree_note}: landing")
                else:
                    commands_log.write(operator="fleet-api", drone=name, command="land", args={"landing_zone": "not_checked"}, ok=False,
                                       message=not_chk_msg)
                st["phase"] = "cleared"
                continue
            elif floor <= 0 or s.get("nav_state") not in ("AUTO_LAND", "AUTO_RTL", "AUTO_DESCEND"):
                continue
            elif in_failsafe_or_return(s, include_return=False) and (
                s.get("nav_state") in ("AUTO_LAND", "AUTO_DESCEND")
                or (_auto_rtl_landing_at_pad(s, here, rallies) and agl is not None and 1.0 < agl <= floor + 3.0)
            ):
                if name not in lz_failsafe_logged:
                    lz_failsafe_logged.add(name)
                    reasons = ", ".join(s.get("failsafe_reasons") or []) or "failsafe"
                    commands_log.write(operator="fleet-api", drone=name, command="landing_zone_check",
                                       args={"landing_zone": "not_checked", "reasons": list(s.get("failsafe_reasons") or [])},
                                       ok=False, message=f"landing zone NOT checked: PX4 failsafe landing ({reasons})")
                continue
            elif agl is None or s.get("nav_state") == "AUTO_DESCEND":
                continue
            elif s.get("nav_state") == "AUTO_RTL":
                spot = _auto_rtl_pad_spot(s, here, rallies)
                if spot is None or not (1.0 < agl <= floor + 3.0) or (st and st["phase"] == "holding"):
                    continue
            elif not (1.0 < agl <= floor + 3.0) or (st and st["phase"] == "holding"):
                continue
            else:
                spot = st["spot"] if (st and st.get("spot") is not None) else here
            who = lz_occupants(name, spot, now)
            if not who:
                if not st:
                    _start_spot_check(
                        name, s, spot, here, agl, floor, rallies,
                        rally=None, tried=set(), approach_from=lz_approach_from.get(name),
                        now=now, hold_first=True, log_pause=True,
                    )
                continue
            if st and st["phase"] in ("landing", "cleared") and agl <= 1.0:
                continue
            _divert_or_hold(name, spot, here, agl, floor, rallies, who, st.get("tried") if st else set(), now)

    gps_alerted = {}   # drone -> the GPS problems last announced (empty = healthy)
    GPS_FAILSAFES = ("global_position_invalid", "local_position_invalid", "local_position_accuracy_low")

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

    def run_landing_guard():
        while not stop_watch.wait(1.0):
            for tick in (landing_guard_tick, gps_alert_tick):
                try:
                    tick()
                except Exception:
                    log.exception("%s failed", tick.__name__)

    app.state.landing_guard_tick = landing_guard_tick
    app.state.lz_state = lz_state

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

    def preflight_for(name, op="fleet-api"):
        view, _ = drone_view(name)
        try:
            traffic.ensure_fresh(preflightmod.AIRSPACE_MAX_AGE_S)
        except Exception:
            log.exception("ADS-B refresh for the pre-flight check failed")
        caps = getattr(fleet, "capabilities", lambda n: None)(name) or {}
        g = get_geofence(op)
        return preflightmod.evaluate(name, view, caps, g["drones"].get(name), g["fence"], traffic.snapshot(),
                                     gate.manifest(), gate.state()["attestations"].get(name), flightsmod.resolve_git_sha())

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
            lz_state.pop(name, None)
            _lz_clear_memory(name)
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
                                   message="refused: plugins cannot override the landing-zone check")
                raise HTTPException(403, "plugins cannot override the landing-zone check")
            f, _ = site_of(name)
            if not forced_land and snap and f and float(f.get("min_cruise_altitude_m") or 0) > 0:
                here = (float(snap[0].get("local_x") or 0.0), float(snap[0].get("local_y") or 0.0))
                who = lz_occupants(name, here)
                if who:
                    if not plugin_op:
                        stop_job(name, op, "pilot: land (landing zone occupied)")
                        control.claim(name, op, force=True)
                    lz_state.pop(name, None)
                    await run_in_threadpool(fleetmod.COMMANDS["hold"], fleet, name, {})
                    _, rallies = site_of(name)
                    clear = [r for r in rallies if math.hypot(r[0] - here[0], r[1] - here[1]) > LZ_RADIUS_M
                             and not lz_occupants(name, r)]
                    snap_z = snap[2]
                    try:
                        agl = float(snap_z) - float(snap[0].get("local_z"))
                    except (TypeError, ValueError):
                        agl = None
                    floor_m = float(f.get("min_cruise_altitude_m") or 0)
                    where_agl = f" {_agl_phrase(agl, floor_m)}" if agl is not None else ""
                    if not clear:
                        _lz_clear_memory(name)
                        lz_alert(name, here, who, f"land refused: holding{where_agl}; no clear backup spot, waiting for the pilot")
                        raise HTTPException(409, "landing zone occupied: " + lz_text(who)
                                            + " from the landing spot; holding. No clear backup spot: wait until it's clear.")
                    rally = min(clear, key=lambda r: math.hypot(r[0] - here[0], r[1] - here[1]))
                    alt = max(floor_m, round(agl or 0.0, 1))
                    await run_in_threadpool(fleetmod.COMMANDS["goto"], fleet, name, {"north": rally[0], "east": rally[1], "altitude": alt})
                    _lz_clear_memory(name)
                    lz_state[name] = {
                        "phase": "diverting", "spot": here, "rally": rally, "goal": rally,
                        "tried": {(round(here[0], 1), round(here[1], 1))}, "approach_from": here, "t": time.time(),
                    }
                    msg = f"holding{where_agl or ' above the trees'} and diverting to the backup spot N{rally[0]:.0f} E{rally[1]:.0f} at {alt:g} m"
                    lz_alert(name, here, who, msg)
                    commands_log.write(operator=op, drone=name, command=command, args=args, ok=True,
                                       message=f"landing zone occupied: {msg}; it lands there once clear")
                    return {"drone": name, "command": command, "ok": True,
                            "message": f"landing zone occupied ({lz_text(who)}): {msg}; it lands there once clear"}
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
                    lx = float(st.get("local_x") if st.get("local_x") is not None else 0.0)
                    ly = float(st.get("local_y") if st.get("local_y") is not None else 0.0)
                    if not (math.isfinite(lx) and math.isfinite(ly)):
                        if fence.applies(eff_home):
                            raise geomod.FenceError("position unknown: cannot check geofence")
                        lx, ly = 0.0, 0.0
                    pts, legs, alt = geomod.command_shape(command, args, (lx, ly))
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
                    elif snap and snap[2] is not None and st.get("local_z") is not None:
                        try:
                            hz_f, lz_f = float(snap[2]), float(st["local_z"])
                            if math.isfinite(hz_f) and math.isfinite(lz_f):
                                curr_alt = round(hz_f - lz_f, 2)
                        except (TypeError, ValueError):
                            curr_alt = None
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
            here = (float(st0.get("local_x") or 0.0), float(st0.get("local_y") or 0.0))
            _lz_clear_memory(name)
            lz_state[name] = {"phase": "forced", "spot": here, "rally": None, "t": time.time()}
            message = "pilot forced landing: zone check overridden"
        else:
            lz_state.pop(name, None)
            _lz_clear_memory(name)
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
        if not token or who(token) is None:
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
        """The 10 BVLOS readiness checks for this drone, live. ready=false lists what fails."""
        return {**preflight_for(name, op), "bvlos_mode": gate.state()["enabled"]}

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
        rel_alt_m, heading_deg, speed_mps, vertical_rate_mps, callsign}; or absolute {lat, lon, alt_m, ...}."""
        try:
            ac = traffic.inject(body, traffic_drones())
        except (ValueError, TypeError) as e:
            raise HTTPException(422, str(e))
        commands_log.write(operator=op, drone=body.get("drone"), command="traffic_inject",
                           args={k: body.get(k) for k in ("north_m", "east_m", "rel_alt_m", "heading_deg", "speed_mps",
                                                          "vertical_rate_mps", "callsign")},
                           ok=True, message=f"simulated aircraft {ac['icao']} ({ac['callsign']}) added")
        traffic.tick()
        return {k: v for k, v in ac.items() if k not in ("lat", "lon")} | {"injected": True}

    @app.delete("/api/v1/traffic/inject")
    def clear_traffic(icao: str | None = None, op: str = Depends(admin)):
        n = traffic.clear_inject(icao)
        commands_log.write(operator=op, drone=None, command="traffic_clear", args={"icao": icao}, ok=True,
                           message=f"removed {n} simulated aircraft")
        traffic.tick()
        return {"removed": n}

    @app.websocket("/api/v1/traffic/stream")
    async def traffic_stream(ws: WebSocket, token: str = Query(""), hz: float = Query(1.0, gt=0, le=2)):
        """GET /api/v1/traffic pushed at hz. Alerts (caution/warning) also arrive on /api/v1/events
        as command "traffic_alert"."""
        if not token or who(token) is None:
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
        if not token or who(token) is None:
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
