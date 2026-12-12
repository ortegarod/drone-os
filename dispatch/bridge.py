#!/usr/bin/env python3
"""
Dispatch Bridge — connects the CAD system to an AI dispatcher.

Polls for new incidents → sends each to an OpenAI-compatible chat endpoint (an AI gateway)
→ updates status. Has pause/resume control via REST API on :8082 (localhost).

It holds exactly two credentials, and stays paused with a reason until both are right:
- the AI token, read from one file (DISPATCH_AI_TOKEN_FILE);
- a fleet API credential that must belong to a viewer account (checked with /api/v1/me).
"""

import asyncio
import json
import os
import re
import time
import logging
from pathlib import Path
from urllib.parse import urlparse

import aiohttp
from aiohttp import web

# --- Dispatch logger (end-to-end tracing) ---
STATE_DIR = Path(os.environ.get("DRONEOS_STATE_DIR", "~/.local/state/droneos")).expanduser()
DISPATCH_LOG = os.environ.get("DISPATCH_LOG", str(STATE_DIR / "dispatch_bridge.log"))
dispatch_logger = logging.getLogger("dispatch_trace")
dispatch_logger.setLevel(logging.DEBUG)


def setup_logging():
    """Trace to DISPATCH_LOG (in the state dir by default) and to stderr."""
    Path(DISPATCH_LOG).expanduser().parent.mkdir(parents=True, exist_ok=True)
    fh = logging.FileHandler(Path(DISPATCH_LOG).expanduser(), mode='a')
    fh.setFormatter(logging.Formatter("%(asctime)s [%(levelname)s] %(message)s"))
    dispatch_logger.addHandler(fh)
    sh = logging.StreamHandler()
    sh.setFormatter(logging.Formatter("%(asctime)s [DISPATCH] %(message)s"))
    dispatch_logger.addHandler(sh)

# --- Prompt template (loaded from file, editable without code changes) ---
PROMPT_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dispatch-prompt.md")

def load_prompt_template():
    with open(PROMPT_FILE, "r") as f:
        return f.read()

# --- Config (all overridable via env vars) ---
DISPATCH_API = os.environ.get("DISPATCH_API_URL", "http://localhost:8081")
POLL_INTERVAL = float(os.environ.get("DISPATCH_POLL_INTERVAL", "2"))
BRIDGE_PORT = int(os.environ.get("DISPATCH_BRIDGE_PORT", "8082"))
# While paused for a reason (config, fleet credential), re-check this often.
RECHECK_INTERVAL = float(os.environ.get("DISPATCH_RECHECK_INTERVAL", "30"))
DEFAULT_AI_TOKEN_FILE = "/run/secrets/dispatch_ai_token"


def load_ai_config(env=None):
    """AI endpoint config from DISPATCH_AI_* only. Returns (config, None) or (None, reason)."""
    env = os.environ if env is None else env
    url = (env.get("DISPATCH_AI_URL") or "").strip().rstrip("/")
    if not url:
        return None, "DISPATCH_AI_URL is not set (the OpenAI-compatible base URL, e.g. http://127.0.0.1:<port>/v1)"
    model = (env.get("DISPATCH_AI_MODEL") or "").strip()
    if not model:
        return None, "DISPATCH_AI_MODEL is not set"
    token_file = (env.get("DISPATCH_AI_TOKEN_FILE") or "").strip() or DEFAULT_AI_TOKEN_FILE
    token = None
    try:
        token = Path(token_file).read_text().strip() or None
    except OSError:
        pass
    if not token and env.get("DISPATCH_AI_ALLOW_NO_TOKEN") != "1":
        return None, (f"no AI token: DISPATCH_AI_TOKEN_FILE ({token_file}) is missing or empty "
                      "(set DISPATCH_AI_ALLOW_NO_TOKEN=1 for an endpoint without auth)")
    return {
        "url": url,
        "model": model,
        "token": token,
        "session_header": (env.get("DISPATCH_AI_SESSION_HEADER") or "").strip() or None,
    }, None


def make_fleet_client():
    """Fleet API client: DRONEOS_TOKEN_FILE if set, else the SDK's own config (env, client.json)."""
    from droneos import Client, DroneError
    token_file = os.environ.get("DRONEOS_TOKEN_FILE")
    if token_file:
        try:
            token = Path(token_file).read_text().strip()
        except OSError:
            token = ""
        if not token:
            raise DroneError(f"DRONEOS_TOKEN_FILE ({token_file}) is missing or empty")
        return Client(api=(os.environ.get("DRONEOS_API") or "http://127.0.0.1:8090").rstrip("/"), key=token)
    return Client()


class DispatchBridge:
    def __init__(self):
        self.paused = False  # start active; POST /api/bridge/pause|resume (localhost)
        self.running = False
        self.seen_incidents = set()
        self.activity_log = []
        # Why the bridge can't run (config or fleet credential); None once ready.
        self.reason = "starting: checking config and fleet credential"
        self.ai = None
        self.fleet_client = None
        self.fleet_operator = None
        self.fleet_role = None
        self._next_check = 0.0

    def log(self, msg: str):
        entry = {"time": time.time(), "message": msg}
        self.activity_log.append(entry)
        if len(self.activity_log) > 50:
            self.activity_log = self.activity_log[-50:]
        print(f"[bridge] {msg}")

    def _block(self, reason: str):
        if reason != self.reason:
            self.log(f"AI DISPATCH PAUSED: {reason}")
            dispatch_logger.warning(f"bridge paused: {reason}")
        self.reason = reason
        return False

    async def check_ready(self) -> bool:
        """Load the AI config and confirm the fleet credential is a viewer. Sets self.reason."""
        from droneos import DroneError
        self._next_check = time.monotonic() + RECHECK_INTERVAL
        ai, reason = load_ai_config()
        if reason:
            return self._block(reason)
        try:
            client = make_fleet_client()
            me = await asyncio.to_thread(client.request, "GET", "/api/v1/me", None, 10)
        except DroneError as e:
            return self._block(f"fleet API /api/v1/me failed: {e}")
        except Exception as e:
            return self._block(f"fleet credential unusable: {e}")
        me = me if isinstance(me, dict) else {}
        self.fleet_operator, self.fleet_role = me.get("operator"), me.get("role")
        if self.fleet_role != "viewer":
            return self._block(
                f"fleet credential '{self.fleet_operator}' has role '{self.fleet_role}'; the bridge only "
                "polls with a viewer account (droneos operators add <name> --role viewer)")
        self.ai, self.fleet_client = ai, client
        if self.reason is not None:
            self.log(f"AI DISPATCH READY (model {ai['model']}, fleet operator {self.fleet_operator})")
        self.reason = None
        return True

    async def send_to_ai(self, message: str, incident_id: str = None, on_text=None) -> str | None:
        """Send a message to the AI via an OpenAI-compatible Chat Completions endpoint, streaming.

        If DISPATCH_AI_SESSION_HEADER is set, that header carries `dispatch:<incident>` so the
        endpoint can keep one session per incident. Calls on_text for real-time tag parsing.
        """
        ai = self.ai
        if not ai:
            return None
        url = f"{ai['url']}/chat/completions"

        headers = {"Content-Type": "application/json"}
        if ai["session_header"]:
            headers[ai["session_header"]] = f"dispatch:{incident_id}" if incident_id else "dispatch"
        if ai["token"]:
            headers["Authorization"] = f"Bearer {ai['token']}"

        body = {
            "model": ai["model"],
            "messages": [{"role": "user", "content": message}],
            "stream": bool(on_text),
        }

        try:
            async with aiohttp.ClientSession() as session:
                async with session.post(url, json=body, headers=headers, timeout=aiohttp.ClientTimeout(total=300)) as resp:
                    if resp.status in (401, 403):
                        # Status only: the body may echo request details.
                        self.log(f"AI endpoint refused the token (HTTP {resp.status})")
                        dispatch_logger.error(f"[{incident_id}] AI endpoint refused the token (HTTP {resp.status})")
                        # Stop sending incidents until the next check re-reads the token file
                        self._block(f"AI endpoint refused the token (HTTP {resp.status})")
                        self._next_check = time.monotonic() + RECHECK_INTERVAL
                        return None
                    if resp.status != 200:
                        error_text = await resp.text()
                        self.log(f"HTTP API error {resp.status}: {error_text[:200]}")
                        dispatch_logger.error(f"[{incident_id}] HTTP API error {resp.status}: {error_text[:200]}")
                        return None

                    if on_text:
                        accumulated = []
                        async for line in resp.content:
                            line = line.decode("utf-8").strip()
                            if not line.startswith("data: "):
                                continue
                            data_str = line[6:]
                            if data_str == "[DONE]":
                                break
                            try:
                                chunk = json.loads(data_str)
                                delta = (chunk.get("choices", [{}])[0].get("delta", {}).get("content", ""))
                                if delta:
                                    accumulated.append(delta)
                                    try:
                                        await on_text("".join(accumulated))
                                    except Exception as e:
                                        self.log(f"on_text callback error: {e}")
                            except json.JSONDecodeError:
                                continue
                        return "".join(accumulated) if accumulated else None
                    else:
                        result = await resp.json()
                        choices = result.get("choices", [])
                        if choices:
                            return choices[0].get("message", {}).get("content", "")
                        return None

        except Exception as e:
            self.log(f"AI endpoint error: {e}")
            dispatch_logger.error(f"[{incident_id}] AI endpoint error: {e}")
            return None

    async def get_active_incidents(self) -> list:
        try:
            async with aiohttp.ClientSession() as s:
                async with s.get(f"{DISPATCH_API}/api/incidents/active") as resp:
                    if resp.status == 200:
                        return await resp.json()
            return []
        except Exception:
            return []

    def get_fleet_state_sync(self, target_x=0, target_y=0) -> str:
        """All drones from the fleet API. Returns fleet status sorted by distance to target."""
        import math
        from droneos import DroneError, fleet

        # Get active incidents for cross-referencing
        incident_by_drone = {}
        try:
            import urllib.request
            with urllib.request.urlopen(f"{DISPATCH_API}/api/incidents/active", timeout=3) as resp:
                incidents = json.loads(resp.read())
                for inc in incidents:
                    if inc.get("assigned_to") and inc["status"] in ("dispatched", "on_scene", "returning"):
                        incident_by_drone[inc["assigned_to"]] = inc
        except Exception:
            pass

        try:
            all_drones = fleet(self.fleet_client)
        except DroneError as e:
            return f"  Fleet API unavailable: {e}"

        drones = []
        for d in all_drones:
            if not d["online"]:
                continue
            name = d["name"]
            armed = d["armed"]
            nav = (d["mode"] or "").upper()
            p = d["position"]
            x, y, alt = p["north"], p["east"], p["altitude"]
            bat_pct = d["battery"]["percent"]
            dist_target = math.sqrt((x - target_x)**2 + (y - target_y)**2)

            if "LAND" in nav:
                status, avail = "LANDING", "no"
            elif "RTL" in nav or "RETURN" in nav:
                status, avail = "RETURNING", "yes (reroutable)"
            elif "TAKEOFF" in nav:
                status, avail = "TAKEOFF", "no"
            elif armed and alt > 1.0:
                status, avail = "IN FLIGHT", "no"
            elif armed:
                status, avail = "ARMED", "no"
            else:
                status, avail = "READY", "yes"

            if bat_pct < 30:
                avail = "no (low battery)"
            if d.get("controller") and avail.startswith("yes") and status == "READY":
                avail = f"yes (controlled by {d['controller']})"

            mission_ctx = ""
            inc = incident_by_drone.get(name)
            if inc:
                loc = inc.get("location", {})
                mission_ctx = f" | mission: INC-{inc['id']} ({inc['status']}) at {loc.get('name', '?')} ({loc.get('x', '?')},{loc.get('y', '?')})"

            recommend = " ★ AVAILABLE" if avail.startswith("yes") else ""
            drones.append((dist_target, name,
                f"  {name}: {status} | pos=({x:.0f}, {y:.0f}) alt={alt:.0f}m | bat={bat_pct:.0f}% | dist_to_target={dist_target:.0f}m | available={avail}{mission_ctx}{recommend}"
            ))

        drones.sort(key=lambda d: d[0])

        if not drones:
            return "  No drones responding"

        lines = [d[2] for d in drones]

        available = [(dist, name) for dist, name, _ in drones if "AVAILABLE" in _]
        if available:
            best = available[0]
            lines.append(f"\n  → CLOSEST AVAILABLE: {best[1]} ({best[0]:.0f}m from target)")

        return "\n".join(lines)

    async def update_incident(self, incident_id: str, status: str, assigned_to: str = None):
        """Update incident status in the dispatch service."""
        try:
            data = {"status": status}
            if assigned_to:
                data["assigned_to"] = assigned_to
            async with aiohttp.ClientSession() as s:
                async with s.patch(f"{DISPATCH_API}/api/incidents/{incident_id}", json=data) as resp:
                    return resp.status == 200
        except Exception as e:
            self.log(f"Error updating incident {incident_id}: {e}")
            return False

    async def process_incident(self, incident: dict):
        """Send incident to AI, stream response, parse DISPATCHED tag, update incident."""
        inc_id = incident["id"]
        dispatch_logger.info(f"===== INCIDENT {inc_id} START =====")
        dispatch_logger.info(f"INCIDENT: id={inc_id} type={incident.get('type')} P{incident.get('priority')} location={incident.get('location')}")

        # Gather context
        target_x = incident['location']['x']
        target_y = incident['location']['y']
        dispatch_logger.info(f"[{inc_id}] Querying fleet status...")
        fleet_status = await asyncio.to_thread(self.get_fleet_state_sync, target_x, target_y)
        dispatch_logger.info(f"[{inc_id}] Fleet status:\n{fleet_status}")

        all_incidents = await self.get_active_incidents()
        incident_lines = []
        for inc in all_incidents:
            if inc["id"] == inc_id:
                continue
            status = inc.get("status", "unknown")
            assigned = inc.get("assigned_to", "")
            loc = inc.get("location", {})
            assign_str = f" — {assigned}" if assigned else ""
            incident_lines.append(
                f"  {inc['id']}: {inc['type']} P{inc['priority']} at {loc.get('name', '?')} "
                f"({loc.get('x', '?')}, {loc.get('y', '?')}) [{status}{assign_str}]"
            )
        active_ctx = "\n".join(incident_lines) if incident_lines else "  None"

        prompt_template = load_prompt_template()
        message = prompt_template.format(
            inc_id=inc_id,
            inc_type=incident['type'],
            priority=incident['priority'],
            description=incident['description'],
            location_name=incident['location']['name'],
            target_x=target_x,
            target_y=target_y,
            fleet_status=fleet_status,
            active_ctx=active_ctx,
        )

        # Stream response + parse DISPATCHED tag in real-time
        dispatched_drone = [None]

        async def on_streaming_text(accumulated_text: str):
            match = re.search(r'dispatched\s*:\s*(drone\d+)', accumulated_text.lower())
            if match and not dispatched_drone[0]:
                dispatched_drone[0] = match.group(1)
                dispatch_logger.info(f"[{inc_id}] DISPATCHED (streaming): {dispatched_drone[0]}")
                await self.update_incident(inc_id, "dispatched", dispatched_drone[0])

        dispatch_logger.info(f"[{inc_id}] Sending to AI (session=dispatch:{inc_id})...")
        dispatch_logger.debug(f"[{inc_id}] Full prompt:\n{message}")
        response = await self.send_to_ai(message, incident_id=inc_id, on_text=on_streaming_text)

        if response:
            dispatch_logger.info(f"[{inc_id}] AI response: {len(response)} chars")
            dispatch_logger.info(f"[{inc_id}] Full response:\n{response}")

            # Final pass if streaming missed it
            if not dispatched_drone[0]:
                match = re.search(r'dispatched\s*:\s*(drone\d+)', response.lower())
                if match:
                    dispatched_drone[0] = match.group(1)
                    await self.update_incident(inc_id, "dispatched", dispatched_drone[0])
                    dispatch_logger.info(f"[{inc_id}] DISPATCHED (final pass): {dispatched_drone[0]}")

            if dispatched_drone[0]:
                self.log(f"INC-{inc_id}: P{incident['priority']} {incident['type']} → {dispatched_drone[0]}")
            else:
                self.log(f"INC-{inc_id}: no drone assigned")
                dispatch_logger.warning(f"[{inc_id}] NO DRONE ASSIGNED")
        else:
            self.log(f"INC-{inc_id}: no AI response")
            dispatch_logger.error(f"[{inc_id}] NO AI RESPONSE")

        dispatch_logger.info(f"===== INCIDENT {inc_id} END =====")

    async def poll_loop(self):
        """Main loop: poll for new incidents and send to AI."""
        self.running = True
        self.active_tasks: set[asyncio.Task] = set()

        self.log("AI DISPATCH ONLINE")

        while self.running:
            # Re-checked while running too: a rotated token or a credential that is no longer a
            # viewer stops the polling within RECHECK_INTERVAL.
            if time.monotonic() >= self._next_check:
                await self.check_ready()
            if not self.paused and self.reason is None:
                incidents = await self.get_active_incidents()
                new_incidents = [
                    inc for inc in incidents
                    if inc["id"] not in self.seen_incidents and inc["status"] == "new"
                ]
                if new_incidents:
                    print(f"[bridge] Found {len(new_incidents)} new incident(s): {[i['id'] for i in new_incidents]}")

                for inc in new_incidents:
                    self.seen_incidents.add(inc["id"])
                    task = asyncio.create_task(self.process_incident(inc))
                    self.active_tasks.add(task)
                    def _on_done(t, iid=inc["id"]):
                        self.active_tasks.discard(t)
                        if t.exception():
                            print(f"[bridge] TASK ERROR for {iid}: {t.exception()}")
                    task.add_done_callback(_on_done)
            await asyncio.sleep(POLL_INTERVAL)

    def stop(self):
        self.running = False


# --- Control API on :8082 (localhost: stop/start AI dispatch, see what it did) ---
def create_control_api(bridge: DispatchBridge, port: int = BRIDGE_PORT) -> web.Application:
    # Only these Host values: a page on another site that rebinds its name to 127.0.0.1 gets 421.
    allowed_hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}

    @web.middleware
    async def host_check(request, handler):
        if request.headers.get("Host", "").lower() not in allowed_hosts:
            return web.json_response({"error": "misdirected request"}, status=421)
        return await handler(request)

    async def get_status(request):
        ai_url = (bridge.ai or {}).get("url") or (os.environ.get("DISPATCH_AI_URL") or "").strip()
        parsed = urlparse(ai_url) if ai_url else None
        ai_url_host = None
        if parsed and parsed.hostname:
            ai_url_host = parsed.hostname + (f":{parsed.port}" if parsed.port else "")
        reason = bridge.reason or ("paused from the control API" if bridge.paused else None)
        return web.json_response({
            "paused": bridge.paused or bridge.reason is not None,
            "reason": reason,
            "ai_url_host": ai_url_host,
            "model": (bridge.ai or {}).get("model") or (os.environ.get("DISPATCH_AI_MODEL") or None),
            "fleet_operator": bridge.fleet_operator,
            "fleet_role": bridge.fleet_role,
            "running": bridge.running,
            "seen_count": len(bridge.seen_incidents),
            "activity_log": bridge.activity_log[-20:],
        })

    async def post_pause(request):
        bridge.paused = True
        bridge.log("AI DISPATCH PAUSED")
        return web.json_response({"paused": True})

    async def post_resume(request):
        bridge.paused = False
        bridge.log("AI DISPATCH RESUMED")
        return web.json_response({"paused": bridge.reason is not None, "reason": bridge.reason})

    app = web.Application(middlewares=[host_check])
    app.router.add_get("/api/bridge/status", get_status)
    app.router.add_post("/api/bridge/pause", post_pause)
    app.router.add_post("/api/bridge/resume", post_resume)
    return app


async def main():
    setup_logging()
    bridge = DispatchBridge()

    app = create_control_api(bridge, BRIDGE_PORT)
    runner = web.AppRunner(app)
    await runner.setup()
    # Localhost only.
    site = web.TCPSite(runner, os.environ.get("DISPATCH_BRIDGE_BIND", "127.0.0.1"), BRIDGE_PORT)
    await site.start()
    print(f"[bridge] Control API running on :{BRIDGE_PORT}")

    try:
        await bridge.poll_loop()
    except KeyboardInterrupt:
        bridge.stop()
        await runner.cleanup()


if __name__ == "__main__":
    asyncio.run(main())
