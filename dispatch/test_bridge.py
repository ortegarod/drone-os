"""Dispatch bridge: AI endpoint config, fleet credential check, control API Host check.

Each test runs the bridge's poll loop against one stub server that plays the dispatch
service, the fleet API and the AI endpoint, and records what reached it.
"""

import asyncio
import builtins
import importlib.util
import io
import json
import os
import time
from pathlib import Path

import aiohttp
import pytest
from aiohttp import web

BRIDGE_PY = Path(__file__).resolve().parent / "bridge.py"
INCIDENT = {"id": "7", "type": "fire", "priority": 1, "description": "smoke", "status": "new",
            "location": {"name": "Depot", "x": 10, "y": 20}}


class Stub:
    """Dispatch service + fleet API + AI endpoint on one port."""

    def __init__(self, role="viewer", ai_status=200):
        self.role, self.ai_status = role, ai_status
        self.ai_requests, self.polls, self.patches, self.me_calls = [], 0, [], 0
        self.incident = dict(INCIDENT)

    async def start(self):
        app = web.Application()
        app.router.add_get("/api/incidents/active", self.active)
        app.router.add_patch("/api/incidents/{id}", self.patch)
        app.router.add_get("/api/v1/me", self.me)
        app.router.add_get("/api/v1/drones", self.drones)
        app.router.add_post("/ai/v1/chat/completions", self.chat)
        app.router.add_post("/v1/chat/completions", self.chat)
        self.runner = web.AppRunner(app)
        await self.runner.setup()
        site = web.TCPSite(self.runner, "127.0.0.1", 0)
        await site.start()
        self.port = site._server.sockets[0].getsockname()[1]
        self.base = f"http://127.0.0.1:{self.port}"

    async def stop(self):
        await self.runner.cleanup()

    async def active(self, request):
        self.polls += 1
        return web.json_response([self.incident])

    async def patch(self, request):
        self.patches.append(await request.json())
        return web.json_response({"ok": True})

    async def me(self, request):
        self.me_calls += 1
        return web.json_response({"operator": "bridge", "role": self.role})

    async def drones(self, request):
        return web.json_response([])

    async def chat(self, request):
        self.ai_requests.append({"path": request.path, "headers": dict(request.headers),
                                 "body": await request.json()})
        if self.ai_status != 200:
            return web.json_response({"error": "echo of the request"}, status=self.ai_status)
        resp = web.StreamResponse(headers={"Content-Type": "text/event-stream"})
        await resp.prepare(request)
        chunk = {"choices": [{"delta": {"content": "DISPATCHED: drone1"}}]}
        await resp.write(f"data: {json.dumps(chunk)}\n\ndata: [DONE]\n\n".encode())
        await resp.write_eof()
        return resp


def load_bridge():
    spec = importlib.util.spec_from_file_location("bridge_under_test", BRIDGE_PY)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture
def env(tmp_path, monkeypatch):
    """Clean env: tmp HOME, real AI token file, no fleet client.json."""
    for k in list(os.environ):
        if k.startswith(("DISPATCH_", "DRONEOS_")) or "GATEWAY" in k:
            monkeypatch.delenv(k)
    home = tmp_path / "home"
    home.mkdir()
    monkeypatch.setenv("HOME", str(home))
    token = tmp_path / "ai_token"
    token.write_text("REAL\n")
    monkeypatch.setenv("DISPATCH_AI_TOKEN_FILE", str(token))
    monkeypatch.setenv("DISPATCH_AI_MODEL", "gateway/dispatcher")
    monkeypatch.setenv("DISPATCH_LOG", str(tmp_path / "dispatch.log"))
    monkeypatch.setenv("DISPATCH_POLL_INTERVAL", "1")
    monkeypatch.setenv("DRONEOS_TOKEN", "viewer-token")
    import droneos.client
    monkeypatch.setattr(droneos.client, "CONFIG_PATH", home / ".config/droneos/client.json")
    return {"home": home, "tmp": tmp_path, "mp": monkeypatch}


async def wait_for(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        await asyncio.sleep(0.05)
    return cond()


async def status_of(bridge_mod, bridge):
    """GET /api/bridge/status through the control API (with an accepted Host)."""
    runner = web.AppRunner(bridge_mod.create_control_api(bridge))
    await runner.setup()
    site = web.TCPSite(runner, "127.0.0.1", 0)
    await site.start()
    port = site._server.sockets[0].getsockname()[1]
    try:
        async with aiohttp.ClientSession() as s:
            async with s.get(f"http://127.0.0.1:{port}/api/bridge/status",
                             headers={"Host": f"127.0.0.1:{bridge_mod.BRIDGE_PORT}"}) as r:
                return r.status, await r.json()
    finally:
        await runner.cleanup()


def run_bridge(env, stub, ai_path="/ai/v1", until=None, settle=0.0, extra_env=None):
    """Start the stub, point the bridge at it, run the poll loop until `until(stub)` or timeout."""

    async def scenario():
        await stub.start()
        env["mp"].setenv("DISPATCH_API_URL", stub.base)
        env["mp"].setenv("DRONEOS_API", stub.base)
        if ai_path is not None:
            env["mp"].setenv("DISPATCH_AI_URL", stub.base + ai_path)
        for k, v in (extra_env or {}).items():
            env["mp"].setenv(k, v)
        mod = load_bridge()
        bridge = mod.DispatchBridge()
        loop_task = asyncio.create_task(bridge.poll_loop())
        try:
            if until:
                await wait_for(lambda: until(stub))
            await asyncio.sleep(settle)
            status = await status_of(mod, bridge)
        finally:
            bridge.stop()
            loop_task.cancel()
            for t in list(getattr(bridge, "active_tasks", ())):
                t.cancel()
            await asyncio.gather(loop_task, return_exceptions=True)
            await stub.stop()
        return mod, bridge, status

    return asyncio.run(scenario())


def got_ai_request(stub):
    return bool(stub.ai_requests)


# --- B1: the token comes from DISPATCH_AI_TOKEN_FILE only; nothing under HOME is read ---

def test_token_from_token_file_and_home_config_never_opened(env, monkeypatch):
    home = env["home"]
    decoy = home / ".config" / "ai-gateway" / "gateway.json"
    decoy.parent.mkdir(parents=True)
    decoy.write_text(json.dumps({"gateway": {"auth": {"token": "DECOY"}}}))

    opened = []
    real_open, real_io_open = builtins.open, io.open

    def spy(file, *a, **kw):
        opened.append(str(file))
        return real_open(file, *a, **kw)

    def io_spy(file, *a, **kw):
        opened.append(str(file))
        return real_io_open(file, *a, **kw)

    monkeypatch.setattr(builtins, "open", spy)
    monkeypatch.setattr(io, "open", io_spy)

    stub = Stub()
    run_bridge(env, stub, until=got_ai_request)

    assert not [p for p in opened if p.startswith(str(home))], opened
    assert len(stub.ai_requests) == 1
    assert stub.ai_requests[0]["headers"].get("Authorization") == "Bearer REAL"


# --- B2: URL, model and the optional session header come from DISPATCH_AI_* ---

def test_url_model_and_no_session_header_by_default(env):
    stub = Stub()
    run_bridge(env, stub, until=got_ai_request)
    assert len(stub.ai_requests) == 1
    req = stub.ai_requests[0]
    assert req["path"] == "/ai/v1/chat/completions"
    assert req["body"]["model"] == "gateway/dispatcher"
    assert "dispatch:7" not in req["headers"].values()


def test_session_header_when_configured(env):
    stub = Stub()
    run_bridge(env, stub, ai_path="/ai/v1/", until=got_ai_request,
               extra_env={"DISPATCH_AI_SESSION_HEADER": "X-Session-Key"})
    req = stub.ai_requests[0]
    assert req["path"] == "/ai/v1/chat/completions"
    assert req["headers"].get("X-Session-Key") == "dispatch:7"
    # The streamed answer still dispatches.
    assert {"status": "dispatched", "assigned_to": "drone1"} in stub.patches


# --- B3: no token file → paused with a reason, no request to the AI endpoint ---

def test_missing_token_file_pauses_with_reason(env):
    env["mp"].setenv("DISPATCH_AI_TOKEN_FILE", str(env["tmp"] / "nope"))
    stub = Stub()
    _, _, (code, st) = run_bridge(env, stub, settle=1.5)
    assert stub.ai_requests == []
    assert stub.polls == 0
    assert code == 200 and st["paused"] is True
    assert "DISPATCH_AI_TOKEN_FILE" in st["reason"]


def test_empty_token_file_allowed_without_auth_when_opted_in(env):
    (env["tmp"] / "ai_token").write_text("")
    stub = Stub()
    run_bridge(env, stub, until=got_ai_request, extra_env={"DISPATCH_AI_ALLOW_NO_TOKEN": "1"})
    assert len(stub.ai_requests) == 1
    assert "Authorization" not in stub.ai_requests[0]["headers"]


def test_missing_url_pauses_with_reason(env):
    stub = Stub()
    _, _, (_, st) = run_bridge(env, stub, ai_path=None, settle=1.5)
    assert stub.ai_requests == [] and stub.polls == 0
    assert st["paused"] is True and "DISPATCH_AI_URL" in st["reason"]


# --- B4: the fleet credential must be a viewer ---

def test_pilot_fleet_credential_refuses_to_poll(env):
    stub = Stub(role="pilot")
    _, _, (_, st) = run_bridge(env, stub, settle=1.5)
    assert stub.polls == 0 and stub.ai_requests == []
    assert stub.me_calls >= 1
    assert st["paused"] is True and "viewer" in st["reason"]
    assert st["fleet_role"] == "pilot" and st["fleet_operator"] == "bridge"


def test_viewer_fleet_credential_runs(env):
    stub = Stub(role="viewer")
    _, _, (_, st) = run_bridge(env, stub, until=got_ai_request)
    assert stub.polls >= 1 and len(stub.ai_requests) == 1
    assert st["paused"] is False and st["reason"] is None
    assert st["fleet_role"] == "viewer"
    assert st["model"] == "gateway/dispatcher"
    assert st["ai_url_host"] == f"127.0.0.1:{stub.port}"
    assert "REAL" not in json.dumps(st)


def test_unreachable_fleet_api_stays_paused(env):
    stub = Stub()
    _, _, (_, st) = run_bridge(env, stub, settle=1.5,
                               extra_env={"DRONEOS_API": "http://127.0.0.1:9"})
    assert stub.polls == 0 and stub.ai_requests == []
    assert st["paused"] is True and "/api/v1/me" in st["reason"]


# --- 401/403 from the AI endpoint: incident stays "new", body not logged ---

def test_ai_endpoint_401_leaves_incident_new(env):
    stub = Stub(ai_status=401)
    _, bridge, _ = run_bridge(env, stub, until=got_ai_request, settle=0.3)
    assert len(stub.ai_requests) == 1
    assert stub.patches == []
    logged = json.dumps(bridge.activity_log)
    assert "401" in logged and "echo of the request" not in logged
    assert "refused the token" in (bridge.reason or "")


def test_recheck_notices_a_credential_that_is_no_longer_a_viewer(env):
    stub = Stub(role="viewer")

    def until(s):
        if s.polls >= 1:
            s.role = "pilot"
        return s.me_calls >= 2

    _, _, (_, st) = run_bridge(env, stub, until=until, settle=0.3,
                               extra_env={"DISPATCH_RECHECK_INTERVAL": "0.3"})
    assert stub.me_calls >= 2
    assert st["paused"] is True and "viewer" in st["reason"]


# --- B5: control API only answers to its own Host ---

@pytest.mark.parametrize("host,code", [
    ("rebind.example:8082", 421),
    ("localhost:8082", 200),
    ("127.0.0.1:8082", 200),
])
def test_control_api_host_check(env, host, code):
    mod = load_bridge()

    async def scenario():
        bridge = mod.DispatchBridge()
        runner = web.AppRunner(mod.create_control_api(bridge))
        await runner.setup()
        site = web.TCPSite(runner, "127.0.0.1", 0)
        await site.start()
        port = site._server.sockets[0].getsockname()[1]
        try:
            async with aiohttp.ClientSession() as s:
                async with s.get(f"http://127.0.0.1:{port}/api/bridge/status", headers={"Host": host}) as r:
                    get_code = r.status
                async with s.post(f"http://127.0.0.1:{port}/api/bridge/pause", headers={"Host": host}) as r:
                    post_code = r.status
            return get_code, post_code, bridge.paused
        finally:
            await runner.cleanup()

    get_code, post_code, paused = asyncio.run(scenario())
    assert get_code == code and post_code == code
    assert paused is (code == 200)
