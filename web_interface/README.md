# DroneOS Command Center (web interface)

The operator's web UI: monitor every drone on the map, plan and authorize missions, fly manually or via plugins, review recorded flights, and administer geofences, operators, and plugins. The browser talks **only to the fleet API**; it never touches ROS.

```
Browser ──HTTP + WebSocket──> frontend server (:3000) ──proxy /api/v1──> Fleet API (:8090) ──rosbridge──> drone_core
                                                                                   └── /api/v1/plugins/<id> → plugin services
                                         └── /camera → camera proxy (:8080) → web_video_server on the drone side
```

Only `:3000` listens on the network; everything behind it binds to `127.0.0.1`. Set `SIM_HOST` in `docker/vps/.env` (copy from [docker/vps/.env.example](../docker/vps/.env.example)). `dist/` is built on container start and isn't in git.

## Pieces
- `frontend/`: React 18 + TypeScript, built with Vite into `dist/` and served in production by `server.js` (Express), which also proxies `/api/v1` and `/camera`.
  - `src/api/fleet.ts`: login, HTTP commands (`/api/v1/...`), and one shared telemetry WebSocket (`/api/v1/telemetry`).
  - `src/command/`: the six Command Center screens (`FleetScreen`, `PlanScreen`, `PreflightScreen`, `FlyScreen`, `ReviewScreen`, `SettingsScreen`), shared `FleetMap`, `CameraView`, unified `alerts.tsx`, and `ActivityLog`.
  - `src/command/apps/`: mission plugin UIs. Built-in planners/overlays live here; plugin UIs load from their plugin and run in sandboxed frames via `sandbox.tsx` (see [docs/plugins.md](../docs/plugins.md)).
  - `src/plugin-runtime/`: the page inside each plugin frame (`/plugin-frame.html`, bundled with esbuild by `plugin-frame.mjs`; `vite build` writes it to `dist/plugin-frame/`).
  - `src/command/PluginAdmin.tsx`, `OperatorAdmin.tsx`: plugin and operator management inside Settings (admins only).
  - `src/components/LoginGate.tsx`: operator login (fleet API key; skipped when auto-login is enabled for allowed peer addresses) and role context.
- No AI chat in the page: your AI agent talks to you on your own channel and flies through the same fleet API (`droneos` CLI).

Operator keys and the API itself are documented in [fleet_api/README.md](../fleet_api/README.md).

## Authentication and Camera Access
- **`DRONEOS_WEB_ORIGINS`** (default `http://localhost:3000,http://127.0.0.1:3000`): comma-separated origins operators browse to, e.g. `http://cc.example.ts.net:3000,https://cc.example.ts.net`. Every request (pages, API, camera, WebSockets) whose `Host` isn't one of them gets `421` with the reason, which stops DNS-rebinding pages from reaching the server. Unsafe requests and WebSocket handshakes that rely on the session cookie must also carry one of these exact `Origin`s (else `403`). The Vite dev/preview `allowedHosts` come from the same list. Every response forbids framing (`X-Frame-Options: DENY`, `frame-ancestors 'none'`) and MIME sniffing.
- **`DRONEOS_WEB_BIND`** (default `0.0.0.0`): listen address of `server.js`.
- **The browser never holds a key.** Logging in posts the key once to `POST /api/session` (`Authorization: Bearer <key>`). The server checks it with the fleet API's `GET /api/v1/me` (tokens-file operators, accounts and plugin keys all work), keeps it server-side, and sets an `HttpOnly`, `SameSite=Strict` session cookie (`__Host-droneos_session` with `Secure` when the origin is `https://`). `GET /api/session` returns `{operator, role, expires_at}`; `DELETE /api/session` logs out.
- **Proxy.** With a session, `/api/v1/**` (HTTP and the telemetry/events WebSockets) is forwarded with the session's key in `Authorization` and `X-DroneOS-Client: command-center`; the browser's `Cookie`, `Authorization` and other `X-DroneOS-*` headers are dropped. A request that brings its own bearer key and no cookie (SDK, CLI) goes through unchanged. `/camera` needs a session whose key the fleet API still accepts (re-checked at most every 30 s; kept for up to 5 min while the fleet API is unreachable).
- **Plugin UIs** run in `<iframe sandbox="allow-scripts">` frames served from `/plugin-frame.html` (CSP: sandboxed, scripts only from this server, `connect-src 'none'`, framed only by the command center). They reach the fleet API only through the page, which allows a plugin its own `/plugins/<id>/...`, a few reads and starting its own jobs (`src/plugin-runtime/protocol.ts`), and names it in `X-DroneOS-UI-Plugin` (recorded in the command log). Only the frame's two runtime files are served with `Access-Control-Allow-Origin: *` (an opaque-origin frame needs CORS to load its module script); nothing under `/api` is.
- **Plugin pages** (`/api/v1/plugins/**` responses, e.g. a report opened in a tab) are served with `Content-Security-Policy: sandbox`, so they run with an opaque origin and no scripts, and they can't set cookies or CORS headers.
- **Sessions** end after `DRONEOS_WEB_SESSION_IDLE_S` (default 7200, 2 h) with no requests and no open telemetry socket, `DRONEOS_WEB_SESSION_MAX_S` (default 43200, 12 h) after login, on logout, and as soon as the fleet API rejects their key (revoked or rotated): the UI goes back to the key screen. **`DRONEOS_WEB_SESSIONS`**: optional file (written mode 600; holds hashed session ids and their keys) so sessions survive a web-server restart; the VPS compose sets it. Without it a restart sends operators back to the login screen (the drones aren't affected).
- **`AUTO_LOGIN_OPERATOR`**: optional pilot or viewer account that `POST /api/auto-login` logs in without a key screen. Its key is read from **`AUTO_LOGIN_KEY_FILE`** (default `/run/secrets/web_auto_login_key`; one key, nothing else), checked with the fleet API, and must belong to that operator. Admin accounts are refused (`403`): admins log in with their key. The response is `{operator, role}`, never the key. Unset or empty disables auto-login. The web server doesn't read `FLEET_API_TOKENS`.
- **`AUTO_LOGIN_ALLOW_CIDRS`**: comma-separated IPv4/IPv6 CIDR allowlist matched against the TCP socket peer address for `POST /api/auto-login` (unset or empty defaults to loopback only, `127.0.0.0/8` and `::1`; forwarded headers are ignored).
- **`FLEET_API_TARGET`** (default `http://127.0.0.1:8090`) and **`CAMERA_PROXY_TARGET`** (default `http://127.0.0.1:8080`): where the proxies go.

## Known limitations
- **rosbridge on the drone or sim host has no authentication.** Anyone who can reach its port (`9090`) on the network can command `drone_core` directly, bypassing the fleet API's operators and roles. Keep it reachable only from the command-center host (private network, firewall). The fleet API key is the only identity in the system; the web server's job is to make sure a browser can't be tricked into using it.
- A plugin frame can't make requests, but it could still send out what it was given (telemetry in `ctx`, its own data) by navigating its own frame to another site or over WebRTC, which CSP doesn't stop. The command center drops a frame that leaves its page, but only after the fact. A plugin never receives a key or the session cookie. Install only plugins you trust with the data they're shown.
- Cookies aren't scoped by port: other web services on the same host name (e.g. the dispatch service on `:8081`) receive the session cookie too. Serve the command center on its own host name if those services aren't trusted.
- With `DRONEOS_WEB_SESSIONS` set, the session file holds the logged-in operators' keys (mode 600, inside the frontend's state directory). Protect that directory like the tokens file.
- Behind a TLS proxy on the same host (e.g. `tailscale serve`), every browser's connection comes from loopback: set `AUTO_LOGIN_ALLOW_CIDRS` to an address no browser has, or leave `AUTO_LOGIN_OPERATOR` empty.
- HTTPS isn't required on a private network; serve the command center over HTTPS (e.g. `tailscale serve`) to get `Secure`, `__Host-` session cookies.

## Screens
- **Fleet (`/fleet`)**: fleet rail sorted by attention priority, full-bleed map, selected-drone health inspector, and activity log. Selecting a drone never takes control.
- **Plan (`/plan`)**: mission planner for Inspect, Patrol, Search, Follow, Dispatch, and installed plugins, with live geofence and altitude checks.
- **Preflight (`/plan/preflight`)**: BVLOS/readiness checklist grouped across aircraft, mission/area, safety/legal, and airspace, gating mission launch.
- **Fly (`/fly/:drone`)**: Split / Video / Map cockpit layouts, telemetry safety bar, manual flight tools, flight action bar, alert overlay, and 2-second hold Emergency Stop.
- **Review (`/review`)**: post-flight GPS track replay, scrubbable multi-lane timeline, compliance findings, FAA CSV export, and FAA `.zip` bundle download.
- **Settings (`/settings`, admins)**: property geofence editor, BVLOS gate & Remote ID attestation, operators/roles, plugins, and raw telemetry diagnostics.

## Develop
```bash
cd web_interface/frontend
npm install
npm run dev       # Vite dev server on :3000 (same login and proxies as server.js: /api/v1 -> :8090, /camera -> :8080)
npm run build     # builds dist/ with Vite
npm start         # = node server.js: serves production dist/ on :3000 and proxies the APIs
```
On the VPS everything runs from `docker/vps/docker-compose.vps.yml` (`frontend` service): `docker restart frontend_node` rebuilds the bundle on start.

## Testing
Run the automated Playwright UI suite (requires **no simulator, no drones, and no real Fleet API** — Vite starts automatically and all `/api/v1` HTTP + WebSocket endpoints are mocked in-process):

```bash
cd web_interface/frontend
npm run test:server    # Host/Origin guard, login, sessions, proxy and auto-login tests against server.js and Vite (node:test)
npm run test:install   # one-time Chromium install
npm test
```

Covers clean rendering across all six screens (zero console errors), Fleet drone listing and rail/map inspector selection, Fly control/takeoff/hold/return-home/land requests + WebSocket state updates, 2-second hold Emergency Stop safety guard, Plan → Preflight check values → mission start, live WebSocket alerts + acknowledgement, Review replay + FAA CSV/bundle exports, and Settings geofence loading + `PUT /api/v1/geofence`, login without a key in the browser, and plugin UIs in their sandbox (`tests/plugin-sandbox.spec.ts`: a hostile plugin, and the real patrol, inspect and dispatch UIs loaded from `plugins/` and `dispatch/`).
