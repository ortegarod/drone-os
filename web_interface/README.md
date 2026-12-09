# DroneOS Command Center (web interface)

The operator's web UI: monitor every drone on the map, plan and authorize missions, fly manually or via plugins, review recorded flights, and administer geofences, operators, and plugins. The browser talks **only to the fleet API**; it never touches ROS.

```
Browser ──HTTP + WebSocket──> frontend server (:3000) ──proxy /api/v1──> Fleet API (:8090) ──rosbridge──> drone_core
                                                                                   └── /api/v1/plugins/<id> → plugin services
                                         └── /camera → camera proxy (:8080) → web_video_server on the drone side
```

Only `:3000` listens on the network; everything behind it binds to `127.0.0.1`. Set `SIM_HOST` in `docker/vps/.env` (see `.env.example`). `dist/` is built on container start and isn't in git.

## Pieces
- `frontend/`: React 18 + TypeScript, built with Vite into `dist/` and served in production by `server.js` (Express), which also proxies `/api/v1` and `/camera`.
  - `src/api/fleet.ts`: login, HTTP commands (`/api/v1/...`), and one shared telemetry WebSocket (`/api/v1/telemetry`).
  - `src/command/`: the six Command Center screens (`FleetScreen`, `PlanScreen`, `PreflightScreen`, `FlyScreen`, `ReviewScreen`, `SettingsScreen`), shared `FleetMap`, `CameraView`, unified `alerts.tsx`, and `ActivityLog`.
  - `src/command/apps/`: mission plugin UIs. Built-in planners/overlays live here; external plugin UIs load dynamically via `external.ts` (see `docs/plugins.md`).
  - `src/command/PluginAdmin.tsx`, `OperatorAdmin.tsx`: plugin and operator management inside Settings (admins only).
  - `src/components/LoginGate.tsx`: operator login (fleet API key; skipped when auto-login is enabled for allowed peer addresses) and role context.
- No AI chat in the page: your AI agent talks to you on your own channel and flies through the same fleet API (`droneos` CLI).

Operator keys and the API itself are documented in `fleet_api/README.md`.

## Authentication and Camera Access
- **Camera session cookie (`/api/session`)**: `/camera` streams load via `<img>` and require a valid `HttpOnly`, `SameSite=Strict` session cookie backed by a server-side session map (`POST /api/session` with `Authorization: Bearer <token>`, cleared via `DELETE /api/session`). The UI creates this session automatically on login and page load with a stored key, and clears it on logout; `/camera` checks that the session's token is still present in `FLEET_API_TOKENS`.
- **`AUTO_LOGIN_OPERATOR`**: optional operator name in `FLEET_API_TOKENS` returned by `GET /api/auto-login` so local/trusted browsers sign in without pasting a key (unset or empty disables auto-login).
- **`AUTO_LOGIN_ALLOW_CIDRS`**: comma-separated IPv4/IPv6 CIDR allowlist matched against the TCP socket peer address for `GET /api/auto-login` (unset or empty defaults to loopback only, `127.0.0.0/8` and `::1`; forwarded headers are ignored).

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
npm run dev       # Vite dev server on :3000 (proxies /api/v1 -> :8090, /camera -> :8080)
npm run build     # builds dist/ with Vite
node server.js    # serves production dist/ on :3000 and proxies the APIs
```
On the VPS everything runs from `docker/vps/docker-compose.vps.yml` (`frontend` service): `docker restart frontend_node` rebuilds the bundle on start.

## Testing
Run the automated Playwright UI suite (requires **no simulator, no drones, and no real Fleet API** — Vite starts automatically and all `/api/v1` HTTP + WebSocket endpoints are mocked in-process):

```bash
cd web_interface/frontend
npm run test:server    # server auto-login CIDR and camera session tests (node:test)
npm run test:install   # one-time Chromium install
npm test
```

Covers clean rendering across all six screens (zero console errors), Fleet drone listing and rail/map inspector selection, Fly control/takeoff/hold/return-home/land requests + WebSocket state updates, 2-second hold Emergency Stop safety guard, Plan → Preflight check values → mission start, live WebSocket alerts + acknowledgement, Review replay + FAA CSV/bundle exports, and Settings geofence loading + `PUT /api/v1/geofence`.
