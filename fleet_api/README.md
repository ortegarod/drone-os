# DroneOS Fleet API

The one door into the drones. The Command Center web UI, the `droneos` CLI, SDK scripts, job plugins, and AI agents all use this API, and it is the only ground component that talks to `drone_core` (over `rosbridge`).

```
Web UI ─┐
CLI ────┼──> Fleet API (:8090) ──rosbridge──> drone_core (sim host or companion computer)
SDK/AI ─┘
```

## What it does
- **Drones:** discovers every `/<name>/drone_state` topic, maintains the latest state, and marks a drone offline if its state goes quiet for 3 s.
- **Positions in operator terms:** meters north/east of PX4 Home and altitude in meters above it, taken from `drone_core` (`home: {lat, lon, alt_amsl, valid}` in each drone's state). Coordinates are `null` while Home is unknown, and `takeoff`/`goto`/`orbit`/`patrol` are refused then. `GET /api/v1/config` returns PX4's pinned release limits (`pinned` / `geofence`: `radius_m` = `GF_MAX_HOR_DIST`, `max_altitude_m` = `GF_MAX_VER_DIST`), `max_speed_mps`, and per-drone live PX4 values (`live`).
- **PX4's own configuration, live:** each drone view carries `limits` (`gf_max_hor_dist`, `gf_max_ver_dist`, `mpc_xy_cruise`), `battery.thresholds` (`BAT_LOW_THR` / `BAT_CRIT_THR` / `BAT_EMERGEN_THR`, fractions), and `px4_failsafes` (what PX4 will do on link loss, RC loss, low battery, fence breach, and flight time, built from live params; `known: false` when missing; all `null` when PX4 params are unreported). Altitudes above live `GF_MAX_VER_DIST` and points beyond live `GF_MAX_HOR_DIST` are refused, never clamped; 120 m above Home is DroneOS's absolute ceiling.
- **Landed state:** `landed_state` comes from PX4's land detector via `drone_core`: `UNKNOWN`, `ON_GROUND` (armed, not yet taken off), `AIRBORNE`, `LANDED` (disarmed, or touched down before auto-disarm). `landed_state_valid`, `disarmed_in_air` (latched until the next arm), and `last_disarm_reason` come with it.
- **One pilot per drone:** the first flight command claims control. Other operators receive `409` until control is released, taken over with `force`, or idle for 15 min. **Safety commands** (`land`, `return_home`, `kill`, `hold`, `patrol_pause`, `traffic_override`) work for any logged-in pilot/admin at any time.
- **Command log:** every command, refusal, and failure is appended to JSONL (`FLEET_API_LOG`, default `~/.local/state/droneos/fleet_api_log.jsonl`) with operator, drone, args, and result. Optional `X-DroneOS-Client` and `X-DroneOS-UI-Plugin` headers are recorded under `via` for audit only.
- **Operators and roles:** every token resolves to **admin** (everything, incl. geofences, BVLOS gate, operators, and plugins), **pilot** (fly, start/stop jobs, sync geofence), or **viewer** (read-only: drones, preflight, flights, log, telemetry). Two sources:
  - **accounts**, managed through the API by an admin (`droneos operators add NAME --role pilot`, or the **Settings** screen at `/settings`): token generated once, stored as SHA-256 (`FLEET_API_OPERATORS`, default `~/.local/state/droneos/fleet_api_operators.json`). Rotate with `droneos operators token NAME`; `remove` revokes the token and releases any held drones.
  - **tokens file** `{"<token>": "<operator>"}` (`FLEET_API_TOKENS`, default `~/.config/droneos/fleet_api_tokens.json`, mode `600`): bootstrap operators and bundled plugins. Operators listed in `FLEET_API_ADMINS` are admins; the rest are pilots.
  - **installed plugins** receive their own pilot token on installation.

## API (v1)
All endpoints except `/api/v1/health` require `Authorization: Bearer <token>` (also accepted on WebSocket handshakes; legacy `?token=<token>` query fallback is deprecated).

| Method | Path | Body / Params | Description |
|---|---|---|---|
| GET | `/api/v1/health` | | Connection status and discovered drone count |
| GET | `/api/v1/config` | | Pinned release limits (`pinned`), per-drone live PX4 limits (`live`), and `max_speed_mps` |
| GET | `/api/v1/me` | | Caller identity: `{"operator", "role"}` |
| GET/POST | `/api/v1/operators` | POST `{"name", "role"}` | Admins: list all operators / create account (returns token once) |
| PATCH/DELETE | `/api/v1/operators/{name}` | PATCH `{"role"}` | Admins: change account role / revoke account |
| POST | `/api/v1/operators/{name}/token` | | Admins: rotate an account's token |
| GET/PUT/DELETE | `/api/v1/geofence` | PUT fence JSON | View / set (admins, all drones grounded) / clear (admins) site polygon geofence, cruise floor, and rally points |
| POST | `/api/v1/geofence/sync` | | Re-push configured geofence and trigger onboard PX4 reload |
| GET | `/api/v1/drones` | | Fleet summary list (position, battery, GPS, health, controller, active job) |
| GET | `/api/v1/drones/{name}` | `?raw=true` | Single drone view (plus raw `DroneState` when `raw=true`) |
| GET | `/api/v1/drones/{name}/sightings` | `?since=<unix>` | Object-detector sightings confirmed in 3+ frames over the last 10 min |
| GET | `/api/v1/drones/{name}/preflight` | | Run all 13 BVLOS pre-flight checks (`ready`, `checks`, `failing`, `manifest`, `bvlos_mode`) |
| POST/DELETE | `/api/v1/drones/{name}/control` | POST `{"force": false}` | Claim or release pilot control of a drone |
| POST | `/api/v1/drones/{name}/takeoff` | `{"altitude": 10}` | Arm and climb in place (`2–120 m` above Home) |
| POST | `/api/v1/drones/{name}/goto` | `{"north": 20, "east": 0, "altitude"?: 15, "heading"?: 90, "speed"?: 5}` | Fly to N/E meters from Home (must be airborne) |
| POST | `/api/v1/drones/{name}/hold` | | Stop and hover in place (PX4 Hold; pauses active patrol) |
| POST | `/api/v1/drones/{name}/orbit` | `{"north": 20, "east": 0, "radius"?: 20, "speed"?: 3, "altitude"?: 20, "clockwise"?: true}` | Circle a point with nose facing center |
| POST | `/api/v1/drones/{name}/land` | `{"force"?: true}` | Land in place; refused with `409` if onboard check sees pad occupied (`force` overrides for human pilots) |
| GET/POST | `/api/v1/drones/{name}/landing_check` | POST `{"command": "land_now"\|"divert_to"\|"cancel_check", "pad_id"?}` | Read onboard `LZ_CHECK` status/pads or send a human-pilot override |
| POST | `/api/v1/drones/{name}/return_home` | | Return to launch (`AUTO_RTL`) and land |
| POST | `/api/v1/drones/{name}/arm` / `disarm` | | Arm or disarm motors |
| POST | `/api/v1/drones/{name}/kill` | | **Emergency stop**: PX4 force-disarm (motors stop immediately; drone falls if airborne; recoverable). `200` only after PX4 confirms `DISARMED` |
| POST | `/api/v1/drones/{name}/patrol` | `{"route": [[40,0],[40,30]], "altitude": 15, "loops": 2, "hold"?: 0, "radius"?: 2, "speed"?: 5}` | Low-level onboard `PATROL` route command (takes off if needed, flies route onboard, then RTL + land) |
| POST | `/api/v1/drones/{name}/patrol_pause` / `patrol_resume` | | Pause or resume an onboard `PATROL` mission |
| GET | `/api/v1/drones/{name}/patrol` | `?raw=true` | Onboard mission/patrol status from `drone_core` |
| POST | `/api/v1/drones/{name}/traffic_override` | | Human-pilot override clearing an active onboard traffic-avoidance lockout |
| GET/POST | `/api/v1/plugins` | POST manifest (`?rotate_token=true`) | List plugins / admins: install or update a plugin (see [docs/plugins.md](../docs/plugins.md)) |
| DELETE | `/api/v1/plugins/{id}` | | Admins: remove an installed plugin and revoke its token |
| any | `/api/v1/plugins/{id}/{path}` | | Authenticated proxy to a plugin's HTTP service (passes `X-DroneOS-Operator`) |
| GET/POST/PATCH/DELETE | `/api/v1/drones/{name}/job` | POST `{"plugin": "patrol", "args": {...}}` | Active job lifecycle: inspect, start (plugin claims control), update status/links, or finish/stop |
| GET | `/api/v1/jobs`, `/api/v1/jobs/active` | `?drone=&plugin=&limit=` | Completed job history and currently running jobs per drone |
| GET/POST | `/api/v1/bvlos` | POST `{"enabled": true}` | Read BVLOS gate status & manifest / admins: toggle BVLOS Mode |
| POST/DELETE | `/api/v1/bvlos/freeze` | | Admins: freeze running `fleet_api` + `drone_core` git SHAs into runtime waiver manifest / revert to bundled |
| POST/DELETE | `/api/v1/bvlos/remote_id/{name}` | POST `{"module", "serial"}` | Admins: record or clear standalone FAA Remote ID module attestation |
| GET | `/api/v1/traffic` | | Merged ADS-B / onboard / injected air-traffic snapshot, feed health, and per-drone DAA conflicts |
| POST/DELETE | `/api/v1/traffic/inject` | POST aircraft JSON / DELETE `?icao=` | Admins: inject or clear simulated aircraft for SITL/bench DAA drills |
| GET | `/api/v1/flights` | `?drone=&limit=50` | Recorded arm-to-disarm post-flight reports (default dir `~/.local/state/droneos/flights`) |
| GET | `/api/v1/flights/{id}` | `?download=1` | Full post-flight report JSON with time-series, findings, and version/ULog hashes |
| GET | `/api/v1/flights/{id}/csv` | | FAA-ready telemetry CSV export |
| GET | `/api/v1/flights/{id}/bundle.zip` | | Signed/hashed FAA waiver evidence `.zip` bundle (`SHA256SUMS`) |
| GET | `/api/v1/flights/{id}/raw` | | Raw `.jsonl` telemetry stream |
| GET | `/api/v1/log` | `?limit=100&drone=drone1` | Audited command log, newest first |
| WS | `/api/v1/telemetry` | `?hz=5&raw=true` | Pushes `{"type": "fleet", "connected", "drones": [...]}` (up to 10 Hz) |
| WS | `/api/v1/events` | `?drone=drone1` | Real-time stream of command-log, job, detection, and PX4 completion events |
| WS | `/api/v1/traffic/stream` | `?hz=1` | Pushes `{"type": "traffic", ...}` snapshots (up to 2 Hz) |

> **Note on Patrol:** Patrol is also packaged as plugin #1 (`plugins/patrol`), serving shared routes, reports, and photos under `/api/v1/plugins/patrol/routes`, `/drones/{name}/route`, `/reports`, `/reports/{id}/photos/{n}.jpg`, and `/drones/{name}/pause|resume`. It uses the low-level `/api/v1/drones/{name}/patrol` command above to fly onboard.

Commands return as soon as `drone_core` accepts them; watch `/api/v1/telemetry` or `/api/v1/events` for completion.

## Run
```bash
cd fleet_api && python3 -m venv .venv && .venv/bin/pip install -r requirements.txt pytest httpx
PYTHONPATH=../sdk/python .venv/bin/python -m pytest -q    # unit tests (fake fleet, no ROS needed)
ROSBRIDGE_HOST=127.0.0.1 .venv/bin/uvicorn app:app --host 127.0.0.1 --port 8090
```
On a VPS deployment, run the `fleet_api` service in [docker/vps/docker-compose.vps.yml](../docker/vps/docker-compose.vps.yml).

## Not yet
- No passwords or SSO: operators authenticate with a bearer token (Command Center login screen or `~/.config/droneos/client.json`). Dev setups on a private network can optionally enable `AUTO_LOGIN_OPERATOR` for a non-admin viewer/pilot account (see [web_interface/README.md](../web_interface/README.md)).
- Roles are fleet-wide (no per-drone ACLs yet).
