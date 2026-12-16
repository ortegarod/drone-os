# Writing a DroneOS plugin

A plugin adds a **job**: something a drone does beyond being flown by hand. Patrol, Dispatch,
Inspect, Search and Follow are the first five (Inspect, Search and Follow are written with the plugin SDK). A drone does at most one job at a time. Design and rules:
[design/plugins.md](design/plugins.md).

The smallest complete example is **plugins/inspect** (survey an area or circle a point and take photos with the plugin SDK and a plain-JS UI). Copy its structure to start a new plugin.

## The pieces

```
plugins/<id>/
  droneos-plugin.json   manifest: the fleet API finds the plugin by this
  service.py            the plugin's service (Python with droneos.plugin, or any language: it's just HTTP)
  ui/job.js             optional: the plugin's screens in the Command Center
  (onboard part)        optional: a ROS 2 node / PX4 external mode on the drone (see patrol)
```

### 1. Manifest

```json
{
  "id": "inspect",
  "name": "Inspect",
  "version": "0.1.0",
  "description": "Circle a point and take photos.",
  "operator": "inspect",                    // the name it flies under (needs a fleet API token)
  "service_url": "http://127.0.0.1:8092",   // where the fleet API reaches the service
  "ui": "/ui/job.js"                        // path on the service, or "builtin:<id>", or omit
}
```

Two ways in, both live (no restart of anything):

- **Bundled:** a folder `$FLEET_API_PLUGINS/<id>/droneos-plugin.json` (the repo's `plugins/`). The fleet
  API notices new, changed or deleted folders within a second.
- **Installed:** send the manifest to the fleet API (`droneos plugins install droneos-plugin.json`, the
  **Settings** screen (`/settings`) "Install a plugin" panel, or `POST /api/v1/plugins`). Only admins (`FLEET_API_ADMINS`) can.
  The plugin's service can run anywhere the fleet API reaches. Same id again = update.

### 2. Service

In Python, write the job as one function with the plugin SDK (`pip install './sdk/python[plugin]'`):

```python
from droneos.plugin import Plugin, arg

plugin = Plugin("inspect")            # the manifest's id

@plugin.job(text=lambda a: f"circle N{a['north']:g} E{a['east']:g}")
def inspect(job, north: float, east: float,
            radius: float = arg(20.0, min=5, max=100),
            minutes: float = arg(2.0, min=0.2, max=30)):
    job.climb(40)                                   # take off, wait until it's up there
    job.drone.orbit(north, east, radius=radius)     # job.drone is a droneos.Drone
    for _ in range(int(minutes * 6)):
        job.photo()                                 # into the report, with where the drone was
        job.sleep(10)
    job.home()
    return f"{len(job.report['photos'])} photos"    # the job's summary

app = plugin.app                      # uvicorn service:app --host 127.0.0.1 --port 8092
```

What the SDK does for you:
- **Arguments** come from the function's signature. The annotation converts the value (`float`, `int`, `bool`, `str`, `list`,
  or your own function that raises ValueError, like search's `look_points`), `arg(default, min=, max=)` sets limits, no
  default = required, unknown keys are refused. A bad start gets 422 with every problem and the argument list, so
  `droneos start drone1 inspect north=30` tells you what's missing. `check=` takes rules across arguments
  (raise ValueError). `GET /args` describes them.
- **Ending the job:** return = completed (the return value is the summary); an exception = failed, and if the drone
  is still flying the SDK **sends it home** (a failed job never leaves a drone hovering with nobody flying it).
- **Operators stepping in** (land, return home, kill, take control): the job's next `job.*` call or command through
  `job.drone` raises `Stopped`, so the function unwinds wherever it is; waits (`job.sleep`, `job.wait_until`,
  `job.drone.goto(...)`) end at once. `Stopped` isn't an `Exception`, so `except Exception` doesn't swallow it. Use
  `try/finally` to tidy up; never catch it to keep flying.
- **The report:** `job.report` (a dict saved as `<reports>/<job id>/report.json`: id, drone, operator, started, ended,
  status, summary, args, photos, events + whatever you add, then `job.save()`), served at `/reports[?drone=]`, `/reports/{id}`
  and `/reports/{id}/photos/{n}.jpg`. Your `ui/job.js` (next to service.py) is served at `/ui/job.js`.
- **The rest of `job`:** `state()` (the drone's state), `status(text)` (the short text operators see), `event(text)`,
  `climb(alt)`, `home()`, `photo(**extra)`, `wait_until(pred, timeout)`, `clock()`, `fence()` (where it may fly, in its own north/east), and what the drone sees: `detections()`
  (right now), `on_sighting(fn)` (each object the detector confirms, while the job runs) and `sightings()` (all of them
  since the job started). Docstrings in [sdk/python/droneos/plugin.py](../sdk/python/droneos/plugin.py).
- **Config** from the environment: `<ID>_CONFIG` (json `{"api", "token"}`, default `~/.config/droneos/<id>_plugin.json`),
  `<ID>_REPORTS` (default `~/.local/state/droneos/<id>`), `CAMERA_URL`. Tests call `plugin.configure(client=fake, ...)`
  (see [plugins/inspect/test_service.py](../plugins/inspect/test_service.py)).

Each job runs in its own thread; several drones can run your job at once. Running jobs live in memory, so a
restart of your service ends them (the fleet API sends those drones home, below).

#### Without the SDK (any language)

The service answers three calls from the fleet API (they carry `X-DroneOS-Caller: fleet-api`):

| Call | When | Reply |
|---|---|---|
| `POST /jobs` `{"job": {"id", "drone", "operator"}, "args": {...}}` | someone starts the job | 200 `{"text": "short status", "links": {...}}`, or 4xx `{"detail": "why not"}` (the job is then marked failed) |
| `GET /jobs/{id}` | every 5 s while the job runs | 200 while you're running it; 404 if you don't know it (e.g. you restarted) |
| `POST /jobs/{id}/stopped` `{"reason"}` | an operator stepped in (land, return home, kill, took control) | 200; stop flying, keep your report |

**If the plugin stops answering** `GET /jobs/{id}` (down, erroring, or 404) for 15 s, the fleet API ends
the job as failed and sends the drone home. A blip shorter than that is ignored. Exception: a plugin
with an `onboard_mode` whose onboard part is flying the drone right now (e.g. Patrol): that finishes on
its own, so the fleet API only logs it. So keep the job's state somewhere that survives a restart if you
want a restart not to end your jobs.

While the job runs **the plugin holds the drone's control** under its operator name. It flies with
the normal fleet API commands (`POST /api/v1/drones/{name}/takeoff|goto|orbit|hold|return_home...`)
using its own token. When it's done it ends the job:

```
DELETE /api/v1/drones/{name}/job   {"id": "<job id>", "result": "completed"|"failed", "reason": "...", "links": {...}}
```

Anything else it serves (reports, photos, settings) is reachable by operators through the fleet API at
`/api/v1/plugins/<id>/<path>`; the plugin sees who's asking in `X-DroneOS-Operator`. Keep the service on
localhost: the fleet API is the only door.

Useful from the fleet API:
- `GET /api/v1/drones/{name}?raw=1`: state (position north/east from PX4 Home and altitude above it, `null` while Home is unknown; battery, mode, capabilities...).
  It also carries PX4's own configuration from its live parameters (`null` when PX4 doesn't report one):
  - `limits`: `gf_max_hor_dist`, `gf_max_ver_dist` (PX4's distance and height limits from Home; `0` = off), `mpc_xy_cruise`.
  - `battery.thresholds`: PX4's `low` / `crit` / `emergency` fractions; `battery.warning` is PX4's own verdict.
  - `px4_failsafes`: what PX4 does on `link_loss`, `rc_loss`, `low_battery`, `geofence` and `flight_time`, each as `{trigger, known, action, text, params}`.
  - `landed_state`: `UNKNOWN`, `ON_GROUND` (armed, not yet taken off), `AIRBORNE`, or `LANDED` (disarmed, or touched down before PX4's auto-disarm). `disarmed_in_air` and `last_disarm_reason` come with it.

  `GET /api/v1/config` has the release pins (`pinned`) and each drone's live limits (`live`). `fence()` / `fence_for()`
  use the tightest of the live limits, the pins and the fence. With none of them, the ceiling is DroneOS's own 120 m bound.
  The fleet API refuses heights above live `GF_MAX_VER_DIST` and points beyond live `GF_MAX_HOR_DIST`, never clamps them.
- WebSocket `/api/v1/events` (`Authorization: Bearer <token>`, optional `?drone=<name>`, or legacy `/api/v1/events?token=...&drone=<name>`): every command, job start/end and PX4 "finished" event as it happens.
- `GET /api/v1/drones/{name}/job`: the drone's current job.
- `GET /api/v1/geofence`: the property fence (inclusion/exclusion polygons in lat/lon, height limit) and which drones
  it applies to. Goto/orbit/patrol/takeoff outside it are refused with 422 and a reason; plan inside it.
- **What the drone sees** (its object detector): on the events socket, `"command": "detected"` arrives once per
  object and spot, when the fleet API has seen it in 3+ frames at the same place (one-frame false positives never
  get there). The event's `sighting` has `id`, `label` (person, car, truck, ...), `score`, `north`/`east` (m from
  home), `lat`/`lon`, `box` (in the frame that confirmed it) and `first_seen`/`last_seen`. The same object seen
  again later (track lost and found, drone turned away and back) within 8 m and 10 min is not a new event.
  `GET /api/v1/drones/{name}/sightings?since=<unix time>` lists them, for anything a dropped socket missed.
  **plugins/search** uses both. For where something is *right now* (following it), read `detections` in
  `GET /api/v1/drones/{name}` (objects with `ground` and `confirmed`, ~2 Hz): **plugins/follow** does.

### 3. UI (optional)

One plain ES module, no build step. React and helpers come from `window.DroneOS`:

```js
const { React, h, api, blobUrl } = window.DroneOS;
function Planner({ ctx }) { ... }             // shown on Plan when preparing a job
function Live({ ctx }) { ... }                // shown while the drone is running your job
function Report({ ctx, job }) { ... }         // shown in Review when opening a finished job
function overlay(ctx) { return [...] }        // shapes on the map while the drone is on your job (plain function)
function status(ctx) { return 'point 2/4' }   // short status (plain function)
export default { Planner, Live, Report, overlay, status };
```

`window.DroneOS` provides:
- `React` and `h` (`React.createElement`)
- `api(method, path, body)`: a fleet API call to `/api/v1<path>` (e.g. `api('GET', '/geofence')`, `api('GET', '/plugins/<id>/reports')`); rejects with an error carrying `status` when it fails
- `blobUrl(path)`: a binary response under your own `/plugins/<id>/` (such as report JPEGs) as a cached object URL
- `ui`: the command center's shared components
- `version` (`2`) and `sandboxed: true`

**Your UI runs sandboxed.** Each view (Planner, Live, and a hidden one that computes `overlay` and `status`) runs
in its own `<iframe sandbox="allow-scripts">`: an opaque origin with no cookies, no storage, no access to the
command center's page, and a Content-Security-Policy with `connect-src 'none'` (no `fetch`, WebSocket or
outside images; your own photos come through `blobUrl`). `window.DroneOS.api`, `blobUrl` and everything on `ctx`
are messages to the command center, which makes the call for you with the operator's session and only if your
plugin may make it:
- any method on your own `/plugins/<id>/...`;
- `GET /geofence`, `/config`, `/me`, `/drones`, `/drones/<drone>`, `/drones/<drone>/job`, `/jobs?plugin=<id>`;
- `POST /drones/<drone>/job` with `{"plugin": "<id>", ...}` (starting a job of your own type).

Anything else is answered `403` (`plugin <id> may not call ...`). The fleet API still checks the operator's role
on every call. There is no `DroneOS.command`: use `ctx.returnHome()`, or a call to your own service. Modals and
popups stay inside your panel. If your module fails to load or doesn't start within 5 s, the panel shows
"Plugin UI failed to load" with the reason; the job itself keeps running.

`ctx` has: `drone`, `d` (live state), `job` (current job or null), `home`, `busy`,
`run(label, fn)` (runs a call with a toast + log refresh), `api(method, path, body)` (fleet API),
`mission` (the drone's onboard mission progress), `map.pick(prompt)` (operator clicks a point → `{north, east}`),
`map.draw(shapes, handlers)` (what the open screen shows on the map), `returnHome()`.

Shapes (position as `north`/`east` meters from the drone's PX4 Home, or `lat`/`lon`):
`{type: 'circle', radius}`, `{type: 'line', points: [[n, e], ...], closed?, dashed?}`, `{type: 'marker', clickable?}`,
`{type: 'photo', n}` (a clickable photo spot), `{type: 'route', points, editable?, kind?: 'draft'|'active'}` (numbered points;
editable ones can be dragged and right-click removes a point). Each takes optional `id`, `color`, `label`.

Handlers: `onShape(shape, ev)` with `ev.kind` `'click'` or `'edit'` (`ev.points` = the edited route), and
`onClick({north, east})` + `clickHint` to listen for map clicks (e.g. "click to add points").
Also export `status(ctx)` for the short text in the job header and tab badge.

All five bundled plugin UIs are written this way:
- [plugins/patrol/ui/job.js](../plugins/patrol/ui/job.js) (editable route, live report, photo viewer)
- [plugins/inspect/ui/job.js](../plugins/inspect/ui/job.js) (survey/orbit planner)
- [plugins/search/ui/job.js](../plugins/search/ui/job.js) (multi-point object-detection scan)
- [plugins/follow/ui/job.js](../plugins/follow/ui/job.js) (person lock-on and tracking)
- [dispatch/ui/job.js](../dispatch/ui/job.js) (incident pins and resolution)

Plugins render plain HTML elements (`button`, `input`, `select`, `div`) using the Command Center's stylesheet classes (`.mn-block`, `.mn-title`, `.cc-sub`, `.cc-row`, `.cc-buttons`, `.cc-hint`, `.cc-warnline`, `.cc-pill`, `.cc-progress`, `.pr-grid`, `.pr-thumb`, `.pr-modal`, `button.go`, `button.warn`).
Start your job from the Planner with
`ctx.api('POST', '/drones/' + ctx.drone + '/job', {plugin: '<id>', args: {...}})`.

### 4. Run it

- **Installed plugins** get their own operator token from the install (printed once; the fleet API only
  keeps its hash). Put it in the plugin's config. `--rotate-token` issues a new one; removing the plugin
  (`droneos plugins remove <id>`) revokes it. Removal is refused while one of its jobs runs.
- **Bundled plugins** use a token from the fleet API tokens file (`fleet_api_tokens.json`), like any operator.
- Run the service however you like: a container next to the others ([docker/vps/docker-compose.vps.yml](../docker/vps/docker-compose.vps.yml),
  see `inspect_plugin`) or a plain process. The fleet API calls `service_url` from its own network.
- Open Command Centers pick the plugin up within 10 s (its UI too); a new version reloads the UI.

From the CLI/SDK any job can be started the same way: `POST /api/v1/drones/{name}/job {"plugin": "<id>", "args": {...}}`.

## Rules that keep it safe

- Fly only through the fleet API. No ROS from the cloud side.
- Derive altitude defaults and limits from the site's fence band (`Plugin.fence_for` / `altitude_band`: `[min_cruise_altitude_m, max_altitude_m - 5 m]`) and climb into that band before moving sideways (no obstacle sensors).
- Assume your service can die mid-job: if the drone must not depend on you, put that part onboard
  (patrol does: its PATROL mode finishes and returns home on its own).
- Hold pauses a job; land, return home, kill or a takeover end it. Don't fight it.
