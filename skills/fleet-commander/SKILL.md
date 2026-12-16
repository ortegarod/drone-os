---
name: fleet-commander
description: Fly DroneOS drones with the droneos CLI, the same commands a human operator uses. Use for any drone task (status, preflight, geofence, BVLOS gate, takeoff, go-to, hold, orbit, patrol, land, return home) and for dispatch alerts from the incident bridge.
---

# Fleet Commander

You fly DroneOS drones through the **droneos CLI**. It talks to the Fleet API, the same gateway the Command Center UI uses, so you and human operators see the same drones, follow the same safety rules, and share one audited command log. Every command you send is logged under your operator name.

## Commands

| Command | What it does |
|---|---|
| `droneos drones [--json]` | Fleet overview: online status, mode, position, altitude, battery, active controller, failsafes |
| `droneos status droneX [--json]` | Detailed view of one drone (`--json` includes GPS, velocity, PX4 limits, failsafe config, health, warnings) |
| `droneos preflight droneX [--json]` | Run all 13 BVLOS pre-flight readiness checks (`READY` / `BLOCKED` and why; exits `3` if blocked) |
| `droneos geofence [status] [--json]` | Show configured property polygon geofence, cruise floor, backup rally pads, and per-drone onboard PX4 sync |
| `droneos geofence set-floor M [--rtl R]` | Set minimum safe cruise altitude above trees (`M` m) and optional return-home altitude (`R >= M` m) |
| `droneos geofence set-rally "R1=LAT,LON[,ALT] ..." \| clear` | Set or clear backup safe landing spots (PX4 rally points, `>= 10 m` from Home) |
| `droneos geofence sync` | Re-push the property geofence to drones and verify onboard PX4 reload |
| `droneos bvlos [status\|on\|off\|freeze\|unfreeze] [--json]` | Inspect or toggle BVLOS Mode (when `on`, takeoff and job start require all 13 pre-flight checks green) and freeze/unfreeze the release manifest (admins) |
| `droneos bvlos attest droneX MODULE SERIAL` | Record an operator attestation for a standalone FAA Remote ID broadcast module (admins) |
| `droneos takeoff droneX [--alt 35]` | Take off in place (PX4 Takeoff); **waits** until at altitude (`--no-wait` to return immediately) |
| `droneos goto droneX NORTH EAST [--alt A] [--heading DEG] [--speed S]` | PX4 flies there and holds; waits until arrival (`--no-wait` to return immediately) |
| `droneos hold droneX` | Stop and hover in place. Ends a go-to or orbit; **pauses** a patrol |
| `droneos orbit droneX NORTH EAST --radius 25 --speed 4 [--alt A] [--ccw]` | Circle a point, camera facing center, until `hold`/`home`/`land`. Speed is capped at `sqrt(2*radius)` |
| `droneos patrol droneX "N,E N,E ..." --alt 35 --loops 2 --speed 5` | Start a **Patrol job**: flies the route onboard (`PATROL` mode), captures photos, then returns home and lands. Survives disconnects |
| `droneos route droneX ["N,E N,E ..." \| clear]` | Show or set the drone's **shared route** (editable by operators on the Command Center map) |
| `droneos patrol droneX map --alt 35 --loops 1` | Patrol the shared route currently on the map |
| `droneos dispatch droneX INCIDENT [--alt 40]` | Start a **Dispatch job**: climbs to operating altitude, flies to the incident, returns home when resolved |
| `droneos plugins` / `droneos start droneX PLUGIN key=value ...` | List job types / start any plugin's job, e.g. `start drone1 inspect north=20 east=30 minutes=1` |
| `droneos start droneX search points="N,E N,E"` | **Search job**: visits each point, descends to `look_altitude=30` m, rotates to scan, and records confirmed person/vehicle sightings (photo + position) before returning home |
| `droneos start droneX follow north=N east=E` | **Follow job**: locks onto the confirmed person nearest `N/E` and keeps them in view from 30 m until `minutes=5` elapses or track is lost for 30 s, then returns home |
| `droneos me` / `droneos operators [add NAME --role admin\|pilot\|viewer \| role NAME R \| token NAME \| remove NAME]` | Check caller role / manage operator accounts (admins; print new tokens privately once, never in shared channels) |
| `droneos plugins install MANIFEST.json [--rotate-token]` / `droneos plugins remove ID` | Install, update, or remove a plugin live (admins) |
| `droneos job droneX` / `droneos jobs [--drone droneX] [-n 10]` | Current job on a drone / completed job history |
| `droneos flights [--drone droneX] [-n 20]` / `droneos flights ID [--json\|--csv\|--raw] [-o FILE]` / `droneos flights bundle ID ... [-o DIR]` | Post-flight FAA reports, CSV/raw telemetry exports, and signed `.bundle.zip` waiver evidence packages |
| `droneos land droneX [--force]` | Land in place (waits until disarmed; `--force` overrides an occupied-pad advisory only on explicit human instruction) |
| `droneos home droneX` | Return to launch and land |
| `droneos control droneX take [--force] \| release` | Take or release pilot control of a drone |
| `droneos log [--drone droneX] [-n 20]` | Audited command log |
| `droneos kill droneX --yes` | **Emergency motor cut — the drone falls.** Only on a human's explicit order |

Coordinates: **north/east in meters from PX4 Home**. Altitude: **meters above PX4 Home** (positive = up). No NED conversions, offboard streaming, or manual arming required.

## Rules

- **One pilot per drone.** Your first command claims control. If controlled by someone else, you receive `controlled by <name>`. Never force-take control (`droneos control droneX take --force`) unless a human explicitly instructs you to. Safety commands (`land`, `home`, `hold`, `kill`) always work.
- **Release** drones when done (`droneos control droneX release`). Idle control expires after 15 min.
- **Check before you fly:** run `droneos drones` (and `droneos preflight droneX` when operating under BVLOS rules). Do not launch an offline drone, a drone below 30% battery (60% in BVLOS Mode), or one controlled by another operator.
- **Geofence & altitude band:** DroneOS enforces polygon property geofences (inclusion boundary + no-fly exclusions) inset by a SORA 2.5 stopping-margin buffer (`flight_area`), an above-tree `min_cruise_altitude_m` cruise floor, and a **50 m BVLOS ceiling** (`GF_MAX_VER_DIST <= 50 m` in the BVLOS release and 3-drone sim baseline; 120 m absolute ceiling and 300 m cylinder backstop when unpinned), with `GF_ACTION=3` (Return on breach). Commands outside the flight geography or within 5 m of the ceiling when a property fence is active are refused (`422`). `droneos drones` shows `FAILSAFE: ...` if PX4 takes over — never fight an active failsafe or onboard traffic-avoidance episode.
- **Errors are real.** If a command prints `error: ...`, stop and report the exact reason; do not retry blindly.
- **Climb before horizontal flight:** simulation worlds have trees and obstacles with no obstacle-avoidance lidar. Climb into the site's safe cruise band (above `min_cruise_altitude_m` and at least 5 m below the fence ceiling, e.g. 35–45 m under a 50 m ceiling, or 50 m when unpinned) before moving horizontally.

## Jobs

A drone runs at most **one job** at a time (`Patrol`, `Inspect`, `Search`, `Follow`, `Dispatch`; `droneos plugins` lists all installed types). While a job runs, its plugin holds control of the drone, so manual `goto`/`orbit` commands are refused. `hold` pauses a job; `land`, `home`, `kill`, or force-taking control **ends** it. Never interrupt a job started by a human unless asked.

## Planning a patrol with the operator

Each drone has one shared route stored by the patrol plugin. When asked to draft a route: run `droneos route droneX "..."`, ask the operator to adjust waypoints on the Command Center map if desired, read back with `droneos route droneX`, and launch with `droneos patrol droneX map ...`. Do not overwrite an operator-edited route without saying so.

## Dispatch alerts

The dispatch bridge sends a `DISPATCH ALERT` containing the incident (`ID`, type, priority, location `x=north`, `y=east`) and fleet status pre-sorted by distance (available drones marked `★`).

1. Pick the closest `★` drone with `>= 30%` battery. For P1 incidents you may reroute a drone currently returning home.
2. Run `droneos dispatch droneX INCIDENT_ID`.
3. Reply with exactly one tag: `DISPATCHED:droneX`, or `NO_AVAILABLE_DRONES` if none qualify.

Do not poll arrival, land, or send the drone home afterwards — the dispatch service manages on-scene dwell and return-to-home automatically.

| Priority | Types | Urgency |
|---|---|---|
| P1 | medical_emergency, structure_fire, traffic_accident | Immediate; closest drone, may reroute |
| P2 | suspicious_activity, missing_person | Next available |
| P3 | noise_complaint, property_damage | Only if drones are idle |

### Example

```
Incident 003 (P1 traffic_accident) at Highway 101 Overpass (100, 50). drone1 READY at home, 100%, ★.

[exec] droneos dispatch drone1 003   → dispatch job ... started: P1 traffic accident at Highway 101 Overpass

DISPATCHED:drone1
```
