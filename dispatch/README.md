# Dispatch (demo plugin)

A small simulated 911 dispatch, kept as a demo of DroneOS jobs. It is the **Dispatch plugin**
(manifest `plugins/dispatch`): send a drone to an incident, it climbs to 50 m, flies there, and goes
home when the incident is resolved. Its UI (incident pins, Resolve) ships in `ui/job.js`.

- `dispatch_service.py` (:8081, localhost): makes up incidents and runs Dispatch jobs. Flies only
  through the fleet API, as operator `dispatch`.
- `bridge.py` (:8082, localhost): hands each new incident to an AI dispatcher behind an
  OpenAI-compatible chat endpoint (optionally one session per incident) with `dispatch-prompt.md`.
  The agent sends a drone with `droneos dispatch <drone> <incident>`.

Operators reach the service through the fleet API: `/api/v1/plugins/dispatch/<path>`.

## Incidents

Starts **paused, manual**: nothing happens until you ask.

| Method | Path (on the service) | |
|---|---|---|
| GET | `/api/incidents`, `/api/incidents/active` | all / not resolved |
| POST | `/api/dispatch/trigger` | make one incident now |
| POST | `/api/dispatch/mode` `{"mode": "auto"}` | auto: a new incident every so often (with `resume`) |
| POST | `/api/dispatch/pause`, `/api/dispatch/resume` | stop / start auto incidents |
| POST | `/api/dispatch/resolve/{id}` | resolve: the drone goes home, the job completes |
| POST | `/api/dispatch/clear` | drop all incidents |
| GET | `/api/dispatch/status` | paused, mode, counts |

Statuses: `new` → `dispatched` → `on_scene` → `resolved`.

Example: `curl -X POST -H "Authorization: Bearer <token>" http://127.0.0.1:8090/api/v1/plugins/dispatch/api/dispatch/trigger`

Bridge control (localhost only; any other `Host` gets 421): `GET /api/bridge/status`,
`POST /api/bridge/pause|resume`. Status reports `paused`, `reason`, `ai_url_host`, `model`,
`fleet_operator` and `fleet_role`, never a token.

## Bridge configuration

The bridge talks to any OpenAI-compatible chat endpoint (`POST <base>/chat/completions` with
`Authorization: Bearer`, `model` and `messages`, streamed). It holds exactly two credentials and
reads nothing else: no gateway config file, no other secrets.

| Variable | Default | Meaning |
|---|---|---|
| `DISPATCH_AI_URL` | (required) | Base URL of the endpoint, e.g. `http://127.0.0.1:<port>/v1` |
| `DISPATCH_AI_MODEL` | (required) | Model id, passed through as is (the agent that dispatches) |
| `DISPATCH_AI_TOKEN_FILE` | `/run/secrets/dispatch_ai_token` | File holding the one AI token |
| `DISPATCH_AI_ALLOW_NO_TOKEN` | unset | `1` = the endpoint needs no token |
| `DISPATCH_AI_SESSION_HEADER` | unset | Header that carries `dispatch:<incident>` so the endpoint keeps one session per incident |
| `DRONEOS_TOKEN_FILE` / `DRONEOS_API` | SDK defaults (`client.json`) | Fleet credential; **must be a viewer account** |
| `DISPATCH_LOG` | `~/.local/state/droneos/dispatch_bridge.log` | Trace log |

Until the AI URL, model and token file are set and the fleet credential is a viewer (checked with
`/api/v1/me`), the bridge polls nothing, sends nothing, and `/api/bridge/status` says why. It
re-checks every 30 s. The bridge only reads the fleet; drones are sent by the agent.

Setup:
1. `droneos operators add dispatch-bridge --role viewer`, and save its key (one line, mode 600) as
   `~/.config/droneos/dispatch_bridge_token`: the compose file's `dispatch_bridge_token` secret.
2. Write the AI endpoint's token (one line, mode 600) to `~/.config/droneos/dispatch_ai_token`: the
   `dispatch_ai_token` secret.
3. Set `DISPATCH_AI_URL` and `DISPATCH_AI_MODEL` in `docker/vps/.env` (and
   `DISPATCH_AI_SESSION_HEADER` if your endpoint keys sessions on a header).

Know what the token can do: on some AI gateways a token for the chat endpoint is equivalent to the
gateway owner's credential (it can run any agent with that gateway's tools). Keep the endpoint on
loopback, give the bridge nothing but that one token file, and if you need less, run a dedicated
gateway profile for dispatch with a restricted agent and tool set.

## Run

On the VPS: the `dispatch` and `bridge` services in `docker/vps/docker-compose.vps.yml`.
