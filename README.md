<p align="center">
  <a href="https://droneos.dev">
    <picture>
      <source media="(prefers-color-scheme: dark)" srcset="docs/public/brand/droneos-wordmark-dark.svg">
      <source media="(prefers-color-scheme: light)" srcset="docs/public/brand/droneos-wordmark-light.svg">
      <img alt="DroneOS" src="docs/public/brand/droneos-wordmark-light.svg" width="231" height="64">
    </picture>
  </a>
</p>

<h1 align="center">DroneOS</h1>

<p align="center">
  Open-source software platform for autonomous drone fleets, built on ROS 2 Humble and stock PX4 Autopilot <code>v1.18.0</code>.
</p>

<p align="center">
  <a href="https://droneos.dev"><strong>Website</strong></a> ·
  <a href="https://docs.droneos.dev"><strong>Documentation</strong></a> ·
  <a href="#quick-start-simulation"><strong>Quick Start</strong></a> ·
  <a href="CHANGELOG.md"><strong>Changelog</strong></a>
</p>

## Current Status

- **Built and verified in stock PX4 `v1.18.0` simulation today:**
  - **1-drone and 3-drone Gazebo Harmonic SITL** ([Quick Start](#quick-start-simulation) and [config/sim/README.md](config/sim/README.md))
  - **Fleet API** ([fleet_api/](fleet_api/README.md)) — operator authentication and roles (`admin`, `pilot`, `viewer`), single-pilot control lock, audited command log, and live WebSocket telemetry
  - **Command Center** ([web_interface/](web_interface/README.md)) — 6-screen React/Vite operator UI (`Fleet`, `Plan`, `Preflight`, `Fly`, `Review`, `Settings`)
  - **Python SDK & CLI** (`droneos`, [sdk/python/](sdk/python/README.md)) — script or fly drones through the Fleet API
  - **5 job plugins** ([plugins/](plugins/), [dispatch/](dispatch/README.md), [docs/plugins.md](docs/plugins.md)) — `Patrol`, `Inspect`, `Search`, `Follow`, and `Dispatch`, plus live plugin installation
  - **BVLOS safety stack** — lost-link RTL, GPS polygon geofence with SORA 2.5 stopping-margin inset and backup rally pads (`geofence_loader`), cooperative ADS-B traffic detect-and-avoid (`traffic_bridge` + `drone_core`), onboard camera landing-zone occupancy check (`drone_landing` + `object_detector`), companion telemetry spooler (`flight_spooler`), 13-check pre-flight gate, and FAA-exportable flight reports and evidence bundles
- **Pending before cutting the first official release:**
  - **Real Holybro X500 hardware flight validation** (Pixhawk + companion computer bench and flight test campaign).

## What It Does

DroneOS provides the onboard and ground software layer between operators, autonomous jobs, and PX4. Instead of publishing raw DDS topics, you get:

- **C++ onboard SDK** ([src/drone_core/](src/drone_core/README.md)) — high-level PX4 flight control, safety guards, and onboard traffic avoidance as ROS 2 services
- **Fleet API** ([fleet_api/](fleet_api/README.md)) — the single gateway to the fleet: operator login, one pilot per drone, geofence checks, pre-flight readiness, command log, and live telemetry
- **Python client + CLI** (`droneos`, [sdk/python/](sdk/python/README.md)) — script or fly drones through the Fleet API; AI agents use the exact same CLI
- **Command Center** ([web_interface/](web_interface/README.md)) — 6-screen web ground station built on the Fleet API
- **Jobs as plugins** ([plugins/](plugins/), [docs/plugins.md](docs/plugins.md)) — autonomous missions beyond manual flight: **Patrol**, **Inspect**, **Search**, **Follow**, and **Dispatch** (demo); install custom plugins live while the stack runs

## Quick Start (Simulation)

This takes you from a fresh clone on **Ubuntu 22.04+** to flying a simulated drone with the `droneos` CLI and opening the **Command Center** on a single machine (no physical drone hardware required).

### 1. Prerequisites & Clone

Install Docker (with Compose v2) and Python 3.10+ (`python3-venv`), clone stock PX4 `v1.18.0` and DroneOS, install PX4's Ubuntu simulation dependencies (Gazebo Harmonic + build toolchain), and create the local DroneOS config/state directories **before** starting Docker so bind-mounted host folders are owned by your user rather than `root`:

```bash
# Clone stock PX4 Autopilot v1.18.0 (sim scripts default PX4_DIR to ~/PX4-Autopilot-1.18)
git clone --recursive -b v1.18.0 https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot-1.18
bash ~/PX4-Autopilot-1.18/Tools/setup/ubuntu.sh

# Clone DroneOS with px4-ros2-interface-lib (release/1.18) and Micro-XRCE-DDS-Agent (v2.4.2) submodules
git clone --recurse-submodules https://github.com/ortegarod/drone-os.git

# Create host config and state directories before Docker mounts them
mkdir -p ~/.config/droneos ~/.local/state/droneos
```

*(If `ubuntu.sh` updated your user groups, log out and back in once before building PX4.)*

### 2. Start DroneOS First

Start the DroneOS containers **before** launching PX4 SITL:

```bash
cd drone-os
docker compose -f docker/dev/docker-compose.dev.yml up -d --build micro_agent drone_core rosbridge frontend
```

Why DroneOS starts first:
- **`micro_agent`** must listen on UDP `8888` before stock PX4 `v1.18.0` SITL starts (before its first DDS session, PX4 `v1.18.0` has an upstream `px4_close(0)` reset bug in POSIX SITL if no agent is listening).
- **`drone_core`** compiles `px4_msgs`, `drone_interfaces`, and `drone_core` on first run (~3–5 min), then launches the `drone1` control node.
- **`rosbridge`** automatically waits for `drone_core`'s workspace build to finish before opening WebSocket port `9090`.
- **`frontend`** builds `web_interface/frontend/dist` if missing and serves the Command Center at `http://localhost:3000`.

### 3. Verify `drone_core`

Watch the initial workspace build and service registration:

```bash
docker logs -f drone_core_node
```

Wait until you see `/drone1/arm`, `/drone1/takeoff_to`, `/drone1/goto_location`, `/drone1/set_position`, etc. registered, then press `Ctrl+C` to exit log follow.

### 4. Start PX4 SITL

In a second terminal, build and start stock PX4 `v1.18.0` with Gazebo Harmonic (`PX4_PARAM_UXRCE_DDS_PTCFG=1` configures PX4's `uxrce_dds_client` for localhost-only `127.0.0.1` Fast DDS discovery, matching `config/dds/fastdds_localhost.xml`):

```bash
cd ~/PX4-Autopilot-1.18
PX4_PARAM_UXRCE_DDS_PTCFG=1 HEADLESS=1 make px4_sitl gz_x500
```

Wait for `Ready for takeoff!` in the PX4 terminal.

### 5. Start Fleet API, Fly & Open Command Center

Back in your `drone-os` terminal, generate an operator token, install the Fleet API and Python SDK/CLI inside `fleet_api/.venv` (avoids PEP 668 `externally-managed-environment` errors on Ubuntu 24.04), start `fleet_api`, and fly:

```bash
KEY=$(python3 -c 'import secrets; print(secrets.token_urlsafe(24))')
echo "{\"$KEY\": \"me\"}" > ~/.config/droneos/fleet_api_tokens.json
echo "{\"api\": \"http://127.0.0.1:8090\", \"token\": \"$KEY\"}" > ~/.config/droneos/client.json
chmod 600 ~/.config/droneos/fleet_api_tokens.json ~/.config/droneos/client.json
echo "Command Center operator key: $KEY"

python3 -m venv fleet_api/.venv
fleet_api/.venv/bin/pip install -r fleet_api/requirements.txt ./sdk/python

cd fleet_api
.venv/bin/uvicorn app:app --port 8090 &
sleep 2

.venv/bin/droneos drones
.venv/bin/droneos takeoff drone1 --alt 50      # arm and climb to 50 m above Home
.venv/bin/droneos goto drone1 80 -40           # fly 80 m north, 40 m west of Home
.venv/bin/droneos land drone1                  # land and disarm
cd ..
```

Open **`http://localhost:3000`** in your browser and paste the printed operator key (`$KEY`) to log into the **Command Center** (`Fleet`, `Plan`, `Preflight`, `Fly`, `Review`, and `Settings`). Recorded flights are saved under `~/.local/state/droneos/flights` and visible in `Review` or via `fleet_api/.venv/bin/droneos flights`.

### 6. Cleanup

Stop `fleet_api` (`kill %1`), bring down the Docker services, and press `Ctrl+C` in the PX4 terminal:

```bash
docker compose -f docker/dev/docker-compose.dev.yml down
```

### Full 3-Drone BVLOS Simulation

The minimal quick start above runs a single drone without onboard plugin modes or companion safety daemons. To run **`droneos patrol`**, all 5 job plugins, camera streaming, Edge TPU / CPU object detection, onboard landing-zone checks (`LZ_CHECK`), polygon geofence & rally-point sync, ADS-B traffic avoidance, and companion flight spooling across 3 simulated drones in Gazebo Baylands, follow **[config/sim/README.md](config/sim/README.md)**.

## Program Your Drone (Python SDK + CLI)

The `droneos` Python package and CLI command drones through the **Fleet API** ([fleet_api/README.md](fleet_api/README.md)), the same gateway used by the Command Center and job plugins:

```bash
fleet_api/.venv/bin/droneos drones
fleet_api/.venv/bin/droneos flights
# With the full sim stack (drone_patrol + patrol_plugin) running:
fleet_api/.venv/bin/droneos patrol drone1 "40,0 40,30 -10,30" --alt 30 --loops 2
```

```python
from droneos import Drone

with Drone("drone1") as d:
    d.takeoff(10)                      # arm and climb to 10 m above Home
    for n, e in [(20, 0), (20, 20), (0, 20), (0, 0)]:
        d.goto(n, e)                   # meters north, east of Home; waits until arrival
    d.land()
```

Full SDK and CLI reference: [sdk/python/README.md](sdk/python/README.md). Writing custom job plugins: [docs/plugins.md](docs/plugins.md).

## Real Hardware Deployment

On a companion computer (e.g. Raspberry Pi) wired to a Pixhawk running PX4 `v1.18.0`, pass `DRONE_CORE_GIT_SHA` so the production image stamps the exact commit into `/<drone>/capabilities` for pre-flight verification:

```bash
DRONE_CORE_GIT_SHA=$(git rev-parse --short=12 HEAD) \
  docker compose -f docker/prod/docker-compose.yml up -d --build drone_core micro_agent
```

For full wiring, udev rules, PX4 parameters, MAVLink routing, and companion service setup, see [docs/content/docs/getting-started/pixhawk_drone_deployment.mdx](docs/content/docs/getting-started/pixhawk_drone_deployment.mdx). *(Note: full X500 flight validation of the current `v1.18.0` + BVLOS stack is pending prior to the first tagged release.)*

## Tech Stack

| Layer | Technology |
|-------|-----------|
| Flight Controller | PX4 Autopilot v1.18.0 |
| Simulation | Gazebo Harmonic |
| Middleware | ROS 2 Humble + Micro XRCE-DDS v2.4.2 |
| SDK | C++ (`drone_core`) |
| Ground Control & Apps | FastAPI Fleet API + React/Vite Command Center + Python SDK/CLI |
| Deployment | Docker |

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for development setup, testing requirements, and pull request guidelines.

## Documentation & More Info

- **Project site:** **[droneos.dev](https://droneos.dev)**
- **Documentation:** **[docs.droneos.dev](https://docs.droneos.dev)**
- **Changelog:** **[CHANGELOG.md](CHANGELOG.md)**

## License

Apache 2.0. See [LICENSE](LICENSE) for details.
