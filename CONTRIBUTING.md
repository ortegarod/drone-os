# Contributing to DroneOS

Thanks for your interest in contributing to DroneOS. We follow the [GitHub Flow](https://docs.github.com/en/get-started/using-github/github-flow) model and model our PR, commit, and testing standards on [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot/blob/main/CONTRIBUTING.md).

## Getting Started

1. **Fork the repo** and clone your fork with submodules (`git clone --recurse-submodules ...`)
2. **Set up the development environment** — see [README.md](README.md) and the [Quick Start Guide](https://docs.droneos.dev/docs/getting-started/quick-start)
3. **Install pre-commit hooks** (runs YAML/JSON, secret, whitespace, and Conventional Commit checks automatically on every commit):
   ```bash
   pip install pre-commit
   pre-commit install --hook-type pre-commit --hook-type commit-msg
   ```
4. **Create a branch** off `main`: `git checkout -b fix/short-description` or `git checkout -b feat/short-description`
5. **Make your changes**, add tests, and verify them
6. **Open a pull request** against `main`

## Development Setup

DroneOS requires:
- **Ubuntu 22.04+** (native or WSL2)
- **ROS 2 Humble** (for the C++ and Python onboard ROS 2 packages)
- **PX4 Autopilot `v1.18.0`** + **Gazebo Harmonic** (SITL for simulation)
- **Docker** with Compose v2 (for containerized dev, companion, and VPS stacks)
- **Python 3.10+** (for the Fleet API, Python SDK/CLI, job plugins, companion daemons, and dispatch)
- **Node.js 24+** (for the React/Vite Command Center web interface and documentation site)

See [Prerequisites](https://docs.droneos.dev/docs/getting-started/prerequisites) for detailed setup instructions.

## Project Structure

```
drone-os/
├── src/                   # ROS 2 packages (drone_core, drone_interfaces, drone_patrol, drone_landing,
│                          #   geofence_loader, flight_spooler, traffic_bridge, object_detector, ...)
├── fleet_api/             # FastAPI Fleet API: single gateway to the drones
├── sdk/python/            # droneos Python client, CLI, and plugin SDK
├── dispatch/              # Demo 911 dispatch plugin service + AI bridge
├── web_interface/         # Operator Command Center ground station
│   └── frontend/          # React 18 / TypeScript / Vite app + Express proxy server
├── plugins/               # Job plugins (patrol, inspect, search, follow, dispatch)
├── docs/                  # Project site, documentation (droneos.dev), and design docs
├── docker/                # Docker Compose stacks (dev/, prod/, vps/)
├── skills/                # AI agent skills (SKILL.md)
├── config/                # 3-drone sim stack (config/sim/), Fast DDS profile, PX4 params, udev rules, BVLOS manifest
├── models/                # ML TFLite object-detection models, COCO labels, and models.lock
└── scripts/               # CI checks (scripts/ci/), hardware utilities (scripts/hw/), and model fetch script
```

## Commit Messages & PR Titles

DroneOS uses [Conventional Commits](https://www.conventionalcommits.org/) for commit messages and PR titles:

```
type(scope): short imperative description
```

- **Common types:** `feat`, `fix`, `docs`, `refactor`, `test`, `perf`, `build`, `ci`, `chore`
- **Common scopes:** `drone_core`, `patrol`, `landing`, `fleet_api`, `sdk`, `cc` / `ui`, `plugins`, `sim`, `docker`, `docs`, `github`
- **Breaking changes:** append `!` before the colon (e.g., `feat(fleet_api)!: ...`)

PRs are typically **squash-merged**, so the PR title becomes the commit message on `main`. Once review starts, push new commits to address feedback rather than force-pushing over reviewed history (rebasing onto `main` to resolve conflicts is fine).

## Code Style

- **C++**: Follow ROS 2 style guidelines
- **Python**: PEP 8, type hints encouraged
- **TypeScript/React**: Functional components, hooks, strict TypeScript (`tsc --noEmit`)

## Testing

DroneOS controls real and simulated aircraft, so changes must be backed by matching test evidence before merge:

- **Bug fixes** should include a regression test that fails before the fix and passes after.
- **New features** should include unit and/or integration tests.
- **Flight-control, failsafe, geofence, or SDK changes** must be verified in PX4 `v1.18.0` SITL simulation.
- **Hardware-dependent changes** should include bench or flight test evidence (upload `.ulg` logs to [PX4 Flight Review](https://logs.px4.io/) and link them in the PR).
- Never mask, debounce, or hide a real fault to make a symptom disappear — fix the root cause.

| Test Level | When to Use | How to Run |
|------------|-------------|------------|
| **C++ unit tests** (`gtest`) | `drone_core`, `drone_patrol`, `drone_landing` | `scripts/ci/build_ros2_ws.sh` or `colcon build && colcon test --packages-select drone_core drone_patrol drone_landing` |
| **Python SDK, Fleet API & plugin tests** (`pytest`) | `sdk/python/`, `fleet_api/`, `plugins/{patrol,inspect,search,follow}`, `dispatch/` | `PYTHONPATH=sdk/python pytest -q sdk/python plugins/patrol plugins/inspect plugins/search plugins/follow dispatch/test_bridge.py` and `(cd fleet_api && PYTHONPATH=../sdk/python pytest -q)` |
| **Companion & repo lint tests** (`pytest`) | `src/{flight_spooler,geofence_loader,traffic_bridge,object_detector}`, `scripts/ci/`, `config/sim/scripts/` | `pytest -q scripts/ci config/sim/scripts/test_px4_patches.py config/sim/scripts/test_pad_spacing.py` plus `pytest -q` in the modified companion package |
| **Web UI build & Playwright tests** (Node 24+) | `web_interface/frontend/` | `npx tsc --noEmit && npm run build && npm run test:server && npm test` |
| **Docs link validation** (Node 24+) | `docs/` | `node docs/scripts/lint-links.mjs` |
| **PX4 SITL simulation** | Flight behavior, failsafes, geofence, traffic DAA, landing check, camera/sim | Start `micro_agent` + DroneOS first, then PX4 `v1.18.0` SITL (see [README.md](README.md) or [config/sim/README.md](config/sim/README.md)) |
| **Real hardware** | Hardware-specific changes | Bench/flight test + link `.ulg` log via [Flight Review](https://logs.px4.io/) |

## Pull Request Guidelines

1. **One logical change per PR** — keep scope focused.
2. **Open an issue first** for bugs or larger features using the [GitHub issue templates](https://github.com/ortegarod/drone-os/issues/new/choose).
3. **Fill out the PR template completely** — explain the problem solved, why this solution addresses the root cause, what alternatives were considered, and what tests were run.
4. **Update docs** if you change APIs, CLI commands, configuration, or behavior.
5. **No secrets or local-only files** — keep tokens, credentials, and machine-specific paths out of commits.

## Communication

- **Issues**: Use [GitHub Issues](https://github.com/ortegarod/drone-os/issues) for bugs, feature requests, and questions
- **Docs**: See [docs.droneos.dev](https://docs.droneos.dev)

## License

By contributing, you agree that your contributions will be licensed under the Apache 2.0 license (see [LICENSE](LICENSE)).
