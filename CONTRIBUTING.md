# Contributing to DroneOS

Thanks for your interest in contributing to DroneOS. We follow the [GitHub Flow](https://docs.github.com/en/get-started/using-github/github-flow) model and model our PR, commit, and testing standards on [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot/blob/main/CONTRIBUTING.md).

## Getting Started

1. **Fork the repo** and clone your fork
2. **Set up the development environment** — see the [Quick Start Guide](https://docs.droneos.dev/docs/getting-started/quick-start)
3. **Install pre-commit hooks** (runs YAML/JSON, secret, and Conventional Commit checks automatically on every commit):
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
- **ROS 2 Humble** (for the C++ SDK and flight modes)
- **PX4 Autopilot** (SITL for simulation)
- **Docker** (for containerized deployment)
- **Python 3.10+** (for the fleet API, Python SDK, plugins, and dispatch)
- **Node.js 18+** (for the Command Center web interface and docs)

See [Prerequisites](https://docs.droneos.dev/docs/getting-started/prerequisites) for detailed setup instructions.

## Project Structure

```
drone-os/
├── src/                   # C++ ROS 2 packages (drone_core, drone_patrol, geofence_loader, ...)
├── fleet_api/             # Fleet API: the one gateway to the drones
├── sdk/python/            # droneos Python client + CLI
├── dispatch/              # AI dispatch service + bridge
├── web_interface/         # React/TypeScript ground station
│   ├── frontend/          # React app
│   └── backend/           # Python backend (OpenClaw proxy)
├── plugins/               # Job plugins (patrol, inspect, search, follow, dispatch)
├── docs/                  # Project site and documentation (droneos.dev)
├── docker/                # Docker Compose files (dev + prod)
├── skills/                # AI agent skills (SKILL.md)
├── config/                # Configuration files
├── gazebo/                # Gazebo world files
├── models/                # Drone models
└── scripts/               # Utility scripts
```

## Commit Messages & PR Titles

DroneOS uses [Conventional Commits](https://www.conventionalcommits.org/) for commit messages and PR titles:

```
type(scope): short imperative description
```

- **Common types:** `feat`, `fix`, `docs`, `refactor`, `test`, `perf`, `build`, `ci`, `chore`
- **Common scopes:** `drone_core`, `patrol`, `fleet_api`, `sdk`, `cc` / `ui`, `plugins`, `sim`, `docker`, `docs`, `github`
- **Breaking changes:** append `!` before the colon (e.g., `feat(fleet_api)!: ...`)

PRs are typically **squash-merged**, so the PR title becomes the commit message on `main`. Once review starts, push new commits to address feedback rather than force-pushing over reviewed history (rebasing onto `main` to resolve conflicts is fine).

## Code Style

- **C++**: Follow ROS 2 style guidelines
- **Python**: PEP 8, type hints encouraged
- **TypeScript/React**: Functional components, hooks

## Testing

DroneOS controls real and simulated aircraft, so changes must be backed by matching test evidence before merge:

- **Bug fixes** should include a regression test that fails before the fix and passes after.
- **New features** should include unit and/or integration tests.
- **Flight-control, failsafe, geofence, or SDK changes** must be verified in PX4 SITL simulation.
- **Hardware-dependent changes** should include bench or flight test evidence (upload `.ulg` logs to [PX4 Flight Review](https://logs.px4.io/) and link them in the PR).
- Never mask, debounce, or hide a real fault to make a symptom disappear — fix the root cause.

| Test Level | When to Use | How to Run |
|------------|-------------|------------|
| **C++ unit tests** (`gtest`) | `drone_core`, `drone_patrol`, ROS 2 nodes | `colcon build && colcon test` (CI builds the ROS 2 workspace and runs the `drone_core`/`drone_patrol` gtests on PRs) |
| **Python unit / API tests** (`pytest`) | `fleet_api/`, `sdk/python/`, `plugins/` | `pytest` in the affected package |
| **Web UI build / tests** | `web_interface/frontend/` | `npm run build` / `npm test` |
| **PX4 SITL simulation** | Flight behavior, failsafes, geofence, camera/sim | Start SITL (`HEADLESS=1 make px4_sitl gz_x500`) and run the affected workflow |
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
