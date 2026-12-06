# Contributing to DroneOS

Thanks for your interest in contributing to DroneOS. This document covers how to get started.

## Getting Started

1. **Fork the repo** and clone your fork
2. **Set up the development environment** — see the [Quick Start Guide](https://docs.droneos.dev/docs/getting-started/quick-start)
3. **Create a branch** for your work: `git checkout -b feature/your-feature`
4. **Make your changes**, test them, and commit
5. **Open a pull request** against `main`

## Development Setup

DroneOS requires:
- **Ubuntu 22.04+** (native or WSL2)
- **ROS 2 Humble** (for the SDK)
- **PX4 Autopilot** (SITL for simulation)
- **Docker** (for containerized deployment)
- **Python 3.10+** (for the fleet API, the droneos client and dispatch)
- **Node.js 18+** (for the web interface)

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

## What to Work On

### Good First Issues
- Documentation improvements
- Test coverage for `sdk/python` (the droneos client)
- Docker Compose optimizations
- Frontend UI improvements

### Bigger Projects
- Object detection integration with simulated camera feeds
- Multi-drone collision avoidance
- Additional flight stack adapters (ArduPilot)
- Plugin architecture design

See the [documentation](https://docs.droneos.dev) and [open issues](https://github.com/ortegarod/drone-os/issues) for current direction.

## Code Style

- **C++**: Follow ROS 2 style guidelines
- **Python**: PEP 8, type hints encouraged
- **TypeScript/React**: Functional components, hooks

## Testing

```bash
# Run the simulation
cd PX4-Autopilot
HEADLESS=1 make px4_sitl gz_x500

# Test drone control
droneos drones

# Run the web interface
cd web_interface/frontend
npm run dev
```

## Pull Request Guidelines

1. **One feature per PR** — keep changes focused
2. **Open an issue first** for larger changes using the [GitHub issue templates](https://github.com/ortegarod/drone-os/issues/new/choose)
3. **Test in simulation** before submitting
4. **Update docs** if you change APIs or behavior
5. **Fill out the PR template** with a clear description of what changed and how you verified it

## Communication

- **Issues**: Use [GitHub Issues](https://github.com/ortegarod/drone-os/issues) for bugs, feature requests, and questions
- **Docs**: See [docs.droneos.dev](https://docs.droneos.dev)

## License

By contributing, you agree that your contributions will be licensed under the Apache 2.0 license (see [LICENSE](LICENSE)).
