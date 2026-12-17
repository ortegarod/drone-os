# Changelog

All notable changes to DroneOS are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Highlights

- **Unmodified Stock PX4 `v1.18.0` Foundation:** Migrated the entire onboard C++ SDK (`drone_core`), external flight modes (`PATROL`, `LZ_CHECK`), companion daemons, and 1-drone / 3-drone Gazebo Harmonic simulation stack to official unmodified PX4 Autopilot `v1.18.0` and Micro XRCE-DDS Agent `v2.4.2` with zero firmware patches.
- **End-to-End BVLOS Safety & Waiver Evidence Stack:** Added deterministic JARUS SORA 2.5 polygon geofence stopping-margin insets and backup rally pads (`geofence_loader`), single-authority onboard cooperative ADS-B detect-and-avoid (`traffic_bridge` + `drone_core`), onboard 45°-camera landing-pad occupancy verification (`drone_landing` + `lz_assessor`), resilient 4 Hz companion flight spooling with MAVLink `.ulg` SHA-256 verification (`flight_spooler`), a fail-closed **13-check pre-flight gate** (`config/bvlos_release.json`, 33 pinned PX4 parameters, HMAC-SHA256 launch receipts), and FAA `.bundle.zip` evidence exports.
- **Unified Fleet API, 6-Screen Command Center & 5 Job Plugins:** Built the authenticated Fleet API gateway (`:8090`), the 6-screen React/Vite Command Center (`Fleet`, `Plan`, `Preflight`, `Fly`, `Review`, `Settings`), the zero-dependency `droneos` Python SDK and CLI, and five live-installable autonomous job plugins (`Patrol`, `Inspect`, `Search`, `Follow`, `Dispatch`).
- **Brand Identity & Documentation Overhaul:** Redesigned `droneos.dev` and `docs.droneos.dev` on Fumadocs and Tailwind CSS v4 with a unified DroneOS geometric brand mark, dual dark/light themes, live Gazebo Baylands Command Center screenshots, crisp SVG architecture and safety diagrams, an engineering readiness roadmap, and automated Playwright site verification.

### Added

- **Onboard Flight Core & External Modes (`src/`):**
  - `drone_core` C++17 ROS 2 Humble node exposing 19 flight, mission, and safety services (`arm`, `disarm`, `kill`, `takeoff_to`, `land`, `return_to_launch`, `hold`, `goto_location`, `orbit`, `upload_mission`, `mission_control`, `traffic_override`, and position-only 10 Hz `OffboardControl`).
  - Retained `/<drone>/capabilities` JSON publication reporting build git SHAs (`-dirty` detection), OCI image digest, live PX4 firmware version and MAVLink freshness, Open Drone ID status, SD-card/spooler health, registered external modes, and live safety-critical PX4 parameters.
  - `drone_patrol` onboard PX4 external mode (`PATROL`, `px4-ros2-interface-lib` `release/1.18`) for link-independent multi-loop route execution plus the `DAA_PATROL` PX4 arming check.
  - `drone_landing` onboard PX4 external mode (`LZ_CHECK` + `DAA_LANDING` arming check) and `lz_assessor` node that pause autonomous Returns at `RTL_DESCEND_ALT`, inspect landing pads from a 45° camera standoff, divert automatically to clear backup rally pads when people or vehicles are detected within `8 m`, and stand down immediately on emergency battery.
  - `object_detector` ROS 2 package supporting both Google Coral USB Edge TPU acceleration (`DETECTOR_USE_EDGETPU=true`) and CPU TFLite fallback for real-time people and vehicle detection.
- **Companion BVLOS Services (`src/geofence_loader`, `src/flight_spooler`, `src/traffic_bridge`):**
  - `geofence_loader` and `home_publisher` for uploading JARUS SORA 2.5 inset flight-area polygons, grown exclusions, `GF_MAX_VER_DIST`, and up to 32 backup rally points to PX4 over MAVLink with periodic hash read-back verification.
  - `traffic_bridge` evaluating 4 Hz cooperative ADS-B well-clear volumes (`610 m` horizontal, `76 m` vertical + datum margin, `45 s` warning / `90 s` caution lookahead) strictly in ISA standard pressure altitude (`MAVLink SCALED_PRESSURE.press_abs`) or WGS84 ellipsoid height (`HAE`), never mixing AMSL.
  - `flight_spooler` and `px4_companion_probe` recording 4 Hz onboard telemetry across WAN dropouts, resuming cleanly across brief restarts, downloading PX4 `.ulg` logs over MAVLink after disarm to compute SHA-256 digests, and backfilling incomplete Fleet API flight reports on reconnect.
- **Fleet API, Python SDK/CLI & Autonomous Plugins (`fleet_api/`, `sdk/python/`, `plugins/`, `dispatch/`):**
  - FastAPI Fleet API (`:8090`) with hashed operator tokens (`admin`, `pilot`, `viewer`), single-pilot control lock, single-job lock, `/api/v1/telemetry`, `/api/v1/events`, and `/api/v1/traffic/stream` WebSockets, 3-frame object sighting confirmation, and post-flight compliance reporting (`CSV`, `JSON`, `.bundle.zip`).
  - `droneos` Python SDK (`Drone`, `Client`, `fleet`, geofence/BVLOS/flight helpers) and `droneos` CLI covering flight control, pilot locks, operator RBAC, plugin management, `preflight`, `bvlos`, `geofence`, and `flights bundle`.
  - `droneos.plugin` Python framework and five bundled plugins: `Patrol`, `Inspect`, `Search`, `Follow`, and `Dispatch` (paired with least-privilege `viewer`-role OpenAI-compatible incident `bridge.py`).
- **Command Center Web UI (`web_interface/frontend/`):**
  - Six-screen React 18 + TypeScript + Vite 6 operator interface (`Fleet`, `Plan`, `Preflight`, `Fly`, `Review`, `Settings`) served behind Express `server.js` (`:3000`) with `HttpOnly` `SameSite=Strict` session cookies, `Host`/`Origin` validation, `<iframe sandbox="allow-scripts">` (`connect-src 'none'`) plugin isolation, 2-second hold Emergency Stop, and mocked Playwright E2E tests.
- **Simulation, Hardware Baseline & Documentation (`config/`, `docker/`, `docs/`):**
  - 3-drone Gazebo Harmonic Baylands simulation (`config/sim/`), `>= 76 m` `LZ_CHECK` Home pad spacing validator (`test_pad_spacing.py`), custom world origin tool (`set_world_origin.py`), and automated full-speed geofence-stop ULog containment drill (`fence_stop_drill.py`).
  - Dual-UART Pixhawk 6C + Raspberry Pi 5 hardware baseline (`config/px4/x500_companion.params`, `config/udev/99-droneos-px4.rules`, `scripts/hw/write_udev_rules.sh`, Telit cellular utilities, and 12-point bench qualification guide).
  - Unified DroneOS SVG brand assets (`docs/public/brand/`), 6 Baylands Command Center screenshots, 4 geometric SVG architecture/safety diagrams (`docs/public/images/diagrams/`), expanded subsystem Roadmap, docs Changelog (`/docs/changelog/overview`), internal link linter (`lint-links.mjs`), and Playwright visual/layout verification suite (`docs/scripts/verify-site.mjs`).

### Changed

- **Position-Only Offboard Setpoints:** Simplified `drone_core` `OffboardControl` to stream position-and-yaw setpoints only (`10 Hz`) and stop automatically whenever PX4 leaves `OFFBOARD`, local position goes stale (`> 1 s`), or the vehicle stays disarmed (`5 s`), ensuring `drone_core` never fights PX4 modes or failsafes.
- **Localhost-Only Fast DDS Isolation:** Standardized all dev/prod containers and host simulation units on `config/dds/fastdds_localhost.xml` (`127.0.0.1` UDPv4 only, shared memory disabled, `ROS_LOCALHOST_ONLY` unset) and PX4 `UXRCE_DDS_PTCFG=1`, eliminating cross-UID `/dev/shm` blackholes and preventing RTPS traffic on Wi-Fi, cellular, or VPN interfaces.
- **Streamlined Site Navigation & Dual Theme:** Simplified top-level website navigation (`Docs` + theme toggle + `GitHub`, moving `Roadmap` and `Changelog` to the footer and docs sidebar) and repaired Fumadocs v16 + Tailwind CSS v4 styling across dark (`#05070a`) and light (`#ffffff`) modes.
- **CI & License Hygiene:** Standardized ROS 2 package manifests on `Apache-2.0`, upgraded frontend/docs CI to Node.js 24, removed retired configuration/service clutter, and added automated Compose/DDS/udev/patch invariant tests (`scripts/ci/`).

### Fixed

- **Fresh-Clone Simulation & Docker Startup:** Fixed fresh-clone `docker/dev/docker-compose.dev.yml` startup so `drone_core` compiles the workspace cleanly, `rosbridge` waits for `drone_interfaces` and `px4_msgs` installation before binding `:9090`, and `frontend` builds `dist/` automatically when missing.
- **Standalone PX4 `v1.18.0` SITL DDS Discovery & Pre-Session Reset Guard:** Documented and enforced starting `micro_agent` on UDP `8888` before PX4 SITL (`run.sh px4` listener check avoiding upstream PX4 `v1.18.0` pre-session `px4_close(0)` reset) and passing `PX4_PARAM_UXRCE_DDS_PTCFG=1` in single-drone SITL so PX4 discovers the localhost Fast DDS agent.
- **Non-Root Local Flight Storage:** Defaulted Fleet API local flight recordings and state files to `~/.local/state/droneos` rather than system paths requiring elevated permissions.
- **Emergency Stop Confirmation & Fence Flight-Area Enforcement:** Ensured `kill` (`/{drone}/kill`) returns success only after PX4 confirms `DISARMED`, serialized `DroneState` access safely across threads, and enforced the SORA 2.5 inset `flight_area` consistently across `goto`, `orbit`, `patrol`, `takeoff`, and plugin altitude bands.
