# Package: `drone_core`

**`drone_core`** is the core onboard C++ ROS 2 package in **DroneOS**. It provides high-level PX4 `v1.18.0` vehicle control, mission delegation to external modes, state consolidation, safety guards, and onboard cooperative traffic avoidance.

## Package Structure

The package builds two primary targets plus GoogleTest suites:

1. **`drone_core_lib`**: Shared C++ library implementing PX4 command transport, state tracking, offboard position streaming, mission management, and safety logic
2. **`drone_core`**: ROS 2 node executable hosting a single drone's `DroneController`

### Source Code Organization

```
drone_core/
├── cmake/
│   └── GenerateGitVersion.cmake    # Embeds DRONE_CORE_GIT_SHA on every build
├── include/drone_core/
│   ├── drone_agent.hpp             # PX4 VehicleCommand publisher and ack tracker
│   ├── drone_controller.hpp        # High-level ROS 2 services, capabilities, and DAA executor
│   ├── drone_node.hpp              # ROS 2 node wrapper and parameter loader
│   ├── drone_state.hpp             # Consolidated PX4 state and telemetry tracker
│   ├── mission_manager.hpp         # Waypoint mission validation and PATROL mode delegation
│   ├── offboard_control.hpp        # 10 Hz offboard position-and-yaw setpoint streamer
│   ├── safety_helpers.hpp          # Pure safety, companion status, and DAA decision helpers
│   └── utils/
│       ├── px4_topic.hpp           # Versioned PX4 uXRCE-DDS topic suffix helper
│       └── state_enums.hpp         # Navigation, arming, landing, and position-fix enums
├── src/
│   ├── drone_core/                 # Component implementations (incl. drone_controller_px4.cpp)
│   ├── main.cpp                    # Node entry point
│   └── utils/
│       └── state_enums.cpp         # Enum string conversions
├── test/                           # GoogleTest unit suites (controller, state, home, mission, offboard, safety)
├── CMakeLists.txt
├── LICENSE
└── package.xml
```

## Architecture

### Core Components

1. **`DroneState`** (`drone_state.hpp`)
   - Subscribes to versioned PX4 topics (`VehicleStatus`, `VehicleLandDetected`, `VehicleGlobalPosition`, `VehicleLocalPosition`, `HomePosition`, `BatteryStatus`, `SensorGps`, `FailsafeFlags`, `VehicleAttitude`, `EstimatorStatusFlags`, `PositionSetpointTriplet`, `ModeCompleted`, and external-component registration/arming-check topics) via `drone_core::px4_topic<T>()`
   - Publishes consolidated 10 Hz `/<drone_name>/drone_state` (`drone_interfaces/msg/DroneState`) and `/<drone_name>/mode_completed` (`drone_interfaces/msg/ModeCompleted`)
   - Latches PX4 Home (`HomePosition`) across the flight and tracks `disarmed_in_air` and `last_disarm_reason`

2. **`DroneAgent`** (`drone_agent.hpp`)
   - Publishes `VehicleCommand` messages to `<px4_namespace>in/vehicle_command` with MAVLink `mav_sys_id` targeting
   - Correlates `VehicleCommandAck` responses and state-effect checks without blocking the ROS 2 executor

3. **`OffboardControl`** (`offboard_control.hpp`)
   - Position-only offboard setpoint streamer (`OffboardControlMode.position = true`)
   - Publishes 10 Hz `OffboardControlMode` and local-NED position + yaw `TrajectorySetpoint` messages while active, plus an immediate setpoint update on `set_target_position()`
   - Automatically stopped by `DroneController` if PX4 leaves `OFFBOARD`, if local position goes stale (`> 1 s`) in flight, or after `5 s` disarmed so `drone_core` never fights PX4 modes or failsafes

4. **`MissionManager`** (`mission_manager.hpp`)
   - Validates uploaded `Waypoint[]` missions (`MAV_FRAME_LOCAL_NED`) and coordinates execution with the onboard `PATROL` external mode (`drone_patrol`) over `/<drone_name>/patrol/plan` and `/<drone_name>/patrol/status`

5. **`DroneController`** (`drone_controller.hpp`, `drone_controller.cpp`, `drone_controller_px4.cpp`)
   - Exposes all ROS 2 flight, mode, state, mission, and safety override services
   - Publishes `/<drone_name>/capabilities` (`std_msgs/msg/String`, latched JSON) and executes onboard cooperative traffic avoidance (`/<drone_name>/traffic/status` -> `/<drone_name>/traffic/avoidance`)

6. **`DroneNode`** (`drone_node.hpp`)
   - Loads `drone_name` (default `"drone1"`), `px4_namespace` (default `"/fmu/"`), and `mav_sys_id` (default `1`) and initializes `DroneController`

## ROS 2 Services

All services are namespaced under `/<drone_name>/`:

| Service | Type | Behavior |
|---|---|---|
| `/<drone_name>/arm` | `std_srvs/srv/Trigger` | Leaves non-armable PX4 modes into Hold if needed, then arms (`VEHICLE_CMD_COMPONENT_ARM_DISARM`) |
| `/<drone_name>/disarm` | `std_srvs/srv/Trigger` | Normal disarm (`VEHICLE_CMD_COMPONENT_ARM_DISARM`) |
| `/<drone_name>/kill` | `std_srvs/srv/Trigger` | **Emergency stop**: PX4 force-disarm (`param2=21196`, motors stop immediately; recoverable by arming again). Replies `success=true` only once PX4 accepts and `vehicle_status` confirms `DISARMED` |
| `/<drone_name>/flight_termination` | `std_srvs/srv/Trigger` | PX4 `VEHICLE_CMD_DO_FLIGHTTERMINATION` (irreversible until reboot; not exposed by Fleet API) |
| `/<drone_name>/takeoff_to` | `drone_interfaces/srv/Takeoff` | PX4-native takeoff (`VEHICLE_CMD_NAV_TAKEOFF` + arm) to `altitude` m above PX4 Home (`2–120 m`, checked against live `GF_MAX_VER_DIST`) |
| `/<drone_name>/takeoff` | `std_srvs/srv/Trigger` | Offboard climb to 10 m above current local NED position (requires armed/offboard readiness) |
| `/<drone_name>/land` | `std_srvs/srv/Trigger` | Stops active mission/offboard stream and commands PX4 Land (`VEHICLE_CMD_NAV_LAND`); refused on ground so disarmed vehicles aren't parked in Land mode |
| `/<drone_name>/return_to_launch` | `std_srvs/srv/Trigger` | Stops active mission/offboard stream and commands PX4 RTL (`VEHICLE_CMD_NAV_RETURN_TO_LAUNCH`; exposed as `return_home` in Fleet API) |
| `/<drone_name>/hold` | `std_srvs/srv/Trigger` | Pauses any running mission, stops offboard setpoints, and switches PX4 to Hold (`AUTO_LOITER`) |
| `/<drone_name>/goto_location` | `drone_interfaces/srv/GotoLocation` | PX4-native reposition (`VEHICLE_CMD_DO_REPOSITION`) in `FRAME_LOCAL` (N/E from Home) or `FRAME_GLOBAL` (lat/lon) |
| `/<drone_name>/orbit` | `drone_interfaces/srv/Orbit` | PX4-native orbit (`VEHICLE_CMD_DO_ORBIT`) around a local N/E or global lat/lon center |
| `/<drone_name>/set_offboard` | `std_srvs/srv/Trigger` | Streams current pose for 1.1 s, then switches PX4 to `OFFBOARD` mode |
| `/<drone_name>/set_position_mode` | `std_srvs/srv/Trigger` | Switches PX4 to `POSCTL` (Position mode) |
| `/<drone_name>/set_position` | `drone_interfaces/srv/SetPosition` | Updates target local-NED `(x, y, z)` and `yaw` setpoint in `OffboardControl` |
| `/<drone_name>/get_state` | `drone_interfaces/srv/GetState` | Returns a snapshot of current pose, velocity, nav/arming/landing states, GPS, and battery |
| `/<drone_name>/upload_mission` | `drone_interfaces/srv/UploadMission` | Validates and stores a `Waypoint[]` mission and `cruise_speed` |
| `/<drone_name>/mission_control` | `drone_interfaces/srv/MissionControl` | `START`, `PAUSE`, `RESUME`, `STOP`, or `CLEAR` the stored mission via `PATROL` mode |
| `/<drone_name>/get_mission_status` | `drone_interfaces/srv/GetMissionStatus` | Returns loaded mission status, active/paused/failed flags, and waypoint progress |
| `/<drone_name>/traffic_override` | `std_srvs/srv/Trigger` | Pilot override clearing an active onboard traffic-avoidance lockout and suppressing current warning tracks |

## Usage

### Building & Testing

```bash
# Build from workspace root
colcon build --packages-select drone_core

# Run unit tests
colcon test --packages-select drone_core && colcon test-result --verbose
```

### Running

```bash
# Single drone (MAV_SYS_ID=1, default /fmu/ namespace)
install/drone_core/lib/drone_core/drone_core --ros-args \
    -r __node:=drone1 \
    -p drone_name:=drone1 \
    -p px4_namespace:=/fmu/ \
    -p mav_sys_id:=1

# Second drone in multi-drone SITL (instance 1 -> /px4_1/fmu/, MAV_SYS_ID=2)
install/drone_core/lib/drone_core/drone_core --ros-args \
    -r __node:=drone2 \
    -p drone_name:=drone2 \
    -p px4_namespace:=/px4_1/fmu/ \
    -p mav_sys_id:=2
```

### Example Service Calls

```bash
# PX4-native takeoff, reposition, hold, and land
ros2 service call /drone1/takeoff_to drone_interfaces/srv/Takeoff "{altitude: 20.0}"
ros2 service call /drone1/goto_location drone_interfaces/srv/GotoLocation \
  "{frame: 1, north: 30.0, east: -15.0, altitude: 20.0, speed: 5.0, heading_deg: -1.0}"
ros2 service call /drone1/hold std_srvs/srv/Trigger {}
ros2 service call /drone1/land std_srvs/srv/Trigger {}

# Offboard position control
ros2 service call /drone1/set_offboard std_srvs/srv/Trigger {}
ros2 service call /drone1/set_position drone_interfaces/srv/SetPosition "{x: 10.0, y: 0.0, z: -15.0, yaw: 0.0}"

# State & capabilities monitoring
ros2 topic echo /drone1/drone_state
ros2 topic echo /drone1/capabilities
```

## Capabilities and Onboard Traffic Avoidance

`DroneController` publishes `/<drone_name>/capabilities` (`std_msgs/msg/String` JSON, `RELIABLE` + `TRANSIENT_LOCAL`) from live `VehicleStatus` and companion probe updates (`/<drone_name>/px4_companion_status` or `<DRONEOS_PX4_PARAMS_DIR>/px4_companion_<drone_name>.json`):

- **Build identity (`drone_core_git_sha` / `DRONE_CORE_IMAGE_DIGEST`)**: `cmake/GenerateGitVersion.cmake` computes `DRONE_CORE_GIT_SHA` on every incremental build (appending `"-dirty"` when tracked files have uncommitted changes, unless `-DDRONE_CORE_GIT_SHA=...` is passed explicitly during image build). `DRONE_CORE_IMAGE_DIGEST` populates `drone_core_image_digest` (`null` when unset).
- **Compass validity**: `DroneState` checks `VehicleLocalPosition.heading_good_for_control` and the 1 s `steady_clock` local-position freshness gate, returning `NaN` from `get_latest_compass_heading()` and setting `compass_heading_valid = false` on `DroneState` / `GetState` whenever heading is not valid or stale.
- **Freshness and link health**: Each accepted companion update records a `steady_clock` receive timestamp and expires after 15 s (three 5 s probe periods). Companion files whose `mtime` or payload `stamp` is older than 15 s are ignored. Updates are parsed before validation: text fields may contain any words, non-finite numeric fields used by `drone_core` reject the update (logged at warn, throttled to once per 10 s), and non-finite entries in `px4_params` are dropped during serialization.
- **`onboard_logger_ok` and `onboard_logger_reason`**: `true` only when a fresh companion update explicitly reports `onboard_logger_ok: true`; otherwise `false` with `onboard_logger_reason` (`"no onboard logger status"`, `"onboard logger status stale (<n> s)"`, or logger readiness reason). `onboard_disk_free_mb` is reported strictly as informational telemetry.
- **`remote_id` and `px4_params`**: Once companion data is older than 15 s, or when `px4_link_ok` is `false`, `odid_mav_fresh` is treated as `false` and `px4_params` is reported as `null` with `px4_params_reason` and `remote_id.error` populated accordingly.
- **Traffic avoidance (`/<drone_name>/traffic/status` -> `/<drone_name>/traffic/avoidance`)**: `drone_core` is the single onboard traffic-avoidance decider and executor. It consumes typed `drone_interfaces/msg/TrafficStatus` (4 Hz `RELIABLE` from `traffic_bridge`), `min_cruise_altitude_m` from `/<drone_name>/geofence_status`, and `/<drone_name>/bvlos_mode`:
  - Disarmed/landed, manual pilot modes, active landings, and active PX4 failsafes (`vehicle_status.failsafe`) emit `PHASE_ALERT_ONLY` without commanding PX4. Non-failsafe `AUTO_RTL` is interrupted so the drone never climbs into traffic.
  - `AUTO_TAKEOFF` below the site floor commands `VEHICLE_CMD_NAV_LAND`. Aircraft below by more than the datum margin (`15 m` pressure / `30 m` HAE) or unknown Home/floor commands `HOLD` (`AUTO_LOITER`). Aircraft above/co-altitude/unknown above `floor + 2 m` commands `DESCEND_HOLD` (`VEHICLE_CMD_DO_CHANGE_ALTITUDE` 186, `param1 = home_alt_amsl + floor`, `MAV_FRAME_GLOBAL`), escalating `DESCEND_HOLD -> HOLD -> LAND` (`PHASE_ESCALATED`) if rejected or unacknowledged.
  - During an active episode (`DroneState.traffic_state` = `"AVOIDING"` / `"RECOVERING"`), `goto_location`, `orbit`, `takeoff`, `mission_control` (`START`/`RESUME`), `set_offboard`, and `set_position` are refused until cleared by `/<drone_name>/traffic_override` (`std_srvs/srv/Trigger`) or until `20 s` clear (`traffic.clear_s`) triggers `PHASE_CLEARED` + `AUTO_RTL`.
  - Missing/stale `TrafficStatus` (`> 1.5 s`) or `surveillance_ok == false` while airborne in a job mode emits `PHASE_ALERT_ONLY` and, in BVLOS mode, commands `AUTO_RTL` after `10 s` (`traffic.lost_grace_s`).
- **Stale GPS**: If `SensorGps` stops arriving for more than 3 s, `DroneState` reports `gps_fix_type: "NONE"`, `gps_satellites_used: 0`, `NaN` for `gps_hdop`, `gps_vdop`, `gps_accuracy_horizontal`, and `gps_accuracy_vertical`, and clears `gps_jamming_detected` and `gps_spoofing_detected`.

## Dependencies

- **ROS 2 Humble**: `rclcpp`, `std_msgs`, `std_srvs`
- **px4_msgs**: Vendored PX4 `v1.18.0` message definitions
- **drone_interfaces**: Custom DroneOS messages and services ([src/drone_interfaces/README.md](../drone_interfaces/README.md))
- **yaml-cpp**: Configuration parsing

## Contributing

See [CONTRIBUTING.md](../../CONTRIBUTING.md) for guidelines.

## License

Apache 2.0 — see [LICENSE](../../LICENSE).
