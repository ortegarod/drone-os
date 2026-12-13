# Package: `drone_core`

**`drone_core`** is the main C++ ROS 2 package within the **DroneOS** workspace. It provides a modular SDK for commanding and monitoring PX4-compatible autonomous drones.

## 📦 Package Structure

The package is organized into two main components:

1. **`drone_core_lib`**: A shared C++ library providing core drone control functionality
2. **`drone_core`**: A ROS 2 node executable that utilizes the library

### Source Code Organization

```
drone_core/
├── include/drone_core/
│   ├── drone_agent.hpp      # PX4 command interface
│   ├── drone_controller.hpp # High-level control logic
│   ├── drone_node.hpp       # ROS 2 node implementation
│   ├── drone_state.hpp      # State tracking
│   ├── offboard_control.hpp # Offboard mode management
│   └── utils/
│       └── state_enums.hpp  # Shared state enumerations
├── src/
│   ├── drone_core/          # Implementation files
│   ├── main.cpp            # Node entry point
│   └── utils/              # Utility implementations
├── CMakeLists.txt
└── package.xml
```

## 🏗️ Architecture

### Core Components

1. **`DroneState`** (`drone_state.hpp`)
   - Tracks drone state through PX4 topic subscriptions
   - Monitors: navigation state, arming state, landing state, position fix
   - Provides state query methods and state change notifications
   - Subscribes to:
     - `VehicleStatus`
     - `VehicleLandDetected`
     - `VehicleGlobalPosition`
     - `VehicleLocalPosition`

2. **`DroneAgent`** (`drone_agent.hpp`)
   - Handles PX4 command communication
   - Manages MAVLink system ID targeting
   - Provides methods for sending specific `VehicleCommand`s
   - Ensures commands are routed to the correct PX4 instance

3. **`OffboardControl`** (`offboard_control.hpp`)
   - Manages offboard mode state machine
   - Handles setpoint publishing for position/velocity control
   - Ensures safe initialization to current pose
   - Publishes:
     - `OffboardControlMode`
     - `TrajectorySetpoint`

4. **`DroneController`** (`drone_controller.hpp`)
   - Orchestrates all components
   - Implements high-level control logic
   - Provides ROS 2 service interfaces
   - Manages command execution and state transitions
   - Exposes methods for:
     - Basic commands (arm, disarm, takeoff, land)
     - Mode changes (offboard, position, altitude)
     - Position/velocity control
     - State queries

5. **`DroneNode`** (`drone_node.hpp`)
   - ROS 2 node implementation
   - Handles parameter loading
   - Creates and manages service servers
   - Initializes and runs the controller

## 🚀 Features

### Multi-Vehicle Support
- **ROS 2 Namespacing**: Commands are routed using `px4_namespace` parameter
- **MAVLink Targeting**: Uses `mav_sys_id` for precise vehicle targeting
- **Isolated Control**: Each drone instance operates independently

### Control Capabilities
- **Basic Operations**:
  - Arm/Disarm
  - Takeoff/Land
  - Mode switching (Position, Altitude, Offboard)
- **Position Control**:
  - Set absolute position and yaw
  - Set velocity and yaw rate
  - Synchronous and asynchronous commands
- **State Management**:
  - Real-time state tracking
  - State change notifications
  - Safety checks and validations

### ROS 2 Integration
- **Service-Based Interface**:
  - `/drone_name/arm`
  - `/drone_name/disarm`
  - `/{drone}/kill`: Emergency stop: PX4 force-disarm (motors stop at once; if flying the drone falls; recoverable by arming again). Replies only after PX4 accepts and vehicle_status shows DISARMED; otherwise the reason.
  - `/{drone}/flight_termination`: PX4 flight termination (DO_FLIGHTTERMINATION): irreversible until reboot; not used by the fleet API.
  - `/drone_name/takeoff`
  - `/drone_name/land`
  - `/drone_name/set_offboard`
  - `/drone_name/set_position_mode`
  - `/drone_name/set_position`
- **Parameter Configuration**:
  - `drone_name`: Unique identifier
  - `px4_namespace`: PX4 communication namespace
  - `mav_sys_id`: MAVLink system ID

## 💻 Usage

### Building
```bash
# From workspace root
colcon build --packages-select drone_core
```

### Running
```bash
# Basic usage
ros2 run drone_core drone_core --ros-args \
    -r __node:=drone1 \
    -p drone_name:=drone1 \
    -p px4_namespace:=/fmu/ \
    -p mav_sys_id:=1

# Multi-drone setup
ros2 run drone_core drone_core --ros-args \
    -r __node:=drone2 \
    -p drone_name:=drone2 \
    -p px4_namespace:=/px4_1/fmu/ \
    -p mav_sys_id:=2
```

### Service Calls
```bash
# Basic commands
ros2 service call /drone1/arm std_srvs/srv/Trigger {}
ros2 service call /drone1/disarm std_srvs/srv/Trigger {}
ros2 service call /drone1/takeoff std_srvs/srv/Trigger {}  # Requires offboard + armed
ros2 service call /drone1/land std_srvs/srv/Trigger {}

# Mode changes
ros2 service call /drone1/set_offboard std_srvs/srv/Trigger {}
ros2 service call /drone1/set_position_mode std_srvs/srv/Trigger {}

# Position control
ros2 service call /drone1/set_position drone_interfaces/srv/SetPosition "{x: 0.0, y: 0.0, z: -5.0, yaw: 0.0}"
```

### Monitoring
```bash
# View drone status
ros2 topic echo /px4_1/fmu/out/vehicle_status_v4

# Monitor position
ros2 topic echo /px4_1/fmu/out/vehicle_local_position_v1
```

### Capabilities and Onboard Traffic Avoidance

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

## 🔧 Dependencies

- **ROS 2**: Core communication and node management
- **px4_msgs**: PX4 message definitions
- **std_srvs**: Standard service definitions
- **drone_interfaces**: Custom service definitions
- **yaml-cpp**: Configuration parsing

## 📚 API Documentation

Detailed API documentation is available in the header files:
- `include/drone_core/drone_controller.hpp`: Main control interface
- `include/drone_core/drone_state.hpp`: State management
- `include/drone_core/offboard_control.hpp`: Offboard control
- `include/drone_core/drone_agent.hpp`: PX4 communication
- `include/drone_core/utils/state_enums.hpp`: State definitions

## 🤝 Contributing

This is a proprietary project. For contribution inquiries, please contact the maintainer.

## 📄 License

Proprietary - All rights reserved
