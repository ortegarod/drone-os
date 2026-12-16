# Package: `drone_interfaces`

**`drone_interfaces`** is a ROS 2 package within the **DroneOS** workspace defining all custom message (`msg/`) and service (`srv/`) interfaces shared across onboard C++/Python nodes and ground services (via `rosbridge`).

## Purpose

- **Message Definitions (`msg/`)**: Typed telemetry, mission/patrol state, polygon geofences and landing pads, landing-zone occupancy assessments, and cooperative ADS-B detect-and-avoid status
- **Service Definitions (`srv/`)**: Standardized request/response contracts for PX4 flight actions, offboard position control, waypoint missions, landing-check overrides, and companion flight log backfill

## Messages (`msg/`)

| Message | Topic(s) | Description |
|---|---|---|
| `DroneState.msg` | `/<drone>/drone_state` | Consolidated 10 Hz vehicle telemetry (local NED pose/velocity, compass heading, GPS/ellipsoid altitude, PX4 Home, nav/arming/landed state, battery, failsafe flags, traffic state) |
| `GeoPolygon.msg` | *(nested)* | WGS84 polygon vertex arrays (`lat[]`, `lon[]`) used by `LandingPads.msg` |
| `LandingPad.msg` | *(nested)* | Single landing pad (`home` or `rally-<k>`) with WGS84 coordinates, relative elevation `alt_m`, and N/E offset from Home |
| `LandingPads.msg` | `/<drone>/landing_pads` | Verified onboard flight-area polygons, ceiling, cruise floor, and landing pads published by `geofence_loader` |
| `LzAssessment.msg` | `/<drone>/lz_assessment` | Per-pad occupancy verdict (`OCCUPIED_UNKNOWN`, `OCCUPIED_NO`, `OCCUPIED_YES`) projected by `lz_assessor` from object detections |
| `LzStatus.msg` | `/<drone>/lz_status` | Heartbeat, mode/DAA check registration, active check state, outcome, and live occupied-pad advisories from `drone_landing` (`LZ_CHECK`) |
| `ModeCompleted.msg` | `/<drone>/mode_completed` | Relayed PX4 Navigator mode completion events (`AUTO_TAKEOFF`, `AUTO_RTL`, `AUTO_LAND`, etc.) |
| `PatrolPlan.msg` | `/<drone>/patrol/plan` | Waypoint plan and cruise speed parameters sent from `drone_core` to `drone_patrol` |
| `PatrolPoint.msg` | *(nested)* | Individual local-NED patrol leg (`NAV_WAYPOINT`, `RETURN_TO_LAUNCH`, or `LAND`) in `PatrolPlan.msg` |
| `PatrolStatus.msg` | `/<drone>/patrol/status` | 5 Hz heartbeat, `PATROL` external mode & DAA check registration, and item progress from `drone_patrol` |
| `TrafficAvoidance.msg` | `/<drone>/traffic/avoidance` | Onboard `drone_core` traffic-avoidance phase (`START`, `ESCALATED`, `CLEARED`, `ALERT_ONLY`), action (`HOLD`, `DESCEND_HOLD`, `LAND`, `RTL`), and PX4 ack result |
| `TrafficConflict.msg` | *(nested)* | Per-aircraft DAA conflict metrics (tier, shared altitude datum, range, bearing, relative altitude, CPA/well-clear timing) |
| `TrafficFeed.msg` | `/<drone>/traffic/feed`, `/<drone>/traffic/onboard` | Batch of cooperative air-traffic reports between `fleet_api` and onboard `traffic_bridge` |
| `TrafficReport.msg` | *(nested)* | Single cooperative aircraft report (24-bit ICAO, callsign, source, WGS84 lat/lon, pressure/HAE altitudes, course, ground/vertical speeds) |
| `TrafficStatus.msg` | `/<drone>/traffic/status` | 4 Hz onboard surveillance health, ownship altitudes, ASTM well-clear thresholds, and active `TrafficConflict[]` from `traffic_bridge` |
| `Waypoint.msg` | *(nested)* | Local-NED mission item (`MAV_FRAME_LOCAL_NED`, commands `16` waypoint, `20` RTL, `21` land) used by `UploadMission.srv` |

## Services (`srv/`)

| Service | Endpoint(s) | Description |
|---|---|---|
| `GetMissionStatus.srv` | `/<drone>/get_mission_status` | Query loaded mission state, active/paused/finished/failed flags, and waypoint progress (`current_item` / `total_items`) |
| `GetOnboardFlight.srv` | `/<drone>/get_onboard_flight` | List onboard flight index (`flight_id=""`) or stream chunked `.jsonl` telemetry samples and `.meta.json` from `flight_spooler` |
| `GetState.srv` | `/<drone>/get_state` | Query a snapshot of current pose, velocity, navigation/arming/landing states, GPS, and battery |
| `GotoLocation.srv` | `/<drone>/goto_location` | PX4-native reposition (`VEHICLE_CMD_DO_REPOSITION`) to local N/E meters from Home or global WGS84 lat/lon |
| `LzCommand.srv` | `/<drone>/lz_command` | Pilot override for an active `LZ_CHECK` (`LAND_NOW`, `DIVERT_TO` pad, or `CANCEL_CHECK` into Hold) |
| `MissionControl.srv` | `/<drone>/mission_control` | Control stored mission execution (`START`, `PAUSE`, `RESUME`, `STOP`, `CLEAR`) |
| `Orbit.srv` | `/<drone>/orbit` | PX4-native orbit (`VEHICLE_CMD_DO_ORBIT`) around a local N/E or global lat/lon center |
| `SetPosition.srv` | `/<drone>/set_position` | Set target local-NED position (`x`, `y`, `z`) and `yaw` in offboard position control mode |
| `Takeoff.srv` | `/<drone>/takeoff_to` | PX4-native takeoff (`VEHICLE_CMD_NAV_TAKEOFF` + arm) to a requested height in meters above PX4 Home |
| `UploadMission.srv` | `/<drone>/upload_mission` | Validate and store a complete `Waypoint[]` mission with configurable `cruise_speed` |

## Dependencies

- **ROS 2**: Humble (or newer)
- **Build / Interface Dependencies**: `ament_cmake`, `rosidl_default_generators`, `builtin_interfaces`, `std_msgs`
- **Runtime Dependencies**: `rosidl_default_runtime`, `builtin_interfaces`, `std_msgs`

## Usage

Build from the workspace root:

```bash
colcon build --packages-select drone_interfaces
```

Example service call from a ROS 2 Python node:

```python
from drone_interfaces.srv import SetPosition

request = SetPosition.Request()
request.x = 0.0
request.y = 0.0
request.z = -5.0  # 5 m above local NED origin
request.yaw = 0.0
response = client.call(request)
```

For overall project context, see the root [README.md](../../README.md) and [src/drone_core/README.md](../drone_core/README.md).

## License

Apache 2.0 — see [LICENSE](../../LICENSE).
