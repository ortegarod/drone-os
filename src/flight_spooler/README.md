# flight_spooler

Onboard ROS 2 companion flight telemetry spooler (`flight_spooler.py`) and local MAVLink PX4 probe (`px4_companion_probe.py`).

## Overview

`flight_spooler` records continuous arm-to-disarm telemetry and onboard safety events locally on the drone's companion computer so flight records survive ground-link outages, process restarts, and power loss, then backfill to `fleet_api` on reconnect. (Note: once DDS peers have discovered each other, recording continues across WAN/rosbridge link drops; while `ROS_DISCOVERY_SERVER` is remote and `drone_core` whitelists `tailscale0` only, a container restart during a WAN outage loses DDS discovery until the link returns.)

### ROS 2 Interfaces

- **Subscriptions**
  - `/<drone>/drone_state` (`drone_interfaces/msg/DroneState`, `BEST_EFFORT`) — telemetry and arming transitions
  - `/<drone>/traffic_conflict` (`std_msgs/msg/String` JSON, `RELIABLE`) — onboard ADS-B warning-tier conflicts
  - `/<drone>/traffic_avoidance` (`std_msgs/msg/String` JSON, `RELIABLE`) — onboard `drone_core` avoidance aborts
  - `/<drone>/mode_completed` (`drone_interfaces/msg/ModeCompleted`, `RELIABLE`) — PX4 mode completions (including up to 5 s after disarm)
- **Publications**
  - `/<drone>/onboard_flights` (`std_msgs/msg/String` JSON, `RELIABLE` + `TRANSIENT_LOCAL`, republished every 5 s) — bounded ring-buffer flight index
  - `/<drone>/px4_companion_status` (`std_msgs/msg/String` JSON, `RELIABLE` + `TRANSIENT_LOCAL`, when `--companion-mavlink` is set) — PX4 firmware version, 10-hex git SHA, safety parameters, Open Drone ID status, and logger readiness
- **Service**
  - `/<drone>/get_onboard_flight` (`drone_interfaces/srv/GetOnboardFlight`) — chunked `.jsonl` sample and `.meta.json` reader for ground backfill

## Flight Record Guarantees

- **Arming transitions**: Only `arming_state == "DISARMED"` updates the ground altitude reference or closes an active flight. Non-`ARMED` / non-`DISARMED` values (such as `"UNKNOWN"` during `drone_core` startup) leave the active flight and `home_z` unchanged and increment `unknown_arming_samples`.
- **Mid-flight restart & ground reference**: On startup, if the newest flight on disk is incomplete and the first `ARMED` sample arrives within 120 s (wall clock) of its last recorded sample, the spooler resumes that flight (`resumed_after_gap` records the gap in seconds) keeping the original `id`, `home_z`, and `events`. If a new flight starts with no prior `DISARMED` ground reference, `home_z` and sample `agl` are recorded as `null` with `home_unknown: true` rather than taking an airborne altitude as Home.
- **Torn writes, orphan metadata & crash recovery**: Reload and `GetOnboardFlight` parse `.jsonl` files line by line in binary mode, skipping partial or NUL-filled lines, counting `truncated_lines`, setting `interrupted: true`, and preserving `events` and extra metadata keys. Orphan `.meta.json` files with no `.jsonl` file are never deleted; they are kept on disk and indexed with `samples_missing: true` (`samples_count: 0`) so DAA/failsafe events still appear in flight reports. Every flight file on disk remains in the index so `max_flights` and the 512 MiB disk cap apply cleanly. Callback I/O errors are caught and logged at `error` (throttled) so transient disk faults cannot crash the node.
- **PX4 `.ulg` SHA-256 resolution (fail closed)**:
  - **SITL (`--ulog-dir`)**: Candidate discovery and file-stability polling use independent monotonic deadlines. If the `.ulg` keeps changing past the settle deadline, no hash is attached and `px4_ulog_status` is set to `"not_stable"` (`"not_found"` if absent, `"ok"` when finalized).
  - **Companion MAVLink (`--mavlink`)**: Matches `LOG_ENTRY` strictly when `time_utc` (file `st_mtime`) is within `[arm_time - 5 s, disarm_time + 120 s]`, never falling back to older logs or highest log ID. When multiple entries qualify, chooses the entry closest after disarm and marks `px4_ulog_status: "ambiguous"` (`px4_ulog_ambiguous: true`). Records `px4_ulog_file: null`, `px4_log_id`, and ISO-8601 `px4_log_mtime_utc` (last-modified time) instead of synthesizing a file path.

## PX4 Companion Probe

`px4_companion_probe.py` polls `AUTOPILOT_VERSION` (extracting the 5-byte / 10-hex git hash from `flight_custom_version`) and the 26 pinned safety parameters plus `SDLOG_MODE` without sending `HEARTBEAT`. When no PX4 response has arrived within 30 s (`px4_link_ok: false`), it publishes `px4_firmware_version`, `px4_git_sha`, `px4_params`, `com_arm_odid`, and `px4_sdlog_mode` as `null` and `onboard_logger_ok: false` with `onboard_logger_reason`, and clears cached parameters on reconnect so values from a previous PX4 boot are never reused.

## Testing

```bash
pytest-3 -q -p no:cacheprovider src/flight_spooler
```
