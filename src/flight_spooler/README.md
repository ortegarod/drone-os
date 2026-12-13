# flight_spooler

Onboard ROS 2 companion flight telemetry spooler (`flight_spooler.py`) and local MAVLink PX4 probe (`px4_companion_probe.py`).

## Overview

`flight_spooler` records continuous arm-to-disarm telemetry and onboard safety events locally on the drone's companion computer so flight records survive ground-link outages, process restarts, and power loss, then backfill to `fleet_api` on reconnect. Onboard DDS discovery is localhost-only (`config/dds/fastdds_localhost.xml`, `ipc: host`, and PX4 `UXRCE_DDS_PTCFG=1`), so recording continues across WAN/rosbridge link drops and onboard container restarts.

### ROS 2 Interfaces

- **Subscriptions**
  - `/<drone>/drone_state` (`drone_interfaces/msg/DroneState`, `BEST_EFFORT`) — telemetry and arming transitions
  - `/<drone>/traffic/status` (`drone_interfaces/msg/TrafficStatus`, `RELIABLE`) — onboard DAA warning start and clear transitions (with altitude datum and CPA/well-clear metrics)
  - `/<drone>/traffic/avoidance` (`drone_interfaces/msg/TrafficAvoidance`, `RELIABLE`) — onboard `drone_core` avoidance phases (`START`, `ESCALATED`, `CLEARED`, `ALERT_ONLY`) and actions (`DESCEND_HOLD`, `HOLD`, `LAND`, `RTL`)
  - `/<drone>/mode_completed` (`drone_interfaces/msg/ModeCompleted`, `RELIABLE`) — PX4 mode completions (including up to 5 s after disarm)
- **Publications**
  - `/<drone>/onboard_flights` (`std_msgs/msg/String` JSON, `RELIABLE` + `TRANSIENT_LOCAL`, republished every 5 s) — bounded ring-buffer flight index
  - `/<drone>/px4_companion_status` (`std_msgs/msg/String` JSON, `RELIABLE` + `TRANSIENT_LOCAL`, when `--companion-mavlink` is set) — PX4 firmware version, 10-hex git SHA, safety parameters, Open Drone ID status, and logger readiness
- **Service**
  - `/<drone>/get_onboard_flight` (`drone_interfaces/srv/GetOnboardFlight`) — chunked `.jsonl` sample and `.meta.json` reader for ground backfill

## Flight Record Guarantees

- **Arming transitions**: Only `arming_state == "DISARMED"` closes an active flight. Non-`ARMED` / non-`DISARMED` values (such as `"UNKNOWN"` during `drone_core` startup) leave the active flight open and increment `unknown_arming_samples`.
- **Height above Home**: Each sample carries `height_above_home`, drone_core's height above PX4 Home in metres (`null` while Home or the local position is unknown), and `home_valid`. The spooler keeps no Home of its own.
- **Home in flight metadata**: When a flight opens, `home` is drone_core's PX4 Home (`lat`, `lon`, `alt_amsl`, local `x`/`y`/`z`, `update_count`) and `home_unknown` is `false`; if Home is not valid yet, `home` is `null` and `home_unknown` is `true` until Home becomes valid during the flight, when `home` is filled in and `home_unknown` cleared. Every later change of PX4's `home_update_count` in flight is recorded as a `home_changed` event (new Home, `prev_update_count`, `moved_m`, and `at`: `arming` / `takeoff` when it falls within 10 s of either, since PX4 sets Home itself then, `flight` otherwise); `home` keeps the Home the flight started with.
- **Mid-flight restart**: On startup, if the newest flight on disk is incomplete and the first `ARMED` sample arrives within 120 s (wall clock) of its last recorded sample, the spooler resumes that flight (`resumed_after_gap` records the gap in seconds) keeping the original `id`, `home`, and `events`.
- **Older recordings**: Flights recorded by earlier versions carry `agl` in their samples (height above the local z last seen disarmed) and `home_z` in their metadata instead. They are loaded, resumed and reported as before; the fleet API reads `height_above_home` and falls back to `agl`.
- **Torn writes, orphan metadata & crash recovery**: Reload and `GetOnboardFlight` parse `.jsonl` files line by line in binary mode, skipping partial or NUL-filled lines, counting `truncated_lines`, setting `interrupted: true`, and preserving `events` and extra metadata keys. Orphan `.meta.json` files with no `.jsonl` file are never deleted; they are kept on disk and indexed with `samples_missing: true` (`samples_count: 0`) so DAA/failsafe events still appear in flight reports. Every flight file on disk remains in the index so `max_flights` and the 512 MiB disk cap apply cleanly. Callback I/O errors are caught and logged at `error` (throttled) so transient disk faults cannot crash the node.
- **PX4 `.ulg` SHA-256 resolution (fail closed)**:
  - **MAVLink (`--mavlink`, used in both simulation and hardware)**: Waits up to 5 s for an inbound PX4 `HEARTBEAT` (sysid/compid 1) before sending `LOG_REQUEST_LIST`, matches `LOG_ENTRY` strictly when `time_utc` (file `st_mtime`) is within `[arm_time - 5 s, disarm_time + 120 s]` (PX4 v1.18 renumbers its logs on every `LOG_REQUEST_LIST` and sends `last_log_num = num_logs`, `src/modules/mavlink/mavlink_log_handler.cpp:269-288, 501-510`, so the list is complete when ids `0..num_logs-1` have arrived and a gap means asking for the whole list again; before downloading, one byte of another log is requested so PX4 reopens the chosen id instead of a file it kept open under that id, `:312-331`), and streams `LOG_DATA` under a progress-based ceiling (`max(60 s, size / --ulog-min-rate-Bps + 30 s)` up to `--ulog-max-s`) with `--ulog-stall-s` no-progress detection and single re-request per gap. Flight metadata shows `px4_ulog_status: "pending"` with `px4_ulog_bytes` until complete, aborts cleanly with `LOG_REQUEST_END` on re-arm, retries pending/stalled flights on startup while disarmed (the ceiling counts only the bytes still missing, and hitting it is a stall), continues an interrupted download from the bytes already received, also after a spooler restart (kept in `.<flight_id>.ulg.part` plus a `.json` checkpoint in `--dir`, fsync'd about every second and deleted when the log completes or fails), and records `px4_ulog_file: null`, `px4_log_id`, `px4_log_mtime_utc`, `px4_ulog_download_s`, and `px4_ulog_rate_Bps`.
  - **Simulation cross-check (`--ulog-crosscheck-dir`)**: Never used as a primary source. After MAVLink resolution succeeds (`ok`), hashes the matching on-disk `.ulg` file and sets `px4_ulog_crosscheck` (`"match"`, `"mismatch"`, `"not_found"`, or `"not_stable"` if the file is still growing past the settle deadline); a SHA-256 mismatch marks `px4_ulog_status: "error"`.

## PX4 Companion Probe

`px4_companion_probe.py` polls `AUTOPILOT_VERSION` (extracting the 5-byte / 10-hex git hash from `flight_custom_version`) and the safety parameters (`CONTRACT_PARAMS`: every key pinned in `config/bvlos_release.json` including `NAV_TRAFF_*`, `SENS_BARO_QNH`, `RTL_DESCEND_ALT` and `RTL_LAND_DELAY`, plus RC loss, battery thresholds, flight time and `MPC_XY_CRUISE`) plus `SDLOG_BACKEND` (the logger counts as enabled when bit 0, SD-card logging, is set: PX4 v1.18 has no `SDLOG_MODE = -1` and starts no logger when `SDLOG_BACKEND = 0`, `src/modules/logger/module.yaml:32-44`, `ROMFS/px4fmu_common/init.d/rc.logging:55-58`) without sending `HEARTBEAT`, and tracks `mavlink_rx_age_s` from inbound PX4 packets (`HEARTBEAT`, `AUTOPILOT_VERSION`, `PARAM_VALUE`, `OPEN_DRONE_ID_ARM_STATUS`) so the pre-flight gate fails within 5 s of MAVLink link loss. When no PX4 response has arrived within 30 s (`px4_link_ok: false`), it publishes `px4_firmware_version`, `px4_git_sha`, `px4_params`, `com_arm_odid`, and `px4_sdlog_mode` as `null` and `onboard_logger_ok: false` with `onboard_logger_reason`, and clears cached parameters on reconnect so values from a previous PX4 boot are never reused.

## Testing

```bash
pytest-3 -q -p no:cacheprovider src/flight_spooler
```
