# PX4 sim camera models & optional 640x480 override

PX4 `v1.18.0` keeps its stock Gazebo models in `~/PX4-Autopilot-1.18/Tools/simulation/gz/models/` (outside this repository). DroneOS's 3-drone simulation uses our own HD 45-deg-down model in [config/sim/models/](../models/) by default, and keeps an optional `640x480` patch for PX4's stock `x500_mono_cam` here.

## Default: HD camera (`1280x960`) on all three drones

- [config/sim/models/mono_cam_hd/](../models/mono_cam_hd/): `1280x960` @ 15 Hz camera (HFOV `1.74` rad = `99.7` deg, VFOV ~`83.9` deg, sensor `imager`).
- [config/sim/models/x500_mono_cam_hd/](../models/x500_mono_cam_hd/): `x500` airframe (`PX4_SYS_AUTOSTART=4010`) mounting `mono_cam_hd` pitched **45 deg nose-down** (`0.785398` rad in FLU at `0.12 0.03 0.242` from `base_link`).
- **No manual copy or drop-in needed:** [config/sim/scripts/sim_env.sh](../scripts/sim_env.sh) defaults `SIM_MODEL=x500_mono_cam_hd` (`SIM_DRONES=3`), [config/sim/scripts/run.sh](../scripts/run.sh) (`droneos-px4@.service`) automatically points `PX4_GZ_MODELS` at `config/sim/models` when the model lives in this repo, and `droneos-bridge@.service` (`run.sh bridge`) bridges `/world/<world>/model/x500_mono_cam_hd_<instance>/link/camera_link/sensor/imager/image` to `/drone1/camera`, `/drone2/camera`, and `/drone3/camera`.
- `web_video_server` scales on request (`width=640&height=480` -> `640x480`, ~54 KB), keeping remote stream bandwidth low while onboard `object_detector` receives the full `1280x960` frame.
- Measured Gazebo RTF (120 s on the ground, with the detectors in [src/object_detector/README.md](../../../src/object_detector/README.md)): `0.837` with all three HD + detectors (`drone1` Edge TPU 22 passes, `drone2/3` CPU 8 passes); `0.899` (30 s) with all three HD and CPU detectors off; `0.952` (30 s) for single-drone HD (`/drone1/camera` ~10.7 Hz).

## Optional `640x480` override (`x500_mono_cam`)

- `x500_mono_cam/model.sdf`: 45-deg-down camera mount (`0.785398` rad pitch at `0.12 0.03 0.242`) for PX4's `640x480` 15 Hz `mono_cam` (`imager` sensor).
- `x500_mono_cam.patch`: diff against `~/PX4-Autopilot-1.18/Tools/simulation/gz` (nothing applies it automatically; note stock PX4 `v1.18.0`'s `mono_cam` uses sensor name `camera` at `1280x960` 30 Hz).

To test with `x500_mono_cam` in `~/PX4-Autopilot-1.18`:

```bash
cp config/sim/px4_models/x500_mono_cam/model.sdf ~/PX4-Autopilot-1.18/Tools/simulation/gz/models/x500_mono_cam/
SIM_MODEL=x500_mono_cam config/sim/scripts/sim_up.sh
```

`sim_up.sh` (and [config/sim/scripts/respawn_drone.sh](../scripts/respawn_drone.sh)) invokes [config/sim/scripts/restart_px4_clients.sh](../scripts/restart_px4_clients.sh) after PX4 restarts so running `PATROL` / landing / detector containers reconnect cleanly.
