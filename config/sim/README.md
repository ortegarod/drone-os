# DroneOS simulation (PX4 SITL + Gazebo Harmonic, 3 drones)

## Run the sim

Requirements: Ubuntu 22.04, Gazebo Harmonic (`gz sim`), ROS 2 Humble (camera bridge, geofence loader),
`python3-gz-transport13` (walker), `pymavlink` (geofence loader). Tested with PX4 v1.15.4.

1. PX4 (unmodified checkout; docs.px4.io "Building the Code"):
   `git clone --recursive --branch v1.15.4 https://github.com/PX4/PX4-Autopilot ~/PX4-Autopilot && cd ~/PX4-Autopilot && make px4_sitl`
   With a shallow clone (`--depth 1`) the build fails in px_update_git_header.py (no tags): fetch the tag
   (`git fetch --depth 1 origin tag v1.15.4`) and tag NuttX (`git -C platforms/nuttx/NuttX/nuttx tag nuttx-10.3.0`).
2. This repo, cloned with `--recurse-submodules` (or `git submodule update --init`): `config/sim/install.sh` (systemd --user unit templates), `config/sim/scripts/prepare_assets.sh`
   (Fuel Baylands + our ogre2 patches -> `models/baylands_fixed/media`, ~300 MB, gitignored).
   It also applies `px4_patches/` to the PX4 tree (then `make px4_sitl` again). `sensor_sim_noise.patch` only
   touches PX4's SITL sensor modules (`sensor_gps_sim`, `sensor_mag_sim`, built for simulation only): stock v1.15.4
   adds fresh white noise to every GPS sample (0.5 m vertical at 8 Hz) and ~10x a real compass's noise to the mag,
   so EKF2's at-rest drift and yaw checks dropped `can_arm` on parked drones several times a minute. The GPS error
   becomes PX4 v1.16's time-correlated model (GZBridge::addGpsNoise); no PX4 check or parameter changes.
   `px4_patches/hrt_callout_requeue.patch` fixes a race in PX4's POSIX hrt (`platforms/posix`, SITL only; a NuttX
   flight controller runs callouts in the timer interrupt): a periodic callout runs unlocked, and when its work item
   re-arms itself meanwhile (GyroCalibration on every arm and disarm), the callout was queued twice, which dropped
   every callout behind it. All interval-scheduled modules then stopped (sim GPS, mag and battery, load_mon), so a
   drone lost GPS right after takeoff and failsafed to Descend until PX4 restarted.
3. Start: `config/sim/scripts/sim_up.sh` (default world `baylands`). Stop: `config/sim/scripts/sim_down.sh`.
   Then the DroneOS containers (micro agent, drone_core x3, rosbridge): `docker/dev` compose files. Stop them with
   `docker compose -p dev stop`, which stops patrol/landing/drone_core before the micro agent (depends_on), so their
   PX4 mode unregister goes out; `docker stop` of every container at once doesn't keep that order.
   The onboard landing-spot check needs `drone_interfaces` and `drone_landing` built into `install/`
   (`colcon build --packages-select drone_interfaces px4_ros2_cpp drone_patrol drone_landing`, then restart the
   geofence units so they publish `/droneN/landing_pads`) and two more compose files:
   `docker/dev/docker-compose.landing.yml` (LZ_CHECK, one per drone; an overlay on `docker-compose.dev.yml`) and the `lz_assessor*` services in
   `docker/dev/docker-compose.object_detector.yml`. `px4_params.txt` sets the Return pause it uses
   (`RTL_DESCEND_ALT 25`, `RTL_LAND_DELAY 30`).
4. DDS: the host units (login user) and the containers (root) load the same Fast DDS profile,
   `config/dds/fastdds_localhost.xml` (UDP on 127.0.0.1, no shared memory), so they see each other. Don't set
   `ROS_LOCALHOST_ONLY=1` in a shell you use to talk to the sim: it adds shared memory back and that shell won't see
   root's nodes. Use `export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/config/dds/fastdds_localhost.xml` instead.
5. CPU: three drones plus all three CPU object detectors (`object_detector2/3` have no Coral) load a 24-thread
   desktop to ~17. The `can_arm` drops once blamed on that load were the stock SITL sensor noise (see 2): they
   happened at the same rate without load, and our nodes answered PX4's arming-check requests within 7 ms.

Settings (environment or `~/.config/droneos-sim/defaults.env`, see `scripts/sim_env.sh`): `SIM_WORLD`, `PX4_DIR`
(default `~/PX4-Autopilot`), `SIM_DRONES` (3), `SIM_INSTANCE_BASE` (0), `SIM_MODEL` (x500_mono_cam_hd: 1280x960
camera pitched 45 deg down), `SIM_GZ_PARTITION`, `SIM_DDS_PORT` (8888), `ROS_DOMAIN_ID`, `SIM_GUI`, `SIM_GEOFENCE`,
`SIM_POST_UP`, `SIM_UNIT_PREFIX` (droneos). A second sim on the same machine (e.g. a second checkout) needs its own
SIM_NAME, SIM_GZ_PARTITION, SIM_INSTANCE_BASE, SIM_DDS_PORT and ROS_DOMAIN_ID, and its own units:
`install.sh --prefix NAME` + `SIM_UNIT_PREFIX=NAME`. Tested: SIM_NAME=proof SIM_UNIT_PREFIX=proof
SIM_GZ_PARTITION=droneos_proof SIM_INSTANCE_BASE=10 SIM_DDS_PORT=8899 ROS_DOMAIN_ID=42 next to a running main sim.

How it maps to PX4: we run `gz sim` ourselves and PX4 in standalone mode (docs.px4.io sim_gazebo_gz, "Standalone
Mode": `PX4_GZ_STANDALONE=1`, `PX4_GZ_WORLD`, `PX4_GZ_MODEL_POSE`, `PX4_SIM_MODEL`). PX4 spawns `<model>_<instance>`
(gz_bridge GZBridge.cpp:75). Models are found through `GZ_SIM_RESOURCE_PATH` = config/sim/models + PX4's
Tools/simulation/gz/models (PX4 itself only builds that path from `PX4_GZ_MODELS`/`PX4_GZ_WORLDS` when it starts gz,
px4-rc.simulator:70-82; not documented on the sim_gazebo_gz page). Headless params (no RC/GCS) are in
`px4_params.txt`, applied with `param set-default` instead of editing PX4 airframes. The px4 unit applies it on every
start (`ExecStartPost=run.sh px4-baseline`), so sim_up, respawn_drone.sh and a bare
`systemctl --user restart droneos-px4@<sim>-N` all come back with it; log: `journalctl --user -t droneos-px4-baseline@<sim>-N`.
After pulling a change to `systemd/`, re-run `install.sh`.

## Your own location

The simulated GPS comes from the world's `<spherical_coordinates>` (gz NavSat -> GZBridge::navSatCallback);
`PX4_HOME_LAT/LON/ALT` only applies to SIH / Gazebo Classic (px4-rc.simulator:7-17). One command makes a world:

    config/sim/worlds/set_world_origin.py config/sim/worlds/sdf/default.sdf config/sim/worlds/local/mysite.sdf \
        --name mysite --lat LAT --lon LON --elev GROUND_MSL_M
    printf 'POSE_2=0,-4,0,0,0,0\nPOSE_3=4,0,0,0,0,0\n' > config/sim/worlds/local/mysite.env
    SIM_WORLD=mysite config/sim/scripts/sim_up.sh

`worlds/local/` is gitignored: keep real locations there, never in git. (Use any world SDF as the source, e.g.
`$PX4_DIR/Tools/simulation/gz/worlds/default.sdf`.) World env keys: POSE_1..3, HOME_GZ_X/Y, TARGETS, WALKER_LOOP_NE,
WORLD_SDF (see `worlds/baylands.env`).

## Fence stop drill

`scripts/fence_stop_drill.py` (with pure ULog maths in `scripts/fence_stop_analysis.py`) measures how fast a drone approaches the PX4 geofence and ceiling under unsmoothed OFFBOARD velocity setpoints, how long PX4 takes to flag the breach and leave OFFBOARD for Hold/RTL, how far past the onboard fence or ceiling the drone travels, and the residual against the stopping model.

Run with the sim and fleet API up and BVLOS Mode off (pass the admin token via `FLEET_API_KEY`):

    FLEET_API_KEY=<admin-token> python3 config/sim/scripts/fence_stop_drill.py

PX4 holds the flight area (the property inset by the release margin) when the fleet API applies one, or the property itself otherwise. After uploading the temporary ±100 m test property (50 m ceiling), the drill reads the expected PX4 fence from `GET /api/v1/geofence`, verifies every drone's PX4 fence polygon and `GF_MAX_VER_DIST` read-back against it (within 0.05 m), and writes `results/fence_readback.json`. Combined vertical-horizontal (`VH`) runs start 6 m below PX4's ceiling, and the per-set summary (`summary.json` / `summary.txt`, written whenever at least one valid run is recorded) reports both the measurement verdict (latency and stopping-model residual limits) and the containment verdict (≥ 4 m inside the property boundary, ≥ 1 m below the property ceiling on vertical sets, and landed inside the flight area).

The script backs up the current geofence (mode `600`) to `~/.local/state/droneos/drill/<timestamp>/fence-backup.json` and writes numeric per-run JSON lines, read-back verification, worst-case summaries, and restore verification to `~/.local/state/droneos/drill/<timestamp>/results/` (outside the repo, with no coordinates). It restores both the backed-up fence and every original PX4 parameter on exit (verified by read-back, including on error or `Ctrl-C`).

## Layout

- `scripts/`: sim_up / sim_down / run.sh (unit entry point) / spawn_targets / rtf / prepare_assets / fence_stop_drill / fence_stop_analysis
- `systemd/`: unit templates `droneos-{gz,gui,px4,bridge,walker,geofence}@.service` (installed by install.sh)
- `models/`: x500_mono_cam_hd + mono_cam_hd (HD 45 deg camera), baylands_fixed (sdf + DAE patches)
- `worlds/`: `*.env` per world, `sdf/baylands.sdf`, `set_world_origin.py`, `local/` (gitignored)
- `walker/`: walking person for Follow tests; `px4_models/`: 640x480 camera patch for PX4's x500_mono_cam (optional)
