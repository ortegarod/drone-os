# DroneOS simulation (PX4 SITL + Gazebo Harmonic, 3 drones)

## Run the sim

Requirements: Ubuntu 22.04, Gazebo Harmonic (`gz sim`), ROS 2 Humble (camera bridge, geofence loader),
`python3-gz-transport13` (walker), `pymavlink` (geofence loader). Tested with PX4 v1.18.0 (the same release the X500
flies, unmodified).

1. PX4 (unmodified checkout; docs.px4.io "Building the Code"):
   `git clone --recursive --branch v1.18.0 https://github.com/PX4/PX4-Autopilot ~/PX4-Autopilot-1.18 && cd ~/PX4-Autopilot-1.18 && make px4_sitl`
   `sim_env.sh` defaults `PX4_DIR` to `~/PX4-Autopilot-1.18` (override in `~/.config/droneos-sim/defaults.env`).
   With a shallow clone (`--depth 1`) the build fails in px_update_git_header.py (no tags): fetch the tag
   (`git fetch --depth 1 origin tag v1.18.0`).
2. This repo, cloned with `--recurse-submodules` (or `git submodule update --init`): `config/sim/install.sh` (systemd --user unit templates), `config/sim/scripts/prepare_assets.sh`
   (Fuel Baylands + our ogre2 patches -> `models/baylands_fixed/media`, ~300 MB, gitignored).
   It would also apply SITL-only patches from `px4_patches/` and `gz_model_patches/`; on v1.18.0 there are none
   (`scripts/test_px4_patches.py` keeps any future one SITL-only). The three v1.15.4 sim patches are fixed upstream:
   the POSIX hrt callout race that stopped every interval-scheduled module (PX4 9b62a1701d: the hrt lock is a
   recursive mutex held across the callout, `platforms/posix/src/px4/common/drv_hrt.cpp:84-91, 436-449`); the
   white-noise GPS of `sensor_gps_sim` (gz SITL no longer runs it: GPS comes from the gz navsat sensor with PX4's
   time-correlated noise, and `sensor_mag_sim` runs only with `SENS_EN_MAGSIM=1`, `px4-rc.gzsim:219-224`); and the x500
   accelerometer bias random walk (the v1.18 x500 IMU has white noise only, gz models 1a73e1f). The worlds load the
   gz magnetometer system, which the v1.18 x500 compass needs. A `rootfs/<instance>/parameters.bson` carried over from
   v1.15.4 may hold accel offsets learned under the old drifting IMU: set `CAL_ACC0_[XYZ]OFF` to 0 once.
3. Start: `config/sim/scripts/sim_up.sh` (default world `baylands`). Stop: `config/sim/scripts/sim_down.sh`.
   The uXRCE-DDS agent must listen on UDP `SIM_DDS_PORT` before PX4 SITL starts: `sim_up.sh` starts
   `SIM_AGENT_CONTAINER` (`micro_agent_service`) automatically if the container exists, and `run.sh px4` refuses to
   launch `./bin/px4` without a UDP listener on `SIM_DDS_PORT` (before its first session, stock PX4 v1.18.0's
   `SendTopicsSubs::reset()` closes unsubscribed slot `0` — `dataman`'s request fd in POSIX SITL's shared `filemap`;
   fixed upstream after v1.18.0 in `96e2f63660`). Once the first session connects, later agent restarts are safe.
   Then start the remaining DroneOS containers (drone_core x3, rosbridge, etc.): `docker/dev` compose files. Stop them with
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
(default `~/PX4-Autopilot-1.18`), `SIM_DRONES` (3), `SIM_INSTANCE_BASE` (0), `SIM_MODEL` (x500_mono_cam_hd: 1280x960
camera pitched 45 deg down), `SIM_GZ_PARTITION`, `SIM_DDS_PORT` (8888), `ROS_DOMAIN_ID`, `SIM_GUI`, `SIM_GEOFENCE`,
`SIM_RESTART_CONTAINERS`, `SIM_POST_UP`, `SIM_UNIT_PREFIX` (droneos). `SIM_RESTART_CONTAINERS` (e.g. the patrol, camera
and detector containers) are restarted by `scripts/restart_px4_clients.sh` after PX4 restarts: only those already
running, only while `SIM_AGENT_CONTAINER` (micro_agent_service) runs, and only once every PX4 DDS client exchanges data
with it. A stopped dev project is left alone (start it with `docker start` afterwards, micro_agent first). A second sim on the same machine (e.g. a second checkout) needs its own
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
    printf 'POSE_2=50,-62,0,0,0,0\nPOSE_3=-62,-48,0,0,0,0\n' > config/sim/worlds/local/mysite.env
    SIM_WORLD=mysite config/sim/scripts/sim_up.sh

`worlds/local/` is gitignored: keep real locations there, never in git. (Use any world SDF as the source, e.g.
`$PX4_DIR/Tools/simulation/gz/worlds/default.sdf`.) World env keys: POSE_1..3, HOME_GZ_X/Y, TARGETS, WALKER_LOOP_NE,
WORLD_SDF (see `worlds/baylands.env`).

Keep the Home pads far apart. On a return, the onboard landing check flies each drone to a standoff point
look_h / tan(camera pitch) from its pad, at look_h above the pad's ground, so every drone ends up at the same height.
look_h can be up to RTL_DESCEND_ALT plus the 3 m pause band (28 m), so with a 45° camera the standoff is 28 m away.
Its bearing is the approach direction or any of 8 compass points, so the footprint is a 28 m disc around the pad.
Add COM_POS_FS_EPH (5 m) of position error, and a 10 m gap between footprints needs pads ≥ 76 m apart.
The layout above has drone2 62 m S / 50 m E and drone3 48 m S / 62 m W of drone1.
`scripts/test_pad_spacing.py` checks every world env (committed and `local/`) against those values.

## Fence stop drill

`scripts/fence_stop_drill.py` (with pure ULog maths in `scripts/fence_stop_analysis.py`) measures how fast a drone approaches the PX4 geofence and ceiling under unsmoothed OFFBOARD velocity setpoints, how long PX4 takes to flag the breach and leave OFFBOARD for Hold/RTL, how far past the onboard fence or ceiling the drone travels, and the residual against the stopping model.

Run with the sim and fleet API up and BVLOS Mode off (pass the admin token via `FLEET_API_KEY`):

    FLEET_API_KEY=<admin-token> python3 config/sim/scripts/fence_stop_drill.py

PX4 holds the flight area (the property inset by the release margin) when the fleet API applies one, or the property itself otherwise. After uploading the temporary ±100 m test property (50 m ceiling), the drill reads the expected PX4 fence from `GET /api/v1/geofence`, verifies every drone's PX4 fence polygon and `GF_MAX_VER_DIST` read-back against it (within 0.05 m), and writes `results/fence_readback.json`. Combined vertical-horizontal (`VH`) runs start 6 m below PX4's ceiling, and the per-set summary (`summary.json` / `summary.txt`, written whenever at least one valid run is recorded) reports both the measurement verdict (latency and stopping-model residual limits) and the containment verdict (≥ 4 m inside the property boundary, ≥ 1 m below the property ceiling on vertical sets, and landed inside the flight area).

The script backs up the current geofence (mode `600`) to `~/.local/state/droneos/drill/<timestamp>/fence-backup.json` and writes numeric per-run JSON lines, read-back verification, worst-case summaries, and restore verification to `~/.local/state/droneos/drill/<timestamp>/results/` (outside the repo, with no coordinates). It restores both the backed-up fence and every original PX4 parameter on exit (verified by read-back, including on error or `Ctrl-C`).

## Layout

- `scripts/`: sim_up / sim_down / run.sh (unit entry point) / respawn_drone / restart_px4_clients / spawn_targets / place_target / rtf / prepare_assets / fence_stop_drill / fence_stop_analysis
- `systemd/`: 10 unit templates `droneos-{bridge,geofence,gui,gz,home,mavhub,px4,spooler,traffic,walker}@.service` (installed by `install.sh`)
- `models/`: x500_mono_cam_hd + mono_cam_hd (HD 45 deg camera), baylands_fixed (sdf + DAE patches)
- `worlds/`: `*.env` per world, `sdf/baylands.sdf`, `set_world_origin.py`, `local/` (gitignored)
- `walker/`: walking person for Follow tests; `px4_models/`: 640x480 camera patch for PX4's x500_mono_cam (optional)
