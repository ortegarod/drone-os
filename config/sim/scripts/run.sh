#!/bin/bash
# Entry point of the <prefix>-<component>@<instance> units (systemd/*.service). <instance> = SIM_NAME, or
# SIM_NAME-N for per-drone units (N = 1..SIM_DRONES). Reads the state written by sim_up.sh.
comp=$1; arg=$2; name=$arg; n=
case $comp in px4|mavhub|geofence|spooler|traffic) name=${arg%-*}; n=${arg##*-} ;; esac
st=$HOME/.config/droneos-sim/state/$name.env
[ -f "$st" ] || { echo "no $st: run sim_up.sh first" >&2; exit 1; }
. "$st"
if [ -n "$SIM_GZ_PARTITION" ]; then export GZ_PARTITION=$SIM_GZ_PARTITION; else unset GZ_PARTITION; fi
export GZ_SIM_RESOURCE_PATH=$GZ_RES ROS_DOMAIN_ID
i=$(( SIM_INSTANCE_BASE + ${n:-1} - 1 ))
case $comp in
  gz)  exec /usr/bin/gz sim --verbose=1 -r -s "$WORLD_SDF" ;;
  gui) export DISPLAY=$SIM_DISPLAY; [ -n "$SIM_XAUTHORITY" ] && export XAUTHORITY=$SIM_XAUTHORITY; exec /usr/bin/gz sim -g ;;
  px4)
    # PX4 standalone mode: we run gz ourselves (docs.px4.io sim_gazebo_gz "Standalone Mode"); PX4 spawns
    # <SIM_MODEL>/model.sdf as <SIM_MODEL>_<instance> at PX4_GZ_MODEL_POSE (px4-rc.simulator, GZBridge.cpp:75).
    eval pose=\$POSE_$n
    cd "$PX4_DIR/build/px4_sitl_default" || exit 1
    rm -f /tmp/px4-daemon-app-$i.lock /tmp/px4_lock-$i /tmp/px4-sock-$i
    export PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=$SIM_WORLD PX4_SIM_MODEL=gz_$SIM_MODEL PX4_SYS_AUTOSTART=$SIM_AIRFRAME \
      PX4_GZ_MODEL_POSE=$pose PX4_UXRCE_DDS_PORT=$SIM_DDS_PORT PX4_GZ_MODELS=$PX4_DIR/Tools/simulation/gz/models HEADLESS=1
    exec ./bin/px4 -i $i ;;
  bridge)
    . "$SIM_ROS_SETUP"
    topics=(); remaps=()
    for d in $(seq 1 $SIM_DRONES); do
      t=/world/$SIM_WORLD/model/${SIM_MODEL}_$((SIM_INSTANCE_BASE + d - 1))/link/camera_link/sensor/imager/image
      topics+=("$t@sensor_msgs/msg/Image@gz.msgs.Image"); remaps+=(--remap "$t:=/drone$d/camera")
    done
    exec ros2 run ros_gz_bridge parameter_bridge "${topics[@]}" --ros-args "${remaps[@]}" ;;
  walker)
    [ -z "$WALKER_LOOP_NE" ] && { echo "world $SIM_WORLD has no WALKER_LOOP_NE: no walker"; exit 0; }
    export WALKER_WORLD=$SIM_WORLD WALKER_HOME_GZ=$HOME_GZ_X,$HOME_GZ_Y WALKER_LOOP_NE PYTHONUNBUFFERED=1
    exec python3 "$SIM_DIR/walker/walker_mover.py" ;;
  mavhub)
    # SITL instance i: PX4 onboard MAVLink binds 14580+i and pushes to 14540+i (px4-rc.mavlink:4-5,28).
    # Fan out dedicated localhost UDP ports: 14600+i*10 (geofence), +1 (spooler/params), +2 (traffic), +9 (listen).
    base=$((14600 + i * 10))
    exec python3 -u "$REPO_DIR/src/geofence_loader/mavlink_hub.py" \
      --upstream "udp:127.0.0.1:$((14580 + i))" \
      --upstream-bind "127.0.0.1:$((14540 + i))" \
      --listen "127.0.0.1:$((base + 9))" \
      --peer "127.0.0.1:$base" \
      --peer "127.0.0.1:$((base + 1))" \
      --peer "127.0.0.1:$((base + 2))" ;;
  geofence)
    # SITL: dedicated local MAVLink port 14600+i*10 via mavhub + FastDDS UDPv4 profile matching Docker containers
    . "$SIM_ROS_SETUP"
    [ -f "$REPO_DIR/install/setup.bash" ] && . "$REPO_DIR/install/setup.bash"
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export FASTRTPS_DEFAULT_PROFILES_FILE="$REPO_DIR/config/fastdds/fastdds_config_dev_simple.xml"
    exec python3 -u "$REPO_DIR/src/geofence_loader/geofence_loader.py" --drone "drone$n" \
      --mavlink "udpin:127.0.0.1:$((14600 + i * 10))" --sysid "$((i + 1))" ;;
  spooler)
    # SITL: local DDS subscription to /droneN/drone_state + PX4 rootfs/<i>/log .ulg SHA-256 (MAVLink fallback +1)
    . "$SIM_ROS_SETUP"
    [ -f "$REPO_DIR/install/setup.bash" ] && . "$REPO_DIR/install/setup.bash"
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export FASTRTPS_DEFAULT_PROFILES_FILE="$REPO_DIR/config/fastdds/fastdds_config_dev_simple.xml"
    ULOG_DIR="$PX4_DIR/build/px4_sitl_default/rootfs/$i/log"
    [ ! -d "$ULOG_DIR" ] && [ "$i" = 0 ] && [ -d "$PX4_DIR/build/px4_sitl_default/rootfs/log" ] && ULOG_DIR="$PX4_DIR/build/px4_sitl_default/rootfs/log"
    exec python3 -u "$REPO_DIR/src/flight_spooler/flight_spooler.py" \
      --drone "drone$n" --ulog-dir "$ULOG_DIR" --mavlink "udpin:127.0.0.1:$((14601 + i * 10))" --sysid "$((i + 1))" \
      --companion-mavlink "udpout:127.0.0.1:$((14609 + i * 10))" \
      --companion-file "$HOME/.local/state/droneos/px4_companion_drone$n.json" ;;
  traffic)
    # SITL: ADS-B traffic bridge on the mavhub traffic peer 14602+i*10; never sends HEARTBEAT
    . "$SIM_ROS_SETUP"
    [ -f "$REPO_DIR/install/setup.bash" ] && . "$REPO_DIR/install/setup.bash"
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export FASTRTPS_DEFAULT_PROFILES_FILE="$REPO_DIR/config/fastdds/fastdds_config_dev_simple.xml"
    exec python3 -u "$REPO_DIR/src/traffic_bridge/traffic_bridge.py" --drone "drone$n" \
      --mavlink "udpin:127.0.0.1:$((14602 + i * 10))" --sysid "$((i + 1))" ;;
  *) echo "unknown component $comp" >&2; exit 2 ;;
esac
