#!/bin/bash
# Entry point of the <prefix>-<component>@<instance> units (systemd/*.service). <instance> = SIM_NAME, or
# SIM_NAME-N for per-drone units (N = 1..SIM_DRONES). Reads the state written by sim_up.sh.
comp=$1; arg=$2; name=$arg; n=
case $comp in px4|px4-baseline|mavhub|geofence|spooler|traffic|home) name=${arg%-*}; n=${arg##*-} ;; esac
st=$HOME/.config/droneos-sim/state/$name.env
[ -f "$st" ] || { echo "no $st: run sim_up.sh first" >&2; exit 1; }
. "$st"
if [ -n "$SIM_GZ_PARTITION" ]; then export GZ_PARTITION=$SIM_GZ_PARTITION; else unset GZ_PARTITION; fi
export GZ_SIM_RESOURCE_PATH=$GZ_RES ROS_DOMAIN_ID
i=$(( SIM_INSTANCE_BASE + ${n:-1} - 1 ))
# Same DDS transport profile as every container (UDPv4 on 127.0.0.1, no shared memory): these units run as the
# login user, the containers as root, and both must see each other. ROS_LOCALHOST_ONLY would add SHM back.
dds_localhost() {
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$REPO_DIR/config/dds/fastdds_localhost.xml
  unset ROS_LOCALHOST_ONLY
  [ -r "$FASTRTPS_DEFAULT_PROFILES_FILE" ] || { echo "missing $FASTRTPS_DEFAULT_PROFILES_FILE" >&2; exit 1; }
}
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
  px4-baseline)
    # ExecStartPost of the px4 unit, so every start (sim_up.sh, respawn_drone.sh, a bare restart, Restart=) applies
    # the DroneOS PX4 parameter baseline (px4_params.txt) with set-default: values a user/tool set (saved) still win.
    exec > >(systemd-cat -t "$SIM_UNIT_PREFIX-px4-baseline@$arg") 2>&1
    B=$PX4_DIR/build/px4_sitl_default/bin
    # rcS starts uxrce_dds_client after the airframe defaults and navigator, so once it runs our defaults stick
    for t in $(seq 1 150); do timeout 3 "$B/px4-uxrce_dds_client" --instance $i status >/dev/null 2>&1 && break; sleep 1; done
    timeout 3 "$B/px4-uxrce_dds_client" --instance $i status >/dev/null 2>&1 || { echo "PX4 instance $i not up in 150 s: baseline NOT applied"; exit 1; }
    n_set=0; n_fail=0
    while read -r p v; do
      if timeout 3 "$B/px4-param" --instance $i set-default "$p" "$v" >/dev/null 2>&1; then n_set=$((n_set + 1)); else n_fail=$((n_fail + 1)); echo "set-default $p $v failed"; fi
    done < <(grep -vE '^\s*(#|$)' "$SIM_DIR/px4_params.txt")
    # PX4 v1.15.4 Navigator reads NAV_TRAFF_* only in its constructor (navigator_main.cpp:115; params_update() at :130
    # does not refresh them), and uxrce_dds_client reads UXRCE_DDS_PTCFG only when opening a session
    # (uxrce_dds_client.cpp:352), so restart both on the ground to pick up the baseline.
    # A module stop returns before the module has exited (ModuleBase waits up to 5 s), and a start while it still
    # runs is a no-op, so wait for "not running" before starting, then confirm it runs.
    restart_module() {  # <module> <start args...>
      local m=$1 t k; shift
      for k in 1 2; do
        timeout 10 "$B/px4-$m" --instance $i stop >/dev/null 2>&1
        for t in $(seq 1 50); do timeout 3 "$B/px4-$m" --instance $i status 2>&1 | grep -q 'not running' && break; sleep 0.2; done
        timeout 10 "$B/px4-$m" --instance $i start "$@" >/dev/null 2>&1
        for t in $(seq 1 25); do timeout 3 "$B/px4-$m" --instance $i status 2>&1 | grep -q 'Running' && return 0; sleep 0.2; done
        echo "$m did not come back (try $k)"
      done
      return 1
    }
    uxrce_ns=(); [ "$i" -gt 0 ] && uxrce_ns=(-n "px4_$i")
    restart_module navigator || n_fail=$((n_fail + 1))
    restart_module uxrce_dds_client -t udp -h 127.0.0.1 -p "$SIM_DDS_PORT" "${uxrce_ns[@]}" || n_fail=$((n_fail + 1))
    # The logger takes SDLOG_MODE / SDLOG_PROFILE only at start, and rcS started it with its own SITL defaults (boot
    # until disarm, profile 131): restart it with the baseline's, the start arguments rc.logging would give.
    log_mode=$(awk '$1 == "SDLOG_MODE" {print $2}' "$SIM_DIR/px4_params.txt")
    log_args=(-b 1000 -t -p ekf2_timestamps)
    case "$log_mode" in 1) log_args+=(-e) ;; 2) log_args+=(-f) ;; 3) log_args+=(-x) ;; 4) log_args+=(-a) ;; esac
    restart_module logger "${log_args[@]}" || n_fail=$((n_fail + 1))
    echo "PX4 instance $i: baseline applied ($n_set params), navigator, uxrce_dds_client and logger restarted, $n_fail failures"
    [ "$n_fail" = 0 ] ;;
  bridge)
    . "$SIM_ROS_SETUP"
    dds_localhost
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
    # Fan out dedicated localhost UDP ports: 14600+i*10 (geofence), +1 (spooler/params), +2 (traffic), +3 (home),
    # +9 (listen).
    base=$((14600 + i * 10))
    exec python3 -u "$REPO_DIR/src/geofence_loader/mavlink_hub.py" \
      --upstream "udp:127.0.0.1:$((14580 + i))" \
      --upstream-bind "127.0.0.1:$((14540 + i))" \
      --listen "127.0.0.1:$((base + 9))" \
      --peer "127.0.0.1:$base" \
      --peer "127.0.0.1:$((base + 1))" \
      --peer "127.0.0.1:$((base + 2))" \
      --peer "127.0.0.1:$((base + 3))" ;;
  geofence)
    # SITL: dedicated local MAVLink port 14600+i*10 via mavhub + the containers' localhost-only DDS profile
    . "$SIM_ROS_SETUP"
    [ -f "$REPO_DIR/install/setup.bash" ] && . "$REPO_DIR/install/setup.bash"
    dds_localhost
    exec python3 -u "$REPO_DIR/src/geofence_loader/geofence_loader.py" --drone "drone$n" \
      --mavlink "udpin:127.0.0.1:$((14600 + i * 10))" --sysid "$((i + 1))" ;;
  spooler)
    # SITL: local DDS subscription to /droneN/drone_state + MAVLink .ulg SHA-256 (+1), cross-checked against rootfs/<i>/log
    # SITL logs ~206 KiB/s armed even with the X500's SDLOG_PROFILE 1 (SITL builds log the EKF topics at full rate):
    # 256 MiB, the hardware cap (~75 MiB for a 25 min X500 flight), would end at ~21 min; 768 MiB covers ~60 min.
    . "$SIM_ROS_SETUP"
    [ -f "$REPO_DIR/install/setup.bash" ] && . "$REPO_DIR/install/setup.bash"
    dds_localhost
    ULOG_DIR="$PX4_DIR/build/px4_sitl_default/rootfs/$i/log"
    [ ! -d "$ULOG_DIR" ] && [ "$i" = 0 ] && [ -d "$PX4_DIR/build/px4_sitl_default/rootfs/log" ] && ULOG_DIR="$PX4_DIR/build/px4_sitl_default/rootfs/log"
    exec python3 -u "$REPO_DIR/src/flight_spooler/flight_spooler.py" \
      --drone "drone$n" --ulog-crosscheck-dir "$ULOG_DIR" --mavlink "udpin:127.0.0.1:$((14601 + i * 10))" --sysid "$((i + 1))" \
      --companion-mavlink "udpout:127.0.0.1:$((14609 + i * 10))" \
      --companion-file "$HOME/.local/state/droneos/px4_companion_drone$n.json" \
      --ulog-max-bytes $((768 * 1024 * 1024)) ;;
  traffic)
    # SITL: ADS-B traffic bridge on the mavhub traffic peer 14602+i*10; never sends HEARTBEAT
    . "$SIM_ROS_SETUP"
    [ -f "$REPO_DIR/install/setup.bash" ] && . "$REPO_DIR/install/setup.bash"
    dds_localhost
    exec python3 -u "$REPO_DIR/src/traffic_bridge/traffic_bridge.py" --drone "drone$n" \
      --mavlink "udpin:127.0.0.1:$((14602 + i * 10))" --sysid "$((i + 1))" ;;
  home)
    # SITL: PX4 HOME_POSITION on the mavhub home peer 14603+i*10 -> <ns>out/home_position (ns as drone_core's
    # px4_namespace: /fmu/ for instance 0, /px4_<i>/fmu/ otherwise); never sends HEARTBEAT
    . "$SIM_ROS_SETUP"
    [ -f "$REPO_DIR/install/setup.bash" ] && . "$REPO_DIR/install/setup.bash"
    dds_localhost
    ns=/fmu/; [ "$i" -gt 0 ] && ns=/px4_$i/fmu/
    exec python3 -u "$REPO_DIR/src/geofence_loader/home_publisher.py" \
      --mavlink "udpin:127.0.0.1:$((14603 + i * 10))" --sysid "$((i + 1))" --px4-namespace "$ns" ;;
  *) echo "unknown component $comp" >&2; exit 2 ;;
esac
