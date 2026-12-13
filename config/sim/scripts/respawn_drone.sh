#!/bin/bash
# Clean respawn of one sim drone (default drone1), e.g. after a crash: stop PX4, put its gz model back upright at
# POSE_n, start PX4 (it attaches to the existing model; the unit applies the px4_params.txt baseline), restart
# companions. The model is moved, not removed: a model removed and created again under the same name leaves the old
# NavSat sensor publishing on the same topic (gz-sim), so PX4 would fuse a frozen GPS altitude next to the live one.
set -u
d=${1:-1}; N=${2:-main}
. "$HOME/.config/droneos-sim/state/$N.env" || exit 1
[ -n "$SIM_GZ_PARTITION" ] && export GZ_PARTITION=$SIM_GZ_PARTITION
export GZ_IP=${SIM_GZ_IP:-127.0.0.1}
P=${SIM_UNIT_PREFIX:-droneos}; B=$PX4_DIR/build/px4_sitl_default/bin; i=$((SIM_INSTANCE_BASE + d - 1)); M=${SIM_MODEL}_$i
ts(){ date +%T; }
a=$(timeout 3 "$B/px4-listener" --instance $i vehicle_status -n 1 2>/dev/null | awk '/ arming_state:/{print $2}')
[ "$a" = 2 ] && { echo "drone$d is ARMED, refusing" >&2; exit 1; }
systemctl --user stop $P-home@$N-$d $P-traffic@$N-$d $P-spooler@$N-$d $P-geofence@$N-$d $P-px4@$N-$d; sleep 2
eval pose=\$POSE_$d; IFS=, read -r x y z roll pitch yaw <<< "$pose"
q=$(python3 -c "import math,sys; r,p,y=(float(v or 0)/2 for v in sys.argv[1:4]); c,s=math.cos,math.sin
print(f'w: {c(r)*c(p)*c(y)+s(r)*s(p)*s(y)}, x: {s(r)*c(p)*c(y)-c(r)*s(p)*s(y)}, y: {c(r)*s(p)*c(y)+s(r)*c(p)*s(y)}, z: {c(r)*c(p)*s(y)-s(r)*s(p)*c(y)}')" "$roll" "$pitch" "$yaw")
gz service -s /world/$SIM_WORLD/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
  --req "name: \"$M\", position: {x: ${x:-0}, y: ${y:-0}, z: ${z:-0}}, orientation: {$q}" | tr -d '\n'; echo " moved $M to its spawn pose"
systemctl --user reset-failed $P-px4@$N-$d 2>/dev/null; systemctl --user start $P-px4@$N-$d
m="NOT SEEN"; gz model --list 2>/dev/null | grep -q " $M$" && m=$M
echo "[$(ts)] drone$d: PX4 instance $i, model $m"
journalctl --user -t "$P-px4-baseline@$N-$d" -n 1 -o cat --since "-5min"
# Only the companions sim_up.sh runs (SIM_<X>=1, the default; state files from before these were saved have none)
[ "${SIM_MAVHUB:-1}" = 1 ] && { systemctl --user restart $P-mavhub@$N-$d; sleep 1; }
[ "${SIM_GEOFENCE:-1}" = 1 ] && systemctl --user start $P-geofence@$N-$d
[ "${SIM_SPOOLER:-1}" = 1 ] && systemctl --user start $P-spooler@$N-$d
[ "${SIM_TRAFFIC:-1}" = 1 ] && systemctl --user start $P-traffic@$N-$d
[ "${SIM_HOME:-1}" = 1 ] && systemctl --user start $P-home@$N-$d
echo "[$(ts)] companions restarted"
