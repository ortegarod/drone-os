#!/bin/bash
# Move a spawned target (person/car/walker) to N/E metres from drone1 home, e.g. into the Home landing cylinder
# for the occupied-landing-zone drill. Usage: place_target.sh NAME N E [YAW_ENU] [SIM_NAME]
# Moving "walker" stops the walker unit first (it would move the model back on its loop); "walker resume" restarts it.
. "$HOME/.config/droneos-sim/state/${5:-main}.env" || exit 1
[ -n "$SIM_GZ_PARTITION" ] && export GZ_PARTITION=$SIM_GZ_PARTITION
export GZ_IP=${SIM_GZ_IP:-127.0.0.1}
P=${SIM_UNIT_PREFIX:-droneos}
if [ "$1" = walker ] && [ "$2" = resume ]; then systemctl --user start "$P-walker@$SIM_NAME"; echo "walker resumed"; exit 0; fi
[ $# -ge 3 ] || { echo "usage: $0 NAME N E [YAW_ENU] [SIM_NAME] | $0 walker resume" >&2; exit 2; }
[ "$1" = walker ] && systemctl --user stop "$P-walker@$SIM_NAME"
read -r x y qz qw < <(python3 -c "import math;print(round($HOME_GZ_X+$3,2),round($HOME_GZ_Y+$2,2),math.sin(${4:-0}/2),math.cos(${4:-0}/2))")
printf 'place %-14s N=%s E=%s: ' "$1" "$2" "$3"
gz service -s /world/$SIM_WORLD/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
  --req "name: \"$1\", position: {x: $x, y: $y, z: -0.1}, orientation: {z: $qz, w: $qw}" | tr -d '\n'; echo
