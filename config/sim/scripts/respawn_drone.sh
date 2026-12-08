#!/bin/bash
# Clean respawn of one sim drone (default drone1), the sim_up way: stop PX4, remove its gz model, start PX4
# (spawns at POSE_n), apply px4_params.txt set-default + navigator restart, refresh the params snapshot, restart companions.
set -u
d=${1:-1}; N=${2:-main}
. "$HOME/.config/droneos-sim/state/$N.env" || exit 1
[ -n "$SIM_GZ_PARTITION" ] && export GZ_PARTITION=$SIM_GZ_PARTITION
P=${SIM_UNIT_PREFIX:-droneos}; B=$PX4_DIR/build/px4_sitl_default/bin; i=$((SIM_INSTANCE_BASE + d - 1)); M=${SIM_MODEL}_$i
ts(){ date +%T; }
a=$($B/px4-listener --instance $i vehicle_status -n 1 2>/dev/null | awk '/ arming_state:/{print $2}')
[ "$a" = 2 ] && { echo "drone$d is ARMED, refusing" >&2; exit 1; }
systemctl --user stop $P-traffic@$N-$d $P-spooler@$N-$d $P-geofence@$N-$d $P-px4@$N-$d; sleep 2
gz service -s /world/$SIM_WORLD/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 5000 --req "name: \"$M\", type: MODEL" | tr -d '\n'; echo " removed $M"
for t in $(seq 1 20); do gz model --list 2>/dev/null | grep -q " $M$" || break; sleep 1; done
systemctl --user reset-failed $P-px4@$N-$d 2>/dev/null; systemctl --user start $P-px4@$N-$d
m="NOT SEEN"; for t in $(seq 1 90); do gz model --list 2>/dev/null | grep -q " $M$" && { m=$M; break; }; sleep 1; done
echo "[$(ts)] drone$d: PX4 instance $i, model $m"
for t in $(seq 1 30); do timeout 3 $B/px4-param --instance $i show SYS_AUTOSTART >/dev/null 2>&1 && break; sleep 1; done
grep -vE '^\s*(#|$)' "$SIM_DIR/px4_params.txt" | while read -r p v; do timeout 3 $B/px4-param --instance $i set-default "$p" "$v" >/dev/null; done
timeout 5 $B/px4-navigator --instance $i stop >/dev/null 2>&1; sleep 1; timeout 5 $B/px4-navigator --instance $i start >/dev/null 2>&1
echo "[$(ts)] params applied + navigator restarted"
python3 - "$B/px4-param" "$i" "$HOME/.local/state/droneos/px4_params_drone$d.json" <<'PY'
import json, math, os, subprocess, sys
b, inst, out = sys.argv[1:4]
keys = [
    "NAV_DLL_ACT", "COM_DL_LOSS_T", "COM_FAIL_ACT_T", "RTL_TYPE", "RTL_RETURN_ALT",
    "RTL_MIN_DIST", "RTL_CONE_ANG",
    "COM_OBL_RC_ACT", "COM_LOW_BAT_ACT", "GF_ACTION", "GF_MAX_HOR_DIST", "GF_MAX_VER_DIST",
    "EKF2_HGT_REF", "EKF2_BARO_CTRL", "EKF2_BARO_NOISE", "EKF2_NOAID_TOUT",
    "COM_ARM_WO_GPS", "COM_POSCTL_NAVL", "COM_POS_FS_EPH", "COM_POS_FS_DELAY",
    "MPC_LAND_SPEED", "NAV_TRAFF_AVOID",
]
snap = {}
for k in keys:
    r = subprocess.run([b, "--instance", inst, "show", "-q", k], capture_output=True, text=True, timeout=3)
    s = r.stdout.strip()
    if r.returncode != 0 or not s:
        continue
    try:
        v = int(s) if s.lstrip("-").isdigit() else round(float(s), 6)
        if not (isinstance(v, float) and not math.isfinite(v)): snap[k] = v
    except ValueError: pass
with open(out + ".tmp", "w", encoding="utf-8") as fp:
    json.dump(snap, fp, separators=(",", ":"), allow_nan=False)
os.replace(out + ".tmp", out)
print("snapshot", len(snap), "params")
PY
systemctl --user restart $P-mavhub@$N-$d; sleep 1; systemctl --user start $P-geofence@$N-$d $P-spooler@$N-$d $P-traffic@$N-$d
echo "[$(ts)] companions restarted"
