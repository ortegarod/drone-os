#!/bin/bash
# Restart the containers that hold state in PX4 (patrol/landing mode registrations, the sim camera, detectors) after
# sim_up restarted PX4. Usage: restart_px4_clients.sh <px4 bin dir> <first instance> <drones> <agent container> <containers...>
# - Only containers that are running: a stopped dev project starts later in its own order (micro_agent first, then
#   the nodes that depend on it); "docker restart" of a stopped container would start it before micro_agent.
# - Nothing while the agent container is stopped: the nodes would find no PX4 to register with.
# - Only once every PX4 uxrce_dds_client exchanges data with the agent ("connected" with payload rx > 0): a new
#   session spends its first seconds in time sync, and churning registrations then is what to avoid.
B=$1; BASE=$2; N=$3; AGENT=$4; shift 4
DOCKER=${DOCKER:-docker}
WAIT_S=${RESTART_WAIT_S:-90}
running=$($DOCKER ps --format '{{.Names}}' 2>/dev/null)
is_running() { grep -qx "$1" <<<"$running"; }
want=(); for c in "$@"; do is_running "$c" && want+=("$c"); done
[ ${#want[@]} = 0 ] && { echo "post-up: none of $* running, nothing to restart"; exit 0; }
is_running "$AGENT" || { echo "post-up: $AGENT not running: not restarting ${want[*]}"; exit 0; }
linked() {  # instance -> 0 when its client is in a session and receiving from the agent
  local s; s=$(timeout 4 "$B/px4-uxrce_dds_client" --instance "$1" status 2>&1)
  grep -q 'Running, connected' <<<"$s" && grep -E 'Payload rx: +[1-9][0-9]* B/s' <<<"$s" >/dev/null
}
for t in $(seq 1 "$WAIT_S"); do
  ok=1; for i in $(seq "$BASE" $((BASE + N - 1))); do linked "$i" || { ok=0; break; }; done
  [ $ok = 1 ] && break; sleep 1
done
[ $ok = 1 ] || { echo "post-up: PX4 instance $i has no DDS link to $AGENT after ${WAIT_S} s: not restarting ${want[*]}" >&2; exit 1; }
echo "post-up: PX4 DDS links up after ${t} s, restarting ${want[*]}"
$DOCKER restart "${want[@]}" >/dev/null
