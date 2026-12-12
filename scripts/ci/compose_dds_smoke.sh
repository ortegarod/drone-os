#!/usr/bin/env bash
# Smoke test for production Docker Compose localhost-only DDS isolation.
# Brings up an isolated compose project (-p droneos-smoke-$$) using docker/ci/docker-compose.ci.yml,
# verifies ROS 2 node discovery and topic delivery from the rosbridge container, and asserts zero
# wildcard RTPS sockets (0.0.0.0:74xx) and zero RTPS packets on non-loopback interfaces.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SMOKE_PROJECT="droneos-smoke-$$"
SMOKE_TAG="smoke-$$"
SMOKE_STATE_DIR="$(mktemp -d /tmp/droneos-smoke-state.XXXXXX)"
SMOKE_ROS_DOMAIN_ID="${SMOKE_ROS_DOMAIN_ID:-0}"
SMOKE_CAPTURE_SECONDS="${SMOKE_CAPTURE_SECONDS:-120}"
DRONE_CORE_GIT_SHA="${DRONE_CORE_GIT_SHA:-$(git -C "$REPO_DIR" rev-parse --short=12 HEAD 2>/dev/null || echo 0123456789ab)}"

export SMOKE_PROJECT SMOKE_TAG SMOKE_STATE_DIR SMOKE_ROS_DOMAIN_ID DRONE_CORE_GIT_SHA

COMPOSE_FILES=(
    -f "$REPO_DIR/docker/prod/docker-compose.yml"
    -f "$REPO_DIR/docker/prod/docker-compose.web.yml"
    -f "$REPO_DIR/docker/ci/docker-compose.ci.yml"
)

cleanup() {
    local code=$?
    docker compose -p "$SMOKE_PROJECT" "${COMPOSE_FILES[@]}" down -v --remove-orphans >/dev/null 2>&1 || true
    docker image rm -f "droneos-ci-core:$SMOKE_TAG" "droneos-ci-agent:$SMOKE_TAG" "droneos-ci-detector:$SMOKE_TAG" \
        >/dev/null 2>&1 || true
    rm -rf "$SMOKE_STATE_DIR"
    exit "$code"
}
trap cleanup EXIT INT TERM

mkdir -p "$SMOKE_STATE_DIR/onboard_flights" "$SMOKE_STATE_DIR/logs"

echo "[smoke] Building drone_core, micro_agent and object_detector images (project=$SMOKE_PROJECT)..."
docker compose -p "$SMOKE_PROJECT" "${COMPOSE_FILES[@]}" build drone_core micro_agent object_detector

echo "[smoke] Starting onboard and bridge containers..."
docker compose -p "$SMOKE_PROJECT" "${COMPOSE_FILES[@]}" up -d --no-build

EXPECTED_PATTERNS=(
    "^/drone1$"
    "^/drone1_patrol$"
    "^/drone1_landing$"
    "^/drone1_lz_assessor$"
    "^/drone1_object_detector$"
    "geofence_loader"
    "flight_spooler"
    "traffic_bridge"
    "home_publisher"
    "rosbridge_websocket"
    "web_video_server"
)

echo "[smoke] Waiting for ROS 2 node discovery from ${SMOKE_PROJECT}-rosbridge..."
NODES=""
for _ in $(seq 1 30); do
    NODES="$(docker exec "${SMOKE_PROJECT}-rosbridge" bash -lc \
        '. /opt/ros/humble/setup.bash && . /root/ws_droneOS/install/setup.bash && ros2 node list --no-daemon' \
        2>/dev/null || true)"
    all_ok=1
    for pat in "${EXPECTED_PATTERNS[@]}"; do
        if ! printf '%s\n' "$NODES" | grep -Eq "$pat"; then
            all_ok=0
            break
        fi
    done
    if [ "$all_ok" = 1 ]; then
        break
    fi
    sleep 2
done

for pat in "${EXPECTED_PATTERNS[@]}"; do
    if ! printf '%s\n' "$NODES" | grep -Eq "$pat"; then
        echo "[smoke] FAIL: expected node matching '$pat' not discovered from rosbridge. Seen:" >&2
        printf '%s\n' "$NODES" >&2
        docker compose -p "$SMOKE_PROJECT" "${COMPOSE_FILES[@]}" ps >&2 || true
        exit 1
    fi
done
echo "[smoke] Discovered nodes:"
printf '%s\n' "$NODES" | sed 's/^/  /'

echo "[smoke] Verifying DDS topic data delivery (/drone1/drone_state and /drone1/capabilities)..."
docker exec "${SMOKE_PROJECT}-rosbridge" bash -lc \
    '. /opt/ros/humble/setup.bash && . /root/ws_droneOS/install/setup.bash && timeout 15 ros2 topic echo --once /drone1/drone_state >/dev/null'
docker exec "${SMOKE_PROJECT}-rosbridge" bash -lc \
    '. /opt/ros/humble/setup.bash && . /root/ws_droneOS/install/setup.bash && timeout 15 ros2 topic echo --once /drone1/capabilities >/dev/null'

echo "[smoke] Verifying delivery to a non-root process (the sim host units run as the login user)..."
docker exec -u 1000:1000 -e HOME=/tmp "${SMOKE_PROJECT}-rosbridge" bash -c \
    '. /opt/ros/humble/setup.bash && timeout 15 ros2 topic echo --once --no-daemon /drone1/capabilities >/dev/null'

if [ "$(docker inspect -f '{{.State.Running}}' "${SMOKE_PROJECT}-micro_agent")" != "true" ]; then
    echo "[smoke] FAIL: micro_agent container is not running" >&2
    docker logs "${SMOKE_PROJECT}-micro_agent" >&2 || true
    exit 1
fi

echo "[smoke] Checking RTPS UDP sockets (port range 7400-7699)..."
RTPS_SOCKETS="$(ss -H -uln | awk '{print $4}' | grep -E ':7[4-6][0-9]{2}$' || true)"
if [ -z "$RTPS_SOCKETS" ]; then
    echo "[smoke] FAIL: expected localhost RTPS UDP sockets in 7400-7699, found none" >&2
    exit 1
fi
BAD_SOCKETS="$(printf '%s\n' "$RTPS_SOCKETS" | grep -Ev '^(127\.0\.0\.1|239\.255\.0\.1):' || true)"
if [ -n "$BAD_SOCKETS" ]; then
    echo "[smoke] FAIL: wildcard or off-loopback RTPS sockets detected:" >&2
    printf '%s\n' "$BAD_SOCKETS" >&2
    exit 1
fi
echo "[smoke] RTPS sockets bound exclusively to loopback/multicast-lo ($(printf '%s\n' "$RTPS_SOCKETS" | wc -l) sockets, 0 wildcard)."

echo "[smoke] Checking multicast group memberships on non-loopback interfaces..."
NON_LO_MCAST="$(ip maddr show | awk '
    /^[0-9]+:/ { iface=$2 }
    iface != "lo" && /239\.255\.0\.1/ { print iface ": " $0 }
')"
if [ -n "$NON_LO_MCAST" ]; then
    echo "[smoke] FAIL: 239.255.0.1 joined on non-loopback interface:" >&2
    printf '%s\n' "$NON_LO_MCAST" >&2
    exit 1
fi

IFACE="$(ip route show default 2>/dev/null | awk '/default/ {print $5; exit}')"
if [ -z "$IFACE" ]; then
    IFACE="$(ip -o link show up | awk -F': ' '$2 != "lo" {print $2; exit}')"
fi

if [ -n "$IFACE" ] && [ "$SMOKE_CAPTURE_SECONDS" -gt 0 ]; then
    echo "[smoke] Capturing UDP 7400-7700 on primary non-loopback interface for ${SMOKE_CAPTURE_SECONDS}s..."
    PCAP_OUT="$SMOKE_STATE_DIR/tcpdump.out"
    {
        if sudo -n true 2>/dev/null && command -v tcpdump >/dev/null 2>&1; then
            sudo -n timeout "$SMOKE_CAPTURE_SECONDS" tcpdump -ni "$IFACE" 'udp and portrange 7400-7700' || true
        else
            docker run --rm --net=host --cap-add=NET_RAW --cap-add=NET_ADMIN ubuntu:22.04 bash -lc \
                "apt-get -qq update && apt-get -qq install -y tcpdump >/dev/null && timeout $SMOKE_CAPTURE_SECONDS tcpdump -ni '$IFACE' 'udp and portrange 7400-7700'" || true
        fi
    } >"$PCAP_OUT" 2>&1
    PKT_LINE="$(grep -Eo '[0-9]+ packets captured' "$PCAP_OUT" | tail -n 1 || true)"
    if [ "$PKT_LINE" != "0 packets captured" ]; then
        echo "[smoke] FAIL: expected '0 packets captured' on non-loopback interface, got '${PKT_LINE:-unknown}':" >&2
        cat "$PCAP_OUT" >&2
        exit 1
    fi
    echo "[smoke] Verified: $PKT_LINE on non-loopback interface over ${SMOKE_CAPTURE_SECONDS}s."
fi

echo "[smoke] Stopping every container: each must exit 0 well inside the 10 s stop timeout..."
mapfile -t CONTAINERS < <(docker compose -p "$SMOKE_PROJECT" "${COMPOSE_FILES[@]}" ps -q)
stop_start="$(date +%s)"
docker compose -p "$SMOKE_PROJECT" "${COMPOSE_FILES[@]}" stop -t 10 >/dev/null 2>&1
stop_secs=$(( $(date +%s) - stop_start ))
bad_stop=0
for c in "${CONTAINERS[@]}"; do
    name="$(docker inspect -f '{{.Name}}' "$c")"
    code="$(docker inspect -f '{{.State.ExitCode}}' "$c")"
    echo "  ${name#/} exit=$code"
    if [ "$code" != 0 ]; then
        bad_stop=1
    fi
done
if [ "$bad_stop" = 1 ] || [ "$stop_secs" -ge 8 ]; then
    echo "[smoke] FAIL: unclean stop (a non-zero exit above, or stop took ${stop_secs}s of the 10 s timeout)" >&2
    exit 1
fi
echo "[smoke] Clean stop: ${#CONTAINERS[@]} containers exited 0 in ${stop_secs}s."

echo "[smoke] PASS: localhost-only DDS discovery, topic delivery, off-host isolation and clean stop verified."
