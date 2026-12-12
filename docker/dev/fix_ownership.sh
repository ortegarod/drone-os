#!/usr/bin/env bash
# Give root-owned files in the repo back to you.
#
# Dev containers run as root and some write into bind mounts of this repo: colcon build/, install/ and log/ from ad-hoc
# `docker run ... colcon build` and older dev images, drone_core's runtime logs/, __pycache__ / .pytest_cache /
# *.egg-info from tests run in a container, web_interface/frontend/dist from the old root frontend image, and empty
# mount points Docker creates for anonymous volumes (web_interface/frontend/node_modules). Host builds then fail with
# EACCES. The dev compose files avoid most of it now (frontend runs as the host user, the drone_core containers chown
# build/ and install/ after colcon); this cleans what is already there and what root still writes at runtime (logs/).
#
#   docker/dev/fix_ownership.sh       # chown every root-owned path under the repo to the current user
#   docker/dev/fix_ownership.sh -n    # only list them
#
# Uses a throwaway container (Docker group is enough, no sudo). Contents are untouched; only the owner changes.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
uid="$(id -u)"
gid="$(id -g)"

if [ "$uid" = 0 ]; then
    echo "run this as the developer user, not root" >&2
    exit 1
fi

if [ "${1:-}" = "-n" ]; then
    find "$REPO" -xdev -user 0 2>/dev/null | sed "s|^$REPO/||" | sort
    exit 0
fi

count="$(find "$REPO" -xdev -user 0 2>/dev/null | wc -l)"
if [ "$count" = 0 ]; then
    echo "no root-owned files under $REPO"
    exit 0
fi
echo "chown $count root-owned path(s) under $REPO to $uid:$gid"
docker run --rm -v "$REPO:/repo" alpine sh -c "find /repo -xdev -user 0 -exec chown -h $uid:$gid {} +"
left="$(find "$REPO" -xdev -user 0 2>/dev/null | wc -l)"
echo "done; $left root-owned path(s) left"
