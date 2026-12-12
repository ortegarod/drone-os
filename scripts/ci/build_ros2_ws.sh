#!/usr/bin/env bash
# Install ROS 2 dependencies, build packages up to drone_patrol, drone_landing and drone_core,
# and run their unit tests. Expects ROS 2 Humble sourced.
set -euo pipefail

if [ "$#" -ne 0 ]; then
  echo "Usage: $0 (run from repository root with no arguments)" >&2
  exit 2
fi

if [ ! -d "src" ]; then
  echo "ERROR: Run $0 from the DroneOS repository root (missing src/)." >&2
  exit 2
fi

if [ -z "${ROS_DISTRO:-}" ]; then
  echo "ERROR: ROS 2 environment is not sourced (ROS_DISTRO is unset)." >&2
  exit 1
fi

if [ "$(id -u)" -eq 0 ]; then
  apt-get update -qq
else
  sudo apt-get update -qq
fi

if [ ! -d /etc/ros/rosdep/sources.list.d ] || [ -z "$(ls -A /etc/ros/rosdep/sources.list.d 2>/dev/null)" ]; then
  if [ "$(id -u)" -eq 0 ]; then
    rosdep init
  else
    sudo rosdep init
  fi
fi
rosdep update --rosdistro="$ROS_DISTRO"

mapfile -t pkg_paths < <(colcon list --base-paths src --paths-only --packages-up-to drone_patrol drone_landing drone_core)
if [ "${#pkg_paths[@]}" -eq 0 ]; then
  echo "ERROR: colcon found no packages for drone_patrol / drone_landing / drone_core under src/." >&2
  exit 1
fi

rosdep install --from-paths "${pkg_paths[@]}" --ignore-src --rosdistro="$ROS_DISTRO" -y

colcon build --base-paths src --packages-up-to drone_patrol drone_landing drone_core

test_rc=0
colcon test --base-paths src --packages-select drone_core drone_patrol drone_landing || test_rc=$?
colcon test-result --verbose
if [ "$test_rc" -ne 0 ]; then
  exit "$test_rc"
fi
