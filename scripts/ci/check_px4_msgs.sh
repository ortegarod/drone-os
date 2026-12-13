#!/usr/bin/env bash
# Verify that vendored src/px4_msgs .msg and .srv files match the PX4 tag
# declared in config/bvlos_release.json byte-for-byte, and run
# px4-ros2-interface-lib's message compatibility check against that PX4 tree.
# Since PX4 v1.16 the current version of each versioned message lives in
# msg/versioned/ (srv/versioned/); px4_msgs ships them flat in msg/ (srv/), so
# both PX4 directories are compared against the one px4_msgs directory. The
# message history in msg/px4_msgs_old/ is only for PX4's translation node,
# which DroneOS doesn't run, and is not vendored.
set -euo pipefail

if [ "$#" -ne 0 ]; then
  echo "Usage: $0 (run from repository root with no arguments)" >&2
  exit 2
fi

if [ ! -f "config/bvlos_release.json" ] || [ ! -d "src/px4_msgs" ]; then
  echo "ERROR: Run $0 from the DroneOS repository root." >&2
  exit 2
fi

PX4_VERSION="$(python3 -c '
import json, sys
with open("config/bvlos_release.json", encoding="utf-8") as f:
    ver = json.load(f).get("px4_firmware_version")
if not isinstance(ver, str) or not ver.strip():
    sys.exit("ERROR: config/bvlos_release.json must set non-empty px4_firmware_version")
print(ver.strip())
')"
PX4_TAG="v${PX4_VERSION#v}"

TMP_WORK_DIR="$(mktemp -d)"
cleanup() {
  rm -rf "$TMP_WORK_DIR"
}
trap cleanup EXIT

if [ -n "${PX4_DIR:-}" ]; then
  if [ ! -d "$PX4_DIR/msg" ]; then
    echo "ERROR: PX4_DIR='$PX4_DIR' does not contain a msg/ directory." >&2
    exit 2
  fi
  PX4_SRC="$PX4_DIR"
  echo "Checking src/px4_msgs against PX4_DIR=$PX4_SRC (expected PX4 $PX4_TAG)..."
else
  PX4_SRC="$TMP_WORK_DIR/px4"
  echo "Fetching PX4-Autopilot $PX4_TAG msg/ and srv/..."
  git init -q "$PX4_SRC"
  git -C "$PX4_SRC" remote add origin https://github.com/PX4/PX4-Autopilot.git
  git -C "$PX4_SRC" sparse-checkout set msg srv
  git -C "$PX4_SRC" fetch -q --depth 1 --filter=blob:none origin tag "$PX4_TAG"
  git -C "$PX4_SRC" checkout -q FETCH_HEAD
fi

if ! compgen -G "$PX4_SRC/msg/*.msg" > /dev/null; then
  echo "ERROR: No .msg files found in $PX4_SRC/msg." >&2
  exit 2
fi

rc=0

compare_top_level() {
  local subdir="$1"
  local ext="$2"
  local left_dir="src/px4_msgs/$subdir"
  local names_file="$TMP_WORK_DIR/${subdir}.names"
  : > "$names_file"

  if [ -d "$left_dir" ]; then
    find "$left_dir" -maxdepth 1 -type f -name "*.${ext}" -printf '%f\n' >> "$names_file"
  fi
  local right_dir
  for right_dir in "$PX4_SRC/$subdir" "$PX4_SRC/$subdir/versioned"; do
    if [ -d "$right_dir" ]; then
      find "$right_dir" -maxdepth 1 -type f -name "*.${ext}" -printf '%f\n' >> "$names_file"
    fi
  done

  local base
  while IFS= read -r base; do
    [ -n "$base" ] || continue
    local left_file="$left_dir/$base"
    local right_file="$PX4_SRC/$subdir/$base"
    if [ -f "$PX4_SRC/$subdir/versioned/$base" ]; then
      if [ -f "$right_file" ]; then
        echo "AMBIGUOUS in PX4 ($PX4_TAG): $subdir/$base and $subdir/versioned/$base"
        rc=1
        continue
      fi
      right_file="$PX4_SRC/$subdir/versioned/$base"
    fi
    if [ ! -f "$left_file" ]; then
      echo "ONLY in PX4 ($PX4_TAG): $subdir/$base"
      rc=1
    elif [ ! -f "$right_file" ]; then
      echo "ONLY in src/px4_msgs: $subdir/$base"
      rc=1
    elif ! cmp -s "$left_file" "$right_file"; then
      echo "DIFFER: $subdir/$base"
      rc=1
    fi
  done < <(LC_ALL=C sort -u "$names_file")
}

compare_top_level "msg" "msg"
compare_top_level "srv" "srv"

if [ "$rc" -eq 0 ]; then
  echo "OK: src/px4_msgs .msg and .srv files match PX4 $PX4_TAG (msg/, msg/versioned/, srv/, srv/versioned/)."
else
  echo "FAILED: src/px4_msgs .msg/.srv files differ from PX4 $PX4_TAG."
fi

COMPAT_SCRIPT="src/px4-ros2-interface-lib/scripts/check-message-compatibility.py"
if [ ! -f "$COMPAT_SCRIPT" ]; then
  echo "ERROR: Missing $COMPAT_SCRIPT (is the submodule initialized?)" >&2
  exit 1
fi

python3 "$COMPAT_SCRIPT" -v src/px4_msgs "$PX4_SRC" || rc=1

exit "$rc"
