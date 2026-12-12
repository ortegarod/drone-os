#!/usr/bin/env bash
# Write /etc/udev/rules.d/99-droneos-px4.rules on the companion computer.
#
# Usage:
#   write_udev_rules.sh
#       List the serial devices this computer has, then exit.
#   sudo write_udev_rules.sh --dds DEVICE --mavlink DEVICE [--match path|serial] [--yes] [--no-reload]
#       DEVICE is the adapter or UART wired to TELEM2 (--dds) and TELEM1 (--mavlink),
#       e.g. /dev/ttyUSB0, a /dev/serial/by-path/... link, or /dev/ttyAMA2.
#       --match path   (default) match a USB adapter on the USB port it is plugged into
#       --match serial match a USB adapter on its serial number (needs a unique serial)
#       --yes          remove old rule files for the earlier pixhawk-* names without asking
#       --no-reload    don't reload udev afterwards
#
# The px4-usb rules come from config/udev/99-droneos-px4.rules in this repo. Running the
# script again with the same devices writes the same file.
#
# Environment (for tests): UDEVADM (default udevadm), DRONEOS_UDEV_RULES_DIR
# (default /etc/udev/rules.d), DRONEOS_DEV_DIR (default /dev).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TEMPLATE="${SCRIPT_DIR}/../../config/udev/99-droneos-px4.rules"
UDEVADM="${UDEVADM:-udevadm}"
RULES_DIR="${DRONEOS_UDEV_RULES_DIR:-/etc/udev/rules.d}"
DEV_DIR="${DRONEOS_DEV_DIR:-/dev}"
OUT="${RULES_DIR}/99-droneos-px4.rules"
PERMS='GROUP="dialout", MODE="0660"'

die() { echo "error: $*" >&2; exit 1; }

list_devices() {
    echo "Serial devices on this computer:"
    local d found=0
    for d in "${DEV_DIR}"/serial/by-id/* "${DEV_DIR}"/serial/by-path/* "${DEV_DIR}"/ttyAMA*; do
        [ -e "$d" ] || continue
        found=1
        if [ -L "$d" ]; then
            echo "  $d -> $(readlink -f "$d")"
        else
            echo "  $d"
        fi
    done
    [ "$found" = 1 ] || echo "  (none found)"
    echo
    echo "Plug in one adapter at a time to see which is which, then run:"
    echo "  sudo $0 --dds <TELEM2 device> --mavlink <TELEM1 device>"
}

prop() {  # prop NAME PROPERTIES -> value or empty
    printf '%s\n' "$2" | sed -n "s/^$1=//p" | head -n 1
}

rule_for() {  # rule_for DEVICE SYMLINK MATCH
    local dev="$1" link="$2" match="$3" real base props
    real="$(readlink -f "$dev")" || die "$dev does not exist"
    base="$(basename "$real")"
    case "$base" in
        ttyAMA*)
            echo "SUBSYSTEM==\"tty\", KERNEL==\"${base}\", SYMLINK+=\"${link}\", ${PERMS}"
            return
            ;;
    esac
    props="$("$UDEVADM" info --query=property --name="$real")" || die "udevadm has no record of $dev"
    if [ "$match" = path ]; then
        local id_path
        id_path="$(prop ID_PATH "$props")"
        [ -n "$id_path" ] || die "$dev has no ID_PATH; try --match serial"
        echo "SUBSYSTEM==\"tty\", ENV{ID_PATH}==\"${id_path}\", SYMLINK+=\"${link}\", ${PERMS}"
    else
        local vid pid serial
        vid="$(prop ID_VENDOR_ID "$props")"
        pid="$(prop ID_MODEL_ID "$props")"
        serial="$(prop ID_SERIAL_SHORT "$props")"
        { [ -n "$vid" ] && [ -n "$pid" ]; } || die "$dev is not a USB adapter; use --match path"
        case "$serial" in
            ""|0|00|000|0000|0001)
                die "$dev has serial '${serial}', a factory default shared by many adapters; use --match path"
                ;;
        esac
        echo "SUBSYSTEM==\"tty\", ENV{ID_VENDOR_ID}==\"${vid}\", ENV{ID_MODEL_ID}==\"${pid}\", ENV{ID_SERIAL_SHORT}==\"${serial}\", SYMLINK+=\"${link}\", ${PERMS}"
    fi
}

DDS="" MAVLINK="" MATCH=path YES=0 RELOAD=1
while [ $# -gt 0 ]; do
    case "$1" in
        --dds) DDS="${2:-}"; shift 2 ;;
        --mavlink) MAVLINK="${2:-}"; shift 2 ;;
        --match) MATCH="${2:-}"; shift 2 ;;
        --yes) YES=1; shift ;;
        --no-reload) RELOAD=0; shift ;;
        -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
        *) die "unknown argument $1 (see --help)" ;;
    esac
done

if [ -z "$DDS" ] && [ -z "$MAVLINK" ]; then
    list_devices
    exit 0
fi
{ [ -n "$DDS" ] && [ -n "$MAVLINK" ]; } || die "give both --dds and --mavlink"
case "$MATCH" in path|serial) ;; *) die "--match must be path or serial" ;; esac
[ -f "$TEMPLATE" ] || die "missing $TEMPLATE"

DDS_RULE="$(rule_for "$DDS" px4-dds "$MATCH")"
MAV_RULE="$(rule_for "$MAVLINK" px4-mavlink "$MATCH")"
[ "${DDS_RULE/px4-dds/X}" != "${MAV_RULE/px4-mavlink/X}" ] || die "--dds and --mavlink are the same device"

NEW="$(
    echo "# Written by scripts/hw/write_udev_rules.sh; run it again to change this file."
    cat "$TEMPLATE"
    echo
    echo "# This companion's links"
    echo "$DDS_RULE"
    echo "$MAV_RULE"
)"

if [ -f "$OUT" ] && [ "$(cat "$OUT")" = "$NEW" ]; then
    echo "$OUT unchanged"
else
    mkdir -p "$RULES_DIR"
    printf '%s\n' "$NEW" > "$OUT" || die "can't write $OUT (run with sudo)"
    chmod 0644 "$OUT"
    echo "wrote $OUT:"
    echo "  $DDS_RULE"
    echo "  $MAV_RULE"
fi

# Earlier DroneOS versions named the links /dev/pixhawk-*; those rules would now point
# at the wrong port, so offer to remove them.
for old in "$RULES_DIR"/*.rules; do
    { [ -f "$old" ] && [ "$old" != "$OUT" ]; } || continue
    grep -q 'SYMLINK+="pixhawk-' "$old" || continue
    echo
    echo "Old rule file $old:"
    sed 's/^/  /' "$old"
    answer=n
    if [ "$YES" = 1 ]; then
        answer=y
    else
        read -r -p "Remove it? [y/N] " answer || answer=n
    fi
    case "$answer" in
        y|Y|yes) rm -f "$old"; echo "removed $old" ;;
        *) echo "kept $old; remove it by hand once the new names work" ;;
    esac
done

if [ "$RELOAD" = 1 ]; then
    "$UDEVADM" control --reload-rules
    "$UDEVADM" trigger --subsystem-match=tty --action=add
    echo "udev reloaded; check: ls -l /dev/px4-dds /dev/px4-mavlink"
fi
